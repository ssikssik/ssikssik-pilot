use super::{abi::RawTransfer, api::Api, Usb};
use crate::{transport::Transfer, Error};
use std::{cell::Cell, ptr::NonNull, rc::Rc};

struct Pending {
    pointer: NonNull<RawTransfer>,
    api: Rc<Api>,
    finished: Box<Cell<bool>>,
    submitted: bool,
}
impl Pending {
    fn new(api: &Rc<Api>) -> Result<Self, Error> {
        // SAFETY: libusb allocates an aligned transfer with zero isochronous descriptors; its paired free owns teardown.
        let pointer = NonNull::new(unsafe { (api.alloc)(0) }).ok_or(Error::Allocation(64))?;
        Ok(Self {
            pointer,
            api: Rc::clone(api),
            finished: Box::new(Cell::new(false)),
            submitted: false,
        })
    }
    fn active(&self) -> bool {
        self.submitted && !self.finished.get()
    }
}
impl Drop for Pending {
    fn drop(&mut self) {
        // SAFETY: Batch drains all submitted terminal callbacks before dropping Pending; this pointer has one owner.
        unsafe { (self.api.free)(self.pointer.as_ptr()) };
    }
}

// libusb invokes callbacks on the thread handling this context's events. Rc makes
// Usb !Send/!Sync, and only this owner calls handle_events. No callback allocates,
// indexes, returns an error or unwinds; the boxed Cell stays put until drain ends.
unsafe extern "C" fn completed(transfer: *mut RawTransfer) {
    // SAFETY: libusb supplies the submitted transfer still owned by Pending; user_data is its stable boxed Cell.
    let cell = unsafe { (*transfer).user_data.cast::<Cell<bool>>() };
    // SAFETY: the Cell allocation lives through this terminal callback on its only event-handling thread.
    unsafe { &*cell }.set(true);
}

const LIBUSB_ERROR_NOT_FOUND: i32 = -5;
const LIBUSB_ERROR_INTERRUPTED: i32 = -10;
const MAX_CONSECUTIVE_EVENT_ERRORS: u32 = 8;

fn drain_loop(
    mut has_active: impl FnMut() -> bool,
    mut cancel_all: impl FnMut(),
    mut handle_events: impl FnMut() -> i32,
    mut failure: Option<(i32, &'static str)>,
) -> (Option<(i32, &'static str)>, bool) {
    let mut cancelled = false;
    let mut consecutive_errors = 0_u32;
    while has_active() {
        if failure.is_some() && !cancelled {
            cancel_all();
            cancelled = true;
        }
        let code = handle_events();
        if code < 0 && code != LIBUSB_ERROR_INTERRUPTED {
            if failure.is_none() {
                failure = Some((code, "libusb_handle_events"));
            }
            consecutive_errors = consecutive_errors.saturating_add(1);
            if consecutive_errors >= MAX_CONSECUTIVE_EVENT_ERRORS {
                return (failure, true);
            }
        } else if code >= 0 {
            consecutive_errors = 0;
        }
    }
    (failure, false)
}

struct Batch<'a> {
    usb: &'a Usb,
    pending: Vec<Pending>,
    requests: &'a mut [Transfer],
    drain_aborted: bool,
}
/// Leaks what libusb may still write after an aborted drain: the transfer, its
/// completion Cell and its data. The worker exits right after this failure.
fn abandon<T>(pending: &mut Vec<T>, requests: &mut [Transfer], is_active: impl Fn(&T) -> bool) {
    for (index, item) in pending.drain(..).enumerate() {
        if is_active(&item) {
            if let Some(request) = requests.get_mut(index) {
                std::mem::forget(std::mem::take(&mut request.data));
            }
            std::mem::forget(item);
        }
    }
}
impl Batch<'_> {
    fn drain(&mut self, failure: Option<(i32, &'static str)>) -> Option<(i32, &'static str)> {
        let usb = self.usb;
        let pending = &self.pending;
        let (result, aborted) = drain_loop(
            || pending.iter().any(Pending::active),
            || {
                for item in pending.iter().filter(|item| item.active()) {
                    // SAFETY: submitted transfers are still live; cancellation is followed by mandatory callback drain.
                    let code = unsafe { (usb.api.cancel)(item.pointer.as_ptr()) };
                    if code < 0 && code != LIBUSB_ERROR_NOT_FOUND {
                        eprintln!("usbgpu: USB cancellation failed; awaiting terminal callback");
                    }
                }
            },
            || {
                let mut interval = libc::timeval {
                    tv_sec: 0,
                    tv_usec: 10000,
                };
                // SAFETY: this !Send owner handles its live context with no other event thread; transfer/data remain owned.
                unsafe { (usb.api.events)(usb.context, &mut interval, std::ptr::null_mut()) }
            },
            failure,
        );
        if aborted {
            self.drain_aborted = true;
            eprintln!(
                "usbgpu: aborting USB event drain after {MAX_CONSECUTIVE_EVENT_ERRORS} consecutive libusb errors"
            );
        }
        result
    }
}
impl Drop for Batch<'_> {
    fn drop(&mut self) {
        // Also protect cancellation/unwinding paths: a transfer may never be
        // freed while libusb can still access its buffer or completion Cell.
        if !self.drain_aborted && self.pending.iter().any(Pending::active) {
            if let Some((code, operation)) = self.drain(Some((-1, "USB batch unwound"))) {
                eprintln!("usbgpu: {operation}: {}", self.usb.api.text(code));
            }
        }
        abandon(&mut self.pending, self.requests, Pending::active);
    }
}

impl Usb {
    pub(super) fn batch_owned(&mut self, requests: &mut [Transfer]) -> Result<(), Error> {
        if requests.len() > 124 {
            return Err(Error::Contract("USB batch exceeds 31 four-transfer slots"));
        }
        let usb = &*self;
        let mut batch = Batch {
            usb,
            pending: Vec::with_capacity(requests.len()),
            requests,
            drain_aborted: false,
        };
        for request in batch.requests.iter_mut() {
            let length = i32::try_from(request.data.len())
                .map_err(|_| Error::Contract("USB stream buffer size"))?;
            let mut item = Pending::new(&usb.api)?;
            // SAFETY: this aligned transfer has not been submitted; its exclusive fields match checked SDK layout.
            let transfer = unsafe { item.pointer.as_mut() };
            transfer.handle = usb.handle;
            transfer.flags = 0;
            transfer.endpoint = request.endpoint;
            transfer.kind = if request.stream.is_some() { 4 } else { 2 };
            transfer.timeout = request.timeout_ms;
            transfer.length = length;
            transfer.callback = Some(completed);
            transfer.user_data = std::ptr::from_ref(item.finished.as_ref()).cast_mut().cast();
            transfer.buffer = request.data.as_mut_ptr();
            transfer.iso_packets = 0;
            if let Some(stream) = request.stream {
                // SAFETY: only the library accesses its hidden stream-id allocation; the transfer is live and not yet submitted.
                unsafe { (usb.api.stream_id)(item.pointer.as_ptr(), stream) };
            }
            batch.pending.push(item);
        }
        let mut failure = None;
        for item in &mut batch.pending {
            // SAFETY: transfer, boxed Cell, request buffer, handle, context and API remain alive until drain completes.
            let code = unsafe { (usb.api.submit)(item.pointer.as_ptr()) };
            if code < 0 {
                failure = Some((code, "libusb_submit_transfer"));
                break;
            }
            item.submitted = true;
        }
        if let Some((code, operation)) = batch.drain(failure) {
            usb.api.checked(code, operation)?;
        }
        for (request, item) in batch.requests.iter_mut().zip(&batch.pending) {
            // SAFETY: terminal callbacks have run; libusb no longer mutates these fields and Pending retains storage.
            let transfer = unsafe { item.pointer.as_ref() };
            let actual = u32::try_from(transfer.actual)
                .map_err(|_| Error::Contract("USB stream length outside buffer"))?;
            if transfer.actual > transfer.length {
                return Err(Error::Contract("USB stream length outside buffer"));
            }
            request.status = transfer.status;
            request.actual = actual;
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn terminal_callback_marks_its_live_owned_cell() {
        let finished = Box::new(Cell::new(false));
        let mut transfer = RawTransfer {
            handle: std::ptr::null_mut(),
            flags: 0,
            endpoint: 0x82,
            kind: 2,
            timeout: 1000,
            status: 0,
            length: 0,
            actual: 0,
            callback: Some(completed),
            user_data: std::ptr::from_ref(finished.as_ref()).cast_mut().cast(),
            buffer: std::ptr::null_mut(),
            iso_packets: 0,
        };
        assert!(!finished.get());
        // SAFETY: the actual production callback receives this live transfer and its stable boxed Cell on the same thread.
        unsafe { completed(&mut transfer) };
        assert!(finished.get());
    }

    #[test]
    fn drain_loop_retries_eintr_but_bounds_repeated_fatal_libusb_errors() {
        // EINTR repeats beyond MAX_CONSECUTIVE_EVENT_ERRORS without failing or aborting.
        let active = Cell::new(true);
        let mut cancels = 0usize;
        let mut calls = 0u32;
        let (failure, aborted) = drain_loop(
            || active.get(),
            || cancels += 1,
            || {
                calls += 1;
                if calls <= MAX_CONSECUTIVE_EVENT_ERRORS + 2 {
                    LIBUSB_ERROR_INTERRUPTED
                } else {
                    active.set(false);
                    0
                }
            },
            None,
        );
        assert_eq!(failure, None);
        assert!(!aborted);
        assert_eq!(cancels, 0);

        // Repeated fatal error cancels once and exits cleanly after MAX_CONSECUTIVE_EVENT_ERRORS.
        let mut cancels = 0usize;
        let mut calls = 0u32;
        let (failure, aborted) = drain_loop(
            || true,
            || cancels += 1,
            || {
                calls += 1;
                -4
            },
            None,
        );
        assert_eq!(failure, Some((-4, "libusb_handle_events")));
        assert!(aborted);
        assert_eq!(cancels, 1);
        assert_eq!(calls, MAX_CONSECUTIVE_EVENT_ERRORS);

        // Progress resets consecutive error count while retaining the first error.
        let active = Cell::new(true);
        let mut cancels = 0usize;
        let mut step = 0u32;
        let (failure, aborted) = drain_loop(
            || active.get(),
            || cancels += 1,
            || {
                step += 1;
                if step < MAX_CONSECUTIVE_EVENT_ERRORS || step == MAX_CONSECUTIVE_EVENT_ERRORS + 1
                {
                    -1
                } else if step == MAX_CONSECUTIVE_EVENT_ERRORS {
                    0
                } else {
                    active.set(false);
                    0
                }
            },
            None,
        );
        assert_eq!(failure, Some((-1, "libusb_handle_events")));
        assert!(!aborted);
        assert_eq!(cancels, 1);
    }

    #[test]
    fn abandon_leaks_only_active_transfers_and_their_data_buffers() {
        struct Item<'a> {
            active: bool,
            dropped: &'a Cell<usize>,
        }
        impl Drop for Item<'_> {
            fn drop(&mut self) {
                self.dropped.set(self.dropped.get() + 1);
            }
        }
        let dropped = Cell::new(0);
        let mut pending = vec![
            Item {
                active: false,
                dropped: &dropped,
            },
            Item {
                active: true,
                dropped: &dropped,
            },
        ];
        let mut requests = vec![
            Transfer {
                endpoint: 0x02,
                stream: None,
                timeout_ms: 1000,
                data: vec![1, 2, 3, 4],
                status: 0,
                actual: 0,
            },
            Transfer {
                endpoint: 0x82,
                stream: None,
                timeout_ms: 1000,
                data: vec![5, 6, 7, 8],
                status: 0,
                actual: 0,
            },
        ];
        abandon(&mut pending, &mut requests, |item| item.active);
        assert!(pending.is_empty());
        assert_eq!(dropped.get(), 1);
        assert_eq!(requests[0].data, vec![1, 2, 3, 4]);
        assert!(requests[1].data.is_empty());
    }
}
