//! Whole-image uploads, following the pinned runtimes' `usb.py` staged copies.
//!
//! All SDMA copies of an image are queued with one doorbell. Each one waits for
//! a sentinel in the last word of its SRAM half, so the host only alternates the
//! two halves instead of exchanging several USB requests with the GPU per chunk.
use super::{format_hang_error, Buffer, BufferOptions, CopyPackets, Error, Gpu, RuntimeBus};
use std::{fs, path::Path, time::Duration};

const HALF: usize = crate::custom_asm::SRAM_HALF as usize;
const SLOT: usize = 0x4000;
/// The last 512-byte block of a half carries the sentinel.
const CHUNK: usize = HALF - 512;
/// Keep a submission, including ring wrap padding, inside the 4 KiB SDMA ring.
const MAX_CHUNKS: usize = 16;
const DRAIN_TIMEOUT: Duration = Duration::from_secs(1);
/// Present while the check runs. A worker that failed or was killed there
/// leaves it behind, and later workers of this boot keep the chunked uploads.
pub(crate) const CHECK_MARKER: &str = "/dev/shm/carrot-egpu-stream-check";
pub(crate) const CHECK_FAILED: &str = "eGPU staged upload check failed";

pub(super) struct Stream {
    /// Chunks the GPU has copied, in bridge memory the host can poll cheaply.
    fence: Buffer,
    count: u32,
}

fn wire(bytes: usize) -> usize {
    (bytes + 512).next_multiple_of(SLOT)
}
fn sentinel(chunk: u32) -> u32 {
    (chunk & 0xff_ffff) | 0x5100_0000
}
/// The half of `chunk` is free once every chunk before the previous one is done.
fn half_is_free(chunk: u32, done: u8) -> bool {
    (chunk as u8).wrapping_sub(done) <= 1
}
/// Payload and sentinel sit at the end of the half; the sentinel arrives last.
fn seal(buffer: &mut Vec<u8>, payload: &[u8], chunk: u32) {
    buffer.clear();
    buffer.extend_from_slice(payload);
    buffer.resize(wire(payload.len()), 0);
    let end = buffer.len();
    buffer[end - 4..].copy_from_slice(&sentinel(chunk).to_le_bytes());
}
fn encode(
    queue: &mut CopyPackets<'_>,
    halves: [u64; 2],
    fence: u64,
    first: u32,
    chunks: &[(u64, usize)],
) -> Result<(), Error> {
    for (index, &(destination, bytes)) in (0u32..).zip(chunks) {
        let chunk = first.wrapping_add(index);
        let end = halves[chunk as usize & 1] + HALF as u64;
        queue.wait_equal(end - 4, sentinel(chunk))?;
        queue.copy(destination, end - wire(bytes) as u64, bytes as u64)?;
        queue.signal(end - 4, 0, false)?;
        queue.signal(fence, chunk.wrapping_add(1), false)?;
    }
    Ok(())
}

impl<B: RuntimeBus> Gpu<B> {
    /// Upload camera inputs together, or one chunk at a time if unavailable.
    pub(crate) fn upload_images(&mut self, parts: &[(Buffer, &[u8])]) -> Result<(), Error> {
        if self.stream.is_none() {
            return parts
                .iter()
                .try_for_each(|(destination, bytes)| self.upload(*destination, bytes));
        }
        if let Some(error) = &self.error {
            return Err(Error::Protocol(error.clone()));
        }
        let mut chunks = Vec::new();
        for (destination, bytes) in parts {
            if bytes.len() as u64 > destination.size() {
                return Err(Error::Contract("upload exceeds GPU buffer"));
            }
            for (index, chunk) in bytes.chunks(CHUNK).enumerate() {
                chunks.push((
                    destination.view((index * CHUNK) as u64, chunk.len() as u64)?,
                    chunk,
                ));
            }
        }
        let result = chunks
            .chunks(MAX_CHUNKS)
            .try_for_each(|chunks| self.stream_chunks(chunks));
        if let Err(error) = &result {
            // Queued copies may wait forever for a chunk that never arrived.
            self.error = Some(error.to_string());
        }
        result
    }
    fn stream_chunks(&mut self, chunks: &[(Buffer, &[u8])]) -> Result<(), Error> {
        let missing = Error::Contract("staged upload is not enabled");
        let (Some(second), Some(stream)) = (self.second_staging, self.stream.as_ref()) else {
            return Err(missing);
        };
        let (fence, first) = (stream.fence, stream.count);
        // No earlier copy may still be reading either half.
        let latest = self.uploads.latest();
        if latest != 0 {
            self.wait_signal(self.timeline, latest, self.options.wait)?;
        }
        let value = self.next_signal()?;
        let mut queue = CopyPackets::new(
            &self.heap.asic.hw.catalog,
            self.properties.sdma_version[0],
            self.properties.target[0],
        )?;
        queue.wait(self.timeline.address(), value - 1)?;
        let copies: Vec<_> = chunks
            .iter()
            .map(|(destination, bytes)| (destination.address(), bytes.len()))
            .collect();
        encode(
            &mut queue,
            [self.staging.address(), second.address()],
            fence.address(),
            first,
            &copies,
        )?;
        queue.signal(self.timeline.address(), value, true)?;
        let (words, sizes) = (queue.words, queue.command_sizes);
        self.submit_copy_words(&words, &sizes)?;
        self.uploads.occupied(value);
        self.stream.as_mut().ok_or(missing)?.count = first.wrapping_add(copies.len() as u32);

        let mut data = Vec::with_capacity(HALF);
        for (index, (_, bytes)) in (0u32..).zip(chunks) {
            let chunk = first.wrapping_add(index);
            seal(&mut data, bytes, chunk);
            self.wait_half(fence, chunk)?;
            let end = (chunk as usize & 1) * HALF + HALF;
            let bus = &mut self.heap.asic.hw.bus;
            bus.write_staging((end - data.len()) as u64, &mut data)?;
        }
        Ok(())
    }
    fn wait_half(&mut self, fence: Buffer, chunk: u32) -> Result<(), Error> {
        let start = self.heap.asic.hw.bus.now();
        loop {
            let done = self.heap.read(fence, 1)?;
            let done = *done
                .first()
                .ok_or(Error::Contract("invalid CPU scalar response"))?;
            if half_is_free(chunk, done) {
                return Ok(());
            }
            if self.heap.asic.hw.bus.now().saturating_sub(start) >= DRAIN_TIMEOUT {
                return Err(Error::Protocol(format_hang_error(&format!(
                    "staged upload timed out (chunk={chunk}, done={done})"
                ))));
            }
        }
    }
    /// Verify whole-image uploads against `target` before the first live frame.
    pub(crate) fn enable_stream(&mut self, target: Buffer, marker: &Path) -> Result<(), Error> {
        if self.stream.is_some() || self.second_staging.is_none() || !self.has_copy_queue() {
            return Ok(());
        }
        if marker.exists() {
            eprintln!("eGPU staged upload disabled for this boot after a failed check");
            return Ok(());
        }
        fs::write(marker, b"")?;
        match self.check_stream(target) {
            Ok(true) => {
                eprintln!("eGPU staged image upload verified");
                fs::remove_file(marker)?;
                Ok(())
            }
            Ok(false) => {
                self.stream = None;
                eprintln!("eGPU staged upload mismatch; using chunked uploads");
                Ok(())
            }
            Err(error) => {
                let detail = error.to_string();
                if crate::model_delivery::failure::gpu_transport_failure(&detail) {
                    // The link failed, which says nothing about this upload path.
                    fs::remove_file(marker)?;
                    return Err(error);
                }
                Err(Error::Protocol(format!("{detail}\n{CHECK_FAILED}")))
            }
        }
    }
    fn check_stream(&mut self, target: Buffer) -> Result<bool, Error> {
        self.synchronize()?;
        let fence = self.heap.allocate(
            4,
            BufferOptions {
                host: true,
                uncached: true,
                cpu_access: true,
            },
            &mut self.system,
        )?;
        self.heap.write(fence, &[0; 4])?;
        // SRAM keeps the previous worker's data: remove any old sentinel.
        for end in [HALF, 2 * HALF] {
            let bus = &mut self.heap.asic.hw.bus;
            bus.write_staging((end - SLOT) as u64, &mut [0; SLOT])?;
        }
        self.stream = Some(Stream { fence, count: 0 });
        let mut random = 0x1234_5678u32;
        let expected: Vec<u8> = (0..target.size())
            .map(|_| {
                random ^= random << 13;
                random ^= random >> 17;
                random ^= random << 5;
                random as u8
            })
            .collect();
        self.upload_images(&[(target, &expected)])?;
        Ok(self.download(target, expected.len())? == expected)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::amd_metadata::Catalog;

    const HALVES: [u64; 2] = [0x10_0000, 0x10_0000 + HALF as u64];
    const FENCE: u64 = 0x800;

    /// Execute the SDMA words like the GPU: stop at an unsatisfied wait.
    struct Gpu {
        words: Vec<u32>,
        at: usize,
        sram: Vec<u8>,
        fence: u32,
        output: Vec<u8>,
        ops: [u32; 3],
    }
    impl Gpu {
        fn sram(&self, address: u64) -> usize {
            (address - HALVES[0]) as usize
        }
        fn run(&mut self) {
            while self.at < self.words.len() {
                let w = &self.words[self.at..];
                let address = |i: usize| u64::from(w[i]) | u64::from(w[i + 1]) << 32;
                let op = w[0] & 0xff;
                if op == self.ops[0] {
                    let at = self.sram(address(1));
                    assert_eq!((w[0] >> 28) & 7, 3, "exact sentinel match");
                    if self.sram[at..at + 4] != w[3].to_le_bytes() {
                        return;
                    }
                    self.at += 6;
                } else if op == self.ops[1] {
                    let (bytes, from) = (w[1] as usize + 1, self.sram(address(3)));
                    let to = address(5) as usize;
                    let data = self.sram[from..from + bytes].to_vec();
                    self.output[to..to + bytes].copy_from_slice(&data);
                    self.at += 7;
                } else {
                    assert_eq!(op, self.ops[2]);
                    let (target, value) = (address(1), w[3]);
                    if target == FENCE {
                        self.fence = value;
                    } else {
                        let at = self.sram(target);
                        self.sram[at..at + 4].copy_from_slice(&value.to_le_bytes());
                    }
                    self.at += 4;
                }
            }
        }
    }

    fn transfer(first: u32, parts: &[usize], eager: bool) {
        let size = parts.iter().sum::<usize>();
        let catalog = Catalog::bundled().unwrap();
        let op = |name| catalog.constant("sdma_6_0_0", name).unwrap() as u32;
        let ops = [
            op("SDMA_OP_POLL_REGMEM"),
            op("SDMA_OP_COPY"),
            op("SDMA_OP_FENCE"),
        ];
        let input: Vec<u8> = (0..size)
            .map(|v| (v % 251) as u8 ^ (v >> 12) as u8)
            .collect();
        let mut chunks = Vec::new();
        let mut copies = Vec::new();
        let mut offset = 0;
        for &len in parts {
            for chunk in input[offset..offset + len].chunks(CHUNK) {
                copies.push((offset as u64, chunk.len()));
                chunks.push(chunk);
                offset += chunk.len();
            }
        }
        assert!(chunks.len() <= MAX_CHUNKS);
        let mut queue = CopyPackets::new(&catalog, 7, 12).unwrap();
        encode(&mut queue, HALVES, FENCE, first, &copies).unwrap();
        // Timeline wait, signal and trap are added around these words.
        assert!(2 * (queue.words.len() + 12) * 4 < 4096);
        let mut gpu = Gpu {
            words: queue.words,
            at: 0,
            sram: vec![0; 2 * HALF],
            fence: first,
            output: vec![0; size],
            ops,
        };
        let mut data = Vec::new();
        for (index, bytes) in (0u32..).zip(&chunks) {
            let chunk = first.wrapping_add(index);
            seal(&mut data, bytes, chunk);
            if eager || !half_is_free(chunk, gpu.fence as u8) {
                gpu.run();
            }
            assert!(half_is_free(chunk, gpu.fence as u8));
            let end = (chunk as usize & 1) * HALF + HALF;
            assert_eq!((end - data.len()) % SLOT, 0);
            assert!(data.len() <= HALF && data.len() % 512 == 0);
            gpu.sram[end - data.len()..end].copy_from_slice(&data);
        }
        gpu.run();
        assert_eq!(gpu.at, gpu.words.len());
        assert_eq!(gpu.fence, first.wrapping_add(chunks.len() as u32));
        assert!(gpu.output == input);
        // Consumed sentinels cannot satisfy a later wait.
        for end in [HALF, 2 * HALF] {
            assert_eq!(gpu.sram[end - 4..end], [0; 4]);
        }
    }

    #[test]
    fn camera_images_arrive_intact_for_every_chunk_parity_and_wrap() {
        const C4_FRAMES: usize = 2 * 1408 * 1152;
        for first in [0, 1, 254, 255, 0xff_fffe, u32::MAX - 3] {
            // The two camera planes and both matrices share one submission.
            for parts in [
                &[72][..],
                &[CHUNK],
                &[CHUNK + 1],
                &[C4_FRAMES],
                &[C4_FRAMES, 72],
            ] {
                transfer(first, parts, false);
                transfer(first, parts, true);
            }
        }
    }

    #[test]
    fn a_half_is_reused_only_after_its_previous_copy() {
        assert!(half_is_free(0, 0) && half_is_free(1, 0));
        assert!(!half_is_free(2, 0));
        assert!(half_is_free(2, 1) && half_is_free(256, 255) && half_is_free(256, 0));
        assert!(!half_is_free(257, 255));
    }

    #[test]
    fn chunk_payload_leaves_room_for_its_sentinel() {
        assert_eq!(wire(CHUNK), HALF);
        assert_eq!(wire(72), SLOT);
        assert_eq!(wire(SLOT - 512), SLOT);
        assert_eq!(wire(SLOT - 511), 2 * SLOT);
    }
}
