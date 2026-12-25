use std::{fs, path::Path};

const VENDOR: u16 = 0x1cbe;

fn read_id(path: &Path) -> Option<u16> {
    u16::from_str_radix(fs::read_to_string(path).ok()?.trim(), 16).ok()
}

// A definite miss saves a libusb context and event thread on every idle poll.
// On inaccessible or changing sysfs, let libusb decide. Never claim a panel
// or mark it connected based on sysfs alone.
pub(super) fn kernel_present(root: &Path, product: u16) -> Option<bool> {
    let mut saw_device = false;
    for entry in fs::read_dir(root).ok()? {
        let entry = entry.ok()?;
        if entry.file_name().as_encoded_bytes().contains(&b':') {
            continue; // Interface, not a device.
        }
        let path = entry.path();
        if read_id(&path.join("idVendor"))? == VENDOR
            && read_id(&path.join("idProduct"))? == product
        {
            return Some(true);
        }
        saw_device = true;
    }
    saw_device.then_some(false)
}

#[cfg(test)]
pub(super) fn probe<E>(
    root: &Path,
    product: u16,
    fresh_scan: impl FnOnce(u16, u16) -> Result<Option<u16>, E>,
) -> Result<Option<u16>, E> {
    if kernel_present(root, product) == Some(false) {
        return Ok(None);
    }
    fresh_scan(VENDOR, product)
}

#[cfg(test)]
mod tests {
    use super::*;

    // Standalone rustc tests do not depend on the rest of the runtime workspace.
    struct Temp(std::path::PathBuf);
    impl Temp {
        fn new() -> Self {
            let root = std::env::temp_dir().join(format!(
                "hud-probe-{}-{:?}",
                std::process::id(),
                std::thread::current().id()
            ));
            fs::create_dir(&root).unwrap();
            Self(root)
        }
        fn path(&self) -> &Path {
            &self.0
        }
    }
    impl Drop for Temp {
        fn drop(&mut self) {
            fs::remove_dir_all(&self.0).unwrap();
        }
    }

    fn device(root: &Path, name: &str, vendor: &str, product: &str) {
        let path = root.join(name);
        fs::create_dir_all(&path).unwrap();
        fs::write(path.join("idVendor"), vendor).unwrap();
        fs::write(path.join("idProduct"), product).unwrap();
    }

    #[test]
    fn late_attach_unplug_and_reattach_use_current_devices() {
        let dir = Temp::new();
        let root = dir.path();
        device(root, "usb1", "1d6b", "0002");
        device(root, "1-1", "2c7c", "6007");
        #[cfg(unix)]
        fs::create_dir(root.join("1-1:1.0")).unwrap();
        let mut scans = 0;
        let mut poll = || {
            probe(root, 0x92, |vendor, product| {
                assert_eq!((vendor, product), (0x1cbe, 0x92));
                scans += 1;
                Ok::<_, ()>(Some(product))
            })
            .unwrap()
        };
        assert_eq!(poll(), None);
        device(root, "3-1", "1CBE\n", "0092\n");
        assert_eq!(poll(), Some(0x92));
        fs::remove_dir_all(root.join("3-1")).unwrap();
        assert_eq!(poll(), None);
        device(root, "5-1", "1cbe", "0092");
        assert_eq!(poll(), Some(0x92));
        assert_eq!(scans, 2);
    }

    #[test]
    fn wrong_panel_and_unrelated_devices_do_not_start_output() {
        let dir = Temp::new();
        device(dir.path(), "3-1", "1cbe", "0123");
        device(dir.path(), "3-2", "abcd", "0092");
        assert_eq!(
            probe::<()>(dir.path(), 0x92, |_, _| unreachable!()),
            Ok(None)
        );
    }

    #[test]
    fn incomplete_sysfs_and_racing_removal_defer_to_native_scan() {
        let dir = Temp::new();
        let root = dir.path();
        let scan = |_, product| Ok::<_, ()>(Some(product));
        assert_eq!(probe(&root.join("missing"), 0x92, scan), Ok(Some(0x92)));
        device(root, "3-1", "1cbe", "");
        assert_eq!(probe(root, 0x92, scan), Ok(Some(0x92)));
        device(root, "3-1", "1cbe", "0092");
        assert_eq!(probe::<()>(root, 0x92, |_, _| Ok(None)), Ok(None));
        assert_eq!(probe(root, 0x92, |_, _| Err("gone")), Err("gone"));
        assert_eq!(probe(root, 0x92, scan), Ok(Some(0x92)));
    }
}
