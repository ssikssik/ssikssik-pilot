//! Selection for an installed Rust runtime, shared with the updater overlay.
//! Keep scripts/ssikssik_git_download.sh's missing_blobs in sync.
pub(crate) const REALITY: &str = "openpilot/selfdrive/modeld/parallax/reality/";

pub(crate) fn enabled(branch: &str) -> bool {
    branch == "ssikssik-rust"
        && std::env::var("SSIKSSIK_DEVICE_BUILD").as_deref() != Ok("1")
        && std::env::var("SSIKSSIK_ALLOW_DEVICE_BUILD_FALLBACK").as_deref() != Ok("1")
}

/// Only exclude regular Python inputs when the exact target has view.bin.
/// Use literal names so other files, modes, paths and future formats stay intact.
pub(crate) fn exclusions(entries: &str) -> Vec<String> {
    let mut runtime = false;
    let mut excluded = Vec::new();
    for line in entries.lines() {
        let Some((_, path)) = line
            .strip_prefix("100644 blob ")
            .and_then(|s| s.split_once('\t'))
        else {
            continue;
        };
        let Some(name) = path.strip_prefix(REALITY) else {
            continue;
        };
        if name == "view.bin" {
            runtime = true;
        } else if name == "view.npz"
            || name
                .strip_prefix("programs_")
                .and_then(|s| s.strip_suffix(".pkl.zst"))
                .is_some_and(|key| {
                    key.len() == 16 && key.bytes().all(|b| matches!(b, b'0'..=b'9' | b'a'..=b'f'))
                })
        {
            excluded.push(path.to_owned());
        }
    }
    if !runtime {
        excluded.clear();
    }
    excluded
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn selection_is_limited_to_exact_rust_runtime_inputs() {
        let listing = [
            "view.npz",
            "programs_3b989fece30d5def.pkl.zst",
            "programs_not_hex.pkl.zst",
            "nested/view.npz",
            "programs_3b989fece30d5deZ.pkl.zst",
            "programs_3b989fece30d5def.pkl.zst.bak",
        ]
        .into_iter()
        .map(|file| format!("100644 blob abc\t{REALITY}{file}\n"))
        .collect::<String>();
        assert!(exclusions(&listing).is_empty());
        assert!(exclusions(&format!("{listing}120000 blob abc\t{REALITY}view.bin\n")).is_empty());
        assert_eq!(
            exclusions(&format!("{listing}100644 blob abc\t{REALITY}view.bin\n")),
            [
                format!("{REALITY}view.npz"),
                format!("{REALITY}programs_3b989fece30d5def.pkl.zst")
            ]
        );
        assert!(!enabled("main"));
        assert!(!enabled("developer"));
    }
}
