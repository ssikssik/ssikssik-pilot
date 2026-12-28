//! Keep the USB update policy and web status in sync. The initial release
//! of a minor series is "0.9". A patch may carry one lower-case suffix
//! (0.9.2 < 0.9.2a < 0.9.2b < 0.9.3) once the receiver understands it.
pub const PATCH_BRIDGE: &str = "0.10.4-ssikssik-0.9";
pub const LETTER_BRIDGE: &str = "0.10.4-ssikssik-0.9.2";
pub const PREFIX_BRIDGE: &str = "0.10.4-ssikssik-0.9.4";
pub const TARGET: &str = "0.11.2-ssikssik-0.9.8a";
/// JetPack 7.2.2 gets the same version, built for TensorRT 11.
const TRT11_TARGET: &str = TARGET;

pub fn target(trt11: bool) -> &'static str {
    if trt11 {
        TRT11_TARGET
    } else {
        TARGET
    }
}

pub fn next_for_runtime(version: &str, trt11: bool) -> Option<&'static str> {
    if trt11 {
        let current = revision(version)?;
        ((9, 4, b'c') <= current && current < revision(TRT11_TARGET)?).then_some(TRT11_TARGET)
    } else {
        next(version)
    }
}

/// The first server that answers a NOO v8 progress poll.
const NOO_PROGRESS: &str = "0.11.2-ssikssik-0.9.4b";
/// The first server that can upgrade its own JetPack.
const JETPACK: &str = "0.11.2-ssikssik-0.9.4e";
/// The first server that can download through the comma.
const JETPACK_USB: &str = "0.11.2-ssikssik-0.9.6";
pub const BRIDGE: &str = "0.10.4-ssikssik-n16.5";

fn number(s: &str) -> Option<u32> {
    if !(1..=6).contains(&s.len()) || s.starts_with('0') || !s.bytes().all(|b| b.is_ascii_digit()) {
        return None;
    }
    s.parse().ok()
}

fn semver_prefix(prefix: &str) -> bool {
    let mut parts = prefix.split('.');
    let Some(a) = parts.next() else { return false };
    let Some(b) = parts.next() else { return false };
    let Some(c) = parts.next() else { return false };
    if parts.next().is_some() {
        return false;
    }
    [a, b, c]
        .iter()
        .all(|p| !p.is_empty() && p.bytes().all(|ch| ch.is_ascii_digit()))
}

fn revision(version: &str) -> Option<(u32, u32, u8)> {
    let (prefix, value) = version.split_once("-ssikssik-0.")?;
    if !semver_prefix(prefix) {
        return None;
    }
    match value.split_once('.') {
        Some((minor, patch)) => {
            let (digits, letter) = match patch.as_bytes().last() {
                Some(&c) if c.is_ascii_lowercase() => (&patch[..patch.len() - 1], c),
                _ => (patch, 0),
            };
            Some((number(minor)?, number(digits)?, letter))
        }
        None => Some((number(value)?, 0, 0)),
    }
}

pub fn known(version: &str) -> bool {
    revision(version).is_some()
        || version
            .strip_prefix("0.10.4-ssikssik-n16.")
            .and_then(number)
            .is_some()
}

pub fn next(version: &str) -> Option<&'static str> {
    next_for(version, TARGET)
}

// Older receivers trust only two-part versions in the original metadata fields.
fn next_for(version: &str, target: &'static str) -> Option<&'static str> {
    match version {
        "0.10.4-ssikssik-n16.4" => Some(BRIDGE),
        BRIDGE => Some(PATCH_BRIDGE),
        _ => {
            let current = revision(version)?;
            let bridge = revision(PATCH_BRIDGE)?;
            let wanted = revision(target)?;
            let letters = revision(LETTER_BRIDGE)?;
            let prefixes = revision(PREFIX_BRIDGE)?;
            if current < (5, 0, 0) || current >= wanted {
                None
            } else if current < bridge {
                Some(PATCH_BRIDGE)
            } else if !target.starts_with("0.10.4-ssikssik-0.")
                && version.starts_with("0.10.4-ssikssik-0.")
                && current < prefixes
            {
                // These receivers only accept latest_version, which stays at PREFIX_BRIDGE.
                Some(PREFIX_BRIDGE)
            } else if wanted.2 != 0 && current < letters {
                // 0.9 and 0.9.1 accept only numeric patch versions.
                (letters < wanted).then_some(LETTER_BRIDGE)
            } else {
                Some(target)
            }
        }
    }
}

pub fn newer(version: &str) -> bool {
    newer_for_runtime(version, false)
}

pub fn newer_for_runtime(version: &str, trt11: bool) -> bool {
    revision(version) > revision(target(trt11))
}

pub fn integrated_noo(version: &str) -> bool {
    // 0.9 implements the original graph and only accepts noo-v8-2.
    matches!(revision(version), Some((9, 1.., _)))
}

pub fn noo_progress(version: &str) -> bool {
    // Older servers cancel the preparation on an unknown request.
    integrated_noo(version) && revision(version) >= revision(NOO_PROGRESS)
}

pub fn jetpack(version: &str) -> bool {
    // Older servers would take the request for a server version.
    revision(version) >= revision(JETPACK)
}

pub fn jetpack_usb(version: &str) -> bool {
    revision(version) >= revision(JETPACK_USB)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn letter_fixes_use_the_first_compatible_receiver() {
        const A: &str = "0.10.4-ssikssik-0.9.2a";
        const B: &str = "0.10.4-ssikssik-0.9.2b";
        const NEXT: &str = "0.10.4-ssikssik-0.9.3";
        assert_eq!(next_for("0.10.4-ssikssik-0.8", A), Some(PATCH_BRIDGE));
        assert_eq!(next_for(PATCH_BRIDGE, A), Some(LETTER_BRIDGE));
        assert_eq!(next_for("0.10.4-ssikssik-0.9.1", A), Some(LETTER_BRIDGE));
        assert_eq!(next_for(LETTER_BRIDGE, A), Some(A));
        assert_eq!(next_for(A, B), Some(B));
        assert_eq!(next_for(B, NEXT), Some(NEXT));
        assert_eq!(next_for(A, TARGET), Some(PREFIX_BRIDGE));
        assert_eq!(next_for(B, TARGET), Some(PREFIX_BRIDGE));
        assert_eq!(next_for(PREFIX_BRIDGE, TARGET), Some(TARGET));
        assert_eq!(next_for(TARGET, TARGET), None);
        assert_eq!(next_for("0.11.2-ssikssik-0.9.4a", TARGET), Some(TARGET));
        assert_eq!(next_for("0.11.2-ssikssik-0.9.4b", TARGET), Some(TARGET));
        assert_eq!(next_for("0.11.2-ssikssik-0.9.8", TARGET), Some(TARGET));
        assert_eq!(next_for("0.11.2-ssikssik-0.9.8b", TARGET), None);
        assert!(known(TARGET) && integrated_noo(TARGET));
        assert!(!newer(TARGET) && newer("0.11.2-ssikssik-0.9.8b") && next(TARGET).is_none());
    }

    #[test]
    fn trt11_skips_legacy_bridges_and_keeps_its_own_target() {
        assert_eq!(next_for_runtime(PREFIX_BRIDGE, true), None);
        for old in [
            "0.11.2-ssikssik-0.9.4c",
            "0.11.2-ssikssik-0.9.4f",
            "0.11.2-ssikssik-0.9.7a",
            "0.11.2-ssikssik-0.9.8",
        ] {
            assert_eq!(next_for_runtime(old, true), Some(TRT11_TARGET));
        }
        assert_eq!(next_for_runtime(TRT11_TARGET, true), None);
        assert_eq!(next_for_runtime(TARGET, false), None);
        assert!(noo_progress(TRT11_TARGET));
    }

    #[test]
    fn jetpack_requests_need_a_server_that_knows_them() {
        for old in [PREFIX_BRIDGE, "0.11.2-ssikssik-0.9.4d", "0.9.4e", ""] {
            assert!(!jetpack(old), "{old}");
        }
        for new in [JETPACK, TARGET, TRT11_TARGET, "0.11.2-ssikssik-0.10"] {
            assert!(jetpack(new), "{new}");
        }
        for old in ["0.11.2-ssikssik-0.9.5", "0.11.2-ssikssik-0.9.5a", ""] {
            assert!(!jetpack_usb(old), "{old}");
        }
        assert!(jetpack_usb(TARGET) && jetpack_usb(TRT11_TARGET));
    }

    #[test]
    fn only_servers_that_understand_it_get_a_progress_poll() {
        for old in [
            PATCH_BRIDGE,
            PREFIX_BRIDGE,
            "0.11.2-ssikssik-0.9.4a",
            "0.9.4b",
            "",
        ] {
            assert!(!noo_progress(old), "{old}");
        }
        for new in [NOO_PROGRESS, TARGET, "0.11.2-ssikssik-0.9.5"] {
            assert!(noo_progress(new), "{new}");
        }
        // Another minor release may use another preparation protocol.
        assert!(!noo_progress("0.11.2-ssikssik-0.10.1"));
    }

    #[test]
    fn patch_releases_sort_numerically_and_only_use_their_own_protocol() {
        const FIX: &str = "0.10.4-ssikssik-0.9.10";
        assert_eq!(next_for("0.10.4-ssikssik-0.8", FIX), Some(PATCH_BRIDGE));
        assert_eq!(next_for(BRIDGE, FIX), Some(PATCH_BRIDGE));
        assert_eq!(next_for(PATCH_BRIDGE, FIX), Some(FIX));
        assert_eq!(next_for("0.10.4-ssikssik-0.9.2", FIX), Some(FIX));
        assert_eq!(next_for("0.10.4-ssikssik-0.9.11", FIX), None);
        for target in [TARGET, "0.11.2-ssikssik-0.9.8b"] {
            for old in [PATCH_BRIDGE, "0.10.4-ssikssik-0.9.1", LETTER_BRIDGE] {
                assert_eq!(next_for(old, target), Some(PREFIX_BRIDGE));
            }
        }
        assert_eq!(next(PREFIX_BRIDGE), Some(TARGET));
        assert_eq!(next(TARGET), None);
        assert!(!integrated_noo(PATCH_BRIDGE));
        assert!(integrated_noo("0.10.4-ssikssik-0.9.1"));
        assert!(!integrated_noo("0.10.4-ssikssik-0.8.1"));
        assert!(!integrated_noo("0.10.4-ssikssik-0.10"));
        for suffix in [
            "0.9.0",
            "0.9.",
            "0.9.-1",
            "0.9.01",
            "0.9a",
            "0.9.a",
            "0.9.0a",
            "0.9.01a",
            "0.9.2A",
            "0.9.2aa",
            "0.9.2a1",
            "0.9.2é",
            "0.9.1.2",
            "0.9.1234567",
            "n16.5.1",
        ] {
            let version = format!("0.10.4-ssikssik-{suffix}");
            assert!(!known(&version));
            assert_eq!(next(&version), None);
            assert!(!integrated_noo(&version));
        }
    }
}
