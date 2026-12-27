//! The monthly cellular limit on the device screens. The web server counts the
//! usage and turns SIM data off, like `server/services/lte_usage.py`.
use std::{
    path::Path,
    time::{SystemTime, UNIX_EPOCH},
};

const MAX_LIMIT_MB: i32 = 1_000_000;

/// Bytes used this month. They can be up to a minute old.
pub fn month_used() -> u64 {
    let data = std::env::var_os("CARROT_DATA_DIR").unwrap_or_else(|| "/data/carrot".into());
    let now = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_or(0, |now| now.as_secs());
    used_at(&Path::new(&data).join("state/lte_usage.json"), now)
}

fn used_at(path: &Path, now: u64) -> u64 {
    let read = || {
        let state: serde_json::Value = serde_json::from_slice(&std::fs::read(path).ok()?).ok()?;
        // The meter keeps Korean months.
        let today = chrono::DateTime::from_timestamp(i64::try_from(now).ok()? + 9 * 3600, 0)?;
        (state["since"].as_str()?.get(..7)? == today.format("%Y-%m").to_string())
            .then_some(state["rx"].as_u64()?.saturating_add(state["tx"].as_u64()?))
    };
    read().unwrap_or(0)
}

/// GB as typed to MB. Blank or 0 is no limit, `None` is not a limit.
pub fn parse_limit(text: &str) -> Option<i32> {
    let text = text.trim();
    if text.is_empty() {
        return Some(0);
    }
    let (whole, fraction) = text.split_once('.').unwrap_or((text, "0"));
    let digits = |part: &str, most| {
        (1..=most).contains(&part.len()) && part.bytes().all(|byte| byte.is_ascii_digit())
    };
    if !digits(whole, 4) || !digits(fraction, 3) {
        return None;
    }
    let limit =
        whole.parse::<i32>().ok()? * 1000 + format!("{fraction:0<3}").parse::<i32>().ok()?;
    (limit <= MAX_LIMIT_MB).then_some(limit)
}

pub fn limit_text(limit: i32) -> String {
    if limit > 0 {
        (f64::from(limit) / 1000.0).to_string()
    } else {
        String::new()
    }
}

/// The same early stop as the meter.
pub fn reached(limit: i32, used: u64) -> bool {
    u64::try_from(limit).is_ok_and(|limit| {
        let limit = limit * 1_000_000;
        limit > 0 && used >= limit - (limit / 2).min(100_000_000)
    })
}

pub fn usage_text(limit: i32, used: u64) -> String {
    let used = used as f64 / 1e9;
    if limit > 0 {
        format!("{used:.2} / {} GB", limit_text(limit))
    } else {
        format!("{used:.2} GB")
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn typed_limits_and_labels_match_python() {
        for (text, limit) in [
            ("", Some(0)),
            (" 0 ", Some(0)),
            ("5", Some(5000)),
            ("1.5", Some(1500)),
            ("0.001", Some(1)),
            ("1000", Some(MAX_LIMIT_MB)),
            ("1001", None),
            ("-1", None),
            ("5GB", None),
            ("1.2345", None),
            (".", None),
            ("1.", None),
            ("nan", None),
        ] {
            assert_eq!(parse_limit(text), limit, "{text}");
        }
        assert_eq!(limit_text(1500), "1.5");
        assert_eq!(limit_text(5000), "5");
        assert!(!reached(0, 9) && !reached(1, 499_999) && reached(1, 500_000));
        assert!(!reached(20_000, 19_899_999_999) && reached(20_000, 19_900_000_000));
        assert_eq!(usage_text(0, 1_234_000_000), "1.23 GB");
        assert_eq!(usage_text(1500, 0), "0.00 / 1.5 GB");
    }

    #[test]
    fn only_this_month_in_korea_is_shown() {
        let path = std::env::temp_dir().join(format!("lte-usage-{}.json", std::process::id()));
        std::fs::write(
            &path,
            r#"{"since":"2026-12-27","rx":1200,"tx":34,"links":{}}"#,
        )
        .unwrap();
        // 2026-12-31 23:59:59 and 2027-01-01 00:00:00 in Korea.
        assert_eq!(used_at(&path, 1_798_729_199), 1234);
        assert_eq!(used_at(&path, 1_798_729_200), 0);
        std::fs::write(&path, "{").unwrap();
        assert_eq!(used_at(&path, 1_798_729_199), 0);
        std::fs::remove_file(&path).unwrap();
        assert_eq!(used_at(&path, 1_798_729_199), 0);
    }
}
