//! Python 3.12 `phone_media_store.py` results as the reference, plus HTTP
//! round trips over an in-memory connection against temporary report files.
use super::{
    a2b_base64_strict, compact, decode_art, handle_with, image_format, normalize, preserve_art,
    store_diagnostics, Store, ART_MAX_CHARS,
};
use crate::Value;
use hyper::{server::conn::http1, service::service_fn};
use hyper_util::rt::TokioIo;
use num_bigint::BigInt;
use std::{convert::Infallible, fs, path::Path, sync::Arc};
use tokio::io::{AsyncReadExt, AsyncWriteExt};

/// `time.time()` pinned to 1700000000.1234 in the generator.
const NOW_MS: i64 = 1_700_000_000_123;

/// (request body, stored report, store diagnostics) from Python 3.12
/// `_normalize_phone_media` and `_store_art_diagnostics(..., False)`.
const NORMALIZED: &[(&str, &str, &str)] = &[
    (
        r##"{"title":"  테스트 곡  ","artist":"가수","package":"com.x","isPlaying":true,"durationMs":180000,"positionMs":"1200","updatedAtMs":0}"##,
        r##"{"title":"테스트 곡","artist":"가수","package":"com.x","isPlaying":true,"durationMs":180000,"positionMs":1200,"artBase64":"","artMime":"","artHash":"","artSource":"","updatedAtMs":1700000000123,"receivedAtMs":1700000000123,"artInputChars":0,"artBytes":0,"artFormat":"none","artStatus":"missing"}"##,
        r##"{"artInputChars":0,"artChars":0,"artBytes":0,"artFormat":"none","artStatus":"missing","artMime":"","artHash":"","artSource":""}"##,
    ),
    (
        r##"{"isPlaying":"yes","durationMs":-1,"positionMs":1.9,"updatedAtMs":1700}"##,
        r##"{"title":"","artist":"","package":"","isPlaying":true,"durationMs":null,"positionMs":1,"artBase64":"","artMime":"","artHash":"","artSource":"","updatedAtMs":1700,"receivedAtMs":1700000000123,"artInputChars":0,"artBytes":0,"artFormat":"none","artStatus":"missing"}"##,
        r##"{"artInputChars":0,"artChars":0,"artBytes":0,"artFormat":"none","artStatus":"missing","artMime":"","artHash":"","artSource":""}"##,
    ),
    (
        r##"{"isPlaying":" ON ","durationMs":"1_000","positionMs":" 42 ","updatedAtMs":"1700"}"##,
        r##"{"title":"","artist":"","package":"","isPlaying":true,"durationMs":1000,"positionMs":42,"artBase64":"","artMime":"","artHash":"","artSource":"","updatedAtMs":1700,"receivedAtMs":1700000000123,"artInputChars":0,"artBytes":0,"artFormat":"none","artStatus":"missing"}"##,
        r##"{"artInputChars":0,"artChars":0,"artBytes":0,"artFormat":"none","artStatus":"missing","artMime":"","artHash":"","artSource":""}"##,
    ),
    (
        r##"{"isPlaying":"0","durationMs":"4.2","positionMs":true,"updatedAtMs":-5}"##,
        r##"{"title":"","artist":"","package":"","isPlaying":false,"durationMs":null,"positionMs":null,"artBase64":"","artMime":"","artHash":"","artSource":"","updatedAtMs":1700000000123,"receivedAtMs":1700000000123,"artInputChars":0,"artBytes":0,"artFormat":"none","artStatus":"missing"}"##,
        r##"{"artInputChars":0,"artChars":0,"artBytes":0,"artFormat":"none","artStatus":"missing","artMime":"","artHash":"","artSource":""}"##,
    ),
    (
        r##"{"isPlaying":1,"durationMs":NaN,"positionMs":1e3,"updatedAtMs":true}"##,
        r##"{"title":"","artist":"","package":"","isPlaying":true,"durationMs":null,"positionMs":1000,"artBase64":"","artMime":"","artHash":"","artSource":"","updatedAtMs":1700000000123,"receivedAtMs":1700000000123,"artInputChars":0,"artBytes":0,"artFormat":"none","artStatus":"missing"}"##,
        r##"{"artInputChars":0,"artChars":0,"artBytes":0,"artFormat":"none","artStatus":"missing","artMime":"","artHash":"","artSource":""}"##,
    ),
    (
        r##"{"isPlaying":0.0,"durationMs":"-0","positionMs":12345678901234567890123}"##,
        r##"{"title":"","artist":"","package":"","isPlaying":false,"durationMs":0,"positionMs":12345678901234567890123,"artBase64":"","artMime":"","artHash":"","artSource":"","updatedAtMs":1700000000123,"receivedAtMs":1700000000123,"artInputChars":0,"artBytes":0,"artFormat":"none","artStatus":"missing"}"##,
        r##"{"artInputChars":0,"artChars":0,"artBytes":0,"artFormat":"none","artStatus":"missing","artMime":"","artHash":"","artSource":""}"##,
    ),
    (
        r##"{"isPlaying":2.5,"title":123,"artist":1.5,"package":true}"##,
        r##"{"title":"123","artist":"1.5","package":"True","isPlaying":true,"durationMs":null,"positionMs":null,"artBase64":"","artMime":"","artHash":"","artSource":"","updatedAtMs":1700000000123,"receivedAtMs":1700000000123,"artInputChars":0,"artBytes":0,"artFormat":"none","artStatus":"missing"}"##,
        r##"{"artInputChars":0,"artChars":0,"artBytes":0,"artFormat":"none","artStatus":"missing","artMime":"","artHash":"","artSource":""}"##,
    ),
    (
        r##"{"isPlaying":null,"title":null,"artist":[1,"a",null],"package":{"a":1,"b":[true]}}"##,
        r##"{"title":"","artist":"[1, 'a', None]","package":"{'a': 1, 'b': [True]}","isPlaying":false,"durationMs":null,"positionMs":null,"artBase64":"","artMime":"","artHash":"","artSource":"","updatedAtMs":1700000000123,"receivedAtMs":1700000000123,"artInputChars":0,"artBytes":0,"artFormat":"none","artStatus":"missing"}"##,
        r##"{"artInputChars":0,"artChars":0,"artBytes":0,"artFormat":"none","artStatus":"missing","artMime":"","artHash":"","artSource":""}"##,
    ),
    (
        r##"{"isPlaying":[],"title":1e16,"artist":-0.0,"package":1e-7}"##,
        r##"{"title":"1e+16","artist":"-0.0","package":"1e-07","isPlaying":false,"durationMs":null,"positionMs":null,"artBase64":"","artMime":"","artHash":"","artSource":"","updatedAtMs":1700000000123,"receivedAtMs":1700000000123,"artInputChars":0,"artBytes":0,"artFormat":"none","artStatus":"missing"}"##,
        r##"{"artInputChars":0,"artChars":0,"artBytes":0,"artFormat":"none","artStatus":"missing","artMime":"","artHash":"","artSource":""}"##,
    ),
    (
        r##"{"isPlaying":"TRUE","title":"가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가","package":"pppppppppppppppppppppppppppppppppppppppppppppppppppppppppppppppppppppppppppppppppppppppppppppppppppppppppppppppppppppppppppppppppp"}"##,
        r##"{"title":"가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가가","artist":"","package":"pppppppppppppppppppppppppppppppppppppppppppppppppppppppppppppppppppppppppppppppppppppppppppppppppppppppppppppppppppppppp","isPlaying":true,"durationMs":null,"positionMs":null,"artBase64":"","artMime":"","artHash":"","artSource":"","updatedAtMs":1700000000123,"receivedAtMs":1700000000123,"artInputChars":0,"artBytes":0,"artFormat":"none","artStatus":"missing"}"##,
        r##"{"artInputChars":0,"artChars":0,"artBytes":0,"artFormat":"none","artStatus":"missing","artMime":"","artHash":"","artSource":""}"##,
    ),
    (
        r##"{"isPlaying":"\uff54rue","title":"\u001f x \u001c","artist":"\u00a0y\u3000"}"##,
        r##"{"title":"x","artist":"y","package":"","isPlaying":false,"durationMs":null,"positionMs":null,"artBase64":"","artMime":"","artHash":"","artSource":"","updatedAtMs":1700000000123,"receivedAtMs":1700000000123,"artInputChars":0,"artBytes":0,"artFormat":"none","artStatus":"missing"}"##,
        r##"{"artInputChars":0,"artChars":0,"artBytes":0,"artFormat":"none","artStatus":"missing","artMime":"","artHash":"","artSource":""}"##,
    ),
    (
        r##"{"title":"a","title":"b","isPlaying":"on","isPlaying":"off"}"##,
        r##"{"title":"b","artist":"","package":"","isPlaying":false,"durationMs":null,"positionMs":null,"artBase64":"","artMime":"","artHash":"","artSource":"","updatedAtMs":1700000000123,"receivedAtMs":1700000000123,"artInputChars":0,"artBytes":0,"artFormat":"none","artStatus":"missing"}"##,
        r##"{"artInputChars":0,"artChars":0,"artBytes":0,"artFormat":"none","artStatus":"missing","artMime":"","artHash":"","artSource":""}"##,
    ),
    (
        r##"{"title":"j","artBase64":"/9j/4GFuZHJvaWQtanBlZw==","artMime":"image/jpeg","artHash":"h","artSource":"s"}"##,
        r##"{"title":"j","artist":"","package":"","isPlaying":false,"durationMs":null,"positionMs":null,"artBase64":"/9j/4GFuZHJvaWQtanBlZw==","artMime":"image/jpeg","artHash":"h","artSource":"s","updatedAtMs":1700000000123,"receivedAtMs":1700000000123,"artInputChars":24,"artBytes":16,"artFormat":"jpeg","artStatus":"ok"}"##,
        r##"{"artInputChars":24,"artChars":24,"artBytes":16,"artFormat":"jpeg","artStatus":"ok","artMime":"image/jpeg","artHash":"h","artSource":"s"}"##,
    ),
    (
        r##"{"title":"p","artBase64":"data:image/png;base64,iVBORw0KGgpyZXN0"}"##,
        r##"{"title":"p","artist":"","package":"","isPlaying":false,"durationMs":null,"positionMs":null,"artBase64":"data:image/png;base64,iVBORw0KGgpyZXN0","artMime":"","artHash":"","artSource":"","updatedAtMs":1700000000123,"receivedAtMs":1700000000123,"artInputChars":38,"artBytes":12,"artFormat":"png","artStatus":"ok"}"##,
        r##"{"artInputChars":38,"artChars":38,"artBytes":12,"artFormat":"png","artStatus":"ok","artMime":"","artHash":"","artSource":""}"##,
    ),
    (
        r##"{"title":"w","artBase64":"UklGRgAAAABXRUJQVlA4IA"}"##,
        r##"{"title":"w","artist":"","package":"","isPlaying":false,"durationMs":null,"positionMs":null,"artBase64":"UklGRgAAAABXRUJQVlA4IA","artMime":"","artHash":"","artSource":"","updatedAtMs":1700000000123,"receivedAtMs":1700000000123,"artInputChars":22,"artBytes":16,"artFormat":"webp","artStatus":"ok"}"##,
        r##"{"artInputChars":22,"artChars":22,"artBytes":16,"artFormat":"webp","artStatus":"ok","artMime":"","artHash":"","artSource":""}"##,
    ),
    (
        r##"{"title":"bad","artBase64":"%%%"}"##,
        r##"{"title":"bad","artist":"","package":"","isPlaying":false,"durationMs":null,"positionMs":null,"artBase64":"%%%","artMime":"","artHash":"","artSource":"","updatedAtMs":1700000000123,"receivedAtMs":1700000000123,"artInputChars":3,"artBytes":0,"artFormat":"none","artStatus":"invalid-base64:Error"}"##,
        r##"{"artInputChars":3,"artChars":3,"artBytes":0,"artFormat":"none","artStatus":"invalid-base64:Error","artMime":"","artHash":"","artSource":""}"##,
    ),
    (
        r##"{"title":"num","artBase64":12345}"##,
        r##"{"title":"num","artist":"","package":"","isPlaying":false,"durationMs":null,"positionMs":null,"artBase64":"12345","artMime":"","artHash":"","artSource":"","updatedAtMs":1700000000123,"receivedAtMs":1700000000123,"artInputChars":5,"artBytes":0,"artFormat":"none","artStatus":"invalid-base64:Error"}"##,
        r##"{"artInputChars":5,"artChars":5,"artBytes":0,"artFormat":"none","artStatus":"invalid-base64:Error","artMime":"","artHash":"","artSource":""}"##,
    ),
    (
        r##"{"title":"unknown","artBase64":"QUJD"}"##,
        r##"{"title":"unknown","artist":"","package":"","isPlaying":false,"durationMs":null,"positionMs":null,"artBase64":"QUJD","artMime":"","artHash":"","artSource":"","updatedAtMs":1700000000123,"receivedAtMs":1700000000123,"artInputChars":4,"artBytes":3,"artFormat":"unknown","artStatus":"unknown-image-format"}"##,
        r##"{"artInputChars":4,"artChars":4,"artBytes":3,"artFormat":"unknown","artStatus":"unknown-image-format","artMime":"","artHash":"","artSource":""}"##,
    ),
    (
        r##"{"title":"space","artBase64":"  /9j/4GFu \n ZHJvaWQtanBlZw==  "}"##,
        r##"{"title":"space","artist":"","package":"","isPlaying":false,"durationMs":null,"positionMs":null,"artBase64":"/9j/4GFu \n ZHJvaWQtanBlZw==","artMime":"","artHash":"","artSource":"","updatedAtMs":1700000000123,"receivedAtMs":1700000000123,"artInputChars":27,"artBytes":16,"artFormat":"jpeg","artStatus":"ok"}"##,
        r##"{"artInputChars":27,"artChars":27,"artBytes":16,"artFormat":"jpeg","artStatus":"ok","artMime":"","artHash":"","artSource":""}"##,
    ),
    (
        r##"{"title":"nonascii","artBase64":"가나다"}"##,
        r##"{"title":"nonascii","artist":"","package":"","isPlaying":false,"durationMs":null,"positionMs":null,"artBase64":"가나다","artMime":"","artHash":"","artSource":"","updatedAtMs":1700000000123,"receivedAtMs":1700000000123,"artInputChars":3,"artBytes":0,"artFormat":"none","artStatus":"invalid-base64:ValueError"}"##,
        r##"{"artInputChars":3,"artChars":3,"artBytes":0,"artFormat":"none","artStatus":"invalid-base64:ValueError","artMime":"","artHash":"","artSource":""}"##,
    ),
    (
        r##"{"title":"ctrl\n\t\"\\\u0001","artMime":"mmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmm"}"##,
        r##"{"title":"ctrl\n\t\"\\\u0001","artist":"","package":"","isPlaying":false,"durationMs":null,"positionMs":null,"artBase64":"","artMime":"mmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmm","artHash":"","artSource":"","updatedAtMs":1700000000123,"receivedAtMs":1700000000123,"artInputChars":0,"artBytes":0,"artFormat":"none","artStatus":"missing"}"##,
        r##"{"artInputChars":0,"artChars":0,"artBytes":0,"artFormat":"none","artStatus":"missing","artMime":"mmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmmm","artHash":"","artSource":""}"##,
    ),
    (
        r##"{}"##,
        r##"{"title":"","artist":"","package":"","isPlaying":false,"durationMs":null,"positionMs":null,"artBase64":"","artMime":"","artHash":"","artSource":"","updatedAtMs":1700000000123,"receivedAtMs":1700000000123,"artInputChars":0,"artBytes":0,"artFormat":"none","artStatus":"missing"}"##,
        r##"{"artInputChars":0,"artChars":0,"artBytes":0,"artFormat":"none","artStatus":"missing","artMime":"","artHash":"","artSource":""}"##,
    ),
];

fn encode(value: &Value) -> String {
    let mut out = String::new();
    compact(value, &mut out).unwrap();
    out
}

fn object(fields: Vec<(Vec<u32>, Value)>) -> Value {
    Value::Object(fields)
}

#[test]
fn normalizes_and_diagnoses_like_python() {
    for (body, report, diagnostics) in NORMALIZED {
        let body = Value::parse(body).unwrap();
        let mut media = normalize(&body, BigInt::from(NOW_MS)).unwrap();
        let found = store_diagnostics(&mut media, super::art_input_chars(&body), false);
        assert_eq!(encode(&media), *report, "report for {body:?}");
        assert_eq!(
            encode(&object(found)),
            *diagnostics,
            "diagnostics for {body:?}"
        );
    }
}

#[test]
fn infinite_integer_fields_fail_like_python() {
    for key in ["durationMs", "positionMs", "updatedAtMs"] {
        let body = Value::parse(&format!("{{\"{key}\": -Infinity}}")).unwrap();
        let error = normalize(&body, BigInt::from(NOW_MS)).unwrap_err();
        assert_eq!(
            error.to_string(),
            "cannot convert float infinity to integer"
        );
    }
}

/// (input, Python status, decoded hex) picked from the exhaustive corpus.
const ART: &[(&str, &str, &str)] = &[
    ("", "missing", ""),
    ("   ", "missing", ""),
    (",", "missing", ""),
    ("A", "invalid-base64:Error", ""),
    ("AA", "", "00"),
    ("AA=", "", "00"),
    ("AA==", "", "00"),
    ("AB==", "", "00"),
    ("AAA=", "", "0000"),
    ("====", "invalid-base64:Error", ""),
    ("=AA", "invalid-base64:Error", ""),
    ("A=A=", "invalid-base64:Error", ""),
    ("AA==AA", "invalid-base64:Error", ""),
    ("AA=A", "invalid-base64:Error", ""),
    ("AAAAA", "invalid-base64:Error", ""),
    ("A-_B", "", "03efc1"),
    ("+/+/", "", "fbffbf"),
    ("Q Q", "", "41"),
    ("x,QUJD", "", "414243"),
    ("QQ,QQ", "", "41"),
    ("%QQ", "invalid-base64:Error", ""),
    ("가", "invalid-base64:ValueError", ""),
];

#[test]
fn decodes_pictures_like_python() {
    for (input, status, hex) in ART {
        let input: Vec<u32> = input.chars().map(u32::from).collect();
        let (found_status, found_hex) = match decode_art(&input) {
            Ok(bytes) => (String::new(), hex_string(&bytes)),
            Err(status) => (status, String::new()),
        };
        assert_eq!(
            (found_status.as_str(), found_hex.as_str()),
            (*status, *hex),
            "{input:?}"
        );
    }
    // The comma split looks only at the first 96 characters.
    let late: Vec<u32> = format!("{},QUJD", "x".repeat(96))
        .chars()
        .map(u32::from)
        .collect();
    assert_eq!(decode_art(&late).unwrap_err(), "invalid-base64:Error");
    let early: Vec<u32> = format!("{},QUJD", "x".repeat(95))
        .chars()
        .map(u32::from)
        .collect();
    assert_eq!(decode_art(&early).unwrap(), b"ABC");
    assert_eq!(a2b_base64_strict(b""), Some(Vec::new()));
    // Python counts pads only after two data characters; a long run after
    // one is still just an error (and must not overflow a counter).
    let long: Vec<u32> = format!("A{}", "=".repeat(259))
        .chars()
        .map(u32::from)
        .collect();
    assert_eq!(decode_art(&long).unwrap_err(), "invalid-base64:Error");
}

fn hex_string(bytes: &[u8]) -> String {
    bytes.iter().map(|b| format!("{b:02x}")).collect()
}

#[test]
fn claims_only_the_python_paths() {
    for path in ["/health", "/phone/media", "/phone/media/diagnostics"] {
        assert!(super::matches(path, path), "{path}");
    }
    // The router passes the decoded path; aiohttp keeps %2F encoded.
    assert!(super::matches("/phone/%6Dedia", "/phone/media"));
    for raw in [
        "/phone%2Fmedia",
        "/phone%2fmedia",
        "/phone/media%2Fdiagnostics",
    ] {
        let decoded = raw.replace("%2F", "/").replace("%2f", "/");
        assert!(!super::matches(raw, &decoded), "{raw}");
    }
    for path in [
        "/health/",
        "/phone/media/",
        "/phone",
        "/api/phone/media",
        "/phone/media/x",
    ] {
        assert!(!super::matches(path, path), "{path}");
    }
}

#[test]
fn recognizes_picture_formats() {
    assert_eq!(image_format(b"\xff\xd8\xff\xe0"), "jpeg");
    assert_eq!(image_format(b"\x89PNG\r\n\x1a\n"), "png");
    assert_eq!(image_format(b"GIF87a"), "gif");
    assert_eq!(image_format(b"GIF89a"), "gif");
    assert_eq!(image_format(b"BM"), "bmp");
    assert_eq!(image_format(b"RIFF\0\0\0\0WEBP"), "webp");
    assert_eq!(image_format(b"RIFF\0\0\0\0WEB"), "unknown");
    assert_eq!(image_format(b"ABC"), "unknown");
}

fn media(extra: &str) -> Value {
    let body = format!(
        "{{\"title\": \"테스트 곡\", \"artist\": \"테스트 가수\", \"package\": \"com.example.player\"{extra}}}"
    );
    normalize(&Value::parse(&body).unwrap(), BigInt::from(NOW_MS)).unwrap()
}

#[test]
fn keeps_the_picture_only_for_the_same_track() {
    let previous = media(
        ", \"artBase64\": \"/9j/valid\", \"artMime\": \"image/jpeg\", \"artHash\": \"art-hash\", \
         \"artSource\": \"metadata.bitmap\", \"positionMs\": 1000",
    );
    let mut update = media(", \"positionMs\": 3000");
    assert!(preserve_art(&mut update, &previous));
    for key in ["artBase64", "artMime", "artHash", "artSource"] {
        assert_eq!(update.get(key), previous.get(key));
    }

    let mut other = media(", \"title\": \"다른 곡\"");
    assert!(!preserve_art(&mut other, &previous));
    assert!(other.get("artBase64").text_eq(""));

    let mut fresh = media(", \"artBase64\": \"/9j/new\"");
    assert!(!preserve_art(&mut fresh, &previous));
    assert!(fresh.get("artBase64").text_eq("/9j/new"));

    // Case and surrounding space do not matter; a missing artist or package
    // on either side still matches, a different one does not.
    let mut loose = normalize(
        &Value::parse("{\"title\": \" 테스트 곡 \", \"artist\": \"\"}").unwrap(),
        BigInt::from(NOW_MS),
    )
    .unwrap();
    assert!(preserve_art(&mut loose, &previous));
    let mut stranger = media(", \"package\": \"com.other\"");
    assert!(!preserve_art(&mut stranger, &previous));
}

#[test]
fn drops_an_oversize_picture_and_says_so() {
    let oversize = "A".repeat(ART_MAX_CHARS + 1);
    let body = Value::object([
        ("artBase64", Value::text(&oversize)),
        ("artMime", Value::text("image/jpeg")),
    ]);
    let mut stored = normalize(&body, BigInt::from(NOW_MS)).unwrap();
    let diagnostics = object(store_diagnostics(&mut stored, oversize.len(), false));
    assert!(stored.get("artBase64").text_eq(""));
    assert!(diagnostics.get("artStatus").text_eq("dropped-too-large"));
    assert!(diagnostics
        .get("artInputChars")
        .number_eq(i64::try_from(oversize.len()).unwrap()));
    assert!(diagnostics.get("artChars").number_eq(0));
}

fn store(dir: &Path) -> Arc<Store> {
    Arc::new(Store::new(
        dir.join("primary/media.json"),
        dir.join("fallback.json"),
    ))
}

fn set_mtime(path: &Path, seconds: u64) {
    let file = fs::File::options().write(true).open(path).unwrap();
    file.set_modified(std::time::UNIX_EPOCH + std::time::Duration::from_secs(seconds))
        .unwrap();
}

#[test]
fn reads_the_newer_file_and_the_larger_path_on_a_tie() {
    let dir = tempfile::tempdir().unwrap();
    let store = store(dir.path());
    assert_eq!(store.latest(), dir.path().join("primary/media.json"));
    fs::create_dir_all(dir.path().join("primary")).unwrap();
    fs::write(dir.path().join("primary/media.json"), "{\"title\": \"p\"}").unwrap();
    fs::write(dir.path().join("fallback.json"), "{\"title\": \"f\"}").unwrap();
    set_mtime(&dir.path().join("primary/media.json"), 2_000);
    set_mtime(&dir.path().join("fallback.json"), 1_000);
    assert!(store.read().unwrap().unwrap().get("title").text_eq("p"));
    set_mtime(&dir.path().join("primary/media.json"), 1_000);
    // "…/primary/media.json" > "…/fallback.json", like Python's tuple max.
    assert!(store.read().unwrap().unwrap().get("title").text_eq("p"));
    set_mtime(&dir.path().join("fallback.json"), 3_000);
    assert!(store.read().unwrap().unwrap().get("title").text_eq("f"));
    fs::write(dir.path().join("fallback.json"), "[1]").unwrap();
    assert_eq!(store.read().unwrap(), Some(Value::Object(Vec::new())));
}

struct Reply {
    code: u16,
    headers: String,
    body: String,
}

impl Reply {
    fn json(&self) -> Value {
        Value::parse(&self.body).unwrap()
    }
    fn header(&self, name: &str) -> Option<&str> {
        self.headers.lines().find_map(|line| {
            let (key, value) = line.split_once(": ")?;
            key.eq_ignore_ascii_case(name).then_some(value)
        })
    }
}

async fn wire(store: &Arc<Store>, raw: String) -> Reply {
    let (mut client, server) = tokio::io::duplex(1024 * 1024);
    let serve = service_fn(|req: hyper::Request<hyper::body::Incoming>| async {
        let path = req.uri().path().to_owned();
        Ok::<_, Infallible>(
            handle_with(crate::http::decode_request(req), &path, store.clone()).await,
        )
    });
    let connection = http1::Builder::new().serve_connection(TokioIo::new(server), serve);
    let exchange = async {
        client.write_all(raw.as_bytes()).await.unwrap();
        let mut response = String::new();
        client.read_to_string(&mut response).await.unwrap();
        response
    };
    let (result, response) = tokio::join!(connection, exchange);
    result.unwrap();
    let (headers, body) = response.split_once("\r\n\r\n").unwrap();
    Reply {
        code: headers[9..12].parse().unwrap(),
        headers: headers.to_owned(),
        body: body.to_owned(),
    }
}

async fn call(store: &Arc<Store>, method: &str, target: &str) -> Reply {
    wire(
        store,
        format!("{method} {target} HTTP/1.1\r\nHost: d\r\nConnection: close\r\n\r\n"),
    )
    .await
}

async fn post(store: &Arc<Store>, body: &str) -> Reply {
    wire(
        store,
        format!(
            "POST /phone/media HTTP/1.1\r\nHost: d\r\nConnection: close\r\n\
             Content-Type: application/json\r\nContent-Length: {}\r\n\r\n{body}",
            body.len()
        ),
    )
    .await
}

#[tokio::test]
async fn round_trips_a_report_for_the_pretty_view() {
    let dir = tempfile::tempdir().unwrap();
    let store = store(dir.path());
    let empty = call(&store, "GET", "/phone/media").await;
    assert_eq!(
        (empty.code, empty.body.as_str()),
        (200, "{\"ok\": true, \"media\": {}}")
    );

    let stored = post(
        &store,
        r#"{"title": "테스트", "isPlaying": true, "artHash": "abc", "artBase64": "/9j/AA==", "artMime": "image/jpeg"}"#,
    )
    .await;
    assert_eq!(stored.code, 200);
    let stored = stored.json();
    assert!(stored.get("ok").truth() && !stored.get("artPreserved").truth());
    let path = dir.path().join("primary/media.json");
    assert!(stored.get("path").text_eq(&path.to_string_lossy()));
    assert!(stored.get("artStatus").text_eq("ok") && stored.get("artFormat").text_eq("jpeg"));
    assert!(stored.get("artBytes").number_eq(4) && stored.get("artInputChars").number_eq(8));

    // Python's compact, non-ASCII layout and key order.
    let file = fs::read_to_string(&path).unwrap();
    assert!(file
        .starts_with("{\"title\":\"테스트\",\"artist\":\"\",\"package\":\"\",\"isPlaying\":true,"));
    assert!(file.ends_with(
        "\"artInputChars\":8,\"artBytes\":4,\"artFormat\":\"jpeg\",\"artStatus\":\"ok\"}"
    ));
    assert_eq!(
        fs::read_dir(path.parent().unwrap()).unwrap().count(),
        1,
        "no temporary left"
    );

    let light = call(&store, "GET", "/phone/media?art=0").await.json();
    assert!(light.get("media").get("title").text_eq("테스트"));
    assert!(
        !light.get("media").has("artBase64") && light.get("media").get("artHash").text_eq("abc")
    );
    let full = call(&store, "GET", "/phone/media?art=1").await.json();
    assert!(full.get("media").get("artBase64").text_eq("/9j/AA=="));

    // A progress report without a picture keeps it for the same track.
    let progress = post(&store, r#"{"title": "테스트", "positionMs": 5000}"#)
        .await
        .json();
    assert!(progress.get("artPreserved").truth() && progress.get("artStatus").text_eq("preserved"));
    let full = call(&store, "GET", "/phone/media").await.json();
    assert!(full.get("media").get("artBase64").text_eq("/9j/AA=="));
    assert!(full.get("media").get("positionMs").number_eq(5000));

    let diagnostics = call(&store, "GET", "/phone/media/diagnostics").await.json();
    assert!(diagnostics.get("present").truth() && diagnostics.get("title").text_eq("테스트"));
    assert!(diagnostics.get("artStatus").text_eq("preserved"));
    assert!(
        diagnostics.get("artInputChars").number_eq(0) && diagnostics.get("artChars").number_eq(8)
    );
    let size = fs::metadata(&path).unwrap().len();
    assert!(diagnostics
        .get("fileBytes")
        .number_eq(i64::try_from(size).unwrap()));
    assert!(matches!(diagnostics.get("fileAgeSeconds"), Value::Float(age) if *age >= 0.0));
}

#[tokio::test]
async fn answers_health_diagnostics_and_methods_like_aiohttp() {
    let dir = tempfile::tempdir().unwrap();
    let store = store(dir.path());
    let health = call(&store, "GET", "/health").await;
    assert_eq!(
        (health.code, health.body.as_str()),
        (200, "{\"ok\": true, \"phoneMedia\": true}")
    );
    let head = call(&store, "HEAD", "/health").await;
    assert_eq!((head.code, head.body.as_str()), (200, ""));
    assert_eq!(head.header("content-length"), Some("32"));
    let absent = call(&store, "GET", "/phone/media/diagnostics").await;
    assert_eq!(absent.body, "{\"ok\": true, \"present\": false}");

    for (method, target, allow) in [
        ("PUT", "/phone/media", "GET,HEAD,POST"),
        ("DELETE", "/phone/media", "GET,HEAD,POST"),
        ("POST", "/health", "GET,HEAD"),
        ("POST", "/phone/media/diagnostics", "GET,HEAD"),
    ] {
        let refused = call(&store, method, target).await;
        assert_eq!(
            (refused.code, refused.body.as_str()),
            (405, "405: Method Not Allowed"),
            "{method} {target}"
        );
        assert_eq!(refused.header("allow"), Some(allow));
    }
    assert!(
        !dir.path().join("primary").exists(),
        "reads and refusals write nothing"
    );
}

#[tokio::test]
async fn rejects_bad_bodies_without_writing() {
    let dir = tempfile::tempdir().unwrap();
    let store = store(dir.path());
    for (body, error) in [
        ("", "invalid json"),
        ("{", "invalid json"),
        ("[1, 2]", "invalid body"),
        ("\"text\"", "invalid body"),
        ("null", "invalid body"),
    ] {
        let refused = post(&store, body).await;
        assert_eq!(refused.code, 400, "{body:?}");
        assert_eq!(
            refused.body,
            format!("{{\"ok\": false, \"error\": \"{error}\"}}")
        );
    }
    let overflow = post(&store, r#"{"durationMs": Infinity}"#).await;
    assert_eq!(overflow.code, 500);
    assert!(overflow
        .json()
        .get("error")
        .text_eq("cannot convert float infinity to integer"));
    assert!(!dir.path().join("primary").exists());
}

#[tokio::test]
async fn falls_back_then_reports_both_write_failures() {
    let dir = tempfile::tempdir().unwrap();
    // A file where the primary directory should be blocks the primary write.
    fs::write(dir.path().join("primary"), "").unwrap();
    let store = store(dir.path());
    let stored = post(&store, r#"{"title": "f"}"#).await.json();
    assert!(stored
        .get("path")
        .text_eq(&dir.path().join("fallback.json").to_string_lossy()));
    assert!(call(&store, "GET", "/phone/media")
        .await
        .json()
        .get("media")
        .get("title")
        .text_eq("f"));

    let blocked = Arc::new(Store::new(
        dir.path().join("primary/media.json"),
        dir.path().join("primary/fallback.json"),
    ));
    let failed = post(&blocked, r#"{"title": "x"}"#).await;
    assert_eq!(failed.code, 500);
    let Value::Text(error) = failed.json().get("error").clone() else {
        panic!()
    };
    let error: String = error.iter().filter_map(|p| char::from_u32(*p)).collect();
    assert!(
        error.starts_with("phone media write failed: primary=[Errno "),
        "{error}"
    );
    assert!(error.contains("; fallback=[Errno "), "{error}");
}

#[tokio::test]
async fn reads_a_python_written_report_and_reports_a_broken_one() {
    let dir = tempfile::tempdir().unwrap();
    let store = store(dir.path());
    fs::create_dir_all(dir.path().join("primary")).unwrap();
    let path = dir.path().join("primary/media.json");
    fs::write(
        &path,
        r#"{"title":"곡","artist":"","package":"","isPlaying":false,"durationMs":null,"positionMs":null,"artBase64":"QUJD","artMime":"","artHash":"","artSource":"","updatedAtMs":1,"receivedAtMs":2,"artInputChars":4,"artBytes":3,"artFormat":"unknown","artStatus":"unknown-image-format"}"#,
    )
    .unwrap();
    let media = call(&store, "GET", "/phone/media").await.json();
    assert!(
        media.get("media").get("title").text_eq("곡")
            && media.get("media").get("durationMs") == &Value::Null
    );
    let diagnostics = call(&store, "GET", "/phone/media/diagnostics").await.json();
    assert!(diagnostics.get("artStatus").text_eq("unknown-image-format"));
    assert!(
        diagnostics.get("artInputChars").number_eq(4) && diagnostics.get("artBytes").number_eq(3)
    );

    fs::write(&path, "{broken").unwrap();
    let broken = call(&store, "GET", "/phone/media").await;
    assert_eq!(broken.code, 500);
    assert!(broken
        .json()
        .get("error")
        .text_eq("Expecting property name enclosed in double quotes: line 1 column 2 (char 1)"));
    assert_eq!(
        call(&store, "GET", "/phone/media/diagnostics").await.code,
        500
    );
    // A broken previous report does not block a new one.
    assert_eq!(post(&store, r#"{"title": "new"}"#).await.code, 200);
}

#[tokio::test]
async fn concurrent_reports_never_leave_a_torn_file() {
    let dir = tempfile::tempdir().unwrap();
    let store = store(dir.path());
    let mut posts = Vec::new();
    for index in 0..16 {
        let store = Arc::clone(&store);
        posts.push(tokio::spawn(async move {
            let body = format!(
                r#"{{"title": "track {index}", "artBase64": "{}"}}"#,
                "QUJD".repeat(4096)
            );
            post(&store, &body).await.code
        }));
    }
    for result in posts {
        assert_eq!(result.await.unwrap(), 200);
    }
    let file = fs::read_to_string(dir.path().join("primary/media.json")).unwrap();
    assert!(Value::parse(&file)
        .unwrap()
        .get("title")
        .string()
        .unwrap()
        .starts_with("track "));
    assert_eq!(fs::read_dir(dir.path().join("primary")).unwrap().count(), 1);
}

async fn slot(store: &Arc<Store>) -> tokio::sync::OwnedSemaphorePermit {
    Arc::clone(&store.slots).acquire_owned().await.unwrap()
}

#[tokio::test]
async fn stores_reports_in_arrival_order_even_after_a_disconnect() {
    let dir = tempfile::tempdir().unwrap();
    let store = store(dir.path());
    let body = |title: &str, position: i64, art: &str| {
        Value::object([
            ("title", Value::text(title)),
            ("positionMs", Value::integer(position)),
            ("artBase64", Value::text(art)),
        ])
    };
    // Queued in parse order; the first requester goes away before its
    // write, yet its picture is what the second report then keeps.
    let first = store.submit(body("A", 1000, "QUJD"), slot(&store).await);
    let second = store.submit(body("A", 5000, ""), slot(&store).await);
    drop(first);
    let second = object(second.await.unwrap().unwrap());
    assert!(
        second.get("artPreserved").truth(),
        "dropped report was written"
    );
    let media = call(&store, "GET", "/phone/media").await.json();
    assert!(media.get("media").get("positionMs").number_eq(5000));
    assert!(media.get("media").get("artBase64").text_eq("QUJD"));

    // Every permit comes back once the writes finish.
    assert_eq!(store.slots.available_permits(), super::SLOTS);
}

#[tokio::test]
async fn bounds_reports_waiting_for_the_writer() {
    let dir = tempfile::tempdir().unwrap();
    let store = store(dir.path());
    let mut held = Vec::new();
    for _ in 0..super::SLOTS {
        held.push(slot(&store).await);
    }
    // With every slot taken, a new report waits before its body is read.
    let waiting = tokio::spawn({
        let store = Arc::clone(&store);
        async move { post(&store, r#"{"title": "late"}"#).await.code }
    });
    tokio::time::sleep(std::time::Duration::from_millis(100)).await;
    assert!(!waiting.is_finished());
    assert!(!dir.path().join("primary").exists());
    held.pop();
    assert_eq!(waiting.await.unwrap(), 200);
}

#[tokio::test]
async fn an_uncaught_diagnostics_overflow_is_aiohttps_plain_500() {
    let dir = tempfile::tempdir().unwrap();
    let store = store(dir.path());
    fs::create_dir_all(dir.path().join("primary")).unwrap();
    fs::write(
        dir.path().join("primary/media.json"),
        r#"{"artInputChars": 1e999}"#,
    )
    .unwrap();
    let failed = call(&store, "GET", "/phone/media/diagnostics").await;
    assert_eq!(failed.code, 500);
    assert_eq!(
        failed.body,
        "500 Internal Server Error\n\nServer got itself in trouble"
    );
    assert!(failed
        .header("content-type")
        .unwrap()
        .starts_with("text/plain"));
    // The plain GET has no such step and still answers.
    assert_eq!(call(&store, "GET", "/phone/media").await.code, 200);
}
