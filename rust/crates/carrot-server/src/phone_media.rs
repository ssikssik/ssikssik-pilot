//! `/phone/media`, `/phone/media/diagnostics` and `/health` from carrot's
//! `server/features/phone_media.py` and `selfdrive/ssikssik/phone_media_store.py`.
//! A compatible phone app (TMAP Bridge) posts what it is playing; the web's
//! pretty drive view polls it. The stored file keeps Python's paths and layout
//! so a mixed Python/Rust setup reads and writes the same report.
use crate::{
    http::{read_json, Body, RequestBody},
    http_response::{json_response, parser_response, text},
    Error, Value,
};
use hyper::{header, Method, Request, Response, StatusCode};
use num_bigint::BigInt;
use std::{
    fs,
    io::{ErrorKind, Read, Write},
    path::{Path, PathBuf},
    sync::{Arc, Mutex, OnceLock},
    time::{SystemTime, UNIX_EPOCH},
};
use tokio::sync::{mpsc, oneshot, OwnedSemaphorePermit, Semaphore};

const PRIMARY: &str = "/data/media/0/carrotlink_sidecar/phone_media.json";
const FALLBACK: &str = "/tmp/carrotlink_phone_media.json";
pub(crate) const ART_MAX_CHARS: usize = 512 * 1024;
const TEXT_MAX_CHARS: usize = 160;
const ART_FIELDS: [&str; 4] = ["artBase64", "artMime", "artHash", "artSource"];

/// `path` is the decoded request path. aiohttp routes on a path whose `%2F`
/// stays encoded, so `/phone%2Fmedia` is not this route there either.
pub fn matches(raw: &str, path: &str) -> bool {
    !raw.to_ascii_lowercase().contains("%2f")
        && matches!(
            path,
            "/health" | "/phone/media" | "/phone/media/diagnostics"
        )
}

type Fields = Vec<(Vec<u32>, Value)>;
type Job = (
    Value,
    OwnedSemaphorePermit,
    oneshot::Sender<Result<Fields, Error>>,
);
/// Reports being read, queued or written at once. A permit is taken before
/// the body is read and returned after its write, so queued bodies stay
/// bounded even if the disk stalls.
const SLOTS: usize = 8;

/// The two report files. Python stores each report synchronously on its one
/// event-loop thread, in the order the request bodies finished parsing, even
/// if the phone then disconnects. Reports here go to one writer queue the
/// moment they are parsed: the queue keeps that order, the writer finishes a
/// report whose request was dropped, and only one writer uses
/// `{path}.{pid}.tmp`.
pub(crate) struct Store {
    primary: PathBuf,
    fallback: PathBuf,
    queue: Mutex<Option<mpsc::UnboundedSender<Job>>>,
    slots: Arc<Semaphore>,
}

impl Store {
    pub(crate) fn new(primary: PathBuf, fallback: PathBuf) -> Self {
        Self {
            primary,
            fallback,
            queue: Mutex::new(None),
            slots: Arc::new(Semaphore::new(SLOTS)),
        }
    }

    fn device() -> Arc<Self> {
        static STORE: OnceLock<Arc<Store>> = OnceLock::new();
        Arc::clone(STORE.get_or_init(|| Arc::new(Self::new(PRIMARY.into(), FALLBACK.into()))))
    }

    /// Python `_latest_phone_media_path`: the newer of the two by float mtime,
    /// the larger path on a tie, the primary when neither exists.
    fn latest(&self) -> &Path {
        [&self.primary, &self.fallback]
            .into_iter()
            .filter_map(|path| Some((fs::metadata(path).ok()?.modified().ok()?, path)))
            .map(|(modified, path)| (python_time(modified), path))
            .max_by(|left, right| left.0.total_cmp(&right.0).then(left.1.cmp(right.1)))
            .map_or(&self.primary, |(_, path)| path)
    }

    /// Python `_read_latest_phone_media`; a non-object document reads as `{}`.
    fn read(&self) -> Result<Option<Value>, Error> {
        read_file(self.latest())
    }

    /// Queue one parsed report without awaiting, so nothing between parsing
    /// and queueing can be cancelled. Starts the writer on first use.
    fn submit(
        self: &Arc<Self>,
        body: Value,
        slot: OwnedSemaphorePermit,
    ) -> oneshot::Receiver<Result<Fields, Error>> {
        let (reply, result) = oneshot::channel();
        let mut queue = self.queue.lock().unwrap_or_else(|error| error.into_inner());
        let mut job = (body, slot, reply);
        if let Some(sender) = queue.as_ref() {
            match sender.send(job) {
                Ok(()) => return result,
                // The writer's runtime has gone; start a new one below.
                Err(mpsc::error::SendError(returned)) => job = returned,
            }
        }
        let (sender, mut jobs) = mpsc::unbounded_channel::<Job>();
        let store = Arc::downgrade(self);
        tokio::spawn(async move {
            while let Some((body, slot, reply)) = jobs.recv().await {
                let Some(store) = store.upgrade() else {
                    let _ = reply.send(Err(Error::Source("phone media store closed".into())));
                    continue;
                };
                let stored = tokio::task::spawn_blocking(move || {
                    let _slot = slot;
                    store.store(&body)
                })
                .await
                .unwrap_or_else(|_| Err(Error::Source("phone media worker failed".into())));
                let _ = reply.send(stored);
            }
        });
        // A fresh receiver is alive, so this send cannot fail.
        let _ = sender.send(job);
        *queue = Some(sender);
        result
    }

    /// Python `store_phone_media`. Returns the response fields after `ok`.
    /// Only the writer queue calls it.
    fn store(&self, body: &Value) -> Result<Vec<(Vec<u32>, Value)>, Error> {
        let input_chars = art_input_chars(body);
        let mut media = normalize(body, now_ms())?;
        let previous = self
            .read()
            .ok()
            .flatten()
            .unwrap_or(Value::Object(Vec::new()));
        let preserved = preserve_art(&mut media, &previous);
        let diagnostics = store_diagnostics(&mut media, input_chars, preserved);
        let path = self.write(&media)?;
        let mut fields = vec![
            (points("path"), Value::text(&path.to_string_lossy())),
            (points("artPreserved"), Value::Bool(preserved)),
        ];
        fields.extend(diagnostics);
        Ok(fields)
    }

    fn write(&self, media: &Value) -> Result<&Path, Error> {
        let primary = match write_atomic(&self.primary, media) {
            Ok(()) => return Ok(&self.primary),
            Err(error) => error,
        };
        write_atomic(&self.fallback, media)
            .map(|()| self.fallback.as_path())
            .map_err(|fallback| {
                Error::Source(format!(
                    "phone media write failed: primary={primary}; fallback={fallback}"
                ))
            })
    }
}

fn points(text: &str) -> Vec<u32> {
    text.chars().map(u32::from).collect()
}

/// Python `str.isspace`, which also covers U+001C..U+001F.
fn py_space(point: u32) -> bool {
    char::from_u32(point).is_some_and(|c| c.is_whitespace() || ('\u{1c}'..='\u{1f}').contains(&c))
}

/// Python `time.time()` / `os.stat().st_mtime`: seconds plus nanoseconds * 1e-9.
fn python_time(time: SystemTime) -> f64 {
    match time.duration_since(UNIX_EPOCH) {
        Ok(after) => after.as_secs() as f64 + f64::from(after.subsec_nanos()) * 1e-9,
        Err(before) => {
            let before = before.duration();
            -(before.as_secs() as f64 + f64::from(before.subsec_nanos()) * 1e-9)
        }
    }
}

fn now_ms() -> BigInt {
    // Python `int(time.time() * 1000.0)`.
    BigInt::from((python_time(SystemTime::now()) * 1000.0) as i64)
}

/// Python `str(value)` as code points; `None` stays empty only where the
/// caller checks for it first.
fn py_str(value: &Value) -> Vec<u32> {
    match value.py_string() {
        Ok(Value::Text(points)) => points,
        _ => Vec::new(),
    }
}

fn strip(points: &[u32]) -> &[u32] {
    let start = points
        .iter()
        .position(|p| !py_space(*p))
        .unwrap_or(points.len());
    let end = points
        .iter()
        .rposition(|p| !py_space(*p))
        .map_or(start, |i| i + 1);
    &points[start..end]
}

/// Python `_safe_text`: `str(value).strip()[:limit]`, `None` -> "".
fn safe_text(body: &Value, key: &str, limit: usize) -> Vec<u32> {
    match body.get(key) {
        Value::Null => Vec::new(),
        value => strip(&py_str(value)).iter().take(limit).copied().collect(),
    }
}

/// Python `_safe_int`: bools and negatives are `None`, as are `int()`'s
/// ValueError/TypeError. Its OverflowError (a float infinity) escapes as in
/// Python and fails the request.
fn safe_int(value: &Value) -> Result<Option<BigInt>, Error> {
    if matches!(value, Value::Bool(_)) {
        return Ok(None);
    }
    match value.int() {
        Ok(parsed) => Ok((parsed >= BigInt::from(0)).then_some(parsed)),
        Err(error) if matches!(error.kind, "ValueError" | "TypeError") => Ok(None),
        Err(error) => Err(error.into()),
    }
}

/// Python `_safe_bool`.
fn safe_bool(value: &Value) -> bool {
    match value {
        Value::Bool(value) => *value,
        Value::Integer(_) | Value::Float(_) => value.truth(),
        Value::Text(points) => {
            let lowered: String = strip(points)
                .iter()
                .filter_map(|p| char::from_u32(*p))
                .flat_map(char::to_lowercase)
                .collect();
            // A lone surrogate never lowers into one of these words.
            strip(points).iter().all(|p| char::from_u32(*p).is_some())
                && matches!(lowered.as_str(), "1" | "true" | "yes" | "on")
        }
        Value::Null | Value::Array(_) | Value::Object(_) => false,
    }
}

fn optional(value: Option<BigInt>) -> Value {
    value.map_or(Value::Null, Value::Integer)
}

/// Python `_normalize_phone_media`, in its key order.
fn normalize(body: &Value, now: BigInt) -> Result<Value, Error> {
    let mut art = safe_text(body, "artBase64", ART_MAX_CHARS + 1);
    if art.len() > ART_MAX_CHARS {
        art.clear();
    }
    let text = |key: &str, limit: usize| Value::Text(safe_text(body, key, limit));
    // Same evaluation order as Python's dict literal.
    let duration = safe_int(body.get("durationMs"))?;
    let position = safe_int(body.get("positionMs"))?;
    let updated = safe_int(body.get("updatedAtMs"))?
        .filter(|value| *value != BigInt::from(0))
        .unwrap_or_else(|| now.clone());
    Ok(Value::Object(vec![
        (points("title"), text("title", TEXT_MAX_CHARS)),
        (points("artist"), text("artist", TEXT_MAX_CHARS)),
        (points("package"), text("package", 120)),
        (
            points("isPlaying"),
            Value::Bool(safe_bool(body.get("isPlaying"))),
        ),
        (points("durationMs"), optional(duration)),
        (points("positionMs"), optional(position)),
        (points("artBase64"), Value::Text(art)),
        (points("artMime"), text("artMime", 80)),
        (points("artHash"), text("artHash", 160)),
        (points("artSource"), text("artSource", 160)),
        (points("updatedAtMs"), Value::Integer(updated)),
        (points("receivedAtMs"), Value::Integer(now)),
    ]))
}

/// Python `_art_input_chars`.
fn art_input_chars(body: &Value) -> usize {
    match body.get("artBase64") {
        Value::Null => 0,
        value => strip(&py_str(value)).len(),
    }
}

/// Python `binascii.a2b_base64(strict_mode=True)` on ASCII input whose
/// `-`/`_` are already `+`/`/`.
fn a2b_base64_strict(data: &[u8]) -> Option<Vec<u8>> {
    fn sextet(byte: u8) -> Option<u8> {
        match byte {
            b'A'..=b'Z' => Some(byte - b'A'),
            b'a'..=b'z' => Some(byte - b'a' + 26),
            b'0'..=b'9' => Some(byte - b'0' + 52),
            b'+' => Some(62),
            b'/' => Some(63),
            _ => None,
        }
    }
    if data.first() == Some(&b'=') {
        return None;
    }
    let (mut quad, mut left, mut pads, mut padding) = (0u8, 0u8, 0u8, false);
    let mut out = Vec::with_capacity(data.len() / 4 * 3);
    for (index, &byte) in data.iter().enumerate() {
        if byte == b'=' {
            padding = true;
            if quad == 0 {
                return None;
            }
            // C's `quad_pos >= 2 && quad_pos + ++pads >= 4` counts pads
            // only after two data characters.
            if quad >= 2 {
                pads += 1;
            }
            if quad >= 2 && quad + pads >= 4 {
                return (index + 1 == data.len()).then_some(out);
            }
            continue;
        }
        let value = sextet(byte)?;
        if padding {
            return None;
        }
        pads = 0;
        match quad {
            0 => {
                quad = 1;
                left = value;
            }
            1 => {
                quad = 2;
                out.push((left << 2) | (value >> 4));
                left = value & 0x0f;
            }
            2 => {
                quad = 3;
                out.push((left << 4) | (value >> 2));
                left = value & 0x03;
            }
            _ => {
                quad = 0;
                out.push((left << 6) | value);
                left = 0;
            }
        }
    }
    (quad == 0).then_some(out)
}

/// Python `_decode_art_base64`: the decoded picture or its status text.
fn decode_art(value: &[u32]) -> Result<Vec<u8>, String> {
    if value.is_empty() {
        return Err("missing".into());
    }
    let head = &value[..value.len().min(96)];
    let payload = match head.iter().position(|p| *p == u32::from(',')) {
        Some(comma) => &value[comma + 1..],
        None => value,
    };
    let mut compact: Vec<u32> = payload.iter().copied().filter(|p| !py_space(*p)).collect();
    if compact.is_empty() {
        return Err("missing".into());
    }
    compact.resize(compact.len().div_ceil(4) * 4, u32::from('='));
    // `b64decode` encodes a str argument as ASCII first.
    if compact.iter().any(|p| *p > 0x7f) {
        return Err("invalid-base64:ValueError".into());
    }
    let bytes: Vec<u8> = compact
        .iter()
        .map(|p| match *p as u8 {
            b'-' => b'+',
            b'_' => b'/',
            byte => byte,
        })
        .collect();
    match a2b_base64_strict(&bytes) {
        None => Err("invalid-base64:Error".into()),
        Some(decoded) if decoded.is_empty() => Err("decoded-empty".into()),
        Some(decoded) => Ok(decoded),
    }
}

/// Python `_image_format`.
fn image_format(data: &[u8]) -> &'static str {
    if data.starts_with(b"\xff\xd8\xff") {
        "jpeg"
    } else if data.starts_with(b"\x89PNG\r\n\x1a\n") {
        "png"
    } else if data.starts_with(b"GIF87a") || data.starts_with(b"GIF89a") {
        "gif"
    } else if data.starts_with(b"BM") {
        "bmp"
    } else if data.len() >= 12 && data.starts_with(b"RIFF") && &data[8..12] == b"WEBP" {
        "webp"
    } else {
        "unknown"
    }
}

/// Python `str(media.get(key) or "")`.
fn text_or_empty(media: &Value, key: &str) -> Vec<u32> {
    let value = media.get(key);
    if value.truth() {
        py_str(value)
    } else {
        Vec::new()
    }
}

/// Python `_art_diagnostics`, in its key order.
fn art_diagnostics(media: &Value, input_chars: Option<Value>) -> Vec<(Vec<u32>, Value)> {
    let art = text_or_empty(media, "artBase64");
    let (decoded, status) = match decode_art(&art) {
        Ok(decoded) => {
            let status = if image_format(&decoded) == "unknown" {
                "unknown-image-format"
            } else {
                "ok"
            };
            (decoded, status.to_owned())
        }
        Err(status) => (Vec::new(), status),
    };
    let format = if decoded.is_empty() {
        "none"
    } else {
        image_format(&decoded)
    };
    let mut fields = vec![
        (
            points("artInputChars"),
            input_chars.unwrap_or_else(|| Value::integer(art.len())),
        ),
        (points("artChars"), Value::integer(art.len())),
        (points("artBytes"), Value::integer(decoded.len())),
        (points("artFormat"), Value::text(format)),
        (points("artStatus"), Value::Text(points(&status))),
    ];
    for key in ["artMime", "artHash", "artSource"] {
        fields.push((points(key), Value::Text(text_or_empty(media, key))));
    }
    fields
}

fn set(fields: &mut Vec<(Vec<u32>, Value)>, key: &str, value: Value) {
    let key = points(key);
    match fields.iter_mut().find(|(name, _)| *name == key) {
        Some((_, slot)) => *slot = value,
        None => fields.push((key, value)),
    }
}

fn field<'a>(fields: &'a [(Vec<u32>, Value)], key: &str) -> &'a Value {
    fields
        .iter()
        .find(|(name, _)| name.iter().copied().eq(key.chars().map(u32::from)))
        .map_or(&Value::Null, |(_, value)| value)
}

/// Python `_store_art_diagnostics`: also records four fields in the report.
fn store_diagnostics(
    media: &mut Value,
    input_chars: usize,
    preserved: bool,
) -> Vec<(Vec<u32>, Value)> {
    let mut diagnostics = art_diagnostics(media, Some(Value::integer(input_chars)));
    if input_chars > ART_MAX_CHARS {
        set(
            &mut diagnostics,
            "artStatus",
            Value::text("dropped-too-large"),
        );
    } else if preserved {
        set(&mut diagnostics, "artStatus", Value::text("preserved"));
    }
    if let Value::Object(report) = media {
        for key in ["artInputChars", "artBytes", "artFormat", "artStatus"] {
            set(report, key, field(&diagnostics, key).clone());
        }
    }
    diagnostics
}

/// Python `str(x or "").strip().casefold()`. Lowercasing stands in for
/// casefold; they differ only for a few letters such as `ß`.
fn fold(media: &Value, key: &str) -> Vec<u32> {
    strip(&text_or_empty(media, key))
        .iter()
        .flat_map(|p| match char::from_u32(*p) {
            Some(c) => c.to_lowercase().map(u32::from).collect::<Vec<_>>(),
            None => vec![*p],
        })
        .collect()
}

/// Python `_same_media_item`.
fn same_item(left: &Value, right: &Value) -> bool {
    let title = fold(left, "title");
    if title.is_empty() || title != fold(right, "title") {
        return false;
    }
    let (left_artist, right_artist) = (fold(left, "artist"), fold(right, "artist"));
    if !left_artist.is_empty() && !right_artist.is_empty() && left_artist != right_artist {
        return false;
    }
    let (left_package, right_package) = (fold(left, "package"), fold(right, "package"));
    left_package.is_empty() || right_package.is_empty() || left_package == right_package
}

/// Python `_preserve_phone_media_art`: a report without a picture keeps the
/// stored one for the same track.
fn preserve_art(media: &mut Value, previous: &Value) -> bool {
    if media.get("artBase64").truth()
        || !previous.get("artBase64").truth()
        || !same_item(media, previous)
    {
        return false;
    }
    if let Value::Object(report) = media {
        for key in ART_FIELDS {
            let value = if previous.has(key) {
                previous.get(key).clone()
            } else {
                Value::text("")
            };
            set(report, key, value);
        }
    }
    true
}

fn read_file(path: &Path) -> Result<Option<Value>, Error> {
    Ok(open_report(path)?.map(|(media, _)| media))
}

/// One open file for both the report and its size/mtime, so a concurrent
/// replace cannot mix two reports. The shared parser already keeps the last
/// of repeated keys at the first key's place, like `json.loads`.
fn open_report(path: &Path) -> Result<Option<(Value, fs::Metadata)>, Error> {
    let io = |error: std::io::Error| crate::state::io_error(error, path);
    let mut file = match fs::File::open(path) {
        Ok(file) => file,
        Err(error) if error.kind() == ErrorKind::NotFound => return Ok(None),
        Err(error) => return Err(io(error)),
    };
    let metadata = file.metadata().map_err(io)?;
    let mut bytes = Vec::new();
    file.read_to_end(&mut bytes).map_err(io)?;
    let source = String::from_utf8(bytes)
        .map_err(|error| Error::Source(format!("'utf-8' codec can't decode: {error}")))?;
    let media = match Value::parse(&source)? {
        object @ Value::Object(_) => object,
        _ => Value::Object(Vec::new()),
    };
    Ok(Some((media, metadata)))
}

/// `json.dump(..., ensure_ascii=False, separators=(",", ":"))`. The report
/// holds only text, integers, bools and nulls.
fn compact(value: &Value, out: &mut String) -> Result<(), Error> {
    match value {
        Value::Text(points) => out.push_str(&crate::state_json::utf8_text(points, "")?),
        Value::Object(fields) => {
            out.push('{');
            for (index, (key, value)) in fields.iter().enumerate() {
                if index > 0 {
                    out.push(',');
                }
                out.push_str(&crate::state_json::utf8_text(key, "")?);
                out.push(':');
                compact(value, out)?;
            }
            out.push('}');
        }
        Value::Array(items) => {
            out.push('[');
            for (index, item) in items.iter().enumerate() {
                if index > 0 {
                    out.push(',');
                }
                compact(item, out)?;
            }
            out.push(']');
        }
        scalar => out.push_str(&scalar.encode()?),
    }
    Ok(())
}

/// Python `_write_json_atomic`: create the directory, write
/// `{path}.{pid}.tmp`, then replace.
fn write_atomic(path: &Path, value: &Value) -> Result<(), Error> {
    if let Some(directory) = path.parent().filter(|d| !d.as_os_str().is_empty()) {
        fs::create_dir_all(directory).map_err(|error| crate::state::io_error(error, directory))?;
    }
    let mut encoded = String::new();
    compact(value, &mut encoded)?;
    let mut name = path.as_os_str().to_owned();
    name.push(format!(".{}.tmp", std::process::id()));
    let temporary = PathBuf::from(name);
    let written = fs::File::create(&temporary)
        .and_then(|mut file| file.write_all(encoded.as_bytes()))
        .and_then(|()| fs::rename(&temporary, path));
    written.map_err(|error| {
        let _ = fs::remove_file(&temporary);
        crate::state::io_error(error, &temporary)
    })
}

/// aiohttp's own reply to an exception the handler did not catch
/// (`handle_error`): HTML when the client accepts it, then the connection
/// closes.
fn unhandled(html: bool, head: bool) -> Response<Body> {
    let mut response = if html {
        crate::http_response::response(
            StatusCode::INTERNAL_SERVER_ERROR,
            b"<html><head><title>500 Internal Server Error</title></head><body>\n\
              <h1>500 Internal Server Error</h1>\nServer got itself in trouble\n</body></html>\n"
                .to_vec(),
            "text/html; charset=utf-8",
            head,
        )
    } else {
        text(
            StatusCode::INTERNAL_SERVER_ERROR,
            "500 Internal Server Error\n\nServer got itself in trouble",
            head,
        )
    };
    response.headers_mut().insert(
        header::CONNECTION,
        header::HeaderValue::from_static("close"),
    );
    response
        .extensions_mut()
        .insert(hyper::ext::CloseAfterResponse);
    response
}

fn reply(status: StatusCode, value: Value, head: bool) -> Response<Body> {
    json_response(status, value, head, "").unwrap_or_else(|_| unhandled(false, head))
}

fn failure(status: StatusCode, message: &str, head: bool) -> Response<Body> {
    reply(
        status,
        Value::object([("ok", Value::Bool(false)), ("error", Value::text(message))]),
        head,
    )
}

fn not_allowed(allow: &'static str, head: bool) -> Response<Body> {
    let mut response = text(
        StatusCode::METHOD_NOT_ALLOWED,
        "405: Method Not Allowed",
        head,
    );
    response
        .headers_mut()
        .insert(header::ALLOW, header::HeaderValue::from_static(allow));
    response
}

fn art_off(request: &Request<RequestBody>) -> bool {
    url::form_urlencoded::parse(request.uri().query().unwrap_or("").as_bytes())
        .find(|(key, _)| key == "art")
        .is_some_and(|(_, value)| value == "0")
}

async fn blocking<T: Send + 'static>(
    work: impl FnOnce() -> Result<T, Error> + Send + 'static,
) -> Result<T, Error> {
    tokio::task::spawn_blocking(work)
        .await
        .unwrap_or_else(|_| Err(Error::Source("phone media worker failed".into())))
}

async fn get_media(request: Request<RequestBody>, store: Arc<Store>, head: bool) -> Response<Body> {
    let art = !art_off(&request);
    match blocking(move || store.read()).await {
        Ok(media) => {
            let mut media = media.unwrap_or(Value::Object(Vec::new()));
            if let (false, Value::Object(fields)) = (art, &mut media) {
                // Pollers fetch the picture only when artHash changes.
                fields
                    .retain(|(key, _)| !key.iter().copied().eq("artBase64".chars().map(u32::from)));
            }
            reply(
                StatusCode::OK,
                Value::object([("ok", Value::Bool(true)), ("media", media)]),
                head,
            )
        }
        Err(error) => failure(StatusCode::INTERNAL_SERVER_ERROR, &error.to_string(), head),
    }
}

enum Failure {
    /// Caught by the Python handler: `{"ok": false, "error": str(exc)}`.
    Reported(Error),
    /// Raised outside the handler's `try`: aiohttp's plain 500.
    Unhandled,
}

/// Python `get_phone_media_diagnostics`.
fn diagnostics(store: &Store) -> Result<Value, Failure> {
    let path = store.latest().to_path_buf();
    let Some((media, metadata)) = open_report(&path).map_err(Failure::Reported)? else {
        return Ok(Value::object([
            ("ok", Value::Bool(true)),
            ("present", Value::Bool(false)),
        ]));
    };
    let input = safe_int(media.get("artInputChars")).map_err(|_| Failure::Unhandled)?;
    let mut fields = art_diagnostics(&media, input.map(Value::Integer));
    for key in ["artBytes", "artFormat", "artStatus"] {
        if media.has(key) {
            set(&mut fields, key, media.get(key).clone());
        }
    }
    let age = metadata
        .modified()
        .map(|modified| (python_time(SystemTime::now()) - python_time(modified)).max(0.0))
        .unwrap_or(0.0);
    let mut response = vec![
        (points("ok"), Value::Bool(true)),
        (points("present"), Value::Bool(true)),
        (points("path"), Value::text(&path.to_string_lossy())),
        (points("fileBytes"), Value::integer(metadata.len())),
        (points("fileAgeSeconds"), Value::Float(age)),
        (points("title"), Value::Text(text_or_empty(&media, "title"))),
        (
            points("artist"),
            Value::Text(text_or_empty(&media, "artist")),
        ),
    ];
    for (key, value) in fields {
        match response.iter_mut().find(|(name, _)| *name == key) {
            Some((_, slot)) => *slot = value,
            None => response.push((key, value)),
        }
    }
    Ok(Value::Object(response))
}

async fn set_media(request: Request<RequestBody>, store: Arc<Store>) -> Response<Body> {
    // The semaphore is never closed, so this only waits.
    let Ok(slot) = Arc::clone(&store.slots).acquire_owned().await else {
        return failure(StatusCode::INTERNAL_SERVER_ERROR, "phone media busy", false);
    };
    let body = match read_json(request).await {
        Ok(body) => body,
        Err(error) => {
            if let Some(response) = parser_response(&error, false) {
                return response;
            }
            return failure(StatusCode::BAD_REQUEST, "invalid json", false);
        }
    };
    if !matches!(body, Value::Object(_)) {
        return failure(StatusCode::BAD_REQUEST, "invalid body", false);
    }
    let stored = store
        .submit(body, slot)
        .await
        .unwrap_or_else(|_| Err(Error::Source("phone media worker failed".into())));
    match stored {
        Ok(stored) => {
            let mut fields = vec![(points("ok"), Value::Bool(true))];
            fields.extend(stored);
            reply(StatusCode::OK, Value::Object(fields), false)
        }
        Err(error) => failure(StatusCode::INTERNAL_SERVER_ERROR, &error.to_string(), false),
    }
}

pub(crate) async fn handle(request: Request<RequestBody>, path: &str) -> Response<Body> {
    handle_with(request, path, Store::device()).await
}

pub(crate) async fn handle_with(
    request: Request<RequestBody>,
    path: &str,
    store: Arc<Store>,
) -> Response<Body> {
    let method = request.method().clone();
    let head = method == Method::HEAD;
    let read = matches!(method, Method::GET | Method::HEAD);
    match path {
        "/health" if read => reply(
            StatusCode::OK,
            Value::object([("ok", Value::Bool(true)), ("phoneMedia", Value::Bool(true))]),
            head,
        ),
        "/phone/media" if read => get_media(request, store, head).await,
        "/phone/media" if method == Method::POST => set_media(request, store).await,
        "/phone/media" => not_allowed("GET,HEAD,POST", head),
        "/phone/media/diagnostics" if read => {
            let html = request.headers().get(header::ACCEPT).is_some_and(|accept| {
                String::from_utf8_lossy(accept.as_bytes()).contains("text/html")
            });
            let work = tokio::task::spawn_blocking(move || diagnostics(&store));
            match work.await {
                Ok(Ok(value)) => reply(StatusCode::OK, value, head),
                Ok(Err(Failure::Reported(error))) => {
                    failure(StatusCode::INTERNAL_SERVER_ERROR, &error.to_string(), head)
                }
                Ok(Err(Failure::Unhandled)) | Err(_) => unhandled(html, head),
            }
        }
        _ => not_allowed("GET,HEAD", head),
    }
}

#[cfg(test)]
mod tests;
