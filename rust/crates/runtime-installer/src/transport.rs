use crate::{invalid, Result};
use std::{
    fs::File,
    io::{Read, Write},
    path::Path,
    process::{Command, ExitStatus, Stdio},
    sync::{
        atomic::{AtomicBool, Ordering},
        Mutex,
    },
    thread,
    time::{Duration, Instant},
};

use crate::web_transfer::Transfer;

mod split;

const MAX_TRANSIENT_RETRIES: usize = 12;
const MAX_RANGE_RESETS: usize = 2;

pub trait Download: Sync {
    fn download(&self, url: &str, destination: &Path, max_bytes: u64) -> Result<()>;

    fn download_cancellable(
        &self,
        url: &str,
        destination: &Path,
        max_bytes: u64,
        cancel: &AtomicBool,
    ) -> Result<()> {
        if cancel.load(Ordering::Relaxed) {
            return Err(invalid("runtime download cancelled"));
        }
        self.download(url, destination, max_bytes)
    }
}

#[derive(Debug)]
pub struct CurlDownload;
impl Download for CurlDownload {
    fn download(&self, url: &str, destination: &Path, max_bytes: u64) -> Result<()> {
        let cancel = AtomicBool::new(false);
        self.download_cancellable(url, destination, max_bytes, &cancel)
    }

    fn download_cancellable(
        &self,
        url: &str,
        destination: &Path,
        max_bytes: u64,
        cancel: &AtomicBool,
    ) -> Result<()> {
        if !url.starts_with("https://github.com/ssikssik/ssikssik-pilot/releases/download/runtime-")
        {
            return Err(invalid(
                "download origin is outside runtime release repository",
            ));
        }
        if split::download(url, destination, max_bytes, cancel)? {
            return Ok(());
        }
        curl_download_with_limits(
            url,
            destination,
            max_bytes,
            true,
            cancel,
            MAX_TRANSIENT_RETRIES,
            Duration::from_secs(5),
        )
    }
}

fn parse_final_response_headers(header_bytes: &[u8]) -> (Option<u16>, Option<String>) {
    let mut http_status = None;
    let mut content_range = None;
    for line in header_bytes.split(|byte| *byte == b'\n') {
        let Ok(line) = std::str::from_utf8(line) else {
            continue;
        };
        let line = line.trim_end_matches('\r');
        if line.starts_with("HTTP/") {
            http_status = line
                .split_ascii_whitespace()
                .nth(1)
                .and_then(|code| code.parse::<u16>().ok());
            content_range = None;
        } else if let Some((name, value)) = line.split_once(':') {
            if name.trim().eq_ignore_ascii_case("content-range") {
                content_range = Some(value.trim().to_owned());
            }
        }
    }
    (http_status, content_range)
}

fn parse_ascii_u64(value: &str) -> Option<u64> {
    if value.is_empty() || !value.bytes().all(|b| b.is_ascii_digit()) {
        return None;
    }
    value.parse::<u64>().ok()
}

fn content_range_matches(header: Option<&str>, expected_offset: u64, max_bytes: u64) -> bool {
    let Some(value) = header else {
        return false;
    };
    let Some((unit, rest)) = value.split_once(' ') else {
        return false;
    };
    if !unit.eq_ignore_ascii_case("bytes") {
        return false;
    }
    let Some((range, total)) = rest.trim().split_once('/') else {
        return false;
    };
    let Some((start, end)) = range.split_once('-') else {
        return false;
    };
    let (Some(start), Some(end)) = (parse_ascii_u64(start), parse_ascii_u64(end)) else {
        return false;
    };
    if start != expected_offset || end < start || end >= max_bytes {
        return false;
    }
    if total == "*" {
        return true;
    }
    let Some(total) = parse_ascii_u64(total) else {
        return false;
    };
    end < total && total <= max_bytes
}

fn sleep_cancellable(duration: Duration, cancel: &AtomicBool) -> bool {
    let deadline = Instant::now() + duration;
    while Instant::now() < deadline {
        if cancel.load(Ordering::Relaxed) {
            return false;
        }
        let remaining = deadline.saturating_duration_since(Instant::now());
        thread::sleep(remaining.min(Duration::from_millis(50)));
    }
    !cancel.load(Ordering::Relaxed)
}

#[cfg(test)]
fn curl_download(url: &str, destination: &Path, max_bytes: u64, https_only: bool) -> Result<()> {
    let cancel = AtomicBool::new(false);
    curl_download_with_limits(
        url,
        destination,
        max_bytes,
        https_only,
        &cancel,
        MAX_TRANSIENT_RETRIES,
        Duration::from_secs(5),
    )
}

fn curl_download_with_limits(
    url: &str,
    destination: &Path,
    max_bytes: u64,
    https_only: bool,
    cancel: &AtomicBool,
    max_retries: usize,
    retry_delay: Duration,
) -> Result<()> {
    let transfer = Transfer::start(max_bytes);
    let resumable = destination.extension().is_some_and(|ext| ext == "part");
    let mut retries = 0_usize;
    let mut range_resets = 0_usize;
    loop {
        if cancel.load(Ordering::Relaxed) {
            return Err(invalid("runtime download cancelled"));
        }
        let offset = if resumable {
            match std::fs::symlink_metadata(destination) {
                Ok(m) if m.is_file() && m.len() < max_bytes => m.len(),
                Ok(_) => return Err(invalid("invalid partial download")),
                Err(e) if e.kind() == std::io::ErrorKind::NotFound => 0,
                Err(e) => return Err(e.into()),
            }
        } else {
            0
        };
        if let Some(transfer) = &transfer {
            transfer.bytes(offset, max_bytes, false);
        }
        let (status, http_status, content_range) = curl_attempt(
            url,
            destination,
            max_bytes,
            https_only,
            offset,
            cancel,
            transfer.as_ref(),
        )?;
        if offset > 0
            && (status.code() == Some(33)
                || http_status == Some(416)
                || (status.success()
                    && (http_status != Some(206)
                        || !content_range_matches(content_range.as_deref(), offset, max_bytes))))
        {
            std::fs::remove_file(destination)?;
            range_resets += 1;
            if range_resets > MAX_RANGE_RESETS {
                return Err(invalid("server returned invalid Content-Range on resume"));
            }
            continue;
        }
        if status.success() {
            if let Some(transfer) = &transfer {
                if let Ok(metadata) = destination.metadata() {
                    transfer.bytes(metadata.len(), max_bytes, metadata.len() == max_bytes);
                }
            }
            return Ok(());
        }
        match (status.code(), http_status) {
            (Some(code @ (5 | 6 | 7 | 18 | 28 | 35 | 52 | 55 | 56 | 60)), _)
            | (Some(code @ 22), Some(408 | 429 | 500 | 502 | 503 | 504)) => {
                if !resumable || destination.metadata()?.len() >= max_bytes {
                    std::fs::remove_file(destination)?;
                }
                if retries >= max_retries {
                    return Err(invalid(format!(
                        "runtime download failed after {retries} retries: curl_exit={code} http_status={http_status:?}"
                    )));
                }
                retries += 1;
                report(&format!("Network retry in {}s", retry_delay.as_secs()));
                println!(
                    "Runtime download waiting for network/time; curl_exit={code} http_status={http_status:?} retry_seconds={} attempt={retries}/{max_retries}",
                    retry_delay.as_secs()
                );
                if !sleep_cancellable(retry_delay, cancel) {
                    return Err(invalid("runtime download cancelled"));
                }
            }
            (Some(22), Some(404)) => return Err(crate::Error::NotFound(url.to_owned())),
            _ => return Err(invalid(format!("runtime download failed: {status}"))),
        }
    }
}
fn curl_attempt(
    url: &str,
    destination: &Path,
    max_bytes: u64,
    https_only: bool,
    offset: u64,
    cancel: &AtomicBool,
    transfer: Option<&Transfer>,
) -> Result<(ExitStatus, Option<u16>, Option<String>)> {
    if cancel.load(Ordering::Relaxed) {
        return Err(invalid("runtime download cancelled"));
    }
    let protocol = if https_only { "=https" } else { "=http,https" };
    let bound = (max_bytes - offset)
        .checked_add(1)
        .ok_or_else(|| invalid("download size overflow"))?;
    let mut file = if offset == 0 {
        File::create(destination)?
    } else {
        File::options().append(true).open(destination)?
    };
    let mut command = Command::new("curl");
    command.arg("--disable");
    if offset > 0 {
        command.arg("--continue-at").arg(offset.to_string());
    }
    command.args([
        "--fail",
        "--silent",
        "--show-error",
        "--location",
        "--proto",
        protocol,
        "--proto-redir",
        protocol,
        "--connect-timeout",
        "20",
        "--speed-limit",
        "1",
        "--speed-time",
        "90",
        "--max-filesize",
        &max_bytes.to_string(),
        url,
    ]);
    let response = run_curl(
        command,
        bound,
        cancel,
        || true,
        |mut output| copy_progress(&mut output, &mut file, offset, max_bytes, cancel, transfer),
    )?;
    if response.0.success() {
        file.sync_all()?;
    }
    Ok(response)
}

// Shared byte bound, response parsing, cancellation and child cleanup for
// both ordinary downloads and interface-bound range requests.
fn run_curl(
    mut command: Command,
    bound: u64,
    cancel: &AtomicBool,
    permitted: impl Fn() -> bool + Sync,
    copy: impl FnOnce(std::io::Take<std::process::ChildStdout>) -> std::io::Result<u64>,
) -> Result<(ExitStatus, Option<u16>, Option<String>)> {
    let headers = tempfile::NamedTempFile::new()?;
    let mut child = command
        .arg("--dump-header")
        .arg(headers.path())
        .stdout(Stdio::piped())
        .stderr(Stdio::inherit())
        .spawn()?;
    let output = child
        .stdout
        .take()
        .ok_or_else(|| invalid("curl stdout unavailable"))?;
    let child = Mutex::new(Some(child));
    let done = AtomicBool::new(false);
    let copied = thread::scope(|scope| {
        scope.spawn(|| {
            let mut checked = Instant::now();
            while !done.load(Ordering::Relaxed) {
                let recheck = checked.elapsed() >= Duration::from_millis(250);
                if recheck {
                    checked = Instant::now();
                }
                if cancel.load(Ordering::Relaxed) || (recheck && !permitted()) {
                    if let Some(ref mut c) = *child.lock().unwrap_or_else(|e| e.into_inner()) {
                        let _ = c.kill();
                    }
                    break;
                }
                thread::sleep(Duration::from_millis(20));
            }
        });
        let result = copy(output.take(bound));
        done.store(true, Ordering::Relaxed);
        result
    });
    let mut child = child
        .into_inner()
        .unwrap_or_else(|e| e.into_inner())
        .expect("curl child present");
    if cancel.load(Ordering::Relaxed) {
        if let Err(e) = child.kill() {
            if e.kind() != std::io::ErrorKind::InvalidInput {
                eprintln!("installer download cancellation: {e}");
            }
        }
        if let Err(e) = child.wait() {
            eprintln!("installer download reap: {e}");
        }
        return Err(invalid("runtime download cancelled"));
    }
    match copied {
        Ok(n) if n < bound => {
            let status = child.wait()?;
            let mut header_bytes = Vec::new();
            let bytes = File::open(headers.path())?
                .take(65_537)
                .read_to_end(&mut header_bytes)?;
            if bytes > 65_536 {
                return Err(invalid("download headers exceed byte bound"));
            }
            let (http_status, content_range) = parse_final_response_headers(&header_bytes);
            Ok((status, http_status, content_range))
        }
        result => {
            if let Err(e) = child.kill() {
                eprintln!("installer download cancellation: {e}");
            }
            if let Err(e) = child.wait() {
                eprintln!("installer download reap: {e}");
            }
            match result {
                Ok(_) => Err(invalid("download exceeds declared byte bound")),
                Err(e) => Err(e.into()),
            }
        }
    }
}

pub(super) fn report(line: &str) {
    eprintln!("{line}");
    if let Some(path) = std::env::var_os("SSIKSSIK_INSTALL_STATUS") {
        if let Ok(mut file) = File::options().append(true).open(path) {
            let _ = writeln!(file, "{line}");
        }
    }
}

fn progress(done: u64, total: u64, rate: f64) -> String {
    let remaining = (total.saturating_sub(done) as f64 / rate).ceil() as u64;
    format!(
        "{}%  {:.0} KiB/s  ETA {}:{:02}",
        done * 100 / total,
        rate / 1024.0,
        remaining / 60,
        remaining % 60
    )
}

fn copy_progress(
    input: &mut impl Read,
    file: &mut File,
    offset: u64,
    total: u64,
    cancel: &AtomicBool,
    transfer: Option<&Transfer>,
) -> std::io::Result<u64> {
    let start = Instant::now();
    let mut last = start;
    let mut copied = 0;
    let mut buf = [0; 65536];
    loop {
        if cancel.load(Ordering::Relaxed) {
            return Err(std::io::Error::new(
                std::io::ErrorKind::Interrupted,
                "runtime download cancelled",
            ));
        }
        let n = input.read(&mut buf)?;
        if n == 0 {
            return Ok(copied);
        }
        file.write_all(&buf[..n])?;
        copied += n as u64;
        if (total != crate::MAX_JSON_BYTES && last.elapsed() >= Duration::from_secs(1))
            || (total > crate::MAX_JSON_BYTES && copied + offset == total)
        {
            if let Some(transfer) = transfer {
                transfer.bytes(copied + offset, total, false);
            }
            report(&progress(
                copied + offset,
                total,
                copied as f64 / start.elapsed().as_secs_f64().max(0.001),
            ));
            last = Instant::now();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::{
        io::{Read, Write},
        net::{TcpListener, TcpStream},
        sync::{
            atomic::{AtomicUsize, Ordering},
            Arc,
        },
        thread,
    };

    struct Server {
        address: String,
        worker: Option<thread::JoinHandle<()>>,
        requests: Arc<AtomicUsize>,
    }
    impl Server {
        fn new(responses: Vec<Vec<u8>>) -> Self {
            let listener = TcpListener::bind("127.0.0.1:0").unwrap();
            let address = listener.local_addr().unwrap().to_string();
            let requests = Arc::new(AtomicUsize::new(0));
            let worker_requests = Arc::clone(&requests);
            let worker = thread::spawn(move || {
                for (index, connection) in listener.incoming().enumerate() {
                    let mut stream = connection.unwrap();
                    stream
                        .set_read_timeout(Some(std::time::Duration::from_secs(5)))
                        .unwrap();
                    let mut bytes = [0; 4096];
                    let n = stream.read(&mut bytes).unwrap();
                    if n == 0 {
                        break;
                    }
                    worker_requests.fetch_add(1, Ordering::SeqCst);
                    let response = &responses[index.min(responses.len() - 1)];
                    stream.write_all(response).unwrap();
                }
            });
            Self {
                address,
                worker: Some(worker),
                requests,
            }
        }
        fn url(&self) -> String {
            format!("http://{}/runtime.tar.gz", self.address)
        }
    }
    impl Drop for Server {
        fn drop(&mut self) {
            drop(TcpStream::connect(&self.address).unwrap());
            self.worker.take().unwrap().join().unwrap();
        }
    }
    #[test]
    fn restart_resumes_on_disk_prefix() {
        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let url = format!("http://{}/asset", listener.local_addr().unwrap());
        let worker = thread::spawn(move || {
            let (mut stream, _) = listener.accept().unwrap();
            let mut request = [0; 4096];
            let n = stream.read(&mut request).unwrap();
            assert!(String::from_utf8_lossy(&request[..n])
                .to_lowercase()
                .contains("range: bytes=3-"));
            stream.write_all(b"HTTP/1.1 206 Partial Content\r\nContent-Range: bytes 3-7/8\r\nContent-Length: 5\r\nConnection: close\r\n\r\nplete").unwrap();
        });
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("asset.part");
        std::fs::write(&path, b"com").unwrap();
        curl_download(&url, &path, 8, false).unwrap();
        worker.join().unwrap();
        assert_eq!(std::fs::read(path).unwrap(), b"complete");
    }

    #[test]
    fn interrupted_asset_continues_after_redirect() {
        let server = Server::new(vec![
            b"HTTP/1.1 200 OK\r\nContent-Length: 8\r\nConnection: close\r\n\r\ncom".to_vec(),
            b"HTTP/1.1 302 Found\r\nLocation: /cdn\r\nContent-Length: 0\r\nConnection: close\r\n\r\n".to_vec(),
            b"HTTP/1.1 206 Partial Content\r\nContent-Range: bytes 3-7/8\r\nContent-Length: 5\r\nConnection: close\r\n\r\nplete".to_vec(),
        ]);
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("asset.part");
        curl_download(&server.url(), &path, 8, false).unwrap();
        assert_eq!(std::fs::read(path).unwrap(), b"complete");
        assert_eq!(server.requests.load(Ordering::SeqCst), 3);
    }

    #[test]
    fn unsupported_range_restarts_without_appending() {
        let server = Server::new(vec![
            b"HTTP/1.1 200 OK\r\nContent-Length: 8\r\nConnection: close\r\n\r\ncomplete".to_vec(),
        ]);
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("asset.part");
        std::fs::write(&path, b"bad").unwrap();
        curl_download(&server.url(), &path, 8, false).unwrap();
        assert_eq!(std::fs::read(path).unwrap(), b"complete");
        assert_eq!(server.requests.load(Ordering::SeqCst), 2);
    }

    #[test]
    fn eta_uses_remaining_bytes() {
        assert_eq!(progress(61440, 122880, 1024.0), "50%  1 KiB/s  ETA 1:00");
    }

    #[test]
    fn interrupted_response_retries_from_zero() {
        // Given an owned HTTP server truncating the first response then serving the complete asset.
        let server = Server::new(vec![
            b"HTTP/1.1 200 OK\r\nContent-Length: 8\r\nConnection: close\r\n\r\npar".to_vec(),
            b"HTTP/1.1 200 OK\r\nContent-Length: 8\r\nConnection: close\r\n\r\ncomplete".to_vec(),
        ]);
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("asset");
        // When the real curl transport handles the download.
        let result = curl_download(&server.url(), &path, 8, false);
        // Then only complete second-attempt bytes remain.
        assert!(result.is_ok(), "{result:?}");
        assert_eq!(std::fs::read(path).unwrap(), b"complete");
    }
    #[test]
    fn delayed_network_recovery_outlasts_three_attempts() {
        let partial =
            b"HTTP/1.1 200 OK\r\nContent-Length: 8\r\nConnection: close\r\n\r\npar".to_vec();
        let server = Server::new(vec![
            partial.clone(),
            partial.clone(),
            partial.clone(),
            partial,
            b"HTTP/1.1 200 OK\r\nContent-Length: 8\r\nConnection: close\r\n\r\ncomplete".to_vec(),
        ]);
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("asset");
        let started = std::time::Instant::now();
        let result = curl_download(&server.url(), &path, 8, false);
        assert!(result.is_ok(), "{result:?}");
        assert!(started.elapsed() >= std::time::Duration::from_secs(20));
        assert_eq!(std::fs::read(path).unwrap(), b"complete");
    }
    #[test]
    fn temporary_http_failure_recovers_after_old_retry_budget() {
        let unavailable =
            b"HTTP/1.1 503 Service Unavailable\r\nX-Header: \xff\r\nContent-Length: 0\r\nConnection: close\r\n\r\n"
                .to_vec();
        let server = Server::new(vec![
            unavailable.clone(),
            unavailable.clone(),
            unavailable.clone(),
            unavailable,
            b"HTTP/1.1 200 OK\r\nContent-Length: 8\r\nConnection: close\r\n\r\ncomplete".to_vec(),
        ]);
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("asset");
        let result = curl_download(&server.url(), &path, 8, false);
        assert!(result.is_ok(), "{result:?}");
        assert_eq!(std::fs::read(path).unwrap(), b"complete");
    }
    #[test]
    fn missing_release_is_a_download_failure() {
        // Given a missing release returned by the owned HTTP server.
        let server = Server::new(vec![
            b"HTTP/1.1 404 Not Found\r\nContent-Length: 0\r\nConnection: close\r\n\r\n".to_vec(),
        ]);
        let dir = tempfile::tempdir().unwrap();
        // When the transport tries to download it.
        let result = curl_download(&server.url(), &dir.path().join("asset"), 8, false);
        // Then installation receives a failure.
        assert!(result.is_err());
        assert_eq!(server.requests.load(Ordering::SeqCst), 1);
    }
    #[test]
    fn oversized_unadvertised_response_is_bounded() {
        // Given a server omitting content length and returning too much data.
        let server = Server::new(vec![
            b"HTTP/1.1 200 OK\r\nConnection: close\r\n\r\n0123456789012345".to_vec(),
        ]);
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("asset");
        // When downloading under an eight-byte descriptor bound.
        let result = curl_download(&server.url(), &path, 8, false);
        // Then the overrun is rejected without storing the full body.
        assert!(result.is_err());
        assert!(std::fs::metadata(path).unwrap().len() <= 9);
        assert_eq!(server.requests.load(Ordering::SeqCst), 1);
    }

    #[test]
    fn content_range_parsing_uses_final_response_block() {
        let headers = b"HTTP/1.1 302 Found\r\nLocation: /cdn\r\nContent-Range: bytes 0-1/2\r\n\r\nHTTP/1.1 206 Partial Content\r\ncontent-range: bytes 3-7/8\r\n\r\n";
        let (status, range) = parse_final_response_headers(headers);
        assert_eq!(status, Some(206));
        assert_eq!(range.as_deref(), Some("bytes 3-7/8"));
        assert!(content_range_matches(range.as_deref(), 3, 8));
        assert!(!content_range_matches(range.as_deref(), 2, 8));
        assert!(!content_range_matches(range.as_deref(), 3, 7));
        assert!(content_range_matches(Some("bytes 3-7/*"), 3, 8));
        assert!(!content_range_matches(None, 3, 8));
        assert!(!content_range_matches(Some("items 3-7/8"), 3, 8));
        assert!(!content_range_matches(Some("bytes 5-4/8"), 5, 8));
        assert!(!content_range_matches(Some("bytes +3-7/8"), 3, 8));
    }

    #[test]
    fn bad_or_missing_content_range_discards_partial_and_restarts_from_zero() {
        for bad_response in [
            b"HTTP/1.1 206 Partial Content\r\nContent-Range: bytes 0-4/8\r\nContent-Length: 5\r\nConnection: close\r\n\r\ncompl".to_vec(),
            b"HTTP/1.1 206 Partial Content\r\nContent-Length: 5\r\nConnection: close\r\n\r\nplete".to_vec(),
        ] {
            let server = Server::new(vec![
                bad_response,
                b"HTTP/1.1 200 OK\r\nContent-Length: 8\r\nConnection: close\r\n\r\ncomplete".to_vec(),
            ]);
            let dir = tempfile::tempdir().unwrap();
            let path = dir.path().join("asset.part");
            std::fs::write(&path, b"bad").unwrap();
            curl_download(&server.url(), &path, 8, false).unwrap();
            assert_eq!(std::fs::read(path).unwrap(), b"complete");
            assert_eq!(server.requests.load(Ordering::SeqCst), 2);
        }
    }

    #[test]
    fn transient_failures_stop_after_retry_bound_and_respect_cancellation() {
        let unavailable =
            b"HTTP/1.1 503 Service Unavailable\r\nContent-Length: 0\r\nConnection: close\r\n\r\n"
                .to_vec();
        let server = Server::new(vec![unavailable.clone()]);
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("asset");
        let cancel = AtomicBool::new(false);
        let err = curl_download_with_limits(
            &server.url(),
            &path,
            8,
            false,
            &cancel,
            2,
            Duration::from_millis(10),
        )
        .unwrap_err();
        assert!(err.to_string().contains("after 2 retries"), "{err}");
        assert_eq!(server.requests.load(Ordering::SeqCst), 3);

        let server = Server::new(vec![unavailable]);
        let cancel = AtomicBool::new(true);
        let err = curl_download_with_limits(
            &server.url(),
            &path,
            8,
            false,
            &cancel,
            10,
            Duration::from_secs(5),
        )
        .unwrap_err();
        assert!(err.to_string().contains("cancelled"), "{err}");
        assert_eq!(server.requests.load(Ordering::SeqCst), 0);
    }
}
