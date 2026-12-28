//! Split only known-size release assets. Never change routes or modem state.
use super::{invalid, progress, report, run_curl, Result, Transfer};
use std::{
    fs::{self, File},
    io::{ErrorKind, Read, Write},
    ops::Range,
    path::Path,
    process::Command,
    sync::{
        atomic::{AtomicBool, Ordering},
        Mutex,
    },
    thread,
    time::{Duration, Instant},
};

const MIN_BYTES: u64 = 2 * 1024 * 1024;
const WINDOW: u64 = 8 * 1024 * 1024;
// Deltas already run up to four files in parallel. Only one gets a second link.
static SLOT: Mutex<()> = Mutex::new(());

fn allowed(params: &Path) -> bool {
    let matches = |name: &str, expected: &[u8], default: bool| match fs::read(params.join(name)) {
        Ok(value) => value.trim_ascii() == expected,
        Err(e) => default && e.kind() == ErrorKind::NotFound,
    };
    matches("SsikssikSplitDownload", b"1", false)
        && matches("GsmEnabled", b"1", true)
        && matches("GsmDataBlocked", b"0", true)
}

// Only use active IPv4 default routes. A tethering AP or JetLink's local
// network is not an Internet path. The modem can be PPP or QMI.
fn links(routes: &str) -> Option<[&'static str; 2]> {
    const UP: u32 = 0x1;
    const REJECT: u32 = 0x200;
    let active = |name: &str| {
        routes.lines().any(|line| {
            let mut fields = line.split_ascii_whitespace();
            fields.next() == Some(name)
                && fields.next() == Some("00000000")
                && fields
                    .nth(1)
                    .and_then(|s| u32::from_str_radix(s, 16).ok())
                    .is_some_and(|flags| flags & (UP | REJECT) == UP)
                && fields.nth(3) == Some("00000000")
        })
    };
    if !active("wlan0") {
        return None;
    }
    ["ppp0", "wwan0"]
        .into_iter()
        .find(|name| active(name))
        .map(|cell| ["wlan0", cell])
}

pub(super) fn download(url: &str, dest: &Path, total: u64, cancel: &AtomicBool) -> Result<bool> {
    let params = Path::new("/data/params/d");
    if total < MIN_BYTES || url.ends_with(".json") || !allowed(params) {
        return Ok(false);
    }
    let Ok(_slot) = SLOT.try_lock() else {
        return Ok(false);
    };
    let Some(interfaces) = fs::read_to_string("/proc/net/route")
        .ok()
        .as_deref()
        .and_then(links)
    else {
        return Ok(false);
    };
    let session = Session {
        url,
        total,
        cancel,
        params,
        interfaces,
    };
    session.run(dest)
}

struct Session<'a> {
    url: &'a str,
    total: u64,
    cancel: &'a AtomicBool,
    params: &'a Path,
    interfaces: [&'a str; 2],
}

struct Chunk {
    body: Vec<u8>,
    elapsed: Duration,
}

impl Session<'_> {
    fn fetch(&self, lane: usize, range: Range<u64>) -> Result<Chunk> {
        let permitted = || lane == 0 || allowed(self.params);
        if self.cancel.load(Ordering::Relaxed) || !permitted() {
            return Err(invalid("split download stopped"));
        }
        let len = range.end - range.start;
        let bytes = format!("{}-{}", range.start, range.end - 1);
        let start = Instant::now();
        let mut command = Command::new("curl");
        let protocol = if cfg!(test) { "=http,https" } else { "=https" };
        command.args([
            "--disable",
            "--fail",
            "--silent",
            "--location",
            "--proto",
            protocol,
            "--proto-redir",
            protocol,
            "--ipv4",
            "--noproxy",
            "*",
            "--interface",
            &format!("if!{}", self.interfaces[lane]),
            "--connect-timeout",
            "6",
            "--max-time",
            "30",
            "--range",
            &bytes,
            "--max-filesize",
            &len.to_string(),
            self.url,
        ]);
        let mut body = Vec::with_capacity(len as usize + 1);
        let (status, http, content_range) =
            run_curl(command, len + 1, self.cancel, permitted, |mut out| {
                out.read_to_end(&mut body).map(|n| n as u64)
            })?;
        let expected = format!("bytes {bytes}/{}", self.total);
        if !status.success()
            || http != Some(206)
            || body.len() as u64 != len
            || content_range.as_deref() != Some(&expected)
        {
            return Err(invalid("split range rejected"));
        }
        Ok(Chunk {
            body,
            elapsed: start.elapsed(),
        })
    }

    fn run(&self, dest: &Path) -> Result<bool> {
        let (offset, create) = match fs::symlink_metadata(dest) {
            Ok(m) if m.is_file() && dest.extension().is_some_and(|ext| ext == "part") => {
                (m.len(), false)
            }
            Ok(_) => return Ok(false),
            Err(e) if e.kind() == ErrorKind::NotFound => (0, true),
            Err(e) => return Err(e.into()),
        };
        if self.total.saturating_sub(offset) < MIN_BYTES {
            return Ok(false);
        }
        let mut file = File::options().create_new(create).append(true).open(dest)?;
        let transfer = Transfer::start(self.total);
        let start = Instant::now();
        let mut done = offset;
        let mut share = 0.5;
        let mut survivor = None;
        report("Wi-Fi + LTE download");
        while done < self.total {
            if self.cancel.load(Ordering::Relaxed) {
                return Err(invalid("runtime download cancelled"));
            }
            let end = self.total.min(done + WINDOW);
            let range = done..end;
            if !allowed(self.params) {
                survivor = Some(0);
            }
            if survivor.is_some() || end - done < MIN_BYTES {
                let Ok(chunk) = self.fetch(survivor.unwrap_or(0), range) else {
                    return self.fallback();
                };
                file.write_all(&chunk.body)?;
            } else {
                let mid = done + ((end - done) as f64 * share) as u64;
                let (wifi, cell) = thread::scope(|scope| {
                    let right = scope.spawn(|| self.fetch(1, mid..end));
                    (self.fetch(0, done..mid), right.join().expect("LTE worker"))
                });
                if self.cancel.load(Ordering::Relaxed) {
                    return Err(invalid("runtime download cancelled"));
                }
                // Append only verified, contiguous ranges. Interrupted .part files
                // remain valid prefixes for the existing resumable downloader.
                match (wifi, cell) {
                    (Ok(left), Ok(right)) => {
                        share = wifi_share(&left, &right);
                        file.write_all(&left.body)?;
                        file.write_all(&right.body)?;
                    }
                    (Ok(left), Err(_)) => {
                        file.write_all(&left.body)?;
                        done = mid;
                        survivor = Some(0);
                        report("Continuing over Wi-Fi");
                        continue;
                    }
                    (Err(_), Ok(right)) => {
                        let Ok(left) = self.fetch(1, done..mid) else {
                            return self.fallback();
                        };
                        file.write_all(&left.body)?;
                        file.write_all(&right.body)?;
                        survivor = Some(1);
                        report("Continuing over LTE");
                    }
                    (Err(_), Err(_)) => return self.fallback(),
                }
            }
            done = end;
            if let Some(t) = &transfer {
                t.bytes(done, self.total, done == self.total);
            }
            let rate = (done - offset) as f64 / start.elapsed().as_secs_f64().max(0.001);
            report(&progress(done, self.total, rate));
        }
        file.sync_all()?;
        Ok(true)
    }

    fn fallback(&self) -> Result<bool> {
        if self.cancel.load(Ordering::Relaxed) {
            return Err(invalid("runtime download cancelled"));
        }
        report("Resuming normal download");
        Ok(false)
    }
}

fn wifi_share(wifi: &Chunk, cell: &Chunk) -> f64 {
    let speed = |chunk: &Chunk| chunk.body.len() as f64 / chunk.elapsed.as_secs_f64().max(0.001);
    let a = speed(wifi);
    (a / (a + speed(cell))).clamp(0.1, 0.9)
}

#[cfg(test)]
mod tests;
