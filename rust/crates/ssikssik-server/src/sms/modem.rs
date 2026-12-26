//! Offroad only. AGNOS owns the raw AT port and PPP. Keep its lock across
//! the entire transaction, including restoring the original read storage.
use rustix::fs::{flock, FlockOperation};
use std::{
    fs::{File, OpenOptions},
    hash::{DefaultHasher, Hash, Hasher},
    io::{ErrorKind, Read, Write},
    os::unix::fs::OpenOptionsExt,
    sync::Mutex,
    time::{Duration, Instant},
};

#[derive(Debug, PartialEq)]
pub(super) enum Error {
    Busy,
    OffroadRequired,
    Unavailable,
    Invalid,
    Duplicate,
    Rejected,
    Unconfirmed,
}
use Error::*;
type Result<T> = std::result::Result<T, Error>;

pub(super) fn encode(number: &str, text: &str) -> Result<String> {
    let digits = number.strip_prefix('+').unwrap_or(number);
    let units = text.encode_utf16().count();
    if !(3..=15).contains(&digits.len())
        || !digits.bytes().all(|x| x.is_ascii_digit())
        || text.trim().is_empty()
        || units > 70
    {
        return Err(Invalid);
    }
    // Default SMSC, SMS-SUBMIT, MR=0, semi-octet address, PID=0, UCS2.
    let ton = if number.starts_with('+') { "91" } else { "81" };
    let mut pdu = format!("000100{:02X}{ton}", digits.len());
    for pair in digits.as_bytes().chunks(2) {
        pdu.push(char::from(*pair.get(1).unwrap_or(&b'F')));
        pdu.push(char::from(pair[0]));
    }
    pdu.push_str(&format!("0008{:02X}", units * 2));
    for unit in text.encode_utf16() {
        pdu.push_str(&format!("{unit:04X}"));
    }
    Ok(pdu)
}

fn received(lines: &[String]) -> Vec<String> {
    lines
        .windows(2)
        .filter_map(|pair| {
            let mut fields = pair[0].strip_prefix("+CMGL: ")?.split(',');
            fields.next()?.parse::<u16>().ok()?;
            if !matches!(fields.next()?, "0" | "1") {
                return None;
            }
            let body = &pair[1];
            if !(4..=512).contains(&body.len())
                || !body.len().is_multiple_of(2)
                || !body.bytes().all(|b| b.is_ascii_hexdigit())
            {
                return None;
            }
            let offset = 2 + 2 * usize::from(u8::from_str_radix(&body[..2], 16).ok()?);
            let first = u8::from_str_radix(body.get(offset..offset + 2)?, 16).ok()?;
            (first & 3 == 0).then(|| body.clone())
        })
        .collect()
}

trait At {
    fn exchange(&mut self, data: &[u8], seconds: u64, prompt: bool) -> Result<Vec<String>>;
    fn cancel(&mut self);
    fn command(&mut self, cmd: &str) -> Result<Vec<String>> {
        self.exchange(
            format!("{cmd}\r").as_bytes(),
            if cmd == "AT+CMGL=4" { 12 } else { 2 },
            false,
        )
    }
    fn storage(&mut self) -> Result<(&'static str, usize)> {
        for line in self.command("AT+CPMS?")? {
            if let Some(value) = line.strip_prefix("+CPMS: ") {
                let mut fields = value.split(',');
                let name = match fields.next() {
                    Some("\"SM\"") => "SM",
                    Some("\"ME\"") => "ME",
                    _ => return Err(Unavailable),
                };
                let count = fields
                    .next()
                    .and_then(|v| v.parse().ok())
                    .ok_or(Unavailable)?;
                return Ok((name, count));
            }
        }
        Err(Unavailable)
    }
    fn select(&mut self, name: &str) -> Result<usize> {
        self.command(&format!("AT+CPMS=\"{name}\""))?;
        let (selected, count) = self.storage()?;
        if selected != name {
            return Err(Unavailable);
        }
        Ok(count)
    }
}
impl At for File {
    fn exchange(&mut self, data: &[u8], seconds: u64, prompt: bool) -> Result<Vec<String>> {
        self.write_all(data).map_err(|_| Unavailable)?;
        let deadline = Instant::now() + Duration::from_secs(seconds);
        let mut buf = Vec::new();
        let mut chunk = [0; 4096];
        while Instant::now() < deadline && buf.len() < 256 * 1024 {
            match self.read(&mut chunk) {
                Ok(0) => {}
                Err(e) if e.kind() == ErrorKind::WouldBlock => {}
                Err(_) => return Err(Unavailable),
                Ok(n) => {
                    buf.extend_from_slice(&chunk[..n]);
                    let last = buf
                        .trim_ascii()
                        .rsplit(|b| *b == b'\n')
                        .next()
                        .unwrap_or_default()
                        .trim_ascii();
                    if prompt && last == b">" {
                        return Ok(Vec::new());
                    }
                    if buf.ends_with(b"\n") {
                        if !prompt && last == b"OK" {
                            return Ok(String::from_utf8_lossy(&buf)
                                .lines()
                                .map(str::to_owned)
                                .collect());
                        }
                        if last == b"ERROR"
                            || last.starts_with(b"+CMS ERROR")
                            || last.starts_with(b"+CME ERROR")
                        {
                            return Err(Rejected);
                        }
                    }
                    continue;
                }
            }
            std::thread::sleep(Duration::from_millis(10));
        }
        Err(Unavailable)
    }
    fn cancel(&mut self) {
        let _ = self.write_all(b"\x1b");
    }
}

fn snapshot(at: &mut impl At, parked: &impl Fn() -> bool) -> Result<Vec<String>> {
    let (original, count) = at.storage()?;
    if !parked() {
        return Err(OffroadRequired);
    }
    let mut pdus = if count > 0 {
        received(&at.command("AT+CMGL=4")?)
    } else {
        vec![]
    };
    if !parked() {
        return Err(OffroadRequired);
    }
    let other = if original == "SM" { "ME" } else { "SM" };
    let result = at.select(other).and_then(|count| {
        if count > 0 {
            if !parked() {
                return Err(OffroadRequired);
            }
            pdus.extend(received(&at.command("AT+CMGL=4")?));
        }
        Ok(pdus)
    });
    if !(0..3).any(|_| at.select(original).is_ok()) {
        return Err(Unavailable);
    }
    result
}

fn submit(
    at: &mut impl At,
    pdu: &str,
    parked: &impl Fn() -> bool,
    reserve: &mut dyn FnMut() -> Result<()>,
) -> Result<()> {
    // Retain only short-lived fingerprints. Never retry after Ctrl-Z.
    static RECENT: Mutex<Vec<(u64, Instant)>> = Mutex::new(Vec::new());
    let mut recent = RECENT.try_lock().map_err(|_| Busy)?;
    let mut hash = DefaultHasher::new();
    pdu.hash(&mut hash);
    let key = hash.finish();
    recent.retain(|(_, t)| t.elapsed().as_secs() < 60);
    if recent
        .iter()
        .any(|(k, t)| *k == key || t.elapsed().as_secs() < 5)
    {
        return Err(Duplicate);
    }
    let start = format!("AT+CMGS={}\r", pdu.len() / 2 - 1);
    if let Err(e) = at.exchange(start.as_bytes(), 5, true) {
        if e != Rejected {
            at.cancel();
        }
        return Err(e);
    }
    if !parked() {
        at.cancel();
        return Err(OffroadRequired);
    }
    if let Err(e) = reserve() {
        at.cancel();
        return Err(e);
    }
    if !parked() {
        at.cancel();
        return Err(OffroadRequired);
    }
    let result = at.exchange(format!("{pdu}\x1a").as_bytes(), 120, false);
    recent.push((key, Instant::now()));
    match result {
        Ok(lines)
            if lines.iter().any(|line| {
                line.strip_prefix("+CMGS: ")
                    .and_then(|s| s.split(',').next())
                    .is_some_and(|v| v.parse::<u16>().is_ok())
            }) =>
        {
            Ok(())
        }
        Err(Rejected) => Err(Rejected),
        _ => {
            at.cancel();
            Err(Unconfirmed)
        }
    }
}

pub(super) fn operate(pdu: Option<&str>, parked: &impl Fn() -> bool) -> Result<Vec<String>> {
    exchange(pdu, parked, &mut || Ok(()))
}

pub(super) fn forward(
    pdu: &str,
    parked: &impl Fn() -> bool,
    reserve: &mut dyn FnMut() -> Result<()>,
) -> Result<()> {
    exchange(Some(pdu), parked, reserve).map(|_| ())
}

fn exchange(
    pdu: Option<&str>,
    parked: &impl Fn() -> bool,
    reserve: &mut dyn FnMut() -> Result<()>,
) -> Result<Vec<String>> {
    let lock = File::open("/dev/shm/modem.lock").map_err(|_| Unavailable)?;
    flock(&lock, FlockOperation::NonBlockingLockExclusive).map_err(|_| Busy)?;
    if !parked() {
        return Err(OffroadRequired);
    }
    let mut port = OpenOptions::new()
        .read(true)
        .write(true)
        .custom_flags(libc::O_NONBLOCK | libc::O_NOCTTY)
        .open("/dev/modem_at0")
        .map_err(|_| Unavailable)?;
    if !port.command("AT+CMGF?")?.iter().any(|v| v == "+CMGF: 0") {
        return Err(Unavailable);
    }
    if let Some(pdu) = pdu {
        submit(&mut port, pdu, parked, reserve)?;
        Ok(Vec::new())
    } else {
        let pdus = snapshot(&mut port, parked)?;
        if !parked() {
            return Err(OffroadRequired);
        }
        Ok(pdus)
    }
}

#[cfg(test)]
mod tests;
