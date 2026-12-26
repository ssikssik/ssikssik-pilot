//! Only Korean UCS-2 SMS from the configured service number are eligible.
//! Share the on-disk format and message identifiers with the Python web server.
use super::modem::{self, Error, Error::*};
use chrono::NaiveDate;
use rustix::fs::{flock, FlockOperation};
use serde::{Deserialize, Serialize};
use sha2::{Digest, Sha256};
use std::{
    collections::{BTreeSet, HashMap},
    fs::{self, File},
    io::{ErrorKind, Write},
    path::Path,
};

type Result<T> = std::result::Result<T, Error>;

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
pub(super) struct Setting {
    number: String,
    sender: String,
}

impl Setting {
    fn valid(&self) -> bool {
        (3..=12).contains(&self.sender.len())
            && self.sender.bytes().all(|b| b.is_ascii_digit())
            && !self.sender.starts_with("01")
            && self.number.len() == 11
            && self.number.starts_with("010")
            && self.number.bytes().all(|b| b.is_ascii_digit())
    }
}

#[derive(Serialize, Deserialize)]
struct State {
    sender: String,
    number: String,
    seen: BTreeSet<String>,
    pending: Vec<String>,
    index: usize,
    result: String,
}

fn lock(path: &Path) -> Result<File> {
    fs::create_dir_all(path.parent().ok_or(Unavailable)?).map_err(|_| Unavailable)?;
    let file = File::options()
        .append(true)
        .create(true)
        .open(path.with_extension("lock"))
        .map_err(|_| Unavailable)?;
    flock(&file, FlockOperation::NonBlockingLockExclusive).map_err(|_| Busy)?;
    Ok(file)
}

fn read(path: &Path) -> Result<State> {
    let state: State = serde_json::from_slice(&fs::read(path).map_err(|_| Unavailable)?)
        .map_err(|_| Unavailable)?;
    let setting = Setting {
        sender: state.sender.clone(),
        number: state.number.clone(),
    };
    if !setting.valid() || state.index >= 10 {
        return Err(Unavailable);
    }
    Ok(state)
}

fn save(path: &Path, state: &State) -> Result<()> {
    let dir = path.parent().ok_or(Unavailable)?;
    let mut temp = tempfile::NamedTempFile::new_in(dir).map_err(|_| Unavailable)?;
    let bytes = serde_json::to_vec(state).map_err(|_| Unavailable)?;
    temp.write_all(&bytes).map_err(|_| Unavailable)?;
    temp.as_file().sync_all().map_err(|_| Unavailable)?;
    temp.persist(path).map_err(|_| Unavailable)?;
    File::open(dir)
        .and_then(|file| file.sync_all())
        .map_err(|_| Unavailable)
}

pub(super) fn info(path: &Path) -> serde_json::Value {
    match read(path) {
        Ok(state) => {
            serde_json::json!({"sender":state.sender,"ending":&state.number[7..],"result":state.result})
        }
        Err(_) if !path.exists() => serde_json::json!({}),
        Err(_) => serde_json::json!({"result":"error"}),
    }
}

fn tpdu(pdu: &str) -> Option<Vec<u8>> {
    let bytes = hex::decode(pdu).ok()?;
    Some(bytes.get(1 + usize::from(*bytes.first()?)..)?.to_vec())
}

fn key(tp: &[u8]) -> String {
    hex::encode(Sha256::digest(tp))
}

pub(super) fn configure(
    path: &Path,
    setting: Setting,
    parked: &impl Fn() -> bool,
    inbox: impl FnOnce() -> Result<Vec<String>>,
) -> Result<()> {
    let _lock = lock(path)?;
    if !parked() {
        return Err(OffroadRequired);
    }
    if setting.sender.is_empty() && setting.number.is_empty() {
        return match fs::remove_file(path) {
            Ok(()) => Ok(()),
            Err(e) if e.kind() == ErrorKind::NotFound => Ok(()),
            _ => Err(Unavailable),
        };
    }
    if !setting.valid() {
        return Err(Invalid);
    }
    let seen = inbox()?
        .iter()
        .filter_map(|p| tpdu(p))
        .map(|tp| key(&tp))
        .collect();
    if !parked() {
        return Err(OffroadRequired);
    }
    save(
        path,
        &State {
            sender: setting.sender,
            number: setting.number,
            seen,
            pending: vec![],
            index: 0,
            result: "ready".into(),
        },
    )
}

fn alert(text: &str) -> bool {
    const BLOCK: &[&str] = &[
        "인증",
        "비밀번호",
        "비번",
        "본인확인",
        "로그인",
        "보안",
        "코드",
        "otp",
        "password",
        "verification",
        "일회용",
        "확인번호",
        "패스워드",
        "passcode",
        "결제",
        "결재",
        "납부",
        "승인",
        "청구",
        "이체",
        "입금",
        "출금",
        "계좌",
        "송금",
        "카드",
        "구매",
        "광고",
        "payment",
    ];
    const USAGE: &[&str] = &[
        "사용",
        "잔여",
        "잔량",
        "남은",
        "남았",
        "남아",
        "차감",
        "이용량",
    ];
    let compact: String = text
        .to_lowercase()
        .chars()
        .filter(|c| c.is_alphanumeric())
        .collect();
    static QUANTITY: std::sync::LazyLock<regex::Regex> = std::sync::LazyLock::new(|| {
        regex::Regex::new(r"(?i)[0-9]\s*(?:[kmgt]b|%|기가|메가)").unwrap()
    });
    compact.contains("데이터")
        && !BLOCK.iter().any(|s| compact.contains(s))
        && (["소진", "초과", "모두사용", "모두이용", "전부사용", "다사용"]
            .iter()
            .any(|s| compact.contains(s))
            || (USAGE.iter().any(|s| compact.contains(s)) && QUANTITY.is_match(text)))
}

struct Part {
    key: String,
    group: String,
    time: i64,
    index: u8,
    total: u8,
    body: String,
    data: Vec<u8>,
}

fn parse(pdu: &str, sender: &str) -> Option<Part> {
    let tp = tpdu(pdu)?;
    let digits = usize::from(*tp.get(1)?);
    if tp[0] & 3 != 0 || !(3..=15).contains(&digits) || !matches!(tp.get(2)?, 0x81 | 0x91 | 0xa1) {
        return None;
    }
    let end = 3 + digits.div_ceil(2);
    let mut address = hex::encode(
        tp.get(3..end)?
            .iter()
            .map(|b| b.rotate_left(4))
            .collect::<Vec<_>>(),
    );
    address.truncate(digits);
    if tp[2] == 0x91 {
        address = address.strip_prefix("82")?.to_owned();
        if address.len() >= 9 && !address.starts_with('0') {
            address.insert(0, '0');
        }
    }
    if address != sender || !matches!(*tp.get(end + 1)?, 8 | 0x18..=0x1b) {
        return None;
    }
    let stamps = tp.get(end + 2..end + 8)?;
    let n = |i: usize| u32::from(stamps[i] % 16 * 10 + stamps[i] / 16);
    let time = NaiveDate::from_ymd_opt(2000 + n(0) as i32, n(1), n(2))?
        .and_hms_opt(n(3), n(4), n(5))?
        .and_utc()
        .timestamp();
    let data = tp.get(end + 10..)?;
    if data.len() != usize::from(tp[end + 9]) || !(1..=140).contains(&data.len()) {
        return None;
    }
    let key = key(&tp);
    let (group, index, total, offset) = if tp[0] & 64 != 0 {
        if !data.starts_with(&[5, 0, 3]) && !data.starts_with(&[6, 8, 4]) {
            return None;
        }
        let offset = usize::from(data[0]) + 1;
        let total = *data.get(offset - 2)?;
        let index = *data.get(offset - 1)?;
        if !(2..=10).contains(&total) || !(1..=total).contains(&index) {
            return None;
        }
        (hex::encode(&data[..offset - 1]), index, total, offset)
    } else {
        (key.clone(), 1, 1, 0)
    };
    let payload = &data[offset..];
    if !payload.len().is_multiple_of(2) {
        return None;
    }
    let body = String::from_utf16(
        &payload
            .chunks_exact(2)
            .map(|v| u16::from_be_bytes([v[0], v[1]]))
            .collect::<Vec<_>>(),
    )
    .ok()?;
    Some(Part {
        key,
        group,
        index,
        total,
        time,
        body,
        data: data.to_vec(),
    })
}

fn messages(pdus: &[String], sender: &str) -> Vec<Vec<Part>> {
    let mut groups: HashMap<String, Vec<Part>> = HashMap::new();
    let mut seen = BTreeSet::new();
    for part in pdus.iter().filter_map(|p| parse(p, sender)) {
        if seen.insert(part.key.clone()) {
            groups.entry(part.group.clone()).or_default().push(part);
        }
    }
    let mut messages = Vec::new();
    // The short concatenation reference can be reused in later alerts.
    let mut batches: Vec<Vec<Part>> = Vec::new();
    for mut parts in groups.into_values() {
        parts.sort_by_key(|part| part.time);
        for (i, part) in parts.into_iter().enumerate() {
            if i == 0
                || batches
                    .last()
                    .is_some_and(|batch| part.time - batch[0].time > 3600)
            {
                batches.push(vec![part]);
            } else if let Some(batch) = batches.last_mut() {
                batch.push(part);
            }
        }
    }
    for mut parts in batches {
        parts.sort_by_key(|part| part.index);
        if parts.len() == usize::from(parts[0].total)
            && parts
                .iter()
                .enumerate()
                .all(|(i, p)| i + 1 == usize::from(p.index))
            && alert(&parts.iter().map(|p| p.body.as_str()).collect::<String>())
        {
            messages.push(parts);
        }
    }
    messages.sort_by_key(|parts| parts[0].time);
    messages
}

fn packet(number: &str, part: &Part) -> String {
    let mut digits = number.as_bytes().to_vec();
    digits.push(b'F');
    let address = digits
        .chunks_exact(2)
        .map(|v| format!("{}{}", char::from(v[1]), char::from(v[0])))
        .collect::<String>();
    format!(
        "00{}000B81{address}0008{:02X}{}",
        if part.total > 1 { "41" } else { "01" },
        part.data.len(),
        hex::encode_upper(&part.data)
    )
}

// One part per cycle so the existing rate limit also applies to concatenated SMS.
fn step(
    path: &Path,
    inbox: impl FnOnce() -> Result<Vec<String>>,
    send: impl FnOnce(&str, &mut dyn FnMut() -> Result<()>) -> Result<()>,
) -> Result<bool> {
    let _lock = lock(path)?;
    let mut state = read(path)?;
    for parts in messages(&inbox()?, &state.sender) {
        let keys: Vec<_> = parts.iter().map(|p| p.key.clone()).collect();
        if !state.pending.is_empty() {
            if state.pending != keys {
                continue;
            }
        } else if keys.iter().any(|k| state.seen.contains(k)) {
            continue;
        }
        let index = state.index;
        let pdu = packet(&state.number, parts.get(index).ok_or(Unavailable)?);
        send(&pdu, &mut || {
            state.seen.extend(keys.iter().cloned());
            state.pending.clear();
            state.index = 0;
            state.result = "unknown".into();
            save(path, &state)
        })?;
        if index + 1 < parts.len() {
            state.pending = keys;
            state.index = index + 1;
            state.result = "sending".into();
        } else {
            state.result = "sent".into();
        }
        save(path, &state)?;
        return Ok(true);
    }
    if !state.pending.is_empty() {
        state.pending.clear();
        state.index = 0;
        state.result = "unknown".into();
        save(path, &state)?;
    }
    Ok(false)
}

#[derive(Default)]
pub(super) struct Watcher {
    previous: Option<(String, std::time::Instant)>,
}

impl Watcher {
    fn scan(
        &mut self,
        signature: String,
        notified: bool,
        poll: impl FnOnce() -> Result<bool>,
    ) -> Result<u64> {
        if !notified
            && self
                .previous
                .as_ref()
                .is_some_and(|(old, at)| old == &signature && at.elapsed().as_secs() < 15)
        {
            return Ok(1000);
        }
        // Only remember a completed scan. A busy modem must not swallow arrivals.
        self.previous = None;
        if poll()? {
            return Ok(5000);
        }
        self.previous = Some((signature, std::time::Instant::now()));
        Ok(1000)
    }

    pub(super) fn tick(&mut self, path: &Path, allowed: &impl Fn() -> bool) -> Result<u64> {
        if !path.exists() || !allowed() {
            self.previous = None;
            return Ok(1000);
        }
        let (signature, notified) = modem::indicator(allowed)?;
        self.scan(signature, notified, || {
            step(
                path,
                || modem::operate(None, allowed),
                |pdu, reserve| modem::forward(pdu, allowed, reserve),
            )
        })
    }
}

#[cfg(test)]
mod tests;
