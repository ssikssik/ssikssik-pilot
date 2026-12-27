//! The web server samples only the modem interfaces. Share lte_usage.json with Python.
use chrono::{NaiveDate, Utc};
use serde::{Deserialize, Serialize};
use serde_json::{json, Value};
use std::{
    collections::BTreeMap,
    fs, io,
    path::{Path, PathBuf},
    sync::{Arc, Mutex},
    time::{Duration, Instant},
};
use tokio::sync::watch;

const INTERFACES: [&str; 2] = ["ppp0", "wwan0"];
const SAMPLE: Duration = Duration::from_secs(5);
const SAVE: Duration = Duration::from_secs(60);
pub(crate) type Latest = Arc<Mutex<Option<Value>>>;

#[derive(Clone, Debug, Deserialize, Eq, PartialEq, Serialize)]
struct Reading {
    id: String,
    rx: u64,
    tx: u64,
}

type Links = BTreeMap<String, Reading>;

fn counters(root: &Path, boot: &Path) -> Links {
    let boot = fs::read_to_string(boot).unwrap_or_default();
    if boot.trim().is_empty() {
        return Links::new();
    }
    INTERFACES
        .into_iter()
        .filter_map(|name| {
            let path = root.join(name);
            let read = |file: &str| {
                fs::read_to_string(path.join(file))
                    .ok()?
                    .trim()
                    .parse::<u64>()
                    .ok()
            };
            let index = read("ifindex")?;
            let rx = read("statistics/rx_bytes")?;
            let tx = read("statistics/tx_bytes")?;
            // A reconnect can replace the interface between reads.
            if index == 0 || index != read("ifindex")? {
                return None;
            }
            Some((
                name.into(),
                Reading {
                    id: format!("{}:{index}", boot.trim()),
                    rx,
                    tx,
                },
            ))
        })
        .collect()
}

#[derive(Clone, Debug, Deserialize, Eq, PartialEq, Serialize)]
struct Total {
    since: String,
    rx: u64,
    tx: u64,
}

#[derive(Clone, Debug, Deserialize, Eq, PartialEq, Serialize)]
struct State {
    since: String,
    rx: u64,
    tx: u64,
    links: Links,
    /// The month the clock left behind. Absent in older checkpoints.
    #[serde(
        default,
        deserialize_with = "previous_total",
        skip_serializing_if = "Option::is_none"
    )]
    before: Option<Total>,
}

fn valid_date(date: &str) -> bool {
    NaiveDate::parse_from_str(date, "%Y-%m-%d").is_ok_and(|d| d.to_string() == date)
}

/// Never discard the current month for a damaged previous one.
fn previous_total<'de, D: serde::Deserializer<'de>>(input: D) -> Result<Option<Total>, D::Error> {
    let value = Value::deserialize(input)?;
    Ok(serde_json::from_value::<Total>(value)
        .ok()
        .filter(|total| valid_date(&total.since)))
}

impl State {
    fn total(&self) -> Total {
        Total {
            since: self.since.clone(),
            rx: self.rx,
            tx: self.tx,
        }
    }

    fn load(path: &Path) -> io::Result<Option<Self>> {
        let data = match fs::read(path) {
            Ok(bytes) => bytes,
            Err(e) if e.kind() == io::ErrorKind::NotFound => return Ok(None),
            Err(e) => return Err(e),
        };
        Ok(serde_json::from_slice::<Self>(&data).ok().filter(|s| {
            valid_date(&s.since)
                && !s.links.is_empty()
                && s.links
                    .iter()
                    .all(|(name, link)| INTERFACES.contains(&name.as_str()) && !link.id.is_empty())
        }))
    }

    fn save(&self, path: &Path) -> io::Result<()> {
        let parent = path.parent().ok_or(io::ErrorKind::InvalidInput)?;
        fs::create_dir_all(parent)?;
        let mut tmp = tempfile::NamedTempFile::new_in(parent)?;
        serde_json::to_writer(&mut tmp, self)?;
        tmp.as_file().sync_all()?;
        tmp.persist(path)?;
        Ok(())
    }
}

#[derive(Default)]
struct Meter {
    current: Option<State>,
    saved: Option<State>,
    saved_at: Duration,
    save_failed: bool,
}

impl Meter {
    fn update(
        &mut self,
        path: &Path,
        today: &str,
        links: Links,
        now: Duration,
        flush: bool,
    ) -> Option<Value> {
        if self.current.is_none() {
            self.saved = State::load(path).ok()?;
            self.current.clone_from(&self.saved);
        }
        let month = &today[..7];
        let active = !links.is_empty();
        let mut checkpoint = flush || !active || now.saturating_sub(self.saved_at) >= SAVE;
        if let Some(state) = self.current.as_mut().filter(|s| &s.since[..7] != month) {
            // The clock can jump to another month and back. Keep the total it left behind.
            // A record that starts later than today came from a wrong clock.
            if let Some(before) = state
                .before
                .take_if(|t| &t.since[..7] == month && t.since.as_str() <= today)
            {
                state.before = Some(state.total());
                (state.since, state.rx, state.tx) = (before.since, before.rx, before.tx);
                checkpoint = true;
            } else if &state.since[..7] > month {
                return None; // A clock rollback must not erase the more recent month.
            }
        }
        if let Some(state) = self.current.as_mut().filter(|s| &s.since[..7] == month) {
            for (name, link) in links {
                let old = state.links.get(&name).filter(|old| old.id == link.id);
                checkpoint |= old.is_none();
                let delta = |value: u64, before: u64| value.checked_sub(before).unwrap_or(value);
                state.rx = state
                    .rx
                    .saturating_add(delta(link.rx, old.map_or(0, |v| v.rx)));
                state.tx = state
                    .tx
                    .saturating_add(delta(link.tx, old.map_or(0, |v| v.tx)));
                state.links.insert(name, link);
            }
        } else {
            if !active {
                return None;
            }
            // Do not count bytes from before the first observation or from last month.
            let previous = self.current.take();
            let before = previous.as_ref().map(State::total);
            // A link that is briefly absent now must not count last month's bytes when it returns.
            let mut all = previous.map_or_else(Links::new, |s| s.links);
            all.extend(links);
            self.current = Some(State {
                since: today.into(),
                rx: 0,
                tx: 0,
                links: all,
                before,
            });
            checkpoint = true;
        }
        let state = self.current.as_ref()?;
        if checkpoint && self.current != self.saved {
            self.save_failed = state.save(path).is_err();
            if !self.save_failed {
                self.saved = Some(state.clone());
                self.saved_at = now;
            }
        }
        Some(
            json!({"since": state.since, "rxBytes": state.rx, "txBytes": state.tx,
                    "active": active, "saveFailed": self.save_failed}),
        )
    }
}

pub(crate) async fn worker(path: PathBuf, latest: Latest, mut stop: watch::Receiver<bool>) {
    let mut meter = Meter::default();
    let start = Instant::now();
    loop {
        let flush = *stop.borrow();
        let file = path.clone();
        let tick = tokio::task::spawn_blocking(move || {
            let today = (Utc::now() + chrono::Duration::hours(9))
                .date_naive()
                .to_string();
            let links = counters(
                Path::new("/sys/class/net"),
                Path::new("/proc/sys/kernel/random/boot_id"),
            );
            let summary = meter.update(&file, &today, links, start.elapsed(), flush);
            (meter, summary)
        })
        .await;
        let Ok((next, summary)) = tick else { return };
        meter = next;
        if let Ok(mut value) = latest.lock() {
            *value = summary;
        }
        if flush {
            return;
        }
        tokio::select! {
            () = tokio::time::sleep(SAMPLE) => {},
            result = stop.changed() => if result.is_err() { return; },
        }
    }
}

#[cfg(test)]
mod tests;
