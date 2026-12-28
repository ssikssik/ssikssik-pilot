mod night;
use serde::{Deserialize, Serialize};
use serde_json::Value;

#[derive(Clone, Debug, Deserialize)]
struct Track {
    #[serde(rename = "box")]
    bounds: [f64; 4],
    raw: String,
    id: Option<i64>,
    #[serde(default)]
    seen_red: bool,
    #[serde(default)]
    wide: bool,
    /// Capture time of the image this light was seen in.
    #[serde(default)]
    time: f64,
    /// Green while no red light counts in this observation.
    only_green: bool,
    #[serde(default)]
    core: bool,
    #[serde(default)]
    template: bool,
}
#[derive(Clone, Debug)]
struct Anchor {
    bounds: [f64; 4],
    id: Option<i64>,
    wide: bool,
    red: bool,
    pending: String,
    count: u64,
    since: f64,
    /// The green count includes a smaller outline than a red allows.
    small: bool,
}
#[derive(Debug, Default, Serialize)]
pub struct Decision {
    pub hold: bool,
    pub warn: bool,
    pub released: bool,
    pub reason: String,
    pub green_confirmed: bool,
}
#[derive(Debug)]
pub struct Guard {
    hold: bool,
    warned: bool,
    session: Option<String>,
    bounds: Option<[f64; 4]>,
    frame: i64,
    timestamp: f64,
    pending: String,
    since: f64,
    count: u64,
    anchors: Vec<Anchor>,
    night_change: Option<night::Change>,
    /// Identity and last place of every red wide enough to count at this stop.
    accepted: Vec<(Option<i64>, [f64; 4])>,
    track_id: Option<i64>,
    track_wide: bool,
    release_authorized: bool,
    green_evidence: bool,
    last_now: f64,
    cooldown: f64,
}
/// Narrowest red light, in road-image pixels, that may start or keep a veto.
/// Shop signs and distant signals of other roads measured 12-16, while the
/// light the car was waiting for measured at least 40.
const MIN_RED_WIDTH: f64 = 18.;
/// A stopped-car veto owns only the stop/creep phase, up to 5 km/h.
pub fn departed_signal_stop(speed: f64) -> bool {
    speed.is_finite() && speed.abs() > 5. / 3.6
}

impl Default for Guard {
    fn default() -> Self {
        Self {
            hold: false,
            warned: false,
            session: None,
            bounds: None,
            frame: -1,
            timestamp: f64::NEG_INFINITY,
            pending: String::new(),
            since: 0.,
            count: 0,
            anchors: Vec::new(),
            night_change: None,
            accepted: Vec::new(),
            track_id: None,
            track_wide: false,
            release_authorized: false,
            green_evidence: false,
            last_now: f64::NEG_INFINITY,
            cooldown: f64::NEG_INFINITY,
        }
    }
}
pub(crate) fn front(b: [f64; 4]) -> bool {
    b.iter().all(|v| v.is_finite())
        && 0. <= b[0]
        && b[0] < b[2]
        && b[2] <= 1344.
        && 0. <= b[1]
        && b[1] < b[3]
        && b[3] <= 760.
        && (0.3..=0.75).contains(&((b[0] + b[2]) / 2688.))
        && (0.08..=0.55).contains(&((b[1] + b[3]) / 1520.))
}
/// A red light the observer continued in the wide camera after it left the top
/// of the road view. Road pixels, so y is above `front` and mostly negative.
fn above(b: [f64; 4]) -> bool {
    b.iter().all(|v| v.is_finite())
        && b[0] < b[2]
        && b[1] < b[3]
        && (0.3..=0.75).contains(&((b[0] + b[2]) / 2688.))
        && (-0.6..0.08).contains(&((b[1] + b[3]) / 1520.))
}
fn intersection(a: [f64; 4], b: [f64; 4]) -> f64 {
    (a[2].min(b[2]) - a[0].max(b[0])).max(0.) * (a[3].min(b[3]) - a[1].max(b[1])).max(0.)
}
fn matches(a: [f64; 4], b: [f64; 4]) -> bool {
    let i = intersection(a, b);
    i / ((a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - i) >= 0.6
}
fn anchor_matches(b: [f64; 4], id: Option<i64>, wide: bool, t: &Track) -> bool {
    // A lit green lens is often outlined smaller than the red one was. While
    // any red light remains, a smaller one is no proof of the same light.
    anchor_matches_from(if t.only_green { 0.4 } else { 0.5 }, b, id, wide, t)
}
fn anchor_matches_from(least: f64, b: [f64; 4], id: Option<i64>, wide: bool, t: &Track) -> bool {
    // A light above the road view is matched by identity, never by place alone.
    if !(wide || t.wide) && matches(b, t.bounds) {
        return true;
    }
    if id.is_none() || id != t.id || !t.seen_red {
        return false;
    }
    let o = t.bounds;
    let (w, h, ow, oh) = (b[2] - b[0], b[3] - b[1], o[2] - o[0], o[3] - o[1]);
    let i = intersection(b, o);
    (least..=2.).contains(&(ow * oh / (w * h)))
        && i / (w * h + ow * oh - i) >= 0.4
        && ((b[0] + b[2] - o[0] - o[2]) / 2.).abs() <= 0.25 * w
        && ((b[1] + b[3] - o[1] - o[3]) / 2.).abs() <= 0.25 * h
}
fn separate(red: [f64; 4], a: [f64; 4], b: [f64; 4]) -> bool {
    red[2] - red[0] <= 0.7 * (a[2] - a[0]).min(b[2] - b[0])
        && red[3] - red[1] <= 0.7 * (a[3] - a[1]).min(b[3] - b[1])
        && red[1] >= a[3].max(b[3]) + 2. * (a[3] - a[1]).max(b[3] - b[1])
}
impl Guard {
    pub(crate) fn holding(&self) -> bool {
        self.hold
    }
    /// The lead-follow exception did not emit a refusal; retain red memory so
    /// a disappearing lead can restore the veto and its one-shot warning.
    pub(crate) fn clear_unemitted_warning(&mut self) {
        self.warned = false;
    }
    fn reset(&mut self) {
        let (last_now, cooldown) = (self.last_now, self.cooldown);
        *self = Self::default();
        self.last_now = last_now;
        self.cooldown = cooldown;
    }
    fn reset_votes(&mut self) {
        self.night_change = None;
        self.green_evidence = false;
        self.pending.clear();
        self.count = 0;
        for a in &mut self.anchors {
            a.pending.clear();
            a.count = 0;
        }
    }
    /// A restarted observer numbers its lights anew; the places stay valid.
    fn forget_identities(&mut self) {
        self.night_change = None;
        for (id, _) in &mut self.accepted {
            *id = None;
        }
    }
    /// A small red counts only as a light already accepted here: the same
    /// identity, or a new one where that light was. Its shrinking is no release.
    fn accept_red(&mut self, t: &Track) -> bool {
        let same = self
            .accepted
            .iter()
            .position(|(id, _)| id.is_some() && *id == t.id);
        if same.is_none()
            && !t.wide
            && t.bounds[2] - t.bounds[0] < MIN_RED_WIDTH
            && !self
                .accepted
                .iter()
                .map(|(_, b)| *b)
                .chain(self.anchors.iter().map(|a| a.bounds))
                .any(|b| intersection(b, t.bounds) > 0.)
        {
            return false;
        }
        if let Some(i) = same {
            self.accepted.remove(i);
        } else if self.accepted.len() >= 64 {
            self.accepted.remove(0);
        }
        self.accepted.push((t.id, t.bounds));
        true
    }
    fn group(&mut self, tracks: &[Track], ts: f64, gap: f64) -> Option<&'static str> {
        let reds: Vec<_> = tracks.iter().filter(|t| t.raw == "red").collect();
        for t in &reds {
            if self.anchors.len() < 8
                && !self
                    .anchors
                    .iter()
                    .any(|a| anchor_matches(a.bounds, a.id, a.wide, t))
            {
                self.anchors.push(Anchor {
                    bounds: t.bounds,
                    id: t.id,
                    wide: t.wide,
                    red: false,
                    pending: String::new(),
                    count: 0,
                    since: ts,
                    small: false,
                });
            }
        }
        let mut greens = Vec::new();
        for a in &mut self.anchors {
            let candidates: Vec<_> = tracks
                .iter()
                .filter(|t| anchor_matches(a.bounds, a.id, a.wide, t))
                .collect();
            let at = candidates.first().map_or(ts, |t| t.time);
            let mut color = if candidates.len() == 1 {
                candidates[0].raw.as_str()
            } else {
                "unknown"
            };
            if color == "green"
                && (!a.red || reds.iter().any(|t| !separate(t.bounds, a.bounds, a.bounds)))
            {
                color = "unknown";
            }
            let small = color == "green"
                && !anchor_matches_from(0.5, a.bounds, a.id, a.wide, candidates[0]);
            if !["red", "green"].contains(&color)
                || color != a.pending
                || gap > 0.7
                || a.small && !reds.is_empty()
            {
                a.pending = color.into();
                a.since = at;
                a.count = 1;
                a.small = small;
            } else {
                a.count += 1;
                a.small |= small;
            }
            if color == "red" {
                a.bounds = candidates[0].bounds;
                a.id = candidates[0].id;
                a.wide = candidates[0].wide;
                if a.count >= 2 && at - a.since >= 0.15 - 1e-9 {
                    a.red = true;
                }
            } else if color == "green" && a.count >= 3 && at - a.since >= 0.7 - 1e-9 {
                greens.push(a.bounds);
            }
        }
        if reds.is_empty()
            && greens
                .iter()
                .any(|b| (0.45..=0.55).contains(&((b[0] + b[2]) / 2688.)))
        {
            return Some("green_transition");
        }
        for (i, a) in greens.iter().enumerate() {
            for b in &greens[i + 1..] {
                let (aw, bw) = (a[2] - a[0], b[2] - b[0]);
                if a[2].min(b[2]) <= a[0].max(b[0])
                    && aw.max(bw) <= 2. * aw.min(bw)
                    && ((a[1] + a[3] - b[1] - b[3]) / 2.).abs() <= (a[3] - a[1]).max(b[3] - b[1])
                    && reds.iter().all(|t| separate(t.bounds, *a, *b))
                {
                    return Some("green_group");
                }
            }
        }
        None
    }
    fn observe(&mut self, now: f64, value: Option<&Value>, model_go: bool) -> &'static str {
        let Some(value) = value.filter(|v| match v {
            Value::Null => false,
            Value::Bool(v) => *v,
            Value::Array(v) => !v.is_empty(),
            Value::Object(v) => !v.is_empty(),
            Value::String(v) => !v.is_empty(),
            Value::Number(v) => v.as_f64() != Some(0.),
        }) else {
            self.night_change = None;
            return "missing";
        };
        // Parse time before identity/tracks to retain source stale-data precedence.
        let Some(ts) = value.get("timestamp").and_then(super::transport::numeric) else {
            self.reset_votes();
            return "malformed";
        };
        if !ts.is_finite() || !(0. ..=0.65).contains(&(now - ts)) {
            self.reset_votes();
            return "stale_or_future";
        }
        let frame = value
            .get("frame_id")
            .and_then(|v| v.as_i64().or_else(|| v.as_bool().map(i64::from)));
        let session = value.get("session").and_then(Value::as_str);
        let (Some(frame), Some(session)) = (frame, session) else {
            self.reset_votes();
            return "malformed";
        };
        if session.is_empty() {
            self.reset_votes();
            return "malformed";
        }
        if self.session.as_deref() != Some(session) {
            self.session = Some(session.into());
            self.bounds = None;
            self.track_id = None;
            self.release_authorized = false;
            self.green_evidence = false;
            self.timestamp = f64::NEG_INFINITY;
            self.frame = -1;
            self.pending.clear();
            self.count = 0;
            self.anchors.clear();
            self.forget_identities();
        }
        if ts < self.timestamp
            || frame < self.frame
            || (ts == self.timestamp) != (frame == self.frame)
        {
            self.night_change = None;
            self.green_evidence = false;
        }
        if !model_go {
            if let Some(change) = self.night_change.as_mut() {
                change.green_since = f64::INFINITY;
            }
        }
        if ts <= self.timestamp || frame <= self.frame {
            return "repeated_or_reordered";
        }
        let gap = ts - self.timestamp;
        self.timestamp = ts;
        self.frame = frame;
        let mut tracks = Vec::new();
        let mut conflict = false;
        let Some(values) = value.get("tracks").and_then(Value::as_array) else {
            self.reset_votes();
            return "malformed";
        };
        for value in values {
            if value.get("box").is_none() {
                self.reset_votes();
                return "malformed";
            }
            let Some(bounds) = value
                .get("box")
                .and_then(|v| serde_json::from_value::<[f64; 4]>(v.clone()).ok())
            else {
                continue;
            };
            let wide = value.get("wide").and_then(Value::as_bool) == Some(true);
            if !(front(bounds) || wide && above(bounds)) {
                continue;
            }
            let time = if wide {
                match value.get("timestamp").and_then(super::transport::numeric) {
                    Some(time) if (0. ..=0.3).contains(&(ts - time)) => time,
                    _ => continue,
                }
            } else {
                ts
            };
            let Some(raw) = value.get("raw") else {
                self.reset_votes();
                return "malformed";
            };
            conflict |= value["night"] == "conflict";
            tracks.push(Track {
                bounds,
                raw: raw.as_str().unwrap_or("unknown").into(),
                id: value.get("id").and_then(Value::as_i64),
                seen_red: value
                    .get("seen_red")
                    .and_then(Value::as_bool)
                    .unwrap_or(false),
                wide,
                time,
                only_green: false,
                core: value["night"] == "core",
                template: value["night"] == "template",
            });
        }
        if gap > 0.2 {
            self.night_change = None;
        }
        self.night_change = if !conflict
            && (self.hold || self.release_authorized)
            && now - ts <= 0.35
            && tracks.len() <= 8
        {
            night::Change::step(self.night_change.take(), &tracks, ts, model_go)
        } else {
            None
        };
        tracks.retain(|t| t.raw != "red" || self.accept_red(t));
        if tracks.iter().all(|t| t.raw != "red") {
            for t in &mut tracks {
                t.only_green = t.raw == "green";
            }
        }
        let group = self.group(&tracks, ts, gap);
        let candidates: Vec<_> = tracks
            .iter()
            .filter(|t| {
                self.bounds
                    .is_some_and(|b| anchor_matches(b, self.track_id, self.track_wide, t))
            })
            .collect();
        let reds: Vec<_> = tracks.iter().filter(|t| t.raw == "red").collect();
        // Before any veto, a light no longer red must not hide another red.
        let turned =
            !self.hold && !self.release_authorized && candidates.iter().all(|t| t.raw != "red");
        let selected =
            if self.bounds.is_none() || ((candidates.is_empty() || turned) && !reds.is_empty()) {
                let s = reds.iter().copied().min_by(|a, b| {
                    (((a.bounds[0] + a.bounds[2]) / 2688.) - 0.5)
                        .abs()
                        .total_cmp(&(((b.bounds[0] + b.bounds[2]) / 2688.) - 0.5).abs())
                });
                if let Some(t) = s {
                    self.bounds = Some(t.bounds);
                    self.track_id = t.id;
                    self.track_wide = t.wide;
                    self.pending.clear();
                    self.count = 0;
                }
                s
            } else {
                candidates
                    .iter()
                    .copied()
                    .find(|t| t.raw == "red")
                    .or_else(|| {
                        if candidates.len() == 1 {
                            Some(candidates[0])
                        } else {
                            None
                        }
                    })
            };
        let at = selected.map_or(ts, |t| t.time);
        let mut color = selected.map_or("unknown", |t| t.raw.as_str());
        if color == "red" {
            let t = selected.unwrap();
            self.bounds = Some(t.bounds);
            self.track_id = t.id;
            self.track_wide = t.wide;
        }
        if color == "green" && !reds.is_empty() {
            color = "unknown";
        }
        // One red sample selects a light; above the road view, green also needs
        // the same light to have been confirmed red here.
        if color == "green"
            && selected.is_some_and(|t| {
                t.wide
                    && !self
                        .anchors
                        .iter()
                        .any(|a| a.red && anchor_matches(a.bounds, a.id, a.wide, t))
            })
        {
            color = "unknown";
        }
        if model_go && self.night_change.as_ref().is_some_and(|a| a.confirmed(ts)) {
            return "night_transition";
        }
        if let Some(g) = group {
            return g;
        }
        if !["red", "green"].contains(&color) || color != self.pending || gap > 0.7 {
            self.pending = color.into();
            self.since = at;
            self.count = 1;
        } else {
            self.count += 1;
        }
        if color == "red" && self.count >= 2 && at - self.since >= 0.15 - 1e-9 {
            return "red";
        }
        if color == "green" && self.count >= 3 && at - self.since >= 0.7 - 1e-9 {
            return "green";
        }
        "unconfirmed"
    }
    /// Complete policy state for deterministic replay diagnostics.
    pub fn snapshot(&self) -> Value {
        fn pending(v: &str) -> Option<&str> {
            if v.is_empty() {
                None
            } else {
                Some(v)
            }
        }
        serde_json::json!({"hold":self.hold,"warned":self.warned,"session":self.session,"box":self.bounds,
            "frame":self.frame,"timestamp":self.timestamp,"pending":pending(&self.pending),"since":self.since,"count":self.count,
            "red_anchors":self.anchors.iter().map(|a|serde_json::json!({"box":a.bounds,"id":a.id,"red":a.red,"pending":pending(&a.pending),"count":a.count,"since":a.since})).collect::<Vec<_>>(),
            "track_id":self.track_id,"release_authorized":self.release_authorized,"green_evidence":self.green_evidence,
            "last_now":self.last_now,"cooldown":self.cooldown})
    }
    pub fn update(&mut self, input: &Input) -> Decision {
        self.update_with_model(input, false)
    }
    pub(crate) fn update_with_model(&mut self, input: &Input, model_go: bool) -> Decision {
        let Input {
            now,
            enabled,
            valid,
            drive,
            gas,
            speed,
            departure,
            ..
        } = *input;
        let decision = |hold, reason: &str| Decision {
            hold,
            reason: reason.into(),
            ..Decision::default()
        };
        if !enabled || !drive {
            self.reset();
            self.last_now = if now.is_finite() {
                now
            } else {
                f64::NEG_INFINITY
            };
            return decision(false, "disabled");
        }
        if gas {
            self.reset();
            self.last_now = if now.is_finite() {
                now
            } else {
                f64::NEG_INFINITY
            };
            self.cooldown = if now.is_finite() {
                now + 10.
            } else {
                f64::INFINITY
            };
            return decision(false, "driver_gas");
        }
        // Lead following can bypass the effective veto while retaining this latch.
        // Retire it once outside stop/creep scope. None of this grants green rights.
        if departed_signal_stop(speed) {
            self.reset();
            self.last_now = if now.is_finite() {
                now
            } else {
                f64::NEG_INFINITY
            };
            return decision(false, "departed_stop");
        }
        if !now.is_finite() || now < self.last_now {
            self.pending.clear();
            self.count = 0;
            self.bounds = None;
            self.session = None;
            self.anchors.clear();
            self.forget_identities();
            self.release_authorized = false;
            self.green_evidence = false;
            return decision(self.hold, "clock_discontinuity");
        }
        self.last_now = now;
        if now < self.cooldown {
            return decision(false, "driver_cooldown");
        }
        if !valid || !speed.is_finite() {
            self.reset_votes();
            return decision(self.hold, "invalid_context");
        }
        if !self.hold && speed.abs() > 0.3 && !(self.release_authorized && speed.abs() < 5. / 3.6) {
            self.reset();
            return decision(false, "moving_no_entry");
        }
        let evidence = self.observe(
            now,
            input.observation.as_ref(),
            // Initial release requires a stop. Keep the same evidence during
            // initial creep until the existing red latch speed limit.
            model_go
                && departure
                && (speed.abs() < 0.1 || self.release_authorized && speed.abs() <= 0.3),
        );
        let mut released = false;
        let green = [
            "green",
            "green_group",
            "green_transition",
            "night_transition",
        ]
        .contains(&evidence);
        if evidence != "repeated_or_reordered" {
            self.green_evidence = green;
        }
        if evidence == "red" {
            self.release_authorized = false;
            self.hold = self.hold || speed.abs() <= 0.3;
        } else if green && self.hold {
            released = true;
            self.hold = false;
            self.warned = false;
            self.release_authorized = true;
        }
        let warn = self.hold && departure && !self.warned;
        self.warned |= warn;
        Decision {
            hold: self.hold,
            warn,
            released,
            reason: evidence.into(),
            green_confirmed: self.release_authorized
                && self.green_evidence
                && !self.hold
                && (0. ..=0.65).contains(&(now - self.timestamp)),
        }
    }
}
#[derive(Debug, Deserialize)]
pub struct Input {
    pub now: f64,
    pub observation: Option<Value>,
    pub enabled: bool,
    pub valid: bool,
    pub drive: bool,
    pub gas: bool,
    pub speed: f64,
    pub departure: bool,
}
pub fn observation_color(input: &Input) -> u8 {
    if !(input.enabled && input.valid && input.drive && input.now.is_finite()) {
        return 0;
    }
    let Some(value) = input.observation.as_ref() else {
        return 0;
    };
    let Some(ts) = value.get("timestamp").and_then(super::transport::numeric) else {
        return 0;
    };
    if !ts.is_finite() || !(0. ..=0.65).contains(&(input.now - ts)) {
        return 0;
    }
    let Some(tracks) = value.get("tracks").and_then(Value::as_array) else {
        return 0;
    };
    let mut color = 0;
    for t in tracks {
        let Some(b) = t
            .get("box")
            .and_then(|v| serde_json::from_value::<[f64; 4]>(v.clone()).ok())
        else {
            return 0;
        };
        if front(b) {
            match t.get("raw").and_then(Value::as_str) {
                Some("red") => color |= 1,
                Some("green") => color |= 2,
                Some(_) => {}
                None => return 0,
            }
        }
    }
    color
}

#[cfg(test)]
mod wide_tests {
    use super::*;
    use serde_json::json;
    fn step(guard: &mut Guard, frame: i64, mut tracks: Value) -> Decision {
        let now = 100. + frame as f64 * 0.1;
        for track in tracks.as_array_mut().unwrap() {
            if track["wide"] == true && track.get("timestamp").is_none() {
                track["timestamp"] = json!(now - 0.1);
            }
        }
        guard.update(&Input {
            now,
            observation: Some(
                json!({"timestamp":now-0.05,"frame_id":frame,"session":"s","tracks":tracks}),
            ),
            enabled: true,
            valid: true,
            drive: true,
            gas: false,
            speed: 0.,
            departure: true,
        })
    }
    fn light(y: f64, raw: &str, wide: bool) -> Value {
        json!({"box":[640.,y,740.,y+26.],"raw":raw,"id":4,"seen_red":true,"wide":wide})
    }

    #[test]
    fn a_continued_red_light_above_the_view_holds_until_it_turns_green() {
        let mut guard = Guard::default();
        for frame in 0..5 {
            step(&mut guard, frame, json!([light(-60., "red", true)]));
        }
        assert!(guard.holding());
        // Neither losing the light nor a farther green light releases it.
        for frame in 5..20 {
            let far = json!({"box":[660.,300.,690.,308.],"raw":"green","id":9,"seen_red":true});
            assert!(step(&mut guard, frame, json!([far])).hold);
        }
        for frame in 20..26 {
            assert!(step(&mut guard, frame, json!([light(-60., "green", true)])).hold);
        }
        let released = (26..32)
            .map(|frame| step(&mut guard, frame, json!([light(-60., "green", true)])))
            .any(|decision| decision.released);
        assert!(released && !guard.holding());
    }

    #[test]
    fn a_light_that_left_the_road_view_while_stopped_keeps_its_identity() {
        let mut guard = Guard::default();
        for frame in 0..5 {
            step(&mut guard, frame, json!([light(50., "red", false)]));
        }
        assert!(guard.holding());
        for frame in 5..8 {
            assert!(step(&mut guard, frame, json!([light(44., "red", true)])).hold);
        }
        let released = (8..20)
            .map(|frame| step(&mut guard, frame, json!([light(44., "green", true)])))
            .any(|decision| decision.released);
        assert!(released);
    }

    #[test]
    fn another_or_barely_seen_light_above_the_view_never_releases() {
        // Overlapping place but a different identity.
        let mut guard = Guard::default();
        for frame in 0..5 {
            step(&mut guard, frame, json!([light(50., "red", false)]));
        }
        let mut other = light(44., "green", true);
        other["id"] = json!(9);
        for frame in 5..30 {
            assert!(step(&mut guard, frame, json!([other])).hold);
        }
        // A single red sample of another light before its green.
        let mut other = light(-90., "red", true);
        other["id"] = json!(9);
        step(&mut guard, 30, json!([other]));
        other["raw"] = json!("green");
        for frame in 31..60 {
            assert!(step(&mut guard, frame, json!([other])).hold);
        }
    }

    #[test]
    fn a_different_road_light_at_a_continued_place_never_releases() {
        let mut guard = Guard::default();
        for frame in 0..5 {
            step(&mut guard, frame, json!([light(44., "red", true)]));
        }
        assert!(guard.holding());
        let mut other = light(50., "green", false);
        other["id"] = json!(9);
        for frame in 5..30 {
            assert!(step(&mut guard, frame, json!([other])).hold);
        }
    }

    #[test]
    fn green_time_is_counted_between_wide_captures() {
        let mut guard = Guard::default();
        for frame in 0..5 {
            step(&mut guard, frame, json!([light(-60., "red", true)]));
        }
        // Published 0.7 s apart but captured only 0.6 s apart.
        for frame in 10..=17 {
            let mut green = light(-60., "green", true);
            let publication = 100. + frame as f64 * 0.1 - 0.05;
            let age = 0.05 + (frame - 10) as f64 * 0.1 / 7.;
            green["timestamp"] = json!(publication - age);
            assert!(step(&mut guard, frame, json!([green])).hold);
        }
        // A light without a usable capture time is not evidence.
        let mut guard = Guard::default();
        for frame in 0..9 {
            let mut red = light(-60., "red", true);
            red["timestamp"] = json!(90.);
            assert!(!step(&mut guard, frame, json!([red])).hold);
        }
    }

    #[test]
    fn unmarked_boxes_above_the_view_and_a_first_seen_green_do_nothing() {
        let mut guard = Guard::default();
        for frame in 0..9 {
            assert!(!step(&mut guard, frame, json!([light(-60., "red", false)])).hold);
        }
        for frame in 9..14 {
            step(&mut guard, frame, json!([light(300., "red", false)]));
        }
        for frame in 14..40 {
            assert!(step(&mut guard, frame, json!([light(-60., "green", true)])).hold);
        }
    }
}

#[cfg(test)]
mod small_red_tests {
    use super::*;
    use serde_json::json;
    fn step(guard: &mut Guard, frame: i64, tracks: Value) -> Decision {
        let now = 100. + frame as f64 * 0.1;
        guard.update(&Input {
            now,
            observation: Some(
                json!({"timestamp":now-0.05,"frame_id":frame,"session":"s","tracks":tracks}),
            ),
            enabled: true,
            valid: true,
            drive: true,
            gas: false,
            speed: 0.,
            departure: true,
        })
    }
    fn light(bounds: [f64; 4], raw: &str, id: i64) -> Value {
        json!({"box":bounds,"raw":raw,"id":id,"seen_red":true})
    }
    const MAIN: [f64; 4] = [738., 285., 778., 305.];

    #[test]
    fn a_small_red_sign_does_not_start_a_veto() {
        let mut guard = Guard::default();
        for frame in 0..20 {
            let sign = light([891., 352., 903., 358.], "red", 1);
            let decision = step(&mut guard, frame, json!([sign]));
            assert!(!decision.hold && !decision.warn);
        }
    }

    #[test]
    fn small_distant_reds_do_not_block_the_green_release() {
        let mut guard = Guard::default();
        let far = [
            light([383., 387., 399., 395.], "red", 2),
            light([405., 389., 421., 397.], "red", 3),
        ];
        for frame in 0..5 {
            step(
                &mut guard,
                frame,
                json!([light(MAIN, "red", 1), far[0], far[1]]),
            );
        }
        assert!(guard.holding());
        let released = (5..14)
            .map(|frame| {
                step(
                    &mut guard,
                    frame,
                    json!([light(MAIN, "green", 1), far[0], far[1]]),
                )
            })
            .position(|decision| decision.released);
        assert_eq!(released, Some(7));
    }

    #[test]
    fn a_red_light_at_the_limit_still_holds_and_blocks_green() {
        let centre = [652., 285., 692., 305.];
        for remains in [true, false] {
            let mut guard = Guard::default();
            let other = light([600., 290., 618., 299.], "red", 2);
            for frame in 0..5 {
                step(&mut guard, frame, json!([light(centre, "red", 1), other]));
            }
            // The second light stays red, now measured slightly below the limit.
            let released = (5..30)
                .map(|frame| {
                    let mut tracks = vec![light(centre, "green", 1)];
                    if remains {
                        tracks.push(light([600., 290., 616., 299.], "red", 2));
                    }
                    step(&mut guard, frame, json!(tracks))
                })
                .position(|decision| decision.released);
            assert_eq!(released, if remains { None } else { Some(7) });
        }
    }

    #[test]
    fn a_lone_red_light_at_the_limit_holds() {
        for (right, hold) in [(690., true), (689., false)] {
            let mut guard = Guard::default();
            for frame in 0..5 {
                let red = light([672., 290., right, 299.], "red", 1);
                assert_eq!(
                    step(&mut guard, frame, json!([red])).hold,
                    hold && frame >= 2
                );
            }
        }
    }

    #[test]
    fn small_greens_do_not_release_while_a_red_remains() {
        let mut guard = Guard::default();
        let low = light([658., 350., 686., 364.], "red", 3);
        for frame in 0..5 {
            let left = light([600., 285., 640., 305.], "red", 1);
            let right = light([700., 285., 740., 305.], "red", 2);
            step(&mut guard, frame, json!([left, right, low]));
        }
        for frame in 5..30 {
            let left = light([606.5, 288.5, 633.5, 301.5], "green", 1);
            let right = light([706.5, 288.5, 733.5, 301.5], "green", 2);
            assert!(step(&mut guard, frame, json!([left, right, low])).hold);
        }
    }

    #[test]
    fn a_small_green_count_does_not_carry_over_to_a_returning_red() {
        let mut guard = Guard::default();
        let low = |raw| light([658., 350., 686., 364.], raw, 3);
        let pair = |small: bool, raw| {
            let d = if small { [6.5, 3.5] } else { [0., 0.] };
            [(600., 1), (700., 2)].map(|(x, id)| {
                light(
                    [x + d[0], 285. + d[1], x + 40. - d[0], 305. - d[1]],
                    raw,
                    id,
                )
            })
        };
        for frame in 0..5 {
            let [a, b] = pair(false, "red");
            step(&mut guard, frame, json!([a, b, low("red")]));
        }
        for frame in 5..30 {
            let [a, b] = pair(frame != 12, "green");
            let rest = low(if frame < 12 { "unknown" } else { "red" });
            // The red returns one frame before the small greens would release.
            let decision = step(&mut guard, frame, json!([a, b, rest]));
            assert!(decision.hold, "{frame}");
        }
    }

    #[test]
    fn a_light_no_longer_red_does_not_hide_a_remaining_red() {
        for next in ["green", "unknown"] {
            let mut guard = Guard::default();
            let other = light([700., 200., 740., 220.], "red", 2);
            for frame in 0..4 {
                let raw = if frame == 0 { "red" } else { next };
                let centre = light([663., 290., 681., 299.], raw, 1);
                step(&mut guard, frame, json!([centre, other]));
            }
            assert!(guard.holding(), "{next}");
        }
    }

    #[test]
    fn a_small_green_does_not_hide_a_remaining_red() {
        let mut guard = Guard::default();
        let other = light([700., 200., 740., 220.], "red", 2);
        let centre = light([652., 285., 692., 305.], "red", 1);
        step(&mut guard, 0, json!([centre, other]));
        for frame in 1..5 {
            let green = light([658.5, 288.5, 685.5, 301.5], "green", 1);
            step(&mut guard, frame, json!([green, other]));
        }
        assert!(guard.holding());
    }

    #[test]
    fn a_green_outlined_smaller_than_the_red_still_releases() {
        let mut guard = Guard::default();
        for frame in 0..5 {
            step(&mut guard, frame, json!([light(MAIN, "red", 1)]));
        }
        assert!(guard.holding());
        // Alternates between full size and 0.44 of the red area.
        let released = (5..14)
            .map(|frame| {
                let bounds = if frame % 2 == 0 {
                    MAIN
                } else {
                    [744.5, 288.5, 771.5, 301.5]
                };
                step(&mut guard, frame, json!([light(bounds, "green", 1)]))
            })
            .position(|decision| decision.released);
        assert_eq!(released, Some(7));
    }

    #[test]
    fn a_held_light_that_shrinks_abruptly_still_blocks_a_neighbouring_green() {
        // With eight other lights the held one is selected but has no anchor.
        for others in [0, 8] {
            let mut guard = Guard::default();
            let centre = [652., 285., 692., 305.];
            let mut start: Vec<Value> = (0..others)
                .map(|i| {
                    let x = 410. + f64::from(i) * 25.;
                    light([x, 100., x + 22., 111.], "red", 10 + i64::from(i))
                })
                .collect();
            if others == 0 {
                start.push(light(centre, "red", 1));
            }
            start.push(light([660., 200., 684., 212.], "red", 2));
            for frame in 0..5 {
                step(&mut guard, frame, json!(start));
            }
            assert!(guard.holding());
            for frame in 5..30 {
                let shrunk = light([664., 202., 680., 210.], "red", 2);
                let tracks = json!([light(centre, "green", 1), shrunk]);
                assert!(step(&mut guard, frame, tracks).hold);
            }
        }
    }

    #[test]
    fn a_shrunk_light_with_a_new_identity_still_blocks_green() {
        let mut guard = Guard::default();
        let centre = [652., 285., 692., 305.];
        for frame in 0..5 {
            let held = light([700., 200., 728., 214.], "red", 2);
            step(&mut guard, frame, json!([light(centre, "red", 1), held]));
        }
        for frame in 5..30 {
            let shrunk = light([706., 203., 722., 211.], "red", 3);
            let tracks = json!([light(centre, "green", 1), shrunk]);
            assert!(step(&mut guard, frame, tracks).hold);
        }
    }

    #[test]
    fn a_shrunk_light_beyond_the_anchor_limit_still_blocks_green() {
        let mut guard = Guard::default();
        let centre = [640., 285., 680., 305.];
        let mut start: Vec<Value> = (0..7)
            .map(|i| {
                let x = 410. + f64::from(i) * 25.;
                light([x, 100., x + 22., 111.], "red", 10 + i64::from(i))
            })
            .collect();
        start.push(light(centre, "red", 1));
        start.push(light([660., 200., 684., 212.], "red", 2));
        for frame in 0..5 {
            step(&mut guard, frame, json!(start));
        }
        assert!(guard.holding());
        let shrunk = light([664., 202., 680., 210.], "red", 2);
        for frame in 5..40 {
            let raw = if frame < 10 { "red" } else { "green" };
            let tracks = json!([light(centre, raw, 1), shrunk]);
            assert!(step(&mut guard, frame, tracks).hold);
        }
    }

    #[test]
    fn a_light_returning_small_from_the_wide_camera_still_blocks_green() {
        let mut guard = Guard::default();
        let centre = [652., 285., 692., 305.];
        for frame in 0..5 {
            let now = 100. + frame as f64 * 0.1;
            let mut held = light([700., 44., 728., 58.], "red", 2);
            held["wide"] = json!(true);
            held["timestamp"] = json!(now - 0.1);
            step(&mut guard, frame, json!([light(centre, "red", 1), held]));
        }
        for frame in 5..30 {
            let back = light([706., 64., 722., 72.], "red", 2);
            let tracks = json!([light(centre, "green", 1), back]);
            assert!(step(&mut guard, frame, tracks).hold);
        }
    }

    #[test]
    fn places_of_red_lights_survive_an_observer_restart() {
        let mut guard = Guard::default();
        let held = light([700., 200., 728., 214.], "red", 2);
        for frame in 0..5 {
            step(&mut guard, frame, json!([held]));
        }
        guard.session = Some("before restart".into());
        let shrunk = light([706., 203., 722., 211.], "red", 7);
        step(&mut guard, 5, json!([shrunk]));
        assert_eq!(guard.accepted.last().unwrap().0, Some(7));
        assert_eq!(guard.accepted[0].0, None);
    }
}
