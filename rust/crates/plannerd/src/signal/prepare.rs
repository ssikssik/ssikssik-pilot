//! Fresh, identity-specific red preparation; never estimates a stop line.
use super::priority::{self, Candidate, Priority};
use serde::{Deserialize, Serialize};
use serde_json::Value;
use std::collections::{BTreeMap, BTreeSet};
pub trait Geometry {
    fn paint_camera(&self) -> Option<[f64; 4]> {
        None
    }
    fn paint_enabled(&self) -> bool {
        false
    }
    fn range(&mut self, bounds: [f64; 4], night: bool) -> Option<[f64; 2]>;
    fn alignment(&mut self, candidate: &Candidate) -> Option<[f64; 2]>;
    fn night_follow(&mut self, _bounds: [f64; 4]) -> Option<[f64; 2]> {
        None
    }
    fn night(&self) -> bool;
}
#[derive(Debug, Deserialize)]
pub struct Input {
    pub now: f64,
    pub observation: Option<Value>,
    pub enabled: bool,
    pub valid: bool,
    pub drive: bool,
    pub speed: f64,
    pub gas: bool,
    pub brake: bool,
    pub lead: bool,
    pub turning: bool,
    pub model_stopping: bool,
    pub entry_allowed: bool,
}
#[derive(Debug, Serialize)]
pub struct Decision {
    pub active: bool,
    pub ease_only: bool,
    pub ease_entry: bool,
    pub recovering: bool,
    pub entered: bool,
    pub reason: String,
    pub track_id: i64,
    pub distance_range: Option<[f64; 2]>,
    pub track_ids: Vec<i64>,
    pub priority: &'static str,
    pub priority_ids: Vec<i64>,
    pub side_green_ids: Vec<i64>,
    pub evidence_kind: &'static str,
    pub support_interval: Option<[f64; 2]>,
}
impl Decision {
    fn reason(reason: &str) -> Self {
        Self {
            active: false,
            ease_only: false,
            ease_entry: false,
            recovering: false,
            entered: false,
            reason: reason.into(),
            track_id: -1,
            distance_range: None,
            track_ids: Vec::new(),
            priority: "none",
            priority_ids: Vec::new(),
            side_green_ids: Vec::new(),
            evidence_kind: "housing",
            support_interval: None,
        }
    }
}
type LampPair = [(i64, [f64; 4]); 2];

#[derive(Debug, Serialize)]
struct ReleasePair {
    until: f64,
    lamps: LampPair,
}

#[derive(Debug)]
pub struct Prepare {
    session: Option<String>,
    last_frame: i64,
    last_capture: f64,
    histories: BTreeMap<i64, (f64, u64)>,
    priority: Option<Priority>,
    priority_since: Option<f64>,
    priority_count: u64,
    active: bool,
    last_now: Option<f64>,
    cooldown: f64,
    last_sound: f64,
    easing: bool,
    last_night_support: f64,
    strict_pair: Option<LampPair>,
    release_pair: Option<ReleasePair>,
    night_anchors: BTreeMap<i64, (f64, f64, [f64; 4])>,
}
impl Default for Prepare {
    fn default() -> Self {
        Self {
            session: None,
            last_frame: -1,
            last_capture: f64::NEG_INFINITY,
            histories: BTreeMap::new(),
            priority: None,
            priority_since: None,
            priority_count: 0,
            active: false,
            last_now: None,
            cooldown: f64::NEG_INFINITY,
            last_sound: f64::NEG_INFINITY,
            easing: false,
            last_night_support: f64::NEG_INFINITY,
            strict_pair: None,
            release_pair: None,
            night_anchors: BTreeMap::new(),
        }
    }
}
fn number(value: &Value, key: &str) -> Result<f64, &'static str> {
    value.get(key).and_then(Value::as_f64).ok_or("malformed")
}
fn ident(value: &Value) -> Result<i64, &'static str> {
    value.get("id").and_then(Value::as_i64).ok_or("malformed")
}
fn bounds(value: &Value) -> Result<[f64; 4], &'static str> {
    serde_json::from_value(value.get("box").ok_or("malformed")?.clone()).map_err(|_| "malformed")
}
fn valid_box(b: [f64; 4]) -> bool {
    b.iter().all(|v| v.is_finite())
        && 0. <= b[0]
        && b[0] < b[2]
        && b[2] <= 1344.
        && 0. <= b[1]
        && b[1] < b[3]
        && b[3] <= 760.
}
fn core_box(b: [f64; 4], diameter: f64) -> [f64; 4] {
    let x = b[0] + 0.125 * (b[2] - b[0]);
    let y = (b[1] + b[3]) / 2.;
    [
        x - diameter / 2.,
        y - diameter / 2.,
        x + diameter / 2.,
        y + diameter / 2.,
    ]
}

fn distinct(a: [f64; 4], b: [f64; 4]) -> bool {
    let (aw, bw) = (a[2] - a[0], b[2] - b[0]);
    let overlap = a[2].min(b[2]) > a[0].max(b[0]) && a[3].min(b[3]) > a[1].max(b[1]);
    !overlap && aw.max(bw) <= 2. * aw.min(bw)
}

impl Prepare {
    // Inferred housings may overlap. Check the actual red cores even
    // after losing road geometry, before easing a previous constraint.
    fn distinct_pair<'a>(&self, ids: impl Iterator<Item = &'a i64>) -> bool {
        let mut cores = ids
            .filter_map(|id| self.night_anchors.get(id))
            .map(|(_, d, b)| core_box(*b, *d));
        matches!((cores.next(),cores.next()),(Some(a),Some(b)) if distinct(a,b))
    }

    pub fn reset_mode(&mut self) {
        self.reset("mode_change");
    }
    fn reset(&mut self, reason: &str) -> Decision {
        if !["no_red", "too_many_red"].contains(&reason) {
            self.night_anchors.clear();
        }
        self.histories.clear();
        self.priority = None;
        self.priority_since = None;
        self.priority_count = 0;
        self.active = false;
        self.easing = false;
        self.last_night_support = f64::NEG_INFINITY;
        self.strict_pair = None;
        self.release_pair = None;
        Decision::reason(reason)
    }
    /// Complete policy state for source comparisons and deterministic replay.
    pub fn snapshot(&self) -> Value {
        let priority = self
            .priority
            .as_ref()
            .map(|p| (&p.kind, &p.support, &p.green_ids));
        serde_json::json!({"session":self.session,"last_frame":self.last_frame,"last_capture":self.last_capture,
            "histories":self.histories,"priority_key":priority,"priority_since":self.priority_since,
            "priority_count":self.priority_count,"active":self.active,"last_now":self.last_now,
            "cooldown":self.cooldown,"last_sound":self.last_sound,"last_night_support":self.last_night_support,
            "night_anchors":self.night_anchors,"strict_pair":self.strict_pair,"release_pair":self.release_pair})
    }
    pub fn update(&mut self, input: &Input, geometry: &mut impl Geometry) -> Decision {
        let now = input.now;
        if !now.is_finite() || self.last_now.is_some_and(|last| now <= last) {
            return self.reset("clock");
        }
        self.last_now = Some(now);
        if input.gas || input.brake {
            self.cooldown = now + 10.;
        }
        let eligible = input.enabled
            && input.valid
            && input.drive
            && !input.gas
            && !input.brake
            && !input.lead
            && !input.turning
            && !input.model_stopping
            && input.entry_allowed
            && input.speed.is_finite()
            && 5. / 3.6 < input.speed
            && input.speed < 82. / 3.6
            && now >= self.cooldown;
        if !eligible {
            return self.reset("ineligible");
        }
        match self.observe(input, geometry) {
            Ok(value) => value,
            Err(reason) => self.reset(reason),
        }
    }
    fn observe(
        &mut self,
        input: &Input,
        geometry: &mut impl Geometry,
    ) -> Result<Decision, &'static str> {
        let now = input.now;
        let obs = input.observation.as_ref().ok_or("malformed")?;
        let stamp = number(obs, "timestamp")?;
        let frame = obs
            .get("frame_id")
            .and_then(Value::as_i64)
            .ok_or("malformed")?;
        let session = obs.get("session").and_then(Value::as_str).ok_or("stale")?;
        let tracks = obs
            .get("tracks")
            .and_then(Value::as_array)
            .ok_or("malformed")?;
        if frame < 0 || !tracks.iter().all(super::red_stop::valid_track_numbers) {
            return Err("malformed");
        }
        let mut direct_night = false;
        if geometry.night() {
            for t in tracks {
                if number(t, "age")? == 0.
                    && t["evidence"]["raw"] == "red"
                    && (t["evidence"]["source"] == "night_lamp_core"
                        || self.night_anchors.contains_key(&ident(t)?))
                {
                    direct_night = true;
                }
            }
        }
        let night = geometry.night()
            && (direct_night
                || self.priority.as_ref().is_some_and(|p| {
                    p.kind == "night_red_group" && p.support.is_empty() && p.green_ids.is_empty()
                }));
        let max_age = if night { 0.35 } else { 0.2 };
        if obs["version"] != 1
            || obs["stream"] != "road"
            || obs["size"] != serde_json::json!([1344, 760])
            || session.is_empty()
            || !stamp.is_finite()
            || stamp < 0.
            || now < stamp
        {
            return Err("stale");
        }
        if now - stamp > max_age {
            if self.session.as_deref() == Some(session)
                && frame == self.last_frame
                && stamp == self.last_capture
                && now - stamp <= 0.25 + 0.2
            {
                self.active = false;
                self.easing = false;
                self.release_pair = None;
                return Ok(Decision::reason("awaiting_fresh"));
            }
            return Err("stale");
        }
        if self.session.as_deref() != Some(session) {
            self.reset("new_session");
            self.session = Some(session.into());
            self.last_frame = -1;
            self.last_capture = f64::NEG_INFINITY;
        }
        if frame < self.last_frame || stamp < self.last_capture {
            return Err("reordered");
        }
        let fresh = frame != self.last_frame && stamp > self.last_capture;
        if !fresh && (frame != self.last_frame || stamp != self.last_capture) {
            return Err("inconsistent_frame");
        }
        if fresh {
            if stamp - self.last_capture > 0.25 {
                self.reset("capture_gap");
            }
            self.last_frame = frame;
            self.last_capture = stamp;
        }
        self.night_anchors
            .retain(|_, a| (0. ..=0.5).contains(&(stamp - a.0)));
        if fresh && night {
            for t in tracks {
                let e = &t["evidence"];
                let b = bounds(t)?;
                if !valid_box(b) {
                    return Err("malformed");
                }
                let diameter = e["core_diameter"].as_f64().unwrap_or(0.);
                if number(t, "age")? == 0.
                    && e["raw"] == "red"
                    && e["source"] == "night_lamp_core"
                    && (0.5..=1.).contains(&e["quality"].as_f64().unwrap_or(0.))
                    && (3. ..=22.).contains(&diameter)
                    && (b[2] - b[0] - 4. * diameter).abs() <= 2.
                    && (b[3] - b[1] - 2. * diameter).abs() <= 2.
                {
                    self.night_anchors.insert(ident(t)?, (stamp, diameter, b));
                }
            }
        }
        if night {
            for t in tracks {
                if number(t, "age")? == 0. && t["evidence"]["raw"] == "green" {
                    let b = bounds(t)?;
                    if (0.25 * 1344. ..=0.8 * 1344.).contains(&((b[0] + b[2]) / 2.)) {
                        return Err("night_green_conflict");
                    }
                }
            }
        }
        let following = night
            && self.active
            && self.histories.len() == 2
            && stamp - self.last_night_support <= 0.25;
        let mut reduced = false;
        let mut direct_reds = BTreeSet::new();
        let mut reds = Vec::new();
        let mut greens = Vec::new();
        for t in tracks {
            let e = &t["evidence"];
            let state = t["state"].as_str().ok_or("malformed")?;
            if number(t, "age")? != 0.
                || !["red", "green"].contains(&state)
                || e["raw"] != state
                || (!night && e["source"] != "detected")
                || number(t, "observations")? < 3.
                || !(0.5..=1.).contains(&e["quality"].as_f64().unwrap_or(0.))
            {
                continue;
            }
            let mut b = bounds(t)?;
            let strong_red = (0.4..=1.).contains(&e["red_score"].as_f64().unwrap_or(0.))
                && (0. ..0.08).contains(&e["green_score"].as_f64().unwrap_or(1.));
            if night && state == "red" && strong_red && e["source"] == "night_lamp_core" {
                let id = ident(t)?;
                if self.night_anchors.get(&id).is_some_and(|a| {
                    a.0 == stamp && Some(a.1) == e["core_diameter"].as_f64() && a.2 == b
                }) {
                    direct_reds.insert(id);
                }
            }
            let id = ident(t)?;
            let mut distance = geometry.range(b, night);
            if distance.is_none()
                && following
                && self.histories.contains_key(&id)
                && direct_reds.contains(&id)
            {
                distance = geometry.night_follow(b);
                reduced |= distance.is_some();
            }
            let Some(distance) = distance else {
                continue;
            };
            if state == "green" {
                greens.push(Candidate {
                    id,
                    distance,
                    bounds: b,
                });
            } else if strong_red {
                if night {
                    let Some(anchor) = self.night_anchors.get(&id) else {
                        continue;
                    };
                    let diameter = if e["source"] == "night_lamp_core" {
                        let diameter = e["core_diameter"].as_f64().unwrap_or(0.);
                        if !(3. ..=22.).contains(&diameter) || anchor.0 != stamp {
                            continue;
                        }
                        diameter
                    } else if e["source"] == "causal_template"
                        && (0.9..=1.).contains(&e["match_score"].as_f64().unwrap_or(0.))
                    {
                        let old = anchor.2;
                        let diameter = anchor.1;
                        if ((b[0] + b[2] - old[0] - old[2]) / 2.).abs() > 2. * diameter
                            || ((b[1] + b[3] - old[1] - old[3]) / 2.).abs() > 2. * diameter
                            || !(0.8..=1.25).contains(&((b[2] - b[0]) / (old[2] - old[0])))
                            || !(0.8..=1.25).contains(&((b[3] - b[1]) / (old[3] - old[1])))
                        {
                            continue;
                        }
                        diameter
                    } else {
                        continue;
                    };
                    b = core_box(b, diameter);
                }
                reds.push(Candidate {
                    id,
                    distance,
                    bounds: b,
                });
            }
        }
        let required = if night { 2 } else { 1 };
        let mut release = self.release_pair.take();
        if !(required..=4).contains(&reds.len()) {
            if night && reds.len() < 2 {
                let same = self.histories.len() == 2
                    && self.histories.keys().eq(direct_reds.iter())
                    && self.distinct_pair(self.histories.keys());
                let recovering = stamp - self.last_night_support <= 0.35;
                // A braking pair may finish its positive ramp after geometry
                // expires. Arm only at the original handoff, never renew the timer.
                if recovering && same && self.active {
                    release = self
                        .strict_pair
                        .filter(|pair| direct_reds.iter().eq(pair.iter().map(|(id, _)| id)))
                        .map(|lamps| ReleasePair {
                            until: now + 0.4,
                            lamps,
                        });
                }
                release = release.filter(|p| {
                    let mut seen = BTreeSet::new();
                    now <= p.until + 1e-9
                        && now - stamp <= 0.2
                        && direct_reds.len() <= 4
                        && self.distinct_pair(p.lamps.iter().map(|(id, _)| id))
                        && tracks.iter().all(|t| {
                            t["state"] != "green"
                                && t["evidence"]["raw"] != "green"
                                && ident(t).is_ok_and(|id| seen.insert(id))
                        })
                        && p.lamps.iter().all(|(id, b)| {
                            direct_reds.contains(id)
                                && self.night_anchors.get(id).is_some_and(|v| {
                                    b.iter().zip(v.2).all(|(a, b)| (*a - b).abs() <= 32.)
                                })
                        })
                });
                if recovering && (same || release.is_none()) {
                    let mut d = Decision::reason("night_waiting");
                    d.evidence_kind = "night_lamp_group";
                    self.easing = (self.easing || self.active) && same;
                    self.active = false;
                    if self.easing {
                        d.reason = "night_recover".into();
                        d.track_ids = self.histories.keys().copied().collect();
                        d.ease_only = true;
                        d.recovering = true;
                        self.release_pair = release;
                    }
                    return Ok(d);
                }
                if let Some(pair) = release {
                    // No votes, negative cap, stop distance or new entry. Extra reds
                    // cannot substitute for either of the original two direct lamps.
                    self.reset("no_red");
                    let mut d = Decision::reason("night_release");
                    d.evidence_kind = "night_lamp_group";
                    d.track_ids = pair.lamps.iter().map(|(id, _)| *id).collect();
                    d.ease_only = true;
                    d.recovering = true;
                    self.release_pair = Some(pair);
                    return Ok(d);
                }
            }
            return Err(if reds.len() < required {
                "no_red"
            } else {
                "too_many_red"
            });
        }
        let mut ids: Vec<_> = reds.iter().map(|c| c.id).collect();
        ids.sort_unstable();
        let distance = [
            reds.iter()
                .map(|c| c.distance[0])
                .fold(f64::NEG_INFINITY, f64::max),
            reds.iter()
                .map(|c| c.distance[1])
                .fold(f64::INFINITY, f64::min),
        ];
        if ids.iter().collect::<BTreeSet<_>>().len() != ids.len() || distance[0] >= distance[1] {
            return Err("incompatible_red_group");
        }
        let mut row_jitter = false;
        for (i, a) in reds.iter().enumerate() {
            for b in &reds[i + 1..] {
                let (a, b) = (a.bounds, b.bounds);
                if !distinct(a, b) {
                    return Err("incompatible_red_group");
                }
                let excess =
                    ((a[1] + a[3] - b[1] - b[3]) / 2.).abs() - 2. * (a[3] - a[1]).max(b[3] - b[1]);
                if excess > 0. {
                    // Allow one pixel per core only on an established pair.
                    // Never count this frame or extend the support deadline.
                    if !(night
                        && ids.len() == 2
                        && excess <= 2.
                        && self.histories.keys().eq(ids.iter())
                        && stamp - self.last_night_support <= 0.25)
                    {
                        return Err("incompatible_red_group");
                    }
                    row_jitter = true;
                }
            }
        }
        // Lower-confidence lanes or jitter may continue the same direct pair.
        // Never grant votes, entry or a later deadline on these frames.
        let direct_pair = night && ids.len() == 2 && direct_reds.iter().eq(ids.iter());
        if reduced || (row_jitter && self.active) {
            if !direct_pair || !self.histories.keys().eq(ids.iter()) || !greens.is_empty() {
                return Err("incompatible_red_group");
            }
            let mut d = Decision::reason("night_follow");
            d.active = true;
            d.track_id = ids[0];
            d.track_ids = ids;
            d.priority = "night_red_group";
            d.evidence_kind = "night_lamp_group";
            d.support_interval = Some(distance);
            return Ok(d);
        }
        let priority = if greens.is_empty() {
            Priority {
                kind: if night { "night_red_group" } else { "red_only" },
                support: Vec::new(),
                green_ids: Vec::new(),
            }
        } else {
            priority::central(&reds, &greens, |c| geometry.alignment(c)).ok_or("mixed_colors")?
        };
        if self.priority.as_ref() != Some(&priority) {
            if self
                .priority
                .as_ref()
                .is_some_and(|p| (p.kind == "night_red_group") != night)
            {
                self.histories.clear();
            }
            self.priority = Some(priority.clone());
            self.priority_since = None;
            self.priority_count = 0;
        }
        if fresh && !row_jitter {
            // Snapshot the last strict pair before the next observation
            // replaces the live anchors, including on a weaker handoff.
            self.strict_pair = None;
            if night {
                self.last_night_support = stamp;
                if direct_pair && greens.is_empty() {
                    let lamp = |id| {
                        self.night_anchors
                            .get(&id)
                            .map(|a| (id, a.2))
                            .ok_or("malformed")
                    };
                    self.strict_pair = Some([lamp(ids[0])?, lamp(ids[1])?]);
                }
            }
            self.priority_since.get_or_insert(stamp);
            self.priority_count += 1;
        }
        self.histories.retain(|id, _| ids.contains(id));
        if fresh && !row_jitter {
            for id in &ids {
                let entry = self.histories.entry(*id).or_insert((stamp, 0));
                entry.1 += 1;
            }
        }
        let confirmed: Vec<_> = self
            .histories
            .iter()
            .filter(|(_, h)| h.1 >= 4 && stamp - h.0 >= 0.6 - 1e-9)
            .map(|(id, _)| *id)
            .collect();
        let mut id = confirmed.first().copied().unwrap_or(ids[0]);
        let was_active = self.active;
        self.active = if night {
            let dense = self.last_night_support == stamp
                && greens.is_empty()
                && direct_pair
                && (self.easing || was_active)
                && self
                    .histories
                    .values()
                    .all(|(since, count)| *count >= 8 && stamp - since >= 0.5 - 1e-9);
            !row_jitter && (confirmed.len() >= 2 || dense)
        } else {
            !confirmed.is_empty()
        };
        if !greens.is_empty() {
            self.active = self.active
                && priority.support.iter().all(|id| confirmed.contains(id))
                && self.priority_count >= 4
                && self.priority_since.is_some_and(|s| stamp - s >= 0.6 - 1e-9);
            id = priority.support[0];
        }
        // No braking until full confirmation. Require two direct red cores
        // now, both with current road support and five compatible votes.
        let ease_only = night
            && !self.active
            && ids.len() == 2
            && self.histories.len() == 2
            && self.histories.iter().all(|(id, (since, count))| {
                *count >= 5
                    && self.last_night_support - since >= 0.3 - 1e-9
                    && direct_reds.contains(id)
            });
        // On a slower camera the fifth vote may be the confirmation frame.
        let ease_entry = self.active
            && !was_active
            && direct_pair
            && greens.is_empty()
            && self.last_night_support == stamp
            && self.histories.values().all(|(_, count)| *count >= 5);
        self.easing = ease_only;
        let entered = self.active && !was_active && now - self.last_sound >= 10.;
        if entered {
            self.last_sound = now;
        }
        Ok(Decision {
            active: self.active,
            ease_only,
            ease_entry,
            recovering: false,
            entered,
            reason: if self.active {
                "red_prepare"
            } else if ease_only {
                "night_ease"
            } else {
                "confirming"
            }
            .into(),
            track_id: id,
            distance_range: if night { None } else { Some(distance) },
            track_ids: ids,
            priority: priority.kind,
            priority_ids: priority.support,
            side_green_ids: priority.green_ids,
            evidence_kind: if night { "night_lamp_group" } else { "housing" },
            support_interval: if night { Some(distance) } else { None },
        })
    }
}

#[cfg(test)]
mod night_pair_tests {
    use super::*;
    use serde_json::json;

    struct Road(bool);
    impl Geometry for Road {
        fn range(&mut self, _: [f64; 4], night: bool) -> Option<[f64; 2]> {
            assert!(night);
            self.0.then_some([60., 105.])
        }
        fn alignment(&mut self, _: &Candidate) -> Option<[f64; 2]> {
            None
        }
        fn night_follow(&mut self, _: [f64; 4]) -> Option<[f64; 2]> {
            Some([65., 95.])
        }
        fn night(&self) -> bool {
            true
        }
    }
    fn sample(frame: i64, offset: i64) -> Input {
        let ts = frame as f64 * 0.05;
        let lamp = |id: i64, x: i64, y: i64| {
            json!({"id":id,"box":[x,y,x+16,y+8],"age":0,"state":"red","observations":8,
            "evidence":{"raw":"red","quality":0.8,"core_diameter":4,"source":"night_lamp_core","red_score":0.8,"green_score":0}})
        };
        Input {
            now: ts + 0.1,
            observation: Some(
                json!({"version":1,"session":"s","frame_id":frame,"timestamp":ts,"stream":"road","size":[1344,760],
                "tracks":[lamp(1,650,300),lamp(2,700,300+offset)]}),
            ),
            enabled: true,
            valid: true,
            drive: true,
            speed: 16.,
            gas: false,
            brake: false,
            lead: false,
            turning: false,
            model_stopping: false,
            entry_allowed: true,
        }
    }
    fn pair() -> Prepare {
        let mut gate = Prepare::default();
        for frame in 0..=7 {
            let d = gate.update(
                &sample(frame, if frame == 2 { 10 } else { 8 }),
                &mut Road(true),
            );
            assert_eq!(d.ease_only, frame >= 6);
            assert!(!d.active && !d.entered);
        }
        assert_eq!(gate.histories[&1].1, 7);
        gate
    }
    #[test]
    fn fifth_vote_can_also_begin_braking_on_a_slow_camera() {
        let mut gate = Prepare::default();
        for frame in [0, 3, 6, 9, 12, 15] {
            let d = gate.update(&sample(frame, 8), &mut Road(true));
            assert_eq!(d.active, frame >= 12);
            assert_eq!(d.ease_entry, frame == 12);
            assert!(!d.ease_only);
        }
    }

    #[test]
    fn dense_pair_must_enter_on_strict_support_and_follow_only_briefly() {
        let mut gate = pair();
        for k in 8..=10 {
            let a = gate.update(&sample(k, 8), &mut Road(true));
            assert_eq!(a.active, k == 10);
            assert_eq!(a.entered, k == 10);
            assert!(a.distance_range.is_none());
        }
        for k in 11..=16 {
            let a = gate.update(&sample(k, 8), &mut Road(false));
            assert_eq!(a.active, k <= 15);
            assert_eq!(a.recovering, k == 16);
            assert!(!a.entered && a.distance_range.is_none());
            assert_eq!(gate.last_night_support, 0.5);
        }
        let mut gate = pair();
        for k in 8..20 {
            assert!(!gate.update(&sample(k, 8), &mut Road(false)).active);
        }
        for change in ["replace", "template", "green", "jump"] {
            let mut gate = pair();
            for k in 8..=10 {
                gate.update(&sample(k, 8), &mut Road(true));
            }
            let mut frame = sample(11, 8);
            let t = &mut frame.observation.as_mut().unwrap()["tracks"][0];
            match change {
                "replace" => t["id"] = json!(3),
                "template" => t["evidence"]["source"] = json!("causal_template"),
                "green" => t["evidence"]["raw"] = json!("green"),
                _ => t["box"] = json!([650, 260, 666, 268]),
            }
            assert!(!gate.update(&frame, &mut Road(false)).active);
        }
    }

    #[test]
    fn row_jitter_has_no_votes_and_does_not_extend_support() {
        let mut gate = pair();
        for frame in 8..=14 {
            let d = gate.update(&sample(frame, 9), &mut Road(true));
            assert!(!d.active);
        }
        assert!(gate.histories.is_empty());
        let mut gate = pair();
        assert!(!gate.update(&sample(8, 11), &mut Road(true)).ease_only);
    }
    #[test]
    fn recovery_cannot_start_or_renew_the_cap() {
        let mut gate = pair();
        let d = gate.update(&sample(8, 8), &mut Road(false));
        assert!(d.ease_only && d.recovering && !d.active);
        let mut other = sample(9, 8);
        other.observation.as_mut().unwrap()["tracks"][1]["id"] = json!(3);
        assert!(!gate.update(&other, &mut Road(false)).ease_only);
        assert!(!gate.update(&sample(10, 8), &mut Road(false)).ease_only);
        let mut gate = pair();
        let mut green = sample(8, 8);
        green.observation.as_mut().unwrap()["tracks"][1]["evidence"]["raw"] = json!("green");
        assert_eq!(
            gate.update(&green, &mut Road(false)).reason,
            "night_green_conflict"
        );
        assert!(!gate.update(&sample(9, 8), &mut Road(true)).ease_only);
    }

    fn releasing_pair() -> Prepare {
        let mut p = pair();
        for k in 8..=10 {
            p.update(&sample(k, 8), &mut Road(true));
        }
        for k in 11..=16 {
            let d = p.update(&sample(k, 8), &mut Road(false));
            assert_eq!(d.recovering, k == 16);
        }
        p
    }

    #[test]
    fn first_handoff_checks_the_last_strict_pair_not_updated_boxes() {
        for (shift, first) in [(32, 16), (33, 16), (120, 11)] {
            let mut p = pair();
            for k in 8..=20 {
                let mut frame = sample(k, 8);
                if k >= first {
                    for t in frame.observation.as_mut().unwrap()["tracks"]
                        .as_array_mut()
                        .unwrap()
                    {
                        for index in [0, 2] {
                            t["box"][index] = json!(t["box"][index].as_i64().unwrap() + shift);
                        }
                    }
                }
                let d = p.update(&frame, &mut Road(k <= 10));
                if (10..=15).contains(&k) {
                    assert!(d.active);
                } else if k >= 18 {
                    assert!(!d.active);
                    assert_eq!(d.ease_only, shift == 32);
                    assert_eq!(d.reason == "night_release", shift == 32);
                }
            }
        }
    }

    #[test]
    fn only_the_previous_braking_pair_can_unwind_without_new_votes() {
        let mut p = releasing_pair();
        for k in 17..=24 {
            let mut frame = sample(k, 8);
            let tracks = frame.observation.as_mut().unwrap()["tracks"]
                .as_array_mut()
                .unwrap();
            let mut third = tracks[1].clone();
            third["id"] = json!(3);
            third["box"] = json!([750, 290, 766, 298]);
            tracks.push(third);
            let d = p.update(&frame, &mut Road(false));
            assert!(
                d.recovering && d.ease_only && !d.entered && !d.active,
                "{k}"
            );
            assert_eq!(d.track_ids, [1, 2]);
            assert!(d.distance_range.is_none() && p.histories.is_empty());
        }
        assert!(!p.update(&sample(25, 8), &mut Road(false)).ease_only);
        assert!(!p.update(&sample(26, 8), &mut Road(true)).active);
    }

    #[test]
    fn release_cancels_immediately_and_cannot_restart() {
        for veto in [
            "gas",
            "brake",
            "lead",
            "turn",
            "invalid",
            "replace",
            "green",
            "template",
            "weak",
            "jump",
            "session",
            "duplicate",
            "reordered",
            "mode",
            "stale",
        ] {
            let mut p = releasing_pair();
            let mut frame = sample(18, 8);
            let o = frame.observation.as_mut().unwrap();
            match veto {
                "gas" => frame.gas = true,
                "brake" => frame.brake = true,
                "lead" => frame.lead = true,
                "turn" => frame.turning = true,
                "invalid" => frame.valid = false,
                "replace" => o["tracks"][1]["id"] = json!(3),
                "green" | "duplicate" => {
                    let mut other = o["tracks"][0].clone();
                    if veto == "green" {
                        other["state"] = json!("green");
                        other["id"] = json!(3);
                    }
                    o["tracks"].as_array_mut().unwrap().push(other);
                }
                "template" => o["tracks"][1]["evidence"]["source"] = json!("causal_template"),
                "weak" => o["tracks"][1]["evidence"]["quality"] = json!(0.1),
                "jump" => o["tracks"][1]["box"] = json!([780, 308, 796, 316]),
                "session" => o["session"] = json!("new"),
                "reordered" => o["frame_id"] = json!(15),
                "mode" => p.reset_mode(),
                _ => o["timestamp"] = json!(0.4),
            }
            let d = p.update(&frame, &mut Road(false));
            assert!(!d.active && !d.ease_only && !d.recovering, "{veto}");
            assert!(!p.update(&sample(19, 8), &mut Road(false)).ease_only);
        }
    }

    #[test]
    fn active_pair_row_jitter_only_spends_existing_support() {
        for offset in 9..=11 {
            let mut p = pair();
            for k in 8..=10 {
                p.update(&sample(k, 8), &mut Road(true));
            }
            let before = p.histories.clone();
            for k in 11..=16 {
                let d = p.update(&sample(k, offset), &mut Road(true));
                if offset <= 10 && k < 16 {
                    assert!(d.active && !d.entered && d.reason == "night_follow");
                    assert_eq!(p.histories, before);
                    assert_eq!(p.last_night_support, 0.5);
                } else {
                    assert!(!d.active && !d.ease_only && p.histories.is_empty());
                }
            }
        }
    }
    #[test]
    fn release_needs_continuity_from_the_first_handoff() {
        for veto in ["stale", "mixed", "duplicate"] {
            let mut p = pair();
            for k in 8..=15 {
                p.update(&sample(k, 8), &mut Road(k <= 10));
            }
            let mut frame = sample(16, 8);
            let o = frame.observation.as_mut().unwrap();
            if veto == "stale" {
                frame.now += 0.15;
            } else {
                let mut other = o["tracks"][0].clone();
                if veto == "mixed" {
                    other["id"] = json!(3);
                    other["state"] = json!("green");
                    other["box"] = json!([100, 290, 116, 298]);
                }
                o["tracks"].as_array_mut().unwrap().push(other);
            }
            p.update(&frame, &mut Road(false));
            assert!(p.release_pair.is_none(), "{veto}");
            assert!(!p.update(&sample(20, 8), &mut Road(false)).ease_only);
        }
    }

    #[test]
    fn night_release_needs_two_distinct_cores_even_when_housings_overlap() {
        for (dx, distinct) in [(0., false), (3.99, false), (4., true), (8., true)] {
            let mut g = releasing_pair();
            let mut frame = sample(18, 8);
            let tracks = &mut frame.observation.as_mut().unwrap()["tracks"];
            tracks[0]["box"] = json!([675, 304, 691, 312]);
            tracks[1]["box"] = json!([675. + dx, 304, 691. + dx, 312]);
            let d = g.update(&frame, &mut Road(false));
            assert_eq!(d.reason == "night_release", distinct);
            assert_eq!(d.recovering, distinct);
            assert_eq!(d.ease_only, distinct);
            assert!(!d.active);
            if !distinct {
                assert!(!g.update(&sample(19, 8), &mut Road(false)).ease_only);
            }
        }
    }

    #[test]
    fn invalid_signal_numbers_cancel_night_release() {
        for (key, value) in [
            ("id", json!(1.9)),
            ("id", json!("1")),
            ("age", json!(false)),
            ("observations", json!(3.9)),
            ("quality", json!(true)),
            ("red_score", json!("0.8")),
        ] {
            let mut g = releasing_pair();
            let mut frame = sample(18, 8);
            let t = &mut frame.observation.as_mut().unwrap()["tracks"][0];
            if t.get(key).is_some() {
                t[key] = value;
            } else {
                t["evidence"][key] = value;
            }
            let d = g.update(&frame, &mut Road(false));
            assert!(!d.active && !d.recovering && !d.ease_only, "{key}");
            assert!(!g.update(&sample(19, 8), &mut Road(false)).ease_only);
        }
    }
}
