//! Retain an existing model stop through a predicted turn. No lamp-based ranging.
use serde_json::Value;
use std::collections::BTreeSet;

pub(super) fn valid_track_numbers(t: &Value) -> bool {
    let e = &t["evidence"];
    t["id"].as_i64().is_some_and(|v| v >= 0)
        && t["observations"].as_i64().is_some_and(|v| v >= 0)
        && t["age"].as_f64().is_some_and(|v| v >= 0.)
        && t["box"]
            .as_array()
            .is_some_and(|b| b.len() == 4 && b.iter().all(Value::is_number))
        && [
            "quality",
            "red_score",
            "green_score",
            "match_score",
            "core_diameter",
        ]
        .iter()
        .all(|key| e.get(*key).is_none_or(Value::is_number))
}

pub(super) fn direct_red(tracks: &[Value]) -> Option<(i64, f64, f64)> {
    red_track(tracks, false).map(|(id, x, y, _)| (id, x, y))
}

type RedTrack = (i64, f64, f64, [f64; 2]);

fn red_track(tracks: &[Value], template: bool) -> Option<RedTrack> {
    let mut ids = BTreeSet::new();
    let mut best: Option<RedTrack> = None;
    for t in tracks {
        let id = t["id"].as_i64()?;
        let b = t["box"].as_array()?;
        if !valid_track_numbers(t) || !ids.insert(id) {
            return None;
        }
        let [l, u, r, d] = [
            b[0].as_f64()?,
            b[1].as_f64()?,
            b[2].as_f64()?,
            b[3].as_f64()?,
        ];
        if !(0. <= l && l < r && r <= 1344. && 0. <= u && u < d && d <= 760.) {
            return None;
        }
        let (x, y) = ((l + r) / 2., (u + d) / 2.);
        let e = &t["evidence"];
        let raw = e["raw"].as_str()?;
        let state = t["state"].as_str()?;
        if (0.25 * 1344. ..=0.8 * 1344.).contains(&x) && (raw == "green" || state == "green") {
            return None;
        }
        let source_ok = if template {
            e["source"] == "causal_template"
                && e["match_score"]
                    .as_f64()
                    .is_some_and(|v| (0.95..=1.).contains(&v))
        } else {
            matches!(e["source"].as_str(), Some("detected" | "night_lamp_core"))
        };
        if t["age"].as_f64()? == 0.
            && raw == "red"
            && state == "red"
            && t["observations"].as_i64()? >= 3
            && source_ok
            && (0.7..=1.).contains(&e["quality"].as_f64()?)
            && (0.7..=1.).contains(&e["red_score"].as_f64()?)
            && (0. ..0.08).contains(&e["green_score"].as_f64()?)
            && (0.4 * 1344. ..=0.6 * 1344.).contains(&x)
            && y < 380.
            && best
                .is_none_or(|(other, bx, _, _)| ((x - 672.).abs(), id) < ((bx - 672.).abs(), other))
        {
            best = Some((id, x, y, [r - l, d - u]));
        }
    }
    best
}

#[derive(Debug, Default)]
pub struct RedStop {
    session: String,
    id: i64,
    frame: i64,
    stamp: f64,
    now: f64,
    x: f64,
    y: f64,
    size: [f64; 2],
    since: f64,
    count: u32,
    confirmed: Option<f64>,
    direct_stamp: f64,
    path_stamp: f64,
    pub(crate) bridge_right: Option<bool>,
    pub retaining: bool,
}

impl RedStop {
    pub fn update(
        &mut self,
        observation: Option<&Value>,
        now: f64,
        model_stop: bool,
        turning_path: bool,
        transition: bool,
    ) -> bool {
        if !(model_stop || turning_path || transition)
            || observation
                .and_then(|o| self.observe(o, now, model_stop, turning_path, transition))
                .is_none()
        {
            *self = Self::default();
        }
        self.retaining
    }

    fn observe(
        &mut self,
        o: &Value,
        now: f64,
        model_stop: bool,
        turning_path: bool,
        transition: bool,
    ) -> Option<()> {
        let stamp = o["timestamp"].as_f64()?;
        let frame = o["frame_id"].as_i64()?;
        let session = o["session"].as_str()?;
        let size = o["size"].as_array()?;
        if o["version"] != 1
            || o["stream"] != "road"
            || size.len() != 2
            || size[0] != 1344
            || size[1] != 760
            || session.is_empty()
            || frame < 0
            || !(0. ..=0.2).contains(&(now - stamp))
            || stamp < 0.
            || now < self.now
        {
            return None;
        }
        let tracks = o["tracks"].as_array()?;
        if transition && !model_stop && tracks.len() != 1 {
            return None;
        }
        let direct = red_track(tracks, false);
        // A single matched frame can only consume the previous direct sample's
        // original 200 ms lifetime. It cannot begin, confirm or renew a stop.
        let template = direct.is_none();
        let (id, x, y, size) = direct.or_else(|| {
            if transition
                && turning_path
                && self.retaining
                && !model_stop
                && now - self.direct_stamp <= 0.2
                && stamp - self.direct_stamp <= 0.1
                && (self.stamp == self.direct_stamp || frame == self.frame)
            {
                red_track(tracks, true)
            } else {
                None
            }
        })?;
        let same = self.session == session && self.id == id;
        if same
            && (frame < self.frame
                || stamp < self.stamp
                || (frame == self.frame) != (stamp == self.stamp))
        {
            return None;
        }
        if same && frame == self.frame && template != (self.stamp != self.direct_stamp) {
            return None;
        }
        if template
            && (!same
                || (x - self.x).abs() > 8.
                || (y - self.y).abs() > 8.
                || stamp <= self.direct_stamp
                || size
                    .iter()
                    .zip(self.size)
                    .any(|(now, old)| !(0.8 * old..=1.25 * old).contains(now)))
        {
            return None;
        }
        if !same
            || stamp - self.direct_stamp > 0.2
            || (x - self.x).abs() > 32.
            || (y - self.y).abs() > 32.
        {
            self.session = session.to_owned();
            self.id = id;
            self.since = stamp;
            self.count = 0;
            self.confirmed = None;
        }
        if self.count == 0 || frame != self.frame {
            self.stamp = stamp;
            self.frame = frame;
            if !template {
                self.count = self.count.saturating_add(1);
                self.direct_stamp = stamp;
                self.x = x;
                self.y = y;
                self.size = size;
            }
        }
        self.now = now;
        self.retaining = !model_stop && turning_path;
        if model_stop || !transition {
            self.path_stamp = stamp;
        } else if now - self.path_stamp > 1. {
            return None;
        }
        if model_stop {
            self.bridge_right = None;
            if self.count >= 5 && stamp - self.since >= 0.25 - 1e-9 {
                self.confirmed = Some(stamp);
            }
        } else if now - self.confirmed? > 4. {
            return None;
        }
        Some(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    fn lamp(k: usize) -> Value {
        json!({"version":1, "session":"s", "stream":"road","size":[1344,760],
            "frame_id":k, "timestamp":k as f64 * 0.05,
            "tracks":[{"id":1, "box":[667,260,707,270], "age":0,"state":"red","observations":10,
                "evidence":{"source":"detected","raw":"red","quality":0.7,"red_score":0.8,"green_score":0}}]})
    }

    #[test]
    fn a_turn_template_must_match_the_direct_lamp_size_and_numeric_evidence() {
        for (w, h, valid) in [
            (32., 8., true),
            (50., 12.5, true),
            (40., 7.9, false),
            (51., 10., false),
            (480., 10., false),
        ] {
            for score in [json!(0.98), json!(true), json!("0.98")] {
                let mut g = RedStop::default();
                for k in 0..8 {
                    g.update(Some(&lamp(k)), k as f64 * 0.05 + 0.1, true, false, false);
                }
                assert!(g.update(Some(&lamp(8)), 0.5, false, true, true));
                let mut obs = lamp(9);
                let t = &mut obs["tracks"][0];
                t["box"] = json!([687. - w / 2., 265. - h / 2., 687. + w / 2., 265. + h / 2.]);
                t["evidence"]["source"] = json!("causal_template");
                t["evidence"]["match_score"] = score.clone();
                let keep = valid && score.is_number();
                assert_eq!(g.update(Some(&obs), 0.55, false, true, true), keep);
                if !keep {
                    assert!(!g.update(Some(&lamp(10)), 0.6, false, true, true));
                }
            }
        }
    }
}
