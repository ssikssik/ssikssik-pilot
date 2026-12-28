//! Retain an existing model stop through a predicted turn. No lamp-based ranging.
use serde_json::Value;
use std::collections::BTreeSet;

pub(super) fn direct_red(tracks: &[Value]) -> Option<(i64, f64, f64)> {
    let mut ids = BTreeSet::new();
    let mut best: Option<(i64, f64, f64)> = None;
    for t in tracks {
        let id = t["id"].as_i64()?;
        let b = t["box"].as_array()?;
        if id < 0 || !ids.insert(id) || b.len() != 4 {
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
        if t["age"].as_f64()? == 0.
            && raw == "red"
            && state == "red"
            && t["observations"].as_i64()? >= 3
            && matches!(e["source"].as_str(), Some("detected" | "night_lamp_core"))
            && (0.7..=1.).contains(&e["quality"].as_f64()?)
            && (0.7..=1.).contains(&e["red_score"].as_f64()?)
            && (0. ..0.08).contains(&e["green_score"].as_f64()?)
            && (0.4 * 1344. ..=0.6 * 1344.).contains(&x)
            && y < 380.
            && best.is_none_or(|(other, bx, _)| ((x - 672.).abs(), id) < ((bx - 672.).abs(), other))
        {
            best = Some((id, x, y));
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
    since: f64,
    count: u32,
    confirmed: Option<f64>,
    pub retaining: bool,
}

impl RedStop {
    pub fn update(
        &mut self,
        observation: Option<&Value>,
        now: f64,
        model_stop: bool,
        turning_path: bool,
    ) -> bool {
        if !(model_stop || turning_path)
            || observation
                .and_then(|o| self.observe(o, now, model_stop))
                .is_none()
        {
            *self = Self::default();
        }
        self.retaining
    }

    fn observe(&mut self, o: &Value, now: f64, model_stop: bool) -> Option<()> {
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
        let (id, x, y) = direct_red(o["tracks"].as_array()?)?;
        let same = self.session == session && self.id == id;
        if same
            && (frame < self.frame
                || stamp < self.stamp
                || (frame == self.frame) != (stamp == self.stamp))
        {
            return None;
        }
        if !same || stamp - self.stamp > 0.2 || (x - self.x).abs() > 32. || (y - self.y).abs() > 32.
        {
            self.session = session.to_owned();
            self.id = id;
            self.since = stamp;
            self.count = 0;
            self.confirmed = None;
        }
        if self.count == 0 || frame != self.frame {
            self.count = self.count.saturating_add(1);
            self.stamp = stamp;
            self.frame = frame;
            self.x = x;
            self.y = y;
        }
        self.now = now;
        self.retaining = !model_stop;
        if model_stop {
            if self.count >= 5 && stamp - self.since >= 0.25 - 1e-9 {
                self.confirmed = Some(stamp);
            }
        } else if now - self.confirmed? > 4. {
            return None;
        }
        Some(())
    }
}
