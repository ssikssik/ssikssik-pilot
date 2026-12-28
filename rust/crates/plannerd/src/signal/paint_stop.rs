//! Closed-course stop at measured road paint, independent of the model's endpoint.
use super::red_stop::direct_red;
use serde_json::Value;

const FOCAL: f64 = 1141.5;
const RESERVE: f64 = 5.5; // Camera to line, including tracking error and bumper overhang.
type Pair = [(i64, f64, f64); 2];

fn valid_camera([roll, pitch, yaw, height]: [f64; 4]) -> bool {
    roll.abs() <= 0.025 && pitch.abs() < 0.1 && yaw.abs() <= 0.04 && (0.9..=1.65).contains(&height)
}

fn paint_distance(rows: &Value, camera: [f64; 4]) -> Option<f64> {
    let [roll, pitch, yaw, height] = camera;
    let [near, far, span, zebra, period]: [f64; 5] = serde_json::from_value(rows.clone()).ok()?;
    if !(valid_camera(camera)
        && (1. ..=25.).contains(&(near - far))
        && 350. < zebra
        && zebra < far
        && far < near
        && near < 700.
        && (44. ..=256.).contains(&span)
        && (24. ..=160.).contains(&period))
    {
        return None;
    }
    let ground = |row: f64| {
        let k = (row - 380.) / FOCAL;
        let denominator = k * yaw.cos() * pitch.cos() + pitch.sin();
        let xz = yaw.cos() * pitch.sin() * roll.cos() + yaw.sin() * roll.sin();
        (denominator > 0.).then_some(height * (pitch.cos() * roll.cos() - k * xz) / denominator)
    };
    let (d, z) = (ground(near + 0.5)?, ground(zebra)?);
    ((5. ..=30.).contains(&d)
        && (0.22..=0.95).contains(&(ground(far - 0.5)? - d))
        && span * d / FOCAL >= 1.1
        && (1.2..=6.5).contains(&(z - d))
        && (0.65..=1.45).contains(&(period * z / FOCAL)))
    .then_some(d)
}

fn red_pair(tracks: &[Value]) -> Option<Pair> {
    if !(2..=20).contains(&tracks.len()) {
        return None;
    }
    direct_red(tracks)?;
    let mut pair = [(0, 0., 0.); 2];
    let mut count = 0;
    for track in tracks {
        if matches!(track["state"].as_str()?, "green" | "yellow")
            || matches!(track["evidence"]["raw"].as_str()?, "green" | "yellow")
        {
            return None;
        }
        if let Some(point) = direct_red(std::slice::from_ref(track)) {
            *pair.get_mut(count)? = point;
            count += 1;
        }
    }
    if count != 2 {
        return None;
    }
    pair.sort_by(|a, b| a.1.total_cmp(&b.1));
    let [(_, x1, y1), (_, x2, y2)] = pair;
    if !(x1 < 672. && 672. < x2 && (38. ..=260.).contains(&(x2 - x1)) && (y1 - y2).abs() <= 16.) {
        return None;
    }
    pair.sort_by_key(|p| p.0);
    Some(pair)
}

#[derive(Debug, Default)]
pub struct PaintStop {
    pub target: Option<f64>,
    pub hold: bool,
    blocked_until: f64,
    pair: Option<Pair>,
    session: String,
    frame: i64,
    stamp: f64,
    last_line: f64,
    now: Option<f64>,
    count: u32,
    since: f64,
    distance: f64,
    travel: f64,
    speed: f64,
}

pub struct Input<'a> {
    pub observation: Option<&'a Value>,
    pub now: f64,
    pub speed: f64,
    pub enabled: bool,
    pub straight: bool,
    pub entry: bool,
    pub camera: Option<[f64; 4]>,
    pub driver: bool,
}

impl PaintStop {
    pub fn clear(&mut self) {
        *self = Self {
            blocked_until: self.blocked_until,
            ..Default::default()
        };
    }
    pub fn update(&mut self, i: Input<'_>) {
        // Re-arm after an override only once the red has cleared.
        let visible = i.enabled
            && i.now < self.blocked_until
            && i.observation
                .and_then(|o| o["tracks"].as_array())
                .is_some_and(|t| t.iter().any(|lamp| lamp["state"] == "red"));
        if (i.driver || visible) && i.now.is_finite() {
            self.blocked_until = i.now + 3.;
        }
        if !(i.enabled
            && !i.driver
            && i.now.is_finite()
            && i.now >= self.blocked_until
            && (0. ..=25. / 3.6).contains(&i.speed))
        {
            self.clear();
            return;
        }
        // Green or a lost camera never authorizes departure from this stop.
        if self.hold && i.speed < 0.3 {
            return;
        }
        if !i.straight || self.observe(i).is_none() {
            self.clear();
        }
    }
    fn observe(&mut self, i: Input<'_>) -> Option<()> {
        let (now, speed) = (i.now, i.speed);
        let mut active = self.target.is_some();
        if !active && (!i.entry || speed < 1.) {
            return None;
        }
        let dt = self.now.map_or(0., |t| now - t);
        if !(0. ..=0.2).contains(&dt) || self.hold {
            return None;
        }
        let step = 0.5 * (self.speed + speed) * dt;
        self.now = Some(now);
        self.speed = speed;
        self.distance -= step;
        self.travel += step;
        if active && speed < 0.3 && (0. ..=RESERVE + 2.).contains(&self.distance) {
            self.target = Some(0.);
            self.hold = true;
            return Some(());
        }
        let o = i.observation?;
        let camera = i.camera.filter(|c| valid_camera(*c))?;
        let stamp = o["timestamp"].as_f64()?;
        let frame = o["frame_id"].as_i64()?;
        let session = o["session"].as_str()?;
        let size = o["size"].as_array()?;
        if o["version"] != 1
            || o["stream"] != "road"
            || size.len() != 2
            || size[0] != 1344
            || size[1] != 760
            || frame < 0
            || session.is_empty()
            || !(0. ..=0.2).contains(&(now - stamp))
            || stamp < 0.
        {
            return None;
        }
        let pair = red_pair(o["tracks"].as_array()?)?;
        if let Some(previous) = self.pair {
            if self.session != session
                || !(0. ..=0.2).contains(&(stamp - self.stamp))
                || frame < self.frame
                || (frame == self.frame) != (stamp == self.stamp)
                || previous
                    .into_iter()
                    .zip(pair)
                    .any(|((a, x, y), (b, u, v))| {
                        a != b || (x - u).abs() > 32. || (y - v).abs() > 32.
                    })
            {
                return None;
            }
        }
        if self.pair.is_none() || frame != self.frame {
            self.pair = Some(pair);
            self.session.clear();
            self.session.push_str(session);
            self.frame = frame;
            self.stamp = stamp;
            // Clipped paint or another bar must not move the endpoint under the hood.
            if let Some(rows) = o.get("paint").filter(|_| !active || self.distance > 8.) {
                if self.count > 0 && !active && stamp - self.last_line > 0.35 + 1e-9 {
                    return None;
                }
                let measured = paint_distance(rows, camera)? - speed * (now - stamp);
                if self.count == 0 {
                    self.since = stamp;
                    self.distance = measured;
                }
                if (measured - self.distance).abs() > 0.9_f64.max(0.06 * self.distance) {
                    return None;
                }
                self.last_line = stamp;
                self.count = self.count.saturating_add(1);
                if !active
                    && self.count >= 6
                    && stamp - self.since >= 0.35 - 1e-9
                    && self.travel >= 1.5 - 1e-9
                {
                    if (measured - self.distance).abs() > 0.4 * self.travel {
                        return None;
                    }
                    self.distance = self.distance.min(measured);
                    let available = self.distance - RESERVE - 0.5 * speed;
                    if available <= 0. || speed * speed > 2. * 1.6 * available {
                        return None;
                    }
                    active = true;
                }
            } else if !active && (self.count == 0 || stamp - self.last_line > 0.2 + 1e-9) {
                // A missed stripe under the same direct pair cannot add a vote
                // or start braking. An invalid measurement above resets outright.
                return None;
            }
        }
        if active {
            // Follow the established endpoint by odometry when the bar passes below the image.
            let limit = if self.distance <= 12. { 6. } else { 0.45 };
            if now - self.last_line > limit || self.distance < 0. {
                return None;
            }
            self.target = Some((self.distance - RESERVE).max(0.));
        }
        Some(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    fn frame(k: i64, d: f64) -> Value {
        let tracks:Vec<_>=[612,732].iter().enumerate().map(|(id,x)|json!({
            "id":id,"box":[x-20,240,x+20,260],"age":0,"observations":10,"state":"red",
            "evidence":{"source":"detected","raw":"red","quality":0.8,"red_score":0.8,"green_score":0.}
        })).collect();
        let mut o = json!({"version":1,"session":"one","frame_id":k,"timestamp":k as f64*0.05,
            "stream":"road","size":[1344,760],"tracks":tracks});
        if d > 10. {
            o["paint"] = json!([
                380. + 1369.8 / d - 0.5,
                380. + 1369.8 / (d + 0.65) + 0.5,
                240.,
                380. + 1369.8 / (d + 3.),
                1141.5 / (d + 3.)
            ]);
        }
        o
    }
    fn input(o: &Value) -> Input<'_> {
        Input {
            observation: Some(o),
            now: o["timestamp"].as_f64().unwrap(),
            speed: 5.,
            enabled: true,
            straight: true,
            entry: true,
            camera: Some([0., 0., 0., 1.2]),
            driver: false,
        }
    }
    fn ready() -> PaintStop {
        let mut stop = PaintStop::default();
        for i in 0..9 {
            stop.update(input(&frame(i, 20. - i as f64 * 0.25)));
            if i < 7 {
                assert!(stop.target.is_none());
            }
        }
        assert!((stop.target.unwrap() - 12.5).abs() < 1e-8);
        stop
    }
    #[test]
    fn clearance_and_response_time_must_both_fit() {
        for (initial, expected) in [(17., None), (18., Some(10.5))] {
            let mut stop = PaintStop::default();
            for k in 0..9 {
                stop.update(input(&frame(k, initial - k as f64 * 0.25)));
            }
            if let Some(distance) = expected {
                assert!((stop.target.unwrap() - distance).abs() < 1e-8);
            } else {
                assert_eq!(stop.target, None);
            }
        }
    }

    #[test]
    fn calibrated_road_and_odometry_finish_without_a_model_stop() {
        assert!(
            (paint_distance(&json!([465, 463, 256, 453, 60]), [0., 0., 0., 1.2]).unwrap() - 16.)
                .abs()
                < 0.05
        );
        let mut stop = ready();
        for i in 1..116 {
            let v = (5. - i as f64 * 0.05 * 5. / 5.6).max(0.);
            let d = 4. + 14. * (v / 5.).powi(2);
            let before = stop.target.unwrap();
            stop.update(Input {
                speed: v,
                ..input(&frame(i + 8, d))
            });
            assert!(stop.target.unwrap() <= before);
        }
        assert!(stop.hold);
        let green = frame(124, 4.);
        stop.update(Input {
            observation: None,
            speed: 0.,
            ..input(&green)
        });
        assert_eq!(stop.target, Some(0.));
        stop.update(Input {
            driver: true,
            speed: 0.,
            ..input(&green)
        });
        assert!(stop.target.is_none());
    }

    #[test]
    fn stale_or_conflicting_evidence_never_commands_a_stop() {
        for fault in [
            "mode",
            "driver",
            "fast",
            "turn",
            "nan",
            "stale",
            "future",
            "clock",
            "height",
            "repeat",
            "session",
            "mixed",
            "weak",
            "id",
            "missing",
            "old",
            "teleport",
            "duplicate",
            "single",
            "camera",
            "warp",
        ] {
            let mut stop = ready();
            let mut o = frame(9, 17.75);
            match fault {
                "repeat" => o["frame_id"] = json!(8),
                "session" => o["session"] = json!("new"),
                "mixed" => o["tracks"][0]["evidence"]["raw"] = json!("green"),
                "weak" => o["tracks"][0]["evidence"]["quality"] = json!(0.2),
                "id" => o["tracks"][0]["id"] = json!(9),
                "old" => o["tracks"][0]["age"] = json!(0.1),
                "teleport" => o["paint"] = frame(9, 12.)["paint"].clone(),
                "duplicate" => o["tracks"][0]["id"] = json!(1),
                "single" => {
                    o["tracks"].as_array_mut().unwrap().pop();
                }
                "camera" => o["size"] = json!([1928, 1208]),
                "warp" => o["paint"][1] = json!(400),
                _ => {}
            }
            let mut request = input(&o);
            match fault {
                "mode" => request.enabled = false,
                "driver" => request.driver = true,
                "fast" => request.speed = 7.,
                "turn" => request.straight = false,
                "nan" => request.speed = f64::NAN,
                "stale" => request.now = 0.72,
                "future" => request.now = 0.42,
                "clock" => request.now = 0.38,
                "height" => request.camera = Some([0., 0., 0., f64::NAN]),
                "missing" => request.observation = None,
                _ => {}
            }
            stop.update(request);
            assert_eq!(stop.target, None, "{fault}");
        }
    }

    #[test]
    fn duplicates_missing_paint_leads_frozen_and_late_lines_never_prime() {
        for case in ["duplicate", "lead", "frozen", "missing", "late"] {
            let mut stop = PaintStop::default();
            for k in 0..20 {
                let mut o = frame(k, 20. - k as f64 * 0.25);
                match case {
                    "duplicate" => o = frame(0, 20.),
                    "frozen" => o = frame(k, 20.),
                    "missing" => {
                        o.as_object_mut().unwrap().remove("paint");
                    }
                    "late" => o = frame(k, 12. - k as f64 * 0.25),
                    _ => {}
                }
                stop.update(Input {
                    now: k as f64 * 0.05,
                    entry: case != "lead",
                    ..input(&o)
                });
                assert!(stop.target.is_none(), "{case}");
            }
        }
    }
    #[test]
    fn only_a_fresh_line_can_confirm_after_a_short_gap() {
        for missing in [4..6, 3..8, 7..11] {
            let mut stop = PaintStop::default();
            for k in 0..11 {
                let o = frame(
                    k,
                    if missing.contains(&k) {
                        0.
                    } else {
                        20. - 0.25 * k as f64
                    },
                );
                stop.update(input(&o));
                if missing.contains(&k) {
                    assert!(stop.target.is_none());
                }
            }
            assert_eq!(stop.target.is_some(), missing.start == 4);
        }
    }

    #[test]
    fn a_continuous_red_does_not_rearm_on_driver_release() {
        let mut stop = ready();
        for k in 0..101 {
            let o = frame(9 + k, 20. - 0.25 * (k % 25) as f64);
            stop.update(Input {
                driver: k == 0,
                ..input(&o)
            });
            assert!(stop.target.is_none());
        }
    }
}
