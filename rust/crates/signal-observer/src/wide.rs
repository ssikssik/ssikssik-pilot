//! Low-speed continuation of a red light that leaves the top of the road view.
//! The wide camera never introduces a light: one must first be confirmed red by
//! both cameras at the same time, in the same direction, and stay tracked.
#[cfg(feature = "daemon")]
pub mod runtime;

use serde_json::{json, Value};

/// The part of the 1344x760 wide view that is enlarged for the detector:
/// straight up to about 35 degrees, down to well inside the road view.
pub const CROP: [i32; 4] = [171, 36, 1173, 349];
/// Size of that part in the detector image. The rows below stay black; they
/// are outside every detector region.
pub const SCALED: (u32, u32) = (1344, 420);
/// Road focal 1141.5 px over wide focal 425.25 px.
const FOCAL_RATIO: f64 = 1141.5 / 425.25;
const CENTER: [f64; 2] = [672., 380.];
/// Top of the road camera's signal region (8 % of 760), shared with the guard.
const ROAD_TOP: f64 = 0.08 * 760.;
/// Only lights in the upper part of the road view are about to leave it.
const ZONE_BOTTOM: f64 = 215.;
const FIRST_MATCH: f64 = 70.;
const NEXT_MATCH: f64 = 35.;

/// On at 30 km/h or less, off above 35 km/h. Unknown speed is off.
#[derive(Debug, Default)]
pub struct SpeedGate {
    open: bool,
}
impl SpeedGate {
    pub fn update(&mut self, speed: Option<f64>) -> bool {
        self.open = speed.is_some_and(|v| {
            v.is_finite() && v.abs() * 3.6 <= if self.open { 35. } else { 30. } + 1e-3
        });
        self.open
    }
}

/// Detector-image box to road-camera pixels; above the road image y is negative.
pub fn to_road(b: [f64; 4]) -> [f64; 4] {
    let x = |v: f64| {
        let wide = f64::from(CROP[0]) + v * f64::from(CROP[2] - CROP[0]) / f64::from(SCALED.0);
        CENTER[0] + (wide - CENTER[0]) * FOCAL_RATIO
    };
    let y = |v: f64| {
        let wide = f64::from(CROP[1]) + v * f64::from(CROP[3] - CROP[1]) / f64::from(SCALED.1);
        CENTER[1] + (wide - CENTER[1]) * FOCAL_RATIO
    };
    [x(b[0]), y(b[1]), x(b[2]), y(b[3])]
}

#[derive(Clone, Copy, Debug)]
struct Light {
    id: i64,
    bounds: [f64; 4],
    red: bool,
    current: bool,
}
impl Light {
    fn read(track: &Value) -> Option<Self> {
        let bounds: [f64; 4] = serde_json::from_value(track.get("box")?.clone()).ok()?;
        (bounds.iter().all(|v| v.is_finite()) && bounds[0] < bounds[2] && bounds[1] < bounds[3])
            .then_some(())?;
        Some(Self {
            id: track.get("id")?.as_i64()?,
            bounds,
            red: confirmed(track) == "red",
            current: current(track),
        })
    }
    fn center(&self) -> [f64; 2] {
        let b = self.bounds;
        [(b[0] + b[2]) / 2., (b[1] + b[3]) / 2.]
    }
    fn matches(&self, other: &Self, offset: [f64; 2], limit: f64) -> bool {
        let (a, b) = (self.center(), other.center());
        let width = (other.bounds[2] - other.bounds[0]) / (self.bounds[2] - self.bounds[0]);
        (b[0] - offset[0] - a[0]).abs() <= limit
            && (b[1] - offset[1] - a[1]).abs() <= limit
            && (0.5..=2.).contains(&width)
    }
}
fn current(track: &Value) -> bool {
    track["age"].as_f64() == Some(0.)
}
/// Color only when this frame's pixels agree with the tracker's confirmation.
fn confirmed(track: &Value) -> &'static str {
    let raw = track["evidence"]["raw"].as_str();
    if !current(track)
        || track["observations"].as_f64().unwrap_or(0.) < 3.
        || track["state"].as_str() != raw
    {
        return "unknown";
    }
    match raw {
        Some("red") => "red",
        Some("green") if track["seen_red"] == true => "green",
        _ => "unknown",
    }
}
fn ahead(x: f64) -> bool {
    (0.3..=0.75).contains(&(x / 1344.))
}
fn leaving(light: &Light) -> bool {
    let [x, y] = light.center();
    light.red && ahead(x) && y <= ZONE_BOTTOM
}

#[derive(Debug)]
struct Link {
    road: i64,
    wide: i64,
    /// Wide minus road position, which absorbs the camera mounting difference.
    offset: [f64; 2],
    since: f64,
    last: f64,
    count: u32,
    confirmed: bool,
}
#[derive(Debug, Default)]
pub struct Handover {
    links: Vec<Link>,
    last: Option<f64>,
}
impl Handover {
    pub fn links(&self) -> usize {
        self.links.iter().filter(|l| l.confirmed).count()
    }
    /// Whether the wide image can add anything to the current road result.
    pub fn needed(&self, road: &[Value]) -> bool {
        self.links() > 0 || road.iter().filter_map(Light::read).any(|l| leaving(&l))
    }
    /// `wide` boxes are already in road pixels. Returns linked lights that are
    /// now above the road view, at the position continuing their road track.
    pub fn update(&mut self, timestamp: f64, road: &[Value], wide: &[Value]) -> Vec<Value> {
        if self
            .last
            .is_some_and(|last| timestamp <= last || timestamp - last > 0.5)
        {
            self.links.clear();
        }
        self.last = Some(timestamp);
        let road: Vec<_> = road.iter().filter_map(Light::read).collect();
        let lights: Vec<_> = wide.iter().filter_map(Light::read).collect();
        self.links.retain(|link| {
            lights.iter().any(|l| l.id == link.wide)
                && (link.confirmed || timestamp - link.last <= 0.5)
        });
        let reds: Vec<_> = lights.iter().filter(|l| l.red).collect();
        for r in road.iter().filter(|l| leaving(l)) {
            let near = |w: &Light| {
                let known = self.links.iter().find(|l| l.wide == w.id);
                known.map_or_else(
                    || r.matches(w, [0.; 2], FIRST_MATCH),
                    |l| r.matches(w, l.offset, NEXT_MATCH),
                )
            };
            let found: Vec<_> = reds.iter().filter(|w| near(w)).collect();
            let [w] = found[..] else { continue };
            // A second road light at the same place makes the pair ambiguous.
            if road
                .iter()
                .any(|o| o.id != r.id && o.red && o.matches(w, [0.; 2], FIRST_MATCH))
            {
                continue;
            }
            // One road light continues in one wide light only.
            if self.links.iter().any(|l| l.road == r.id && l.wide != w.id) {
                continue;
            }
            let (a, b) = (r.center(), w.center());
            let offset = [b[0] - a[0], b[1] - a[1]];
            if let Some(link) = self.links.iter_mut().find(|l| l.wide == w.id) {
                if link.road != r.id {
                    // Another road identity has to be confirmed from the start.
                    *link = Link {
                        road: r.id,
                        wide: w.id,
                        offset,
                        since: timestamp,
                        last: timestamp,
                        count: 1,
                        confirmed: false,
                    };
                    continue;
                }
                for (kept, new) in link.offset.iter_mut().zip(offset) {
                    *kept += 0.3 * (new - *kept);
                }
                link.count += 1;
                link.last = timestamp;
                link.confirmed |= link.count >= 3 && timestamp - link.since >= 0.15 - 1e-6;
            } else {
                self.links.push(Link {
                    road: r.id,
                    wide: w.id,
                    offset,
                    since: timestamp,
                    last: timestamp,
                    count: 1,
                    confirmed: false,
                });
            }
        }
        let mut out: Vec<Value> = Vec::new();
        for link in self.links.iter().filter(|l| l.confirmed) {
            let Some((light, track)) = wide
                .iter()
                .filter_map(|t| Light::read(t).map(|l| (l, t)))
                .find(|(l, _)| l.id == link.wide && l.current)
            else {
                continue;
            };
            let [dx, dy] = link.offset;
            let b = light.bounds;
            let bounds = [b[0] - dx, b[1] - dy, b[2] - dx, b[3] - dy];
            let [x, y] = [(bounds[0] + bounds[2]) / 2., (bounds[1] + bounds[3]) / 2.];
            // The road camera keeps every light it can still see.
            if y >= ROAD_TOP
                || !ahead(x)
                || road.iter().any(|r| {
                    r.current
                        && r.center()[1] >= ROAD_TOP
                        && (r.id == link.road || r.matches(&light, link.offset, NEXT_MATCH))
                })
                || out.iter().any(|t| t["id"] == link.road)
            {
                continue;
            }
            out.push(json!({"id":link.road,"wide_id":link.wide,"box":bounds,"raw":confirmed(track),"seen_red":true,"wide":true,"timestamp":timestamp}));
        }
        out.truncate(8);
        out
    }
}

/// Continued lights the road camera has not picked up again in a newer frame.
pub fn still_above(continued: Vec<Value>, road: &Value) -> Vec<Value> {
    let road = road.as_array().map_or(&[][..], Vec::as_slice);
    let visible: Vec<_> = road
        .iter()
        .filter_map(Light::read)
        .filter(|r| r.current && r.center()[1] >= ROAD_TOP)
        .collect();
    continued
        .into_iter()
        .filter(|t| {
            Light::read(t).is_some_and(|l| {
                !visible
                    .iter()
                    .any(|r| r.id == l.id || r.matches(&l, [0.; 2], NEXT_MATCH))
            })
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    fn track(id: i64, x: f64, y: f64, color: &str) -> Value {
        json!({"id":id,"box":[x-30.,y-8.,x+30.,y+8.],"state":color,"age":0.,"observations":9,"seen_red":true,"evidence":{"raw":color}})
    }
    /// A light rising out of the road view, 0.1 s per frame; the wide camera
    /// sees it 20 px to the right and 12 px lower.
    fn approach(h: &mut Handover, color: &str) -> f64 {
        let mut t = 10.;
        for y in [200., 180., 155., 125., 90., 65.] {
            let road = [track(4, 650., y, color)];
            assert!(h
                .update(t, &road, &[track(7, 670., y + 12., color)])
                .is_empty());
            t += 0.1;
        }
        t
    }

    #[test]
    fn the_gate_opens_at_30_and_closes_above_35_or_without_speed() {
        let mut gate = SpeedGate::default();
        for (kph, open) in [
            (Some(31.), false),
            (Some(30.), true),
            (Some(34.9), true),
            (Some(35.1), false),
            (Some(32.), false),
            (Some(0.), true),
            (None, false),
            (Some(f64::NAN), false),
        ] {
            assert_eq!(gate.update(kph.map(|v| v / 3.6)), open, "{kph:?}");
        }
    }

    #[test]
    fn the_same_direction_has_the_same_road_pixel() {
        // Detector pixel of wide (672, 380 - 100): 13.2 degrees up.
        let v = (280. - 36.) * 420. / 313.;
        let u = (672. - 171.) * 1344. / 1002.;
        let b = to_road([u, v, u + 13.413, v]);
        assert!((b[0] - 672.).abs() < 1e-6);
        assert!((b[1] - (380. - 100. * FOCAL_RATIO)).abs() < 1e-6);
        assert!((b[2] - b[0] - 10. * FOCAL_RATIO).abs() < 0.01);
        // The detector's first row looks about 35 degrees up.
        let top = to_road([0., 61., 1., 62.])[1];
        assert!(((380. - top) / 1141.5).atan().to_degrees() > 34.);
        // Its last row reaches below the zone where lights are paired.
        assert!(to_road([0., 394., 1., 395.])[1] > ZONE_BOTTOM);
    }

    #[test]
    fn a_red_light_leaving_the_top_continues_and_may_turn_green() {
        let mut h = Handover::default();
        let mut t = approach(&mut h, "red");
        let mut previous = 65.;
        for (y, color) in [(40., "red"), (-60., "red"), (-60., "green")] {
            let out = h.update(t, &[], &[track(7, 670., y + 12., color)]);
            assert_eq!(out.len(), 1);
            assert_eq!(out[0]["raw"], color);
            assert_eq!((&out[0]["id"], &out[0]["wide"]), (&json!(4), &json!(true)));
            let b: [f64; 4] = serde_json::from_value(out[0]["box"].clone()).unwrap();
            assert!(((b[0] + b[2]) / 2. - 650.).abs() < 1.);
            assert!(((b[1] + b[3]) / 2. - y).abs() < 1. && y < previous);
            previous = y + 1.;
            t += 0.1;
        }
        assert!(h.needed(&[]));
    }

    #[test]
    fn a_light_not_seen_red_by_both_cameras_is_never_reported() {
        // Green all along, green only in one camera, and wide only.
        for (road, wide) in [("green", "green"), ("red", "green"), ("green", "red")] {
            let mut h = Handover::default();
            for i in 0..6 {
                let t = 10. + f64::from(i) * 0.1;
                h.update(
                    t,
                    &[track(4, 650., 120., road)],
                    &[track(7, 670., 130., wide)],
                );
            }
            for color in ["red", "green"] {
                h.last = None;
                assert!(h
                    .update(10.6, &[], &[track(7, 670., 20., color)])
                    .is_empty());
            }
        }
        let mut h = Handover::default();
        for i in 0..9 {
            let t = 10. + f64::from(i) * 0.1;
            assert!(h.update(t, &[], &[track(7, 670., -50., "red")]).is_empty());
        }
        assert!(!h.needed(&[]));
    }

    #[test]
    fn brief_or_ambiguous_pairs_are_not_linked() {
        let mut h = Handover::default();
        for t in [10., 10.05] {
            h.update(
                t,
                &[track(4, 650., 80., "red")],
                &[track(7, 670., 92., "red")],
            );
        }
        assert!(h
            .update(10.1, &[], &[track(7, 670., 40., "red")])
            .is_empty());
        let mut h = Handover::default();
        for i in 0..6 {
            let t = 10. + f64::from(i) * 0.1;
            let road = [track(4, 650., 80., "red"), track(5, 710., 80., "red")];
            h.update(t, &road, &[track(7, 680., 92., "red")]);
        }
        assert_eq!(h.links(), 0);
    }

    #[test]
    fn a_visible_road_light_and_a_lost_or_new_wide_light_are_not_reported() {
        let mut h = Handover::default();
        let t = approach(&mut h, "red");
        // The road camera still has a track at that place, even a new one.
        let out = h.update(
            t,
            &[track(9, 650., 63., "red")],
            &[track(7, 670., 66., "red")],
        );
        assert!(out.is_empty());
        // Not detected in this frame, then another light takes over.
        let mut old = track(7, 670., 20., "red");
        old["age"] = json!(0.1);
        assert!(h.update(t + 0.1, &[], &[old]).is_empty());
        assert!(h
            .update(t + 0.2, &[], &[track(8, 670., 20., "green")])
            .is_empty());
        assert_eq!(h.links(), 0);
        // A gap in the camera frames ends every link.
        let mut h = Handover::default();
        let t = approach(&mut h, "red");
        assert!(h
            .update(t + 0.6, &[], &[track(7, 670., 20., "red")])
            .is_empty());
    }

    #[test]
    fn one_road_light_is_never_linked_to_two_wide_lights() {
        let mut h = Handover::default();
        let mut t = approach(&mut h, "red");
        for _ in 0..6 {
            let wide = [track(7, 670., 75., "green"), track(8, 655., 70., "red")];
            h.update(t, &[track(4, 650., 63., "red")], &wide);
            t += 0.1;
        }
        assert_eq!((h.links(), h.links[0].wide), (1, 7));
    }

    #[test]
    fn a_changed_road_identity_is_confirmed_again() {
        let mut h = Handover::default();
        let t = approach(&mut h, "red");
        h.update(
            t,
            &[track(9, 650., 63., "red")],
            &[track(7, 670., 75., "red")],
        );
        assert_eq!(h.links(), 0);
        assert!(h
            .update(t + 0.1, &[], &[track(7, 670., 40., "red")])
            .is_empty());
    }

    #[test]
    fn a_newer_road_sighting_replaces_the_continued_light() {
        let continued = vec![json!({"id":4,"raw":"red","box":[620.,46.,680.,62.]})];
        let seen = json!([track(4, 650., 63., "red")]);
        assert!(still_above(continued.clone(), &seen).is_empty());
        let renamed = json!([track(9, 650., 63., "red")]);
        assert!(still_above(continued.clone(), &renamed).is_empty());
        for road in [
            json!([]),
            json!([track(4, 650., 55., "red")]),
            json!([track(5, 650., 90., "red")]),
        ] {
            assert_eq!(still_above(continued.clone(), &road), continued);
        }
    }

    #[test]
    fn an_unconfirmed_color_is_reported_as_unknown_and_side_lights_are_dropped() {
        let mut h = Handover::default();
        let t = approach(&mut h, "red");
        let mut mixed = track(7, 670., 20., "green");
        mixed["state"] = json!("unknown");
        assert_eq!(h.update(t, &[], &[mixed])[0]["raw"], "unknown");
        let side = track(7, 1100., 20., "red");
        assert!(h.update(t + 0.1, &[], &[side]).is_empty());
    }
}
