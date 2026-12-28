//! Confirm from the camera path that a guided slight turn really is gentle.
//!
//! Stock navigation uses the same "slight" icons for a 130 m radius bend and
//! for a 12 m side street, so the icon alone keeps the low speed. The higher
//! speed needs the camera path to pass the guided point, bend to the guided
//! side and stay wide, and it ends as soon as that is no longer seen.
use crate::curve::ModelPath;

const SPEED_MAX_KPH: f64 = 55.;
const SPEED_MIN_KPH: f64 = 43.;
const LATERAL_ACCEL: f64 = 1.6;
const MIN_HEADING_DEG: f64 = 25.;
/// A path that plans to slow down more is not a gentle turn.
const MIN_PATH_SPEED: f64 = 35. / 3.6;
const MAX_DISTANCE_M: f64 = 160.;
const PATH_BEYOND_M: f64 = 15.;
const GUIDED_RANGE_M: f64 = 30.;
/// Net turning around the guided point, not a bend before or after it.
const MIN_GUIDED_DEG: f64 = 10.;
const MAX_OPPOSITE_DEG: f64 = 5.;
const CONFIRM_S: f64 = 0.4;
const RELEASE_S: f64 = 0.25;
const MAX_GAP_S: f64 = 0.5;
const POINTS: usize = 33;

/// Comfortable speed (km/h) through the camera path's guided bend. `None`: the
/// bend is not in sight. 0: the path is unusable, slow, tight or bends the
/// other way. `side` is 1 to the right and -1 to the left.
fn path_turn_speed(model: &ModelPath, side: f64, distance: f64) -> Option<f64> {
    let (x, velocity, yaw_rate) = (&model.x, &model.velocity, &model.yaw_rate);
    if [x, velocity, yaw_rate]
        .iter()
        .any(|v| v.len() != POINTS || v.iter().any(|value| !value.is_finite()))
        || velocity.iter().any(|v| *v < MIN_PATH_SPEED)
    {
        return Some(0.);
    }
    let mut times = (0_u32..).map(|i| f64::from(i).powi(2) / 1024. * 10.);
    let mut last = times.next()?;
    let (mut heading, mut peak, mut low) = (0_f64, 0_f64, 0_f64);
    let (mut curvature, mut travelled, mut guided) = (0_f64, 0_f64, 0_f64);
    // Heading just before the guided point.
    let mut start = None;
    for ((yaw, speed), time) in yaw_rate.windows(2).zip(velocity.windows(2)).zip(times) {
        let dt = time - last;
        last = time;
        travelled += (speed[0] + speed[1]) * 0.5 * dt;
        if start.is_none() && travelled > distance - GUIDED_RANGE_M {
            start = Some(heading);
        }
        heading += side * (yaw[0] + yaw[1]) * 0.5 * dt;
        low = low.min(heading);
        peak = peak.max(heading);
        if let Some(start) = start.filter(|_| travelled <= distance + GUIDED_RANGE_M) {
            guided = heading - start;
        }
        curvature = curvature.max(yaw[1].abs() / speed[1]);
    }
    if low < -MAX_OPPOSITE_DEG.to_radians() {
        return Some(0.);
    }
    let speed = if curvature > 0. {
        3.6 * (LATERAL_ACCEL / curvature).sqrt()
    } else {
        SPEED_MAX_KPH
    };
    if speed < SPEED_MIN_KPH {
        return Some(0.);
    }
    (distance > 0.
        && distance <= MAX_DISTANCE_M
        && x[POINTS - 1] >= distance + PATH_BEYOND_M
        && peak >= MIN_HEADING_DEG.to_radians()
        && guided >= MIN_GUIDED_DEG.to_radians())
    .then_some(speed.min(SPEED_MAX_KPH))
}

#[derive(Clone, Debug, Default)]
pub struct GentleTurn {
    /// A new camera path, taken by the update.
    pub model: Option<ModelPath>,
    /// Last camera path used while a turn was guided, and the one offered now.
    stamp: u64,
    offered: u64,
    cue: Option<(i64, u8)>,
    distance: f64,
    since: Option<f64>,
    seen: Option<f64>,
    last: Option<f64>,
    speed: f64,
    confirmed: bool,
}

impl GentleTurn {
    /// Offer the latest camera path. One message never counts twice.
    pub fn observe(&mut self, model: &ModelPath, usable: bool, stamp: u64) {
        self.model = (usable && stamp != self.stamp).then(|| model.clone());
        self.offered = stamp;
    }

    /// The confirmed speed in km/h, or 0. `cue` is turn info and display type.
    pub fn update(&mut self, now: f64, cue: Option<(i64, u8)>, distance: f64) -> f64 {
        let model = self.model.take();
        if cue.is_some() && model.is_some() {
            self.stamp = self.offered;
        }
        if cue.is_none()
            || cue != self.cue
            || distance > self.distance + 50.
            || self
                .last
                .is_some_and(|last| !(0. ..=MAX_GAP_S).contains(&(now - last)))
        {
            *self = Self {
                stamp: self.stamp,
                offered: self.offered,
                ..Self::default()
            };
        }
        let Some((turn_info, _)) = cue else {
            return 0.;
        };
        self.cue = cue;
        self.distance = distance;
        self.last = Some(now);
        let side = if turn_info == 2 { 1. } else { -1. };
        let received = model.is_some();
        let path = model.and_then(|m| path_turn_speed(&m, side, distance));
        if let Some(speed) = path.filter(|speed| *speed > 0.) {
            self.seen = Some(now);
            let since = *self.since.get_or_insert_with(|| {
                self.speed = speed;
                now
            });
            // Never rises again within one turn.
            self.speed = self.speed.min(speed);
            self.confirmed |= now - since >= CONFIRM_S;
        } else if path.is_some()
            || (received && !self.confirmed)
            || self.seen.is_none_or(|seen| now - seen > RELEASE_S)
        {
            self.since = None;
            self.confirmed = false;
            self.speed = 0.;
        }
        if self.confirmed { self.speed } else { 0. }
    }
}

#[cfg(test)]
pub(super) mod tests {
    use super::*;

    /// A path at `speed` m/s that bends with `radius` (positive: right) for `heading` degrees.
    pub fn path(speed: f64, radius: f64, heading: f64) -> ModelPath {
        let end = heading.to_radians() * radius.abs() / speed;
        let times: Vec<_> = (0..33)
            .map(|i| f64::from(i).powi(2) / 1024. * 10.)
            .collect();
        ModelPath {
            x: times.iter().map(|t| t * speed).collect(),
            y: vec![0.; 33],
            z: vec![0.; 33],
            velocity: vec![speed; 33],
            yaw_rate: times
                .iter()
                .map(|t| if *t <= end { speed / radius } else { 0. })
                .collect(),
        }
    }

    fn run(model: &ModelPath, cue: (i64, u8), distance: f64) -> f64 {
        let mut turn = GentleTurn::default();
        (0..20).fold(0., |_, i| {
            turn.model = Some(model.clone());
            turn.update(f64::from(i) * 0.05, Some(cue), distance)
        })
    }

    #[test]
    fn only_a_wide_bend_to_the_guided_side_past_the_guided_point_is_gentle() {
        let speed = run(&path(13., 120., 40.), (2, 0x42), 60.);
        assert!(
            (speed - 3.6 * (1.6 * 120_f64).sqrt()).abs() < 1e-6,
            "{speed}"
        );
        assert_eq!(run(&path(13., -120., 40.), (1, 0x47), 60.), speed);
        assert_eq!(run(&path(13., 250., 40.), (2, 0x42), 60.), 55.);
        for (model, distance) in [
            (path(13., -120., 40.), 60.),
            (path(13., 120., 15.), 60.),
            (path(13., 60., 60.), 60.),
            (path(9., 120., 40.), 60.),
            (path(13., 120., 40.), 120.),
            (path(13., 120., 40.), 0.),
            (path(25., 200., 40.), 161.),
            (ModelPath::default(), 60.),
            (
                ModelPath {
                    yaw_rate: vec![f64::NAN; 33],
                    ..path(13., 120., 40.)
                },
                60.,
            ),
        ] {
            assert_eq!(run(&model, (2, 0x42), distance), 0.);
        }
    }

    #[test]
    fn an_earlier_bend_is_not_the_guided_one_and_a_contradicting_path_ends_at_once() {
        assert_eq!(run(&path(15., 130., 28.), (2, 0x42), 120.), 0.);
        let bend = |yaw: fn(f64) -> f64| {
            let mut model = path(13., 120., 40.);
            model.yaw_rate = model.x.iter().map(|x| yaw(*x) * 13. / 120.).collect();
            model
        };
        let bends_back = bend(|x| {
            if x < 65. {
                1.
            } else if x < 114. {
                -1.
            } else {
                0.
            }
        });
        assert_eq!(run(&bends_back, (2, 0x42), 70.), 0.);
        let later = bend(|x| f64::from(u8::from(x > 95.)));
        assert_eq!(run(&later, (2, 0x42), 30.), 0.);
        // One received path is not a confirmation, however often it is read.
        let (mut turn, model) = (GentleTurn::default(), path(13., 120., 40.));
        for i in 0..30 {
            turn.observe(&model, true, 1);
            assert_eq!(turn.update(f64::from(i) * 0.05, Some((2, 0x42)), 70.), 0.);
        }
        // A path that arrived just before the guidance still counts once.
        let mut turn = GentleTurn::default();
        turn.observe(&path(13., 95., 40.), true, 1);
        turn.update(0., None, 0.);
        for i in 1..20 {
            let radius = if i == 1 { 95. } else { 180. };
            turn.observe(&path(13., radius, 40.), true, i.max(2) - 1);
            let speed = turn.update(i as f64 * 0.05, Some((2, 0x42)), 70.);
            if i == 19 {
                assert!((speed - 3.6 * (1.6 * 95_f64).sqrt()).abs() < 1e-6, "{speed}");
            }
        }
        let invalid = ModelPath {
            yaw_rate: vec![f64::NAN; 33],
            ..path(13., 120., 40.)
        };
        for model in [
            invalid,
            path(13., -120., 40.),
            path(13., 40., 90.),
            path(8., 120., 40.),
        ] {
            let mut turn = GentleTurn::default();
            let mut step = |time: f64, model: ModelPath| {
                turn.model = Some(model);
                turn.update(time, Some((2, 0x42)), 70.)
            };
            step(0., path(13., 120., 40.));
            assert!(step(0.45, path(13., 120., 40.)) > 45.);
            assert_eq!(step(0.5, model), 0.);
        }
    }

    #[test]
    fn gentle_speed_needs_confirmation_never_rises_and_ends_without_the_path() {
        let mut turn = GentleTurn::default();
        let mut step = |time: f64, radius: Option<f64>, cue, distance| {
            turn.model = radius.map(|r| path(13., r, 40.));
            turn.update(time, cue, distance)
        };
        let cue = Some((2, 0x42));
        assert_eq!(step(0., Some(120.), cue, 80.), 0.);
        assert_eq!(step(0.35, Some(120.), cue, 76.), 0.);
        let first = step(0.45, Some(120.), cue, 75.);
        assert!(first > 45.);
        let tighter = step(0.5, Some(105.), cue, 74.);
        assert!(tighter < first);
        assert_eq!(step(0.55, Some(140.), cue, 73.), tighter);
        assert_eq!(step(0.75, None, cue, 71.), tighter);
        assert_eq!(step(0.85, None, cue, 70.), 0.);
        for (time, changed, distance) in [
            (2., Some((2, 0x43)), 70.),
            (2., cue, 160.),
            (2., None, 70.),
            (3., cue, 60.),
        ] {
            assert_eq!(step(1., Some(120.), cue, 72.), 0.);
            assert!(step(1.45, Some(120.), cue, 71.) > 0.);
            assert_eq!(step(time - 0.05, Some(120.), changed, distance), 0.);
        }
    }
}
