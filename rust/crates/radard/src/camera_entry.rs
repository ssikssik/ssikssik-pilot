//! Early risk for a slower adjacent vehicle that the camera already moves its
//! lead to.
//!
//! The camera lead slides from the current lead to the entering vehicle about a
//! second before the vehicle's radar track overlaps our path. Neither sign is
//! enough alone: the camera range may jump on its own, and radar tracks beside
//! us are common. Together they only raise the bounded cut-in risk; they never
//! select or change a lead.
use crate::{
    Lead,
    model::VisionLead,
    path::Path,
    point::{Point, TrackId},
};
use indexmap::IndexMap;
use std::collections::VecDeque;

const WINDOW_S: f64 = 0.8;
const CONFIRM_S: f64 = 0.1;
const TRACK_WINDOW_S: f64 = 1.0;
const TRACK_MIN_S: f64 = 0.7;
const MAX_GAP_S: f64 = 0.25;
const MAX_FRAME_S: f64 = 0.15;
const MIN_EGO_SPEED: f64 = 8.0;
const MAX_YAW_RATE: f64 = 0.05;
const MIN_VISION_PROBABILITY: f64 = 0.6;
/// Beyond what the camera lead's own speed explains.
const MIN_VISION_SHRINK_M: f64 = 3.0;
const MIN_PRIMARY_GAP_M: f64 = 10.0;
const MIN_VISION_GAP_M: f64 = 5.0;
const MIN_RANGE_M: f64 = 8.0;
const MIN_CLOSING_SPEED: f64 = 2.0;
const MIN_LEAD_SPEED: f64 = 3.0;
const MAX_SPEED_DELTA: f64 = 2.5;
const LATERAL_RANGE_M: [f64; 2] = [1.0, 4.0];
const MIN_INWARD_M: f64 = 0.1;
const RECENT_S: f64 = 0.28;
/// The camera range has covered a third of the way to the vehicle.
const MAX_REMAINING: f64 = 2. / 3.;
pub const SCORE: f64 = 0.3;

pub struct Frame<'a> {
    pub time_s: f64,
    pub v_ego: f64,
    pub yaw_rate: f64,
    pub points: &'a [Point],
    pub vision: Option<VisionLead>,
    pub path: &'a Path,
    pub primary: Option<&'a Lead>,
}

#[derive(Default)]
pub struct CameraEntryRisk {
    /// Time, range and the range change predicted since the last frame.
    vision: VecDeque<[f64; 3]>,
    /// Time, distance and absolute offsets from our path and from us.
    tracks: IndexMap<TrackId, VecDeque<[f64; 4]>>,
    candidate: Option<TrackId>,
    since_s: f64,
    time_s: Option<f64>,
}

impl CameraEntryRisk {
    pub fn reset(&mut self) {
        *self = Self::default();
    }

    fn vision_shrunk(&mut self, time: f64, v_ego: f64, vision: Option<VisionLead>) -> bool {
        let Some(vision) = vision.filter(|value| value.probability > MIN_VISION_PROBABILITY) else {
            self.vision.clear();
            return false;
        };
        let predicted = self
            .vision
            .back()
            .map_or(0., |last| (vision.velocity - v_ego) * (time - last[0]));
        self.vision.push_back([time, vision.d_rel, predicted]);
        while time - self.vision[0][0] > WINDOW_S + 0.02 {
            self.vision.pop_front();
        }
        if time - self.vision[0][0] < WINDOW_S - 0.08 {
            return false;
        }
        let change: f64 = self.vision.iter().skip(1).map(|sample| sample[2]).sum();
        self.vision[0][1] + change.min(0.) - vision.d_rel > MIN_VISION_SHRINK_M
    }

    fn moved_in(&mut self, time: f64, point: &Point, d_path: f64) -> bool {
        let history = self.tracks.entry(point.track_id).or_default();
        if history
            .back()
            .is_some_and(|last| time - last[0] > MAX_GAP_S || (last[1] - point.d_rel).abs() > 4.)
        {
            history.clear();
        }
        history.push_back([time, point.d_rel, d_path.abs(), point.y_rel.abs()]);
        while time - history[0][0] > TRACK_WINDOW_S + 0.02 {
            history.pop_front();
        }
        // Still coming in, not already going back out. Radar offsets jitter by
        // 0.05-0.15 m, so a shorter comparison would drop real entries.
        let recent = history
            .iter()
            .rev()
            .find(|sample| time - sample[0] >= RECENT_S);
        time - history[0][0] > TRACK_MIN_S
            && history[0][2] - d_path.abs() >= MIN_INWARD_M
            // Not only our path moved.
            && history[0][3] - point.y_rel.abs() >= 0.5 * MIN_INWARD_M
            && recent.is_some_and(|sample| sample[2] > d_path.abs())
    }

    /// The entering front radar point and its lateral offset from our path.
    pub fn update<'a>(&mut self, frame: &Frame<'a>) -> Option<(&'a Point, f64)> {
        let (time, v_ego) = (frame.time_s, frame.v_ego);
        let vision = frame.vision.filter(|value| {
            [value.d_rel, value.y_rel, value.velocity]
                .iter()
                .all(|number| number.is_finite())
        });
        if !time.is_finite()
            || !v_ego.is_finite()
            || vision.is_some() != frame.vision.is_some()
            || self
                .time_s
                .is_some_and(|last| !(time - last > 0. && time - last <= MAX_FRAME_S))
        {
            self.reset();
        }
        if !time.is_finite() || !v_ego.is_finite() {
            return None;
        }
        self.time_s = Some(time);
        let shrunk = self.vision_shrunk(time, v_ego, vision);
        let primary_range = frame
            .primary
            .filter(|lead| lead.status)
            .map_or(f64::NEG_INFINITY, |lead| lead.d_rel);
        let entering = vision.filter(|value| {
            shrunk
                && v_ego > MIN_EGO_SPEED
                && frame.yaw_rate.abs() < MAX_YAW_RATE
                && value.d_rel < primary_range - MIN_VISION_GAP_M
        });
        let mut best: Option<(f64, &Point, f64)> = None;
        for point in frame.points {
            if point.source != "frontRadar"
                || !point.measured
                || point.track_id.0 < 0
                || ![point.d_rel, point.y_rel, point.v_rel, point.v_lead]
                    .iter()
                    .all(|value| value.is_finite())
                || point.d_rel <= MIN_RANGE_M
                || point.v_rel >= -MIN_CLOSING_SPEED
                || point.v_lead <= MIN_LEAD_SPEED
            {
                continue;
            }
            let d_path = frame.path.project(point.d_rel, point.y_rel).d_path;
            let moved_in = self.moved_in(time, point, d_path);
            let Some(vision) = entering.filter(|_| moved_in) else {
                continue;
            };
            if d_path.abs() > LATERAL_RANGE_M[0]
                && d_path.abs() < LATERAL_RANGE_M[1]
                && point.y_rel * vision.y_rel > 0.
                && point.d_rel < primary_range - MIN_PRIMARY_GAP_M
                && point.d_rel > 0.5 * vision.d_rel
                && point.d_rel < vision.d_rel + 3.
                && vision.d_rel - point.d_rel < MAX_REMAINING * (primary_range - point.d_rel)
                && (point.v_lead - vision.velocity).abs() < MAX_SPEED_DELTA
            {
                let error = (point.d_rel - vision.d_rel).abs();
                if best.is_none_or(|value| error < value.0) {
                    best = Some((error, point, d_path));
                }
            }
        }
        self.tracks.retain(|_, history| {
            history
                .back()
                .is_some_and(|last| time - last[0] <= MAX_GAP_S)
        });
        let Some((_, point, d_path)) = best else {
            self.candidate = None;
            return None;
        };
        if self.candidate != Some(point.track_id) {
            self.candidate = Some(point.track_id);
            self.since_s = time;
        }
        (time - self.since_s >= CONFIRM_S - 0.01).then_some((point, d_path))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A slower vehicle drifts in from the right while the camera range slides
    /// from the lead at 70 m to it. Returns the time the risk first appears.
    fn first_risk(
        change: impl Fn(f64, &mut Point, &mut Option<VisionLead>, &mut Lead, &mut f64),
    ) -> Option<f64> {
        let path = Path::new(&[[0., 0.], [100., 0.]]).unwrap();
        let mut tracker = CameraEntryRisk::default();
        (0..60).find_map(|frame| {
            let time = f64::from(frame) * 0.05;
            let mut point = Point {
                source: "frontRadar".into(),
                track_id: TrackId(43),
                d_rel: 50. - 6. * time,
                y_rel: -3.8 + 0.3 * time,
                v_rel: -6.,
                v_lead: 14.,
                measured: true,
                ..Point::default()
            };
            let mut vision = Some(VisionLead {
                probability: 0.9,
                d_rel: if time < 1.5 {
                    70.
                } else {
                    (70. - 40. * (time - 1.5)).max(point.d_rel)
                },
                y_rel: -1.,
                velocity: if time < 1.5 { 20. } else { 14.5 },
                ..VisionLead::default()
            });
            let mut lead = Lead {
                status: true,
                d_rel: 70.,
                ..Lead::default()
            };
            let mut yaw_rate = 0.;
            change(time, &mut point, &mut vision, &mut lead, &mut yaw_rate);
            let points = [point];
            let input = Frame {
                time_s: time,
                v_ego: 20.,
                yaw_rate,
                points: &points,
                vision,
                path: &path,
                primary: Some(&lead),
            };
            tracker.update(&input).map(|_| time)
        })
    }

    #[test]
    fn camera_and_radar_together_report_an_entering_vehicle() {
        let time = first_risk(|_, _, _, _, _| {}).unwrap();
        assert!((1.5..2.5).contains(&time), "{time}");
        // Toyota and Honda count from 0.
        assert_eq!(
            first_risk(|_, p, _, _, _| p.track_id = TrackId(0)),
            Some(time)
        );
    }

    #[test]
    fn neither_sign_alone_nor_a_doubtful_input_reports_an_entry() {
        type Change = fn(f64, &mut Point, &mut Option<VisionLead>, &mut Lead, &mut f64);
        let blocked: [(&str, Change); 17] = [
            ("camera stays on the lead", |_, _, v, _, _| {
                v.as_mut().unwrap().d_rel = 70.
            }),
            ("camera range is fixed", |t, _, v, _, _| {
                let vision = v.as_mut().unwrap();
                (vision.d_rel, vision.velocity) = (62., if t < 1.5 { 28. } else { 14.5 });
            }),
            ("already going back out", |t, p, _, _, _| {
                p.y_rel = -3.8 + 0.6 * t.min(1.2) - 0.28 * (t - 1.2).max(0.)
            }),
            ("camera stops far beyond it", |_, _, v, _, _| {
                let vision = v.as_mut().unwrap();
                vision.d_rel = vision.d_rel.max(62.)
            }),
            ("camera vehicle is far beyond it", |t, p, v, l, _| {
                l.d_rel = 120.;
                p.d_rel = 32. - 6. * t;
                v.as_mut().unwrap().d_rel = if t < 1.5 {
                    120.
                } else {
                    (120. - 100. * (t - 1.5)).max(69.5)
                };
            }),
            ("keeps its lane", |_, p, _, _, _| p.y_rel = -3.5),
            ("moves away", |t, p, _, _, _| p.y_rel = -2.5 - 0.3 * t),
            ("two lanes away", |t, p, _, _, _| p.y_rel = -6. + 0.3 * t),
            ("other side", |_, p, _, _, _| p.y_rel = -p.y_rel),
            ("already the lead", |_, p, _, l, _| l.d_rel = p.d_rel),
            ("no lead", |_, _, _, l, _| l.status = false),
            ("not closing", |_, p, _, _, _| p.v_rel = -1.),
            ("different speed", |_, p, _, _, _| p.v_lead = 9.),
            ("low probability", |_, _, v, _, _| {
                v.as_mut().unwrap().probability = 0.5
            }),
            ("camera drops out", |t, _, v, _, _| {
                if (t * 20.).round() as i32 % 10 == 0 {
                    *v = None;
                }
            }),
            ("turning", |_, _, _, _, yaw| *yaw = 0.1),
            ("corner radar", |_, p, _, _, _| {
                p.source = "corner235".into()
            }),
        ];
        for (name, change) in blocked {
            assert_eq!(first_risk(change), None, "{name}");
        }
        assert_eq!(
            first_risk(|_, _, v, _, _| v.as_mut().unwrap().velocity = f64::NAN),
            None
        );
        assert_eq!(
            first_risk(|t, p, _, _, _| p.track_id = TrackId(1 + (t * 4.) as i128)),
            None
        );
    }
}
