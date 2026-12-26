//! Additional EV4 right-lane observation. Never enter longitudinal or side lists.
use crate::{controller::Input, model::Position, Lead};
use std::collections::{BTreeMap, VecDeque};

#[derive(Default)]
pub(crate) struct ReturnTracker {
    history: BTreeMap<i32, History>,
    stamp: u64,
    last: Option<Lead>,
}
struct History {
    stamps: VecDeque<u64>,
    distance: f64,
    y: f64,
    relative: f64,
}

fn line_valid(line: &Position) -> bool {
    (2..=33).contains(&line.x.len())
        && line.x.len() == line.y.len()
        && line.x.iter().chain(&line.y).all(|x| x.is_finite())
        && line.x.windows(2).all(|p| p[0] < p[1])
}

fn offset(line: &Position, d: f64, y: f64) -> Option<f64> {
    let xs = &line.x;
    if d < xs[0] || d > *xs.last()? {
        return None;
    }
    let j = xs.partition_point(|&x| x < d).max(1);
    let dx = xs[j] - xs[j - 1];
    let dy = line.y[j - 1] - line.y[j];
    // Project on the local normal. Model y is positive right, radar y positive left.
    Some(((y + line.y[j - 1]) * dx - (d - xs[j - 1]) * dy) / dx.hypot(dy))
}

impl ReturnTracker {
    pub(crate) fn update(
        &mut self,
        now: u64,
        model_stamp: u64,
        car_stamp: u64,
        valid: bool,
        input: &Input,
    ) -> Option<Lead> {
        let stamp = input.live_tracks_ns;
        let m = &input.model;
        let ego = input.v_ego;
        if !(valid
            && [stamp, model_stamp, car_stamp]
                .into_iter()
                .all(|t| t != 0 && now.checked_sub(t).is_some_and(|age| age < 150_000_000))
            && ego.is_finite()
            && ego > 0.
            && m.lane_lines.len() >= 4
            && m.lane_probabilities.len() >= 4
            && m.lane_probabilities[2..4]
                .iter()
                .all(|p| (0.5..=1.).contains(p)))
        {
            *self = Self::default();
            return None;
        }
        if stamp == self.stamp {
            return self.last;
        }
        if stamp < self.stamp || stamp - self.stamp > 160_000_000 {
            self.history.clear();
        }
        let dt =
            f64::from(u32::try_from(stamp.saturating_sub(self.stamp)).unwrap_or(u32::MAX)) * 1e-9;
        self.stamp = stamp;
        self.last = None;
        let mut old = std::mem::take(&mut self.history);
        let mut candidates = BTreeMap::new();
        for p in &input.points {
            if p.measured && p.source == "frontRadar" {
                if let Ok(id) = i32::try_from(p.track_id.0) {
                    if id >= 0 {
                        candidates
                            .entry(id)
                            .and_modify(|v| *v = None)
                            .or_insert(Some(p));
                    }
                }
            }
        }
        let lines = [&m.position, &m.lane_lines[2], &m.lane_lines[3]];
        if candidates.is_empty() || !lines.into_iter().all(line_valid) {
            return None;
        }
        let mut best = f64::INFINITY;
        for (id, candidate) in candidates {
            let Some(p) = candidate else { continue };
            let (d, y, v) = (p.d_rel, p.y_rel, p.v_rel);
            if !(d > 25. && d <= 180. && y.is_finite() && v < -0.5 && ego + v >= 15. / 3.6) {
                continue;
            }
            let prev = old.remove(&id).filter(|h| {
                (h.distance + h.relative * dt - d).abs() <= 3.
                    && (h.y - y).abs() <= 2.
                    && (h.relative - v).abs() <= 4.
            });
            if d <= 100. && !prev.as_ref().is_some_and(|h| h.stamps.len() == 10) {
                continue;
            }
            let [Some(path), Some(left), Some(right)] = lines.map(|line| offset(line, d, y)) else {
                continue;
            };
            if !((-5.2..=-2.).contains(&path)
                && left < 0.
                && right > 0.
                && (2.4..=5.).contains(&(right - left)))
            {
                continue;
            }
            let mut stamps = prev.map_or_else(|| VecDeque::with_capacity(10), |h| h.stamps);
            while stamps.len() >= 10 || stamps.front().is_some_and(|&t| stamp - t > 1_000_000_000) {
                stamps.pop_front();
            }
            stamps.push_back(stamp);
            // Rank by the same 3 + 5 + 8 s projection used at admission.
            let projected = d + v * 16.;
            if stamps.len() == 10 && projected < best {
                best = projected;
                self.last = Some(Lead {
                    status: true,
                    radar: true,
                    radar_track_id: id,
                    d_rel: d,
                    y_rel: y,
                    d_path: path,
                    v_rel: v,
                    v_lead: ego + v,
                    v_lead_k: ego + v,
                    ..Default::default()
                });
            }
            self.history.insert(
                id,
                History {
                    stamps,
                    distance: d,
                    y,
                    relative: v,
                },
            );
        }
        self.last
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        model::Model,
        point::{Point, TrackId},
    };

    fn scene(frame: u64) -> Input {
        let line = |a| Position {
            x: vec![0., 100., 200.],
            y: vec![a; 3],
        };
        Input {
            model: Model {
                position: line(0.),
                lane_lines: vec![line(-5.), line(-1.7), line(1.7), line(5.2)],
                lane_probabilities: vec![0.9; 4],
                ..Default::default()
            },
            points: vec![Point {
                d_rel: 137.,
                y_rel: -3.5,
                v_rel: -5.,
                track_id: TrackId(34),
                measured: true,
                source: "frontRadar".into(),
                ..Default::default()
            }],
            v_ego: 29.,
            live_tracks_ns: 1_000_000_000 + frame * 50_000_000,
            time_s: 0.,
            yaw_rate_rad_s: 0.,
            radar_to_model_time_s: 0.,
        }
    }

    fn step(tr: &mut ReturnTracker, i: &Input) -> Option<Lead> {
        let t = i.live_tracks_ns;
        tr.update(t, t, t, true, i)
    }

    #[test]
    fn distinct_scans_and_track_continuity_required() {
        for reason in 0..14 {
            let mut tr = ReturnTracker::default();
            for j in 0..9 {
                assert!(step(&mut tr, &scene(j)).is_none());
                assert!(step(&mut tr, &scene(j)).is_none());
            }
            let mut i = scene(9);
            let t = i.live_tracks_ns;
            match reason {
                0 => i.points[0].source = "cornerFrontRight".into(),
                1 => i.points[0].track_id = TrackId(33),
                2 => i.points[0].measured = false,
                3 => i.points[0].d_rel = 141.,
                4 => i.points[0].y_rel = f64::NAN,
                5 => i.model.position.x[2] = 136.,
                6 => i.model.lane_lines[3].x[1] = -1.,
                7 => i.model.lane_probabilities[3] = 0.49,
                8 => i.points.push(i.points[0].clone()),
                9 => i.live_tracks_ns -= 100_000_000,
                10 => i.live_tracks_ns += 150_000_000,
                11 => i.points[0].v_rel = -28.,
                12 => assert!(tr.update(t + 150_000_000, t, t, true, &i).is_none()),
                _ => assert!(tr.update(t, t, t, false, &i).is_none()),
            }
            assert!(step(&mut tr, &i).is_none());
            assert!(step(&mut tr, &scene(10)).is_none());
        }
    }

    #[test]
    fn equally_closing_tracks_use_the_lower_id_regardless_of_order() {
        let mut tr = ReturnTracker::default();
        for n in 0..10 {
            let mut input = scene(n);
            input.points.push(Point {
                track_id: TrackId(12),
                ..input.points[0].clone()
            });
            if n % 2 == 0 {
                input.points.reverse();
            }
            let lead = step(&mut tr, &input);
            if n == 9 {
                assert_eq!(lead.unwrap().radar_track_id, 12);
            } else {
                assert!(lead.is_none());
            }
        }
    }

    #[test]
    fn closest_projected_lead_overlaps_handover_and_drops_immediately() {
        let mut tr = ReturnTracker::default();
        for j in 0u32..=11 {
            let mut i = scene(j.into());
            i.points[0].d_rel = 105. - 0.5 * f64::from(j);
            i.points[0].v_rel = -10.;
            i.points.push(Point {
                d_rel: 104.,
                v_rel: -2.,
                track_id: TrackId(40),
                ..i.points[0].clone()
            });
            let lead = step(&mut tr, &i);
            if j < 9 {
                assert!(lead.is_none());
            } else {
                let lead = lead.unwrap();
                assert!(lead.status && lead.radar);
                assert_eq!(lead.radar_track_id, 34);
                assert_eq!(lead.d_path, -3.5);
            }
        }
        let mut i = scene(12);
        i.points.clear();
        assert!(step(&mut tr, &i).is_none());
    }
}
