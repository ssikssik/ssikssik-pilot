use super::Road;
use crate::{side::SideState, types::Input};

// Korean controlled-access highway shoulders outside outer lane lines:
// left median clearance (~0.9-1.1 m) and right shoulder (~2.2-3.0 m).
const HWY_LEFT_SHOULDER_M: f64 = 0.9;
const HWY_RIGHT_SHOULDER_M: f64 = 1.8;
const HWY_LEFT_SOLID_EDGE_MAX_M: f64 = 3.8;
const HWY_RIGHT_SOLID_EDGE_MAX_M: f64 = 5.5;

// Temporal stabilization for sensor fallback (20 Hz model ticks):
// hold committed estimate while stopped/crawling and require sustained frames
// before accepting a non-safety-critical lane/count change.
const STOP_HOLD_SPEED_MPS: f64 = 1.5;
const SENSOR_DWELL_FRAMES: u8 = 12;

pub(crate) fn is_solid_lane_line(raw: i32) -> bool {
    if raw <= 0 {
        return false;
    }
    let line_type = raw % 10;
    let line_color = raw / 10;
    matches!(line_type, 1 | 3 | 4 | 8) || (line_color > 0 && !matches!(line_type, 0 | 2 | 5 | 6))
}

#[derive(Default)]
pub(crate) struct Position {
    edges: [Option<f64>; 2],
    committed_lane: u8,
    committed_count: u8,
    committed_confidence: u8,
    pending: Option<(u8, u8)>,
    pending_frames: u8,
    force_commit: bool,
    pub lane: u8,
    pub count: u8,
    pub sensor: bool,
    pub confidence: u8, // percent
}

impl Position {
    pub fn update(&mut self, input: &Input, road: &Road, sides: [&SideState; 2]) {
        self.update_for(input, road, sides, true);
    }

    pub fn update_for(&mut self, input: &Input, road: &Road, sides: [&SideState; 2], ev4: bool) {
        self.estimate(
            input,
            sides,
            crate::types::LaneObservation {
                lane: if input.car.can_valid && road.known() {
                    road.lane
                } else {
                    0
                },
                count: road.count,
                mapped: road.guidance.mapped,
                external_lanes: if input.indicator.navigation_valid
                    && road.guidance.external
                    && !road.stock
                {
                    road.guidance.lanes
                } else {
                    0
                },
                ev4_controlled: ev4 && road.controlled,
                controlled: road.controlled,
                radar_extent: road.radar_lane_extent,
            },
        );
    }

    pub(crate) fn estimate(
        &mut self,
        input: &Input,
        sides: [&SideState; 2],
        obs: crate::types::LaneObservation,
    ) {
        let model = &input.model;
        let width = (model.lane_lines[2][0] - model.lane_lines[1][0]).abs();
        let width = if model.lane_line_probs[1] >= 0.4
            && model.lane_line_probs[2] >= 0.4
            && (2.7..=4.5).contains(&width)
        {
            width
        } else {
            3.45
        };
        self.sensor = !(obs.lane > 0 && obs.lane <= obs.count && obs.count < 15);
        if !self.sensor {
            self.pending = None;
            self.pending_frames = 0;
            self.force_commit = false;
            // Camera and map disagree. Only retain a lane that fits both.
            if obs.mapped != 0 && obs.mapped != obs.count {
                self.lane = if obs.lane <= obs.mapped { obs.lane } else { 0 };
                self.count = 0;
                self.confidence = 0;
                self.committed_lane = 0;
                self.committed_count = 0;
                self.committed_confidence = 0;
                self.edges = [
                    (self.lane != 0).then(|| (f64::from(self.lane) - 0.5) * width),
                    None,
                ];
                return;
            }
            self.lane = obs.lane;
            self.count = obs.count;
            self.confidence = 100;
            self.committed_lane = obs.lane;
            self.committed_count = obs.count;
            self.committed_confidence = 100;
            self.edges =
                [self.lane - 1, self.count - self.lane].map(|n| Some((f64::from(n) + 0.5) * width));
            return;
        }
        let prev_edges = self.edges;
        let left = sides[0].lane_line_info_raw;
        let solid = sides.map(|s| is_solid_lane_line(s.lane_line_info_raw));
        // Yellow dashed (20/25) is never a highway median; tunnel/dusk white solid lines can also
        // read as yellow solid (21) while vision clearly sees both an adjacent left lane and edge.
        let yellow = left / 10 == 2
            && solid[0]
            && !(obs.controlled && sides[0].lane_available && sides[0].edge_available);
        // Only a freeway bus lane bounds the left side.
        let blue = obs.controlled && left / 10 == 3;
        let blindspot = [input.car.left_blindspot, input.car.right_blindspot];
        let dashed = sides.map(|s| {
            matches!(s.lane_line_info_raw, 10 | 15 | 30 | 35)
                || (obs.controlled && matches!(s.lane_line_info_raw, 20 | 25))
        });
        let available = sides.map(|s| s.lane_available || s.edge_available);
        let mut counts = [0u8; 2];
        let mut minimum = [0u8; 2];
        let mut closed = [false; 2];
        let mut valid = [false; 2];
        let mut solid_anchored_side = [false; 2];
        for s in 0..2 {
            let yellow = s == 0 && yellow;
            let blue = s == 0 && blue;
            let edge = model.road_edges[s][0].abs();
            valid[s] = (1.0..=22.).contains(&edge);
            // Require a clear lateral margin before claiming >=2 lanes (prevents a wide adjacent-lane
            // truck at ~5.2 m from expanding a 2-lane map into 3 lanes).
            let radar_lanes = if obs.radar_extent[s] > 0. {
                if obs.radar_extent[s] < 1.75 * width {
                    1
                } else {
                    (obs.radar_extent[s] / width)
                        .round_ties_even()
                        .clamp(2., 3.) as u8
                }
            } else {
                0
            };
            let solid_edge_max = if s == 0 {
                HWY_LEFT_SOLID_EDGE_MAX_M
            } else {
                HWY_RIGHT_SOLID_EDGE_MAX_M
            };
            let solid_anchored = obs.controlled
                && solid[s]
                && !blue
                && !blindspot[s]
                && radar_lanes == 0
                && valid[s]
                && edge <= solid_edge_max;
            solid_anchored_side[s] = solid_anchored;
            let shoulder = if obs.controlled {
                if s == 0 {
                    HWY_LEFT_SHOULDER_M
                } else {
                    HWY_RIGHT_SHOULDER_M
                }
            } else {
                0.0
            };
            let mut raw = if valid[s] {
                (edge - shoulder).max(0.5 * width)
            } else if available[s] {
                1.5 * width
            } else {
                0.5 * width
            };
            if yellow || solid_anchored {
                raw = 0.5 * width;
            } else if blue {
                raw = raw.min(1.5 * width);
            } else if !available[s] && solid[s] && !blindspot[s] {
                raw = raw.min(0.6 * width);
            }
            let alpha = if yellow || solid_anchored || !available[s] && !blindspot[s] {
                0.45
            } else {
                0.18
            };
            let ema = self.edges[s].map_or(raw, |v| alpha * raw + (1. - alpha) * v);
            self.edges[s] = Some(ema);
            // Radar, blind-spot and dashed-line evidence of a neighboring lane.
            if !yellow && !solid_anchored {
                if available[s] && radar_lanes > 0 {
                    minimum[s] = radar_lanes;
                }
                if blindspot[s] || dashed[s] && available[s] {
                    minimum[s] = minimum[s].max(1);
                }
            }
            closed[s] = yellow || solid_anchored || !available[s] && minimum[s] == 0;
            if !closed[s] {
                counts[s] = (((ema - 0.5 * width) / width).round_ties_even() as u8).max(minimum[s]);
                if blue {
                    counts[s] = counts[s].min(1);
                }
            }
        }
        let sensor = (1 + counts[0] + counts[1]).min(6);
        // An old map narrower than the visible road does not shrink it, and a map count cannot
        // tell which lane this is while both sides look closed.
        let mut map_raw = obs.mapped;
        let mut map = (1..=6).contains(&map_raw)
            && !(valid == [true, true] && sensor >= map_raw + 2)
            && !(closed == [true, true] && map_raw > 1);
        // Without a stock CAN map count, external nav (TMAP 7714 atcLaneCount) can corroborate a
        // matching two-edge road width (no self-confirming stretch) or fill one occluded edge when
        // the opposite side is anchored.
        let ext_raw = obs.external_lanes;
        if !map
            && map_raw == 0
            && (2..=6).contains(&ext_raw)
            && closed != [true, true]
            && ((valid == [true, true] && sensor == ext_raw)
                || (valid[0] != valid[1] && (closed[0] || closed[1])))
        {
            map_raw = ext_raw;
            map = true;
        }
        let (raw_lane, raw_count) = if map {
            let count = map_raw.max(minimum[0] + 1 + minimum[1]).min(6);
            let lane = match closed {
                [true, _] => 1,
                [_, true] => count,
                _ => {
                    // Count from the nearer road edge.
                    let low = 1 + minimum[0];
                    let high = low.max(count.saturating_sub(minimum[1]));
                    let from_left =
                        blue || valid[0] && (!valid[1] || self.edges[0] <= self.edges[1]);
                    let lane = if from_left {
                        counts[0] + 1
                    } else {
                        count.saturating_sub(counts[1])
                    };
                    lane.clamp(low, high)
                }
            };
            (lane, count)
        } else {
            let count = sensor;
            // The six-lane cap keeps the lanes confirmed on the right.
            let lane = (counts[0] + 1).min(sensor - minimum[1]).max(1);
            (lane, count)
        };
        let mut confidence = 35;
        if valid == [true, true] {
            confidence += 30;
        }
        if yellow || blue || solid.contains(&true) || available.contains(&false) {
            confidence += 15;
        }
        if blindspot.contains(&true) || obs.radar_extent.iter().any(|&extent| extent > 0.) {
            confidence += 5;
        }
        if map {
            confidence += 10;
        }
        // Without a road edge the lane number is a default, so keep it below the 65 % control gate.
        let raw_confidence = confidence.min(match (valid.contains(&true), map) {
            (false, _) => 60,
            (true, true) => 90,
            (true, false) => 85,
        });

        // Temporal stabilization for sensor fallback:
        // - Commit immediately on first estimate, right after a completed lane change,
        //   or when a hard outer boundary anchor pulls the lane to an edge (safety-conservative veto).
        // - While stopped/crawling (<1.5 m/s), freeze EMA and hold the committed lane/count.
        // - While moving, require SENSOR_DWELL_FRAMES consecutive frames before switching.
        let committed_valid = self.committed_count > 0;
        let hard_edge_veto = committed_valid
            && (((yellow || solid_anchored_side[0]) && raw_lane == 1 && self.committed_lane > 1)
                || (solid_anchored_side[1]
                    && raw_lane == raw_count
                    && self.committed_lane < self.committed_count));
        let stopped = input.car.v_ego.is_finite() && input.car.v_ego < STOP_HOLD_SPEED_MPS;
        if !committed_valid || self.force_commit || hard_edge_veto {
            self.committed_lane = raw_lane;
            self.committed_count = raw_count;
            self.committed_confidence = raw_confidence;
            self.pending = None;
            self.pending_frames = 0;
            self.force_commit = false;
            self.lane = raw_lane;
            self.count = raw_count;
            self.confidence = raw_confidence;
        } else if stopped {
            self.edges = prev_edges;
            self.pending = None;
            self.pending_frames = 0;
            self.lane = self.committed_lane;
            self.count = self.committed_count;
            self.confidence = self.committed_confidence.min(raw_confidence);
        } else if (raw_lane, raw_count) == (self.committed_lane, self.committed_count) {
            self.committed_confidence = raw_confidence;
            self.pending = None;
            self.pending_frames = 0;
            self.lane = raw_lane;
            self.count = raw_count;
            self.confidence = raw_confidence;
        } else {
            let raw_pos = (raw_lane, raw_count);
            if self.pending == Some(raw_pos) {
                self.pending_frames = self
                    .pending_frames
                    .saturating_add(1)
                    .min(SENSOR_DWELL_FRAMES);
            } else {
                self.pending = Some(raw_pos);
                self.pending_frames = 1;
            }
            if self.pending_frames >= SENSOR_DWELL_FRAMES {
                self.committed_lane = raw_lane;
                self.committed_count = raw_count;
                self.committed_confidence = raw_confidence;
                self.pending = None;
                self.pending_frames = 0;
                self.lane = raw_lane;
                self.count = raw_count;
                self.confidence = raw_confidence;
            } else {
                self.lane = self.committed_lane;
                self.count = self.committed_count;
                self.confidence = self.committed_confidence.min(raw_confidence);
            }
        }
    }
    pub fn completed(&mut self, direction: u8) {
        if direction != 1 && direction != 2 {
            return;
        }
        for (s, edge) in self.edges.iter_mut().enumerate() {
            if let Some(v) = edge {
                *v = if usize::from(direction) == s + 1 {
                    (*v - 3.45).max(3.45 * 0.5)
                } else {
                    *v + 3.45
                };
            }
        }
        self.pending = None;
        self.pending_frames = 0;
        self.force_commit = true;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn mismatched_mapped_lane_count_clears_count_and_confidence() {
        let input = Input::default();
        let sides = [SideState::new("left"), SideState::new("right")];
        let mut pos = Position::default();
        let mut road = Road {
            lane: 2,
            count: 3,
            ..Road::default()
        };
        road.guidance.mapped = 2;
        pos.update(&input, &road, [&sides[0], &sides[1]]);
        assert!(!pos.sensor);
        assert_eq!(pos.lane, 2);
        assert_eq!(pos.count, 0);
        assert_eq!(pos.confidence, 0);

        road.lane = 3;
        pos.update(&input, &road, [&sides[0], &sides[1]]);
        assert!(!pos.sensor);
        assert_eq!(pos.lane, 0);
        assert_eq!(pos.count, 0);
        assert_eq!(pos.confidence, 0);

        road.lane = 2;
        road.guidance.mapped = 3;
        pos.update(&input, &road, [&sides[0], &sides[1]]);
        assert!(!pos.sensor);
        assert_eq!(pos.lane, 2);
        assert_eq!(pos.count, 3);
        assert_eq!(pos.confidence, 100);
    }

    struct Case {
        mapped: u8,
        edges: [f64; 2],
        available: [bool; 2],
        lines: [i32; 2],
        blindspot: [bool; 2],
        controlled: bool,
    }

    impl Default for Case {
        fn default() -> Self {
            Self {
                mapped: 0,
                edges: [0.; 2],
                available: [true; 2],
                lines: [0; 2],
                blindspot: [false; 2],
                controlled: true,
            }
        }
    }

    fn sensed(case: &Case) -> Position {
        let mut input = Input::default();
        for s in 0..2 {
            input.model.road_edges[s] = vec![case.edges[s]; 33];
        }
        input.model.lane_line_probs = [0.; 4];
        input.car.left_blindspot = case.blindspot[0];
        input.car.right_blindspot = case.blindspot[1];
        let mut sides = [SideState::new("left"), SideState::new("right")];
        for s in 0..2 {
            sides[s].lane_available = case.available[s];
            sides[s].update_line(case.lines[s]);
        }
        let mut pos = Position::default();
        pos.estimate(
            &input,
            [&sides[0], &sides[1]],
            crate::types::LaneObservation {
                mapped: case.mapped,
                controlled: case.controlled,
                ..Default::default()
            },
        );
        assert!(pos.sensor);
        pos
    }

    #[test]
    fn mapped_count_and_side_evidence_place_the_lane() {
        for (case, expected) in [
            // Rightmost, leftmost and interior lanes of a four-lane road.
            (
                Case {
                    mapped: 4,
                    edges: [5., 1.8],
                    available: [true, false],
                    lines: [0, 11],
                    ..Case::default()
                },
                (4, 4),
            ),
            (
                Case {
                    mapped: 4,
                    edges: [1.9, 5.2],
                    available: [false, true],
                    lines: [11, 0],
                    ..Case::default()
                },
                (1, 4),
            ),
            (
                Case {
                    mapped: 4,
                    edges: [9.5, 5.2],
                    lines: [10, 10],
                    ..Case::default()
                },
                (3, 4),
            ),
            // A car in the blind spot proves another lane; beyond a yellow line it does not.
            (
                Case {
                    mapped: 3,
                    edges: [5.2, 2.],
                    available: [true, false],
                    blindspot: [false, true],
                    ..Case::default()
                },
                (2, 3),
            ),
            (
                Case {
                    mapped: 3,
                    edges: [1.8, 8.5],
                    available: [false, true],
                    lines: [21, 0],
                    blindspot: [true, false],
                    ..Case::default()
                },
                (1, 3),
            ),
            // An outdated two-lane map does not shrink a visible four-lane road.
            (
                Case {
                    mapped: 2,
                    edges: [5.2, 8.8],
                    lines: [10, 10],
                    ..Case::default()
                },
                (2, 4),
            ),
            // The six-lane cap keeps a lane for the car in the right blind spot.
            (
                Case {
                    edges: [19.25, 1.75],
                    available: [true, false],
                    blindspot: [false, true],
                    ..Case::default()
                },
                (5, 6),
            ),
            // A blue line limits the left side only on a freeway.
            (
                Case {
                    edges: [8.8, 1.8],
                    lines: [31, 0],
                    ..Case::default()
                },
                (2, 2),
            ),
            (
                Case {
                    edges: [8.8, 1.8],
                    lines: [31, 0],
                    controlled: false,
                    ..Case::default()
                },
                (3, 3),
            ),
        ] {
            let pos = sensed(&case);
            assert_eq!(
                (pos.lane, pos.count),
                expected,
                "mapped={} lines={:?}",
                case.mapped,
                case.lines
            );
            assert!(pos.confidence >= 65);
        }
    }

    #[test]
    fn map_count_is_not_trusted_without_position_evidence() {
        for (lines, blindspot) in [([11, 0], [false, true]), ([0, 11], [true, false])] {
            let pos = sensed(&Case {
                mapped: 4,
                lines,
                blindspot,
                ..Case::default()
            });
            assert!(pos.confidence < 65);
        }
        let pos = sensed(&Case {
            mapped: 3,
            edges: [5.2; 2],
            available: [false; 2],
            lines: [11; 2],
            ..Case::default()
        });
        assert!(pos.count < 2);
    }

    #[test]
    fn external_lane_count_corroborates_without_stretching_two_edge_width() {
        let run = |ext: u8, edges: [f64; 2], available: [bool; 2], lines: [i32; 2]| {
            let mut input = Input::default();
            for s in 0..2 {
                input.model.road_edges[s] = vec![edges[s]; 33];
            }
            input.model.lane_line_probs = [0.; 4];
            let mut sides = [SideState::new("left"), SideState::new("right")];
            for s in 0..2 {
                sides[s].lane_available = available[s];
                sides[s].update_line(lines[s]);
            }
            let mut pos = Position::default();
            pos.estimate(
                &input,
                [&sides[0], &sides[1]],
                crate::types::LaneObservation {
                    external_lanes: ext,
                    controlled: false,
                    ..Default::default()
                },
            );
            pos
        };
        let matched = run(3, [5.2, 5.2], [true, true], [10, 10]);
        assert_eq!((matched.lane, matched.count, matched.confidence), (2, 3, 75));

        let mismatched = run(5, [9.0, 5.4], [true, true], [10, 10]);
        assert_eq!(
            (mismatched.lane, mismatched.count, mismatched.confidence),
            (3, 4, 65)
        );

        let occluded = run(4, [1.8, 0.0], [false, true], [21, 10]);
        assert_eq!((occluded.lane, occluded.count), (1, 4));
    }

    #[test]
    fn highway_shoulder_dusk_yellow_and_undecided_raw2_handling() {
        assert!(!is_solid_lane_line(0));
        assert!(!is_solid_lane_line(2));
        assert!(!is_solid_lane_line(6));
        assert!(!is_solid_lane_line(10));
        assert!(!is_solid_lane_line(20));
        assert!(is_solid_lane_line(11));
        assert!(is_solid_lane_line(21));

        // Highway right shoulder (4.6 m) with solid outer line -> 2/2, not 2/3.
        let r2 = sensed(&Case {
            edges: [6.4, 4.6],
            lines: [10, 11],
            ..Case::default()
        });
        assert_eq!((r2.lane, r2.count), (2, 2));

        // 4-lane highway rightmost lane with map=4 and shoulder 4.8 m -> 4/4, not 3/4.
        let r4 = sensed(&Case {
            mapped: 4,
            edges: [12.5, 4.8],
            lines: [10, 11],
            ..Case::default()
        });
        assert_eq!((r4.lane, r4.count), (4, 4));

        // Lane 2/4 with ~1.0 m left median clearance (le=6.9 m) -> 2/4, not 3/4.
        let l2 = sensed(&Case {
            mapped: 4,
            edges: [6.9, 9.5],
            lines: [10, 10],
            ..Case::default()
        });
        assert_eq!((l2.lane, l2.count), (2, 4));

        // Non-EV4 highway dusk 20 on left/right -> interior lane 2/3, never false lane 1.
        let dusk20 = sensed(&Case {
            mapped: 3,
            edges: [6.4, 8.0],
            lines: [20, 20],
            ..Case::default()
        });
        assert_eq!((dusk20.lane, dusk20.count), (2, 3));

        // Radar adjacent-lane wide truck at 5.2 m only asserts 1 right lane (keeps map=2).
        let mut input = Input::default();
        input.model.road_edges = [vec![2.9; 33], vec![7.8; 33]];
        let mut sides = [SideState::new("left"), SideState::new("right")];
        sides[0].lane_available = false;
        sides[0].update_line(11);
        sides[1].lane_available = true;
        sides[1].update_line(10);
        let mut pos_rad = Position::default();
        pos_rad.estimate(
            &input,
            [&sides[0], &sides[1]],
            crate::types::LaneObservation {
                mapped: 2,
                controlled: true,
                radar_extent: [0.0, 5.2],
                ..Default::default()
            },
        );
        assert_eq!((pos_rad.lane, pos_rad.count), (1, 2));

        // City undecided raw=2 must not receive +15 solid confidence bonus.
        let raw2 = sensed(&Case {
            edges: [5.2, 5.2],
            lines: [2, 2],
            controlled: false,
            ..Case::default()
        });
        assert_eq!(raw2.confidence, 65);
    }

    #[test]
    fn sensor_temporal_stabilization_dwell_stop_hold_veto_and_completion() {
        let step = |pos: &mut Position,
                    v_ego: f64,
                    edges: [f64; 2],
                    avail: [bool; 2],
                    lines: [i32; 2],
                    mapped: u8,
                    controlled: bool| {
            let mut input = Input::default();
            input.car.v_ego = v_ego;
            for s in 0..2 {
                input.model.road_edges[s] = vec![edges[s]; 33];
            }
            input.model.lane_line_probs = [0.; 4];
            let mut sides = [SideState::new("left"), SideState::new("right")];
            for s in 0..2 {
                sides[s].lane_available = avail[s];
                sides[s].update_line(lines[s]);
            }
            pos.estimate(
                &input,
                [&sides[0], &sides[1]],
                crate::types::LaneObservation {
                    mapped,
                    controlled,
                    ..Default::default()
                },
            );
        };

        // 1. First sensor frame commits immediately (2/3).
        let mut pos = Position::default();
        step(&mut pos, 12.0, [5.2, 5.2], [true, true], [10, 10], 3, false);
        assert_eq!((pos.lane, pos.count, pos.confidence), (2, 3, 75));

        // 2. Short excursion (SENSOR_DWELL_FRAMES - 1 frames) does not switch; returning to raw 2/3 resets dwell.
        for _ in 0..(SENSOR_DWELL_FRAMES - 1) {
            step(&mut pos, 12.0, [5.2, 8.8], [true, true], [10, 10], 4, false);
            assert_eq!((pos.lane, pos.count), (2, 3));
        }
        step(&mut pos, 12.0, [5.2, 5.2], [true, true], [10, 10], 3, false);
        assert_eq!((pos.lane, pos.count), (2, 3));

        // 3. Sustained moving transition commits on exact frame SENSOR_DWELL_FRAMES.
        for _ in 0..(SENSOR_DWELL_FRAMES - 1) {
            step(&mut pos, 12.0, [5.2, 8.8], [true, true], [10, 10], 4, false);
            assert_eq!((pos.lane, pos.count), (2, 3));
        }
        step(&mut pos, 12.0, [5.2, 8.8], [true, true], [10, 10], 4, false);
        assert_eq!((pos.lane, pos.count), (2, 4));

        // 4. Stopped/crawl hold (<1.5 m/s) preserves committed lane/count and freezes EMA.
        let saved_edges = pos.edges;
        for _ in 0..30 {
            step(&mut pos, 0.5, [1.8, 1.8], [false, false], [0, 0], 0, false);
            assert_eq!((pos.lane, pos.count), (2, 4));
        }
        assert_eq!(pos.edges, saved_edges);

        // 5. Missing road edges immediately reduce confidence fail-closed (<= 60).
        step(&mut pos, 12.0, [0.0, 0.0], [false, false], [0, 0], 0, false);
        assert_eq!((pos.lane, pos.count), (2, 4));
        assert!(pos.confidence <= 60);

        // 6. Yellow solid centerline (21) snaps immediately to lane 1 (0-frame safety veto).
        step(&mut pos, 0.5, [1.8, 8.8], [false, true], [21, 10], 0, false);
        assert_eq!(pos.lane, 1);

        // 7. Highway right solid outer edge snaps immediately to last lane (safety veto).
        let mut hwy = Position::default();
        step(&mut hwy, 25.0, [6.4, 8.0], [true, true], [10, 10], 3, true);
        assert_eq!((hwy.lane, hwy.count), (2, 3));
        step(&mut hwy, 25.0, [9.5, 4.6], [true, true], [10, 11], 3, true);
        assert_eq!((hwy.lane, hwy.count), (3, 3));

        // 8. Lane change completion resets dwell lock for immediate next-frame commit.
        let mut lc = Position::default();
        step(&mut lc, 15.0, [5.2, 8.8], [true, true], [10, 10], 4, false);
        assert_eq!((lc.lane, lc.count), (2, 4));
        lc.completed(2);
        step(&mut lc, 15.0, [8.7, 5.3], [true, true], [10, 10], 4, false);
        assert_eq!((lc.lane, lc.count), (3, 4));
    }
}
