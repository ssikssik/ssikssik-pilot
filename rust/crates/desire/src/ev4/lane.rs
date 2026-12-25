use super::Road;
use crate::{side::SideState, types::Input};

#[derive(Default)]
pub(crate) struct Position {
    edges: [Option<f64>; 2],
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
            // Camera and map disagree. Only retain a lane that fits both.
            if obs.mapped != 0 && obs.mapped != obs.count {
                self.lane = if obs.lane <= obs.mapped { obs.lane } else { 0 };
                self.count = 0;
                self.confidence = 0;
                self.edges = [
                    (self.lane != 0).then(|| (f64::from(self.lane) - 0.5) * width),
                    None,
                ];
                return;
            }
            self.lane = obs.lane;
            self.count = obs.count;
            self.confidence = 100;
            self.edges =
                [self.lane - 1, self.count - self.lane].map(|n| Some((f64::from(n) + 0.5) * width));
            return;
        }
        let left = sides[0].lane_line_info_raw;
        let yellow = left / 10 == 2 && !(obs.ev4_controlled && matches!(left, 20 | 25));
        // Only a freeway bus lane bounds the left side.
        let blue = obs.controlled && left / 10 == 3;
        let blindspot = [input.car.left_blindspot, input.car.right_blindspot];
        let solid = sides.map(|s| !matches!(s.lane_line_info_mod, 0 | 5));
        let dashed = sides.map(|s| matches!(s.lane_line_info_raw, 10 | 15 | 30 | 35));
        let available = sides.map(|s| s.lane_available || s.edge_available);
        let mut counts = [0u8; 2];
        let mut minimum = [0u8; 2];
        let mut closed = [false; 2];
        let mut valid = [false; 2];
        for s in 0..2 {
            let yellow = s == 0 && yellow;
            let blue = s == 0 && blue;
            let edge = model.road_edges[s][0].abs();
            valid[s] = (1.0..=22.).contains(&edge);
            let mut raw = if valid[s] {
                edge
            } else if available[s] {
                1.5 * width
            } else {
                0.5 * width
            };
            if yellow {
                raw = 0.5 * width;
            } else if blue {
                raw = raw.min(1.5 * width);
            } else if !available[s] && solid[s] && !blindspot[s] {
                raw = raw.min(0.6 * width);
            }
            let alpha = if yellow || !available[s] && !blindspot[s] {
                0.45
            } else {
                0.18
            };
            let ema = self.edges[s].map_or(raw, |v| alpha * raw + (1. - alpha) * v);
            self.edges[s] = Some(ema);
            // Radar, blind-spot and dashed-line evidence of a neighboring lane.
            if !yellow {
                if available[s] && obs.radar_extent[s] > 0. {
                    minimum[s] = (obs.radar_extent[s] / width)
                        .round_ties_even()
                        .clamp(1., 3.) as u8;
                }
                if blindspot[s] || dashed[s] && available[s] {
                    minimum[s] = minimum[s].max(1);
                }
            }
            closed[s] = yellow || !available[s] && minimum[s] == 0;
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
        if map {
            self.count = map_raw.max(minimum[0] + 1 + minimum[1]).min(6);
            self.lane = match closed {
                [true, _] => 1,
                [_, true] => self.count,
                _ => {
                    // Count from the nearer road edge.
                    let low = 1 + minimum[0];
                    let high = low.max(self.count.saturating_sub(minimum[1]));
                    let from_left =
                        blue || valid[0] && (!valid[1] || self.edges[0] <= self.edges[1]);
                    let lane = if from_left {
                        counts[0] + 1
                    } else {
                        self.count.saturating_sub(counts[1])
                    };
                    lane.clamp(low, high)
                }
            };
        } else {
            self.count = sensor;
            // The six-lane cap keeps the lanes confirmed on the right.
            self.lane = (counts[0] + 1).min(sensor - minimum[1]).max(1);
        }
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
        self.confidence = confidence.min(match (valid.contains(&true), map) {
            (false, _) => 60,
            (true, true) => 90,
            (true, false) => 85,
        });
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
}
