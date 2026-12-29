//! Synthesize a local road-snapped route polyline from Mapbox Streets v8 /
//! Protomaps vector tiles and stock-navi TBT (`vehicle_navi_route.py`), plus
//! mapsd's stock-navi gating and pacing helpers (`mapsd.py`).
use crate::{
    renderer::{mercator, road_level, MapRenderer, MercatorRoad, TileSource, EARTH_CIRCUMFERENCE},
    route::RouteTracker,
    vector_tile::Road,
    Error,
};
use openpilot_navd::position::NavigationPosition;
use serde::{Deserialize, Serialize};
use std::{
    collections::{HashMap, HashSet},
    io,
    path::{Path, PathBuf},
};

pub const GRAPH_RADIUS_M: f64 = 360.0;
pub const SNAP_RADIUS_M: f64 = 2.5;
pub const T_JUNCTION_MIN_END_DIST_M: f64 = 1.0;
pub const MAX_MATCH_DIST_M: f64 = 25.0;
pub const MAX_MATCH_HEADING_DEG: f64 = 55.0;
/// Similar scores on distinct parallel roads do not establish a position.
pub const MATCH_SCORE_MARGIN: f64 = 3.0;
/// Rounded TBT distance cannot distinguish equally plausible nearby branches.
pub const TURN_SCORE_MARGIN: f64 = 10.0;
pub const BACK_TRACE_M: f64 = 75.0;
pub const STRAIGHT_TRACE_M: f64 = 340.0;
/// nav_map covers 192 m ahead of ego; rebuild before the line falls short.
pub const STRAIGHT_CACHE_MIN_AHEAD_M: f64 = 195.0;
pub const STRAIGHT_CACHE_TIMEOUT_S: f64 = 10.0;
pub const STRAIGHT_CACHE_MAX_HEADING_DEG: f64 = 35.0;
pub const POST_TURN_TRACE_M: f64 = 200.0;
pub const TURN_LOOKAHEAD_M: f64 = 225.0;
pub const TURN_FAIL_CLOSED_M: f64 = 175.0;
pub const JUNCTION_EARLY_WINDOW_M: f64 = 50.0;
pub const JUNCTION_LATE_WINDOW_M: f64 = 60.0;
pub const BRANCH_HEADING_LOOKAHEAD_M: f64 = 22.0;
pub const LOCK_TIMEOUT_S: f64 = 12.0;
pub const LOCK_MAX_ROUTE_DIST_M: f64 = 25.0;
pub const LOCK_MAX_PAST_JUNCTION_M: f64 = 45.0;
pub const MIN_ROUTE_LENGTH_M: f64 = 25.0;
pub const TURN_MEASURE_WINDOW_M: f64 = 35.0;
pub const TURN_MEASURE_MIN_DEG: f64 = 5.0;
pub const TURN_MEASURE_MAX_DEG: f64 = 170.0;
const CITY_CURVE_MAX_ALIGNMENT_M: f64 = 15.;
const CITY_CURVE_RETRY_S: f64 = 1.0;
const CITY_CURVE_RETRY_JUNCTION_M: f64 = 5.0;
const CITY_CURVE_MAX_FIX_AGE_S: f64 = 1.5;
const CITY_CURVE_MAX_MATCH_M: f64 = 12.;
const CITY_CURVE_MAX_BEARING_DEG: f64 = 30.;
pub const TURN_MEASURE_RESET_JUMP_M: f64 = 60.0;
/// Matches `carrot_man`'s `TurnStatusReader` and Python `vehicle_navi_route.py`.
pub const TURN_STATUS_PATH: &str = "/dev/shm/carrot_navi_turn.json";
/// Matches `carrot_man`'s `MapRampState` and Python `vehicle_navi_route.py`.
pub const RAMP_STATUS_PATH: &str = "/dev/shm/carrot_navi_ramp.json";
pub const RAMP_CURVE_SAMPLE_M: f64 = 5.0;
pub const RAMP_CURVE_WINDOW_M: f64 = 30.0;
pub const RAMP_CURVE_MAX_RADIUS_M: f64 = 600.0;
pub const RAMP_CURVE_EDGE_MATCH_M: f64 = 8.0;
/// A ramp's diverge kink (~10-20 deg at the junction node) is not a curve.
pub const RAMP_CURVE_MIN_TURN_DEG: f64 = 25.0;
/// ATC needs the city-turn angle even when no consumer wants the nav map image.
pub const TURN_PROBE_INTERVAL_S: f64 = 0.5;

fn road_rank(road: &Road) -> i32 {
    match road.detail.as_str() {
        "motorway" => 6,
        "trunk" => 5,
        "primary" => 4,
        "secondary" | "motorway_link" | "trunk_link" => 3,
        "tertiary" | "primary_link" | "secondary_link" => 2,
        "tertiary_link" | "street" | "street_limited" | "residential" | "unclassified"
        | "living_street" => 1,
        "service" | "driveway" | "parking_aisle" | "alley" | "track" => 0,
        _ => match road.kind.as_str() {
            "highway" => 4,
            "major_road" => 2,
            "minor_road" => 1,
            _ => 0,
        },
    }
}

fn is_minor_detail(detail: &str) -> bool {
    matches!(
        detail,
        "service" | "driveway" | "parking_aisle" | "alley" | "track"
    )
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TurnSpec {
    /// Degrees clockwise (`+right`, `-left`).
    pub min_angle: f64,
    pub max_angle: f64,
    pub ideal_angle: f64,
    pub prefer_link: bool,
    pub uturn: bool,
    pub ordinary_turn: bool,
}

pub fn turn_spec(maneuver_type: &str, maneuver_modifier: &str) -> Option<TurnSpec> {
    let mtype = maneuver_type.trim().to_ascii_lowercase();
    let mmod = maneuver_modifier.trim().to_ascii_lowercase();
    if matches!(
        mtype.as_str(),
        "" | "invalid" | "notification" | "arrive" | "depart" | "continue" | "new name"
    ) {
        return None;
    }
    if mtype == "turn" {
        return match mmod.as_str() {
            "left" => Some(TurnSpec {
                min_angle: -140.0,
                max_angle: -40.0,
                ideal_angle: -90.0,
                prefer_link: false,
                uturn: false,
                ordinary_turn: true,
            }),
            "right" => Some(TurnSpec {
                min_angle: 40.0,
                max_angle: 140.0,
                ideal_angle: 90.0,
                prefer_link: false,
                uturn: false,
                ordinary_turn: true,
            }),
            "sharp left" => Some(TurnSpec {
                min_angle: -160.0,
                max_angle: -70.0,
                ideal_angle: -120.0,
                prefer_link: false,
                uturn: false,
                ordinary_turn: false,
            }),
            "sharp right" => Some(TurnSpec {
                min_angle: 70.0,
                max_angle: 160.0,
                ideal_angle: 120.0,
                prefer_link: false,
                uturn: false,
                ordinary_turn: false,
            }),
            "slight left" => Some(TurnSpec {
                min_angle: -75.0,
                max_angle: -10.0,
                ideal_angle: -30.0,
                prefer_link: false,
                uturn: false,
                ordinary_turn: false,
            }),
            "slight right" => Some(TurnSpec {
                min_angle: 10.0,
                max_angle: 75.0,
                ideal_angle: 30.0,
                prefer_link: false,
                uturn: false,
                ordinary_turn: false,
            }),
            "uturn" => Some(TurnSpec {
                min_angle: 135.0,
                max_angle: 180.0,
                ideal_angle: 180.0,
                prefer_link: false,
                uturn: true,
                ordinary_turn: false,
            }),
            _ => None,
        };
    }
    if mtype == "fork" {
        if mmod.contains("left") {
            return Some(TurnSpec {
                min_angle: -75.0,
                max_angle: -8.0,
                ideal_angle: -30.0,
                prefer_link: false,
                uturn: false,
                ordinary_turn: false,
            });
        }
        if mmod.contains("right") {
            return Some(TurnSpec {
                min_angle: 8.0,
                max_angle: 75.0,
                ideal_angle: 30.0,
                prefer_link: false,
                uturn: false,
                ordinary_turn: false,
            });
        }
        return None;
    }
    if matches!(mtype.as_str(), "off ramp" | "on ramp") {
        if mmod.contains("left") {
            return Some(TurnSpec {
                min_angle: -110.0,
                max_angle: -5.0,
                ideal_angle: -30.0,
                prefer_link: true,
                uturn: false,
                ordinary_turn: false,
            });
        }
        if mmod.contains("right") {
            return Some(TurnSpec {
                min_angle: 5.0,
                max_angle: 110.0,
                ideal_angle: 30.0,
                prefer_link: true,
                uturn: false,
                ordinary_turn: false,
            });
        }
        return Some(TurnSpec {
            min_angle: -110.0,
            max_angle: 110.0,
            ideal_angle: 25.0,
            prefer_link: true,
            uturn: false,
            ordinary_turn: false,
        });
    }
    None
}

/// `+1`/`-1` for a stock-navi city turn to the right/left, `0` otherwise.
pub fn turn_side(maneuver_type: &str, maneuver_modifier: &str) -> i8 {
    if !maneuver_type.trim().eq_ignore_ascii_case("turn") {
        return 0;
    }
    let mmod = maneuver_modifier.trim().to_ascii_lowercase();
    if mmod.contains("uturn") {
        return 0;
    }
    if mmod.contains("right") {
        1
    } else if mmod.contains("left") {
        -1
    } else {
        0
    }
}

/// Signed clockwise angle from heading `a` to heading `b` in `[-180, 180)`.
pub fn angle_diff_deg(a: f64, b: f64) -> f64 {
    (b - a + 180.0).rem_euclid(360.0) - 180.0
}

pub fn segment_heading_deg(p0: [f64; 2], p1: [f64; 2]) -> f64 {
    let (dx, dy) = (p1[0] - p0[0], p1[1] - p0[1]);
    dx.atan2(dy).to_degrees().rem_euclid(360.0)
}

pub fn mercator_to_enu(points: &[[f64; 2]], origin_merc: [f64; 2], scale: f64) -> Vec<[f64; 2]> {
    points
        .iter()
        .map(|p| {
            let dx = (p[0] - origin_merc[0] + 0.5).rem_euclid(1.0) - 0.5;
            let dy = p[1] - origin_merc[1];
            [dx * scale, -dy * scale]
        })
        .collect()
}

pub fn enu_to_lonlat(points_enu: &[[f64; 2]], origin_merc: [f64; 2], scale: f64) -> Vec<[f64; 2]> {
    points_enu
        .iter()
        .map(|p| {
            let mx = (origin_merc[0] + p[0] / scale).rem_euclid(1.0);
            let my = origin_merc[1] - p[1] / scale;
            let lon = mx * 360.0 - 180.0;
            let lat = (std::f64::consts::PI * (1.0 - 2.0 * my))
                .sinh()
                .atan()
                .to_degrees();
            [lon, lat]
        })
        .collect()
}

#[derive(Clone, Debug)]
struct Edge {
    idx: usize,
    u: usize,
    v: usize,
    p0: [f64; 2],
    p1: [f64; 2],
    length: f64,
    heading: f64,
    level: i8,
    rank: i32,
    is_link: bool,
    is_minor: bool,
    reverse_idx: Option<usize>,
    polyline: usize,
}

#[derive(Clone, Copy)]
struct CityCurve {
    branch: usize,
    entry: f64,
    radius: f64,
    incoming_heading: f64,
}

struct FilteredRoad {
    points: Vec<[f64; 2]>,
    level: i8,
    rank: i32,
    is_link: bool,
    is_minor: bool,
    oneway: i8,
}

/// Directed road graph on the local tangent plane around ego.
struct LocalRoadGraph {
    node_pos: Vec<[f64; 2]>,
    edges: Vec<Edge>,
    outgoing: Vec<Vec<usize>>,
    incoming: Vec<Vec<usize>>,
    turn_candidates: bool,
}

impl LocalRoadGraph {
    fn new(polylines: &[(Vec<[f64; 2]>, Road)]) -> Self {
        let mut graph = Self {
            node_pos: Vec::new(),
            edges: Vec::new(),
            outgoing: Vec::new(),
            incoming: Vec::new(),
            turn_candidates: false,
        };
        graph.build(polylines);
        graph
    }

    fn get_node(
        &mut self,
        grid: &mut HashMap<(i8, i64, i64), Vec<usize>>,
        pt: [f64; 2],
        lvl: i8,
    ) -> usize {
        let gx = (pt[0] / SNAP_RADIUS_M).floor() as i64;
        let gy = (pt[1] / SNAP_RADIUS_M).floor() as i64;
        let mut best_id: Option<usize> = None;
        let mut best_d2 = SNAP_RADIUS_M * SNAP_RADIUS_M;
        for dx in -1..=1 {
            for dy in -1..=1 {
                if let Some(bucket) = grid.get(&(lvl, gx + dx, gy + dy)) {
                    for &nid in bucket {
                        let pos = self.node_pos[nid];
                        let d2 = (pos[0] - pt[0]).powi(2) + (pos[1] - pt[1]).powi(2);
                        if d2 <= best_d2 {
                            best_d2 = d2;
                            best_id = Some(nid);
                        }
                    }
                }
            }
        }
        if let Some(nid) = best_id {
            return nid;
        }
        let nid = self.node_pos.len();
        self.node_pos.push(pt);
        self.outgoing.push(Vec::new());
        self.incoming.push(Vec::new());
        grid.entry((lvl, gx, gy)).or_default().push(nid);
        nid
    }

    fn build(&mut self, polylines: &[(Vec<[f64; 2]>, Road)]) {
        let mut filtered: Vec<FilteredRoad> = Vec::new();
        let mut endpoints_by_level: HashMap<i8, Vec<[f64; 2]>> = HashMap::new();

        for (pts, road) in polylines {
            if pts.len() < 2 {
                continue;
            }
            let (mut min_x, mut max_x) = (f64::INFINITY, f64::NEG_INFINITY);
            let (mut min_y, mut max_y) = (f64::INFINITY, f64::NEG_INFINITY);
            for p in pts {
                min_x = min_x.min(p[0]);
                max_x = max_x.max(p[0]);
                min_y = min_y.min(p[1]);
                max_y = max_y.max(p[1]);
            }
            if max_x < -GRAPH_RADIUS_M
                || min_x > GRAPH_RADIUS_M
                || max_y < -GRAPH_RADIUS_M
                || min_y > GRAPH_RADIUS_M
            {
                continue;
            }
            let mut clean = Vec::with_capacity(pts.len());
            clean.push(pts[0]);
            for w in pts.windows(2) {
                let d = (w[1][0] - w[0][0]).hypot(w[1][1] - w[0][1]);
                if d > 0.25 {
                    clean.push(w[1]);
                }
            }
            if clean.len() < 2 {
                continue;
            }
            let lvl = road_level(road);
            let rank = road_rank(road);
            let is_link = road.detail.ends_with("_link");
            let is_minor = is_minor_detail(&road.detail);
            let eps = endpoints_by_level.entry(lvl).or_default();
            eps.push(clean[0]);
            eps.push(*clean.last().expect("at least 2 points"));
            filtered.push(FilteredRoad {
                points: clean,
                level: lvl,
                rank,
                is_link,
                is_minor,
                oneway: road.oneway,
            });
        }

        if filtered.is_empty() {
            return;
        }

        // Split polylines at T-junctions where another same-level road's endpoint
        // touches an interior segment.
        let mut split_polylines: Vec<FilteredRoad> = Vec::with_capacity(filtered.len());
        for mut road in filtered {
            if let Some(eps) = endpoints_by_level.get(&road.level).filter(|e| e.len() > 2) {
                let mut new_pts = Vec::with_capacity(road.points.len());
                new_pts.push(road.points[0]);
                for w in road.points.windows(2) {
                    let (a, b) = (w[0], w[1]);
                    let ab = [b[0] - a[0], b[1] - a[1]];
                    let seg_len2 = ab[0] * ab[0] + ab[1] * ab[1];
                    if seg_len2 > 4.0 {
                        let seg_len = seg_len2.sqrt();
                        let xmin = a[0].min(b[0]) - SNAP_RADIUS_M;
                        let xmax = a[0].max(b[0]) + SNAP_RADIUS_M;
                        let ymin = a[1].min(b[1]) - SNAP_RADIUS_M;
                        let ymax = a[1].max(b[1]) + SNAP_RADIUS_M;
                        let mut splits = Vec::new();
                        for &c in eps {
                            if !(xmin..=xmax).contains(&c[0]) || !(ymin..=ymax).contains(&c[1]) {
                                continue;
                            }
                            let t = ((c[0] - a[0]) * ab[0] + (c[1] - a[1]) * ab[1]) / seg_len2;
                            let proj = [a[0] + t * ab[0], a[1] + t * ab[1]];
                            let perp = (c[0] - proj[0]).hypot(c[1] - proj[1]);
                            let along = t * seg_len;
                            if perp <= SNAP_RADIUS_M
                                && (T_JUNCTION_MIN_END_DIST_M
                                    ..=seg_len - T_JUNCTION_MIN_END_DIST_M)
                                    .contains(&along)
                            {
                                splits.push(t);
                            }
                        }
                        if !splits.is_empty() {
                            splits.sort_by(f64::total_cmp);
                            let mut last_t = 0.0;
                            for tv in splits {
                                if (tv - last_t) * seg_len >= 1.0 {
                                    new_pts.push([a[0] + tv * ab[0], a[1] + tv * ab[1]]);
                                    last_t = tv;
                                }
                            }
                        }
                    }
                    new_pts.push(b);
                }
                road.points = new_pts;
            }
            split_polylines.push(road);
        }

        // Spatial grid node clustering on same level.
        let mut grid: HashMap<(i8, i64, i64), Vec<usize>> = HashMap::new();
        let mut seen_directed: HashSet<(usize, usize)> = HashSet::new();
        for (line_id, road) in split_polylines.iter().enumerate() {
            let node_ids: Vec<usize> = road
                .points
                .iter()
                .map(|&pt| self.get_node(&mut grid, pt, road.level))
                .collect();
            let allow_fwd = road.oneway >= 0;
            let allow_rev = road.oneway <= 0;
            for w in node_ids.windows(2) {
                let (u, v) = (w[0], w[1]);
                if u == v {
                    continue;
                }
                let (p0, p1) = (self.node_pos[u], self.node_pos[v]);
                let length = (p1[0] - p0[0]).hypot(p1[1] - p0[1]);
                if length < 0.25 {
                    continue;
                }
                let mut fwd_idx: Option<usize> = None;
                if allow_fwd && seen_directed.insert((u, v)) {
                    let idx = self.edges.len();
                    self.edges.push(Edge {
                        idx,
                        u,
                        v,
                        p0,
                        p1,
                        length,
                        heading: segment_heading_deg(p0, p1),
                        level: road.level,
                        rank: road.rank,
                        is_link: road.is_link,
                        is_minor: road.is_minor,
                        reverse_idx: None,
                        polyline: line_id,
                    });
                    self.outgoing[u].push(idx);
                    self.incoming[v].push(idx);
                    fwd_idx = Some(idx);
                }
                if allow_rev && seen_directed.insert((v, u)) {
                    let rev_idx = self.edges.len();
                    self.edges.push(Edge {
                        idx: rev_idx,
                        u: v,
                        v: u,
                        p0: p1,
                        p1: p0,
                        length,
                        heading: segment_heading_deg(p1, p0),
                        level: road.level,
                        rank: road.rank,
                        is_link: road.is_link,
                        is_minor: road.is_minor,
                        reverse_idx: fwd_idx,
                        polyline: line_id,
                    });
                    self.outgoing[v].push(rev_idx);
                    self.incoming[u].push(rev_idx);
                    if let Some(fidx) = fwd_idx {
                        self.edges[fidx].reverse_idx = Some(rev_idx);
                    }
                }
            }
        }
    }

    fn same_road_edges(&self, start_idx: usize, max_dist: f64) -> HashSet<usize> {
        let mut same = HashSet::from([start_idx]);
        let start = &self.edges[start_idx];
        let (start_rank, start_is_link, start_is_minor) =
            (start.rank, start.is_link, start.is_minor);
        for forward in [true, false] {
            let mut cur = start_idx;
            let mut dist = 0.0;
            while dist < max_dist {
                let node = if forward {
                    self.edges[cur].v
                } else {
                    self.edges[cur].u
                };
                // Only collapse unbranched vertices. A straight-looking exit or merge
                // is still a competing match, even when it shares the nearest node.
                let mut neighbors = HashSet::new();
                for &i in &self.outgoing[node] {
                    neighbors.insert(self.edges[i].v);
                }
                for &i in &self.incoming[node] {
                    neighbors.insert(self.edges[i].u);
                }
                if neighbors.len() != 2 {
                    break;
                }
                let nxt = if forward {
                    self.straightest_next(cur, 55.0, Some(&same))
                } else {
                    self.straightest_prev(cur, 55.0, Some(&same))
                };
                let Some(nxt_idx) = nxt else {
                    break;
                };
                let nxt_e = &self.edges[nxt_idx];
                if nxt_e.rank != start_rank
                    || nxt_e.is_link != start_is_link
                    || nxt_e.is_minor != start_is_minor
                {
                    break;
                }
                same.insert(nxt_idx);
                dist += nxt_e.length;
                cur = nxt_idx;
            }
        }
        same
    }

    fn match_ego(&self, bearing_deg: f64) -> Option<(usize, f64, [f64; 2])> {
        let mut best: Option<(usize, f64, [f64; 2])> = None;
        let mut best_cost = f64::INFINITY;
        let mut candidates: Vec<(usize, f64, [f64; 2])> = Vec::new();
        for e in &self.edges {
            let ab = [e.p1[0] - e.p0[0], e.p1[1] - e.p0[1]];
            let len2 = (e.length * e.length).max(1e-12);
            let t = (-(e.p0[0] * ab[0] + e.p0[1] * ab[1]) / len2).clamp(0.0, 1.0);
            let proj = [e.p0[0] + t * ab[0], e.p0[1] + t * ab[1]];
            let dist = proj[0].hypot(proj[1]);
            if dist > MAX_MATCH_DIST_M {
                continue;
            }
            let hdg_err = angle_diff_deg(bearing_deg, e.heading).abs();
            if hdg_err > MAX_MATCH_HEADING_DEG {
                continue;
            }
            let cost =
                dist + 0.35 * hdg_err - 0.6 * f64::from(e.rank) + if e.is_minor { 6.0 } else { 0.0 };
            candidates.push((e.idx, cost, proj));
            if cost < best_cost {
                best_cost = cost;
                best = Some((e.idx, t, proj));
            }
        }
        if let Some((best_idx, _, best_proj)) = best {
            let same_road = self.same_road_edges(best_idx, MAX_MATCH_DIST_M);
            if candidates.iter().any(|&(eid, cost, proj)| {
                !same_road.contains(&eid)
                    && cost <= best_cost + MATCH_SCORE_MARGIN
                    && (proj[0] - best_proj[0]).hypot(proj[1] - best_proj[1]) > SNAP_RADIUS_M
            }) {
                return None;
            }
        }
        best
    }

    fn branch_heading(&self, start_idx: usize, max_dist: f64) -> f64 {
        let start = &self.edges[start_idx];
        let origin = start.p0;
        let mut cur = start_idx;
        let mut dist = start.length;
        let mut end_pt = start.p1;
        let mut visited = HashSet::from([cur]);
        while dist < max_dist {
            let Some(nxt_idx) = self.straightest_next(cur, 45.0, Some(&visited)) else {
                break;
            };
            visited.insert(nxt_idx);
            let nxt = &self.edges[nxt_idx];
            dist += nxt.length;
            end_pt = nxt.p1;
            cur = nxt_idx;
        }
        if (end_pt[0] - origin[0]).hypot(end_pt[1] - origin[1]) < 1.0 {
            start.heading
        } else {
            segment_heading_deg(origin, end_pt)
        }
    }

    fn straightest_next(
        &self,
        edge_idx: usize,
        max_angle: f64,
        visited: Option<&HashSet<usize>>,
    ) -> Option<usize> {
        let edge = &self.edges[edge_idx];
        let mut best: Option<usize> = None;
        let mut best_cost = f64::INFINITY;
        for &eid in &self.outgoing[edge.v] {
            if Some(eid) == edge.reverse_idx || visited.is_some_and(|v| v.contains(&eid)) {
                continue;
            }
            let cand = &self.edges[eid];
            let da = angle_diff_deg(edge.heading, cand.heading).abs();
            if da > max_angle {
                continue;
            }
            let rank_penalty = f64::from((cand.rank - edge.rank).abs()) * 4.0;
            let minor_penalty = if cand.is_minor && !edge.is_minor {
                18.0
            } else {
                0.0
            };
            let link_penalty = if cand.is_link && !edge.is_link {
                12.0
            } else {
                0.0
            };
            let cost = da + rank_penalty + minor_penalty + link_penalty;
            if cost < best_cost {
                best_cost = cost;
                best = Some(eid);
            }
        }
        best
    }

    fn straightest_prev(
        &self,
        edge_idx: usize,
        max_angle: f64,
        visited: Option<&HashSet<usize>>,
    ) -> Option<usize> {
        let edge = &self.edges[edge_idx];
        let mut best: Option<usize> = None;
        let mut best_cost = f64::INFINITY;
        for &eid in &self.incoming[edge.u] {
            if Some(eid) == edge.reverse_idx || visited.is_some_and(|v| v.contains(&eid)) {
                continue;
            }
            let cand = &self.edges[eid];
            let da = angle_diff_deg(cand.heading, edge.heading).abs();
            if da > max_angle {
                continue;
            }
            let cost = da
                + f64::from((cand.rank - edge.rank).abs()) * 4.0
                + if cand.is_minor && !edge.is_minor {
                    18.0
                } else {
                    0.0
                };
            if cost < best_cost {
                best_cost = cost;
                best = Some(eid);
            }
        }
        best
    }

    fn trace_backward(&self, start_idx: usize, t_ego: f64, target_dist: f64) -> Vec<[f64; 2]> {
        let start = &self.edges[start_idx];
        let mut pts = Vec::new();
        let mut traveled = t_ego * start.length;
        if traveled > 0.5 {
            pts.push(start.p0);
        }
        let mut cur = start_idx;
        let mut visited = HashSet::from([cur]);
        while traveled < target_dist {
            let Some(prev_idx) = self.straightest_prev(cur, 55.0, Some(&visited)) else {
                break;
            };
            visited.insert(prev_idx);
            let prev = &self.edges[prev_idx];
            traveled += prev.length;
            pts.push(prev.p0);
            cur = prev_idx;
        }
        pts.reverse();
        pts
    }

    fn trace_straight(
        &self,
        start_idx: usize,
        start_pt: [f64; 2],
        initial_remaining: f64,
        target_dist: f64,
        clip_end: bool,
    ) -> Vec<[f64; 2]> {
        let start = &self.edges[start_idx];
        if clip_end && target_dist < initial_remaining {
            let frac = target_dist / initial_remaining;
            return vec![
                start_pt,
                [
                    start_pt[0] + (start.p1[0] - start_pt[0]) * frac,
                    start_pt[1] + (start.p1[1] - start_pt[1]) * frac,
                ],
            ];
        }
        let mut pts = vec![start_pt, start.p1];
        let mut traveled = initial_remaining;
        let mut cur = start_idx;
        let mut visited = HashSet::from([cur]);
        while traveled < target_dist {
            let Some(nxt_idx) = self.straightest_next(cur, 55.0, Some(&visited)) else {
                break;
            };
            let nxt = &self.edges[nxt_idx];
            if clip_end && traveled + nxt.length > target_dist {
                let frac = (target_dist - traveled) / nxt.length;
                pts.push([
                    nxt.p0[0] + (nxt.p1[0] - nxt.p0[0]) * frac,
                    nxt.p0[1] + (nxt.p1[1] - nxt.p0[1]) * frac,
                ]);
                break;
            }
            visited.insert(nxt_idx);
            pts.push(nxt.p1);
            traveled += nxt.length;
            cur = nxt_idx;
        }
        pts
    }

    fn isolated_street(&self, edge_idx: usize, projection: [f64; 2], distance: f64) -> bool {
        let edge = &self.edges[edge_idx];
        // Only a plain, unbranched surface street can report missing geometry.
        // Any nearby second road (including one-way or grade-separated) vetoes it.
        if edge.rank != 1
            || edge.is_minor
            || edge.is_link
            || edge.level != 0
            || projection[0].hypot(projection[1]) > 5.0
        {
            return false;
        }
        // A bend already explained by the mapped street is not a new branch.
        for other in &self.edges {
            let delta = [other.p1[0] - other.p0[0], other.p1[1] - other.p0[1]];
            let t = (-(other.p0[0] * delta[0] + other.p0[1] * delta[1])
                / (other.length * other.length))
                .clamp(0.0, 1.0);
            let closest = [other.p0[0] + t * delta[0], other.p0[1] + t * delta[1]];
            if closest[0].hypot(closest[1]) > distance + 20.0 {
                continue;
            }
            if other.polyline != edge.polyline {
                return false;
            }
            let angle = angle_diff_deg(edge.heading, other.heading).abs();
            if angle.min(180.0 - angle) > 20.0 {
                return false;
            }
        }
        true
    }

    fn through_bend(&self, edge_idx: usize, visited: &HashSet<usize>) -> Option<usize> {
        // A sharp shape point may precede the announced junction. Require a single
        // continuation of the same tile line, with no other approach or exit.
        let edge = &self.edges[edge_idx];
        let exits: Vec<usize> = self.outgoing[edge.v]
            .iter()
            .copied()
            .filter(|&i| self.edges[i].v != edge.u)
            .collect();
        if exits.len() != 1 {
            return None;
        }
        let nxt_idx = exits[0];
        let nxt = &self.edges[nxt_idx];
        if nxt.polyline != edge.polyline
            || visited.contains(&nxt_idx)
            || angle_diff_deg(edge.heading, nxt.heading).abs() > 80.0
            || self.incoming[edge.v]
                .iter()
                .any(|&i| self.edges[i].u != edge.u && self.edges[i].u != nxt.v)
        {
            return None;
        }
        Some(nxt_idx)
    }

    fn trace_with_turn(
        &mut self,
        start_idx: usize,
        start_pt: [f64; 2],
        initial_remaining: f64,
        spec: TurnSpec,
        maneuver_dist: f64,
    ) -> Option<(Vec<[f64; 2]>, [f64; 2], usize)> {
        let search_min = (-5.0_f64).max(maneuver_dist - JUNCTION_EARLY_WINDOW_M);
        let search_max = (35.0_f64).max(maneuver_dist + JUNCTION_LATE_WINDOW_M);
        let walk_limit = (STRAIGHT_TRACE_M + 40.0).min((search_max + 20.0).max(120.0));

        let mut prefix_pts = vec![start_pt];
        let mut cur_idx = start_idx;
        let mut dist_to_v = initial_remaining;
        let mut visited = HashSet::from([cur_idx]);

        let mut best_score = f64::INFINITY;
        let mut through_bend = false;
        let mut best_choice: Option<(Vec<[f64; 2]>, usize, [f64; 2])> = None;
        let mut candidates: Vec<(f64, usize)> = Vec::new();

        loop {
            let cur = &self.edges[cur_idx];
            prefix_pts.push(cur.p1);
            // Beyond a sharp bend, another shape point alone is not evidence of a junction.
            let has_branch = !through_bend
                || self.outgoing[cur.v]
                    .iter()
                    .filter(|&&i| self.edges[i].v != cur.u)
                    .count()
                    >= 2;
            if (search_min..=search_max).contains(&dist_to_v) && has_branch {
                for &eid in &self.outgoing[cur.v] {
                    if Some(eid) == cur.reverse_idx && !spec.uturn {
                        continue;
                    }
                    let cand = &self.edges[eid];
                    let out_hdg = if spec.uturn {
                        cand.heading
                    } else {
                        self.branch_heading(eid, BRANCH_HEADING_LOOKAHEAD_M)
                    };
                    let turn_ang = angle_diff_deg(cur.heading, out_hdg);
                    let ang_err = if spec.uturn {
                        if turn_ang.abs() < spec.min_angle {
                            continue;
                        }
                        (180.0 - turn_ang.abs()).abs()
                    } else {
                        if !(spec.min_angle..=spec.max_angle).contains(&turn_ang) {
                            continue;
                        }
                        (turn_ang - spec.ideal_angle).abs()
                    };
                    let dist_err = (dist_to_v - maneuver_dist).abs();
                    let mut class_adj = 0.0;
                    if spec.prefer_link && cand.is_link {
                        class_adj -= 20.0;
                    }
                    if cand.is_minor && !cur.is_minor {
                        class_adj += 25.0;
                    }
                    if !spec.prefer_link && !cand.is_minor {
                        class_adj -= f64::from(cand.rank.min(4)) * 2.0;
                    }
                    let score = dist_err + 0.55 * ang_err + class_adj;
                    candidates.push((score, eid));
                    if score < best_score {
                        best_score = score;
                        best_choice = Some((prefix_pts.clone(), eid, cur.p1));
                    }
                }
            }

            if dist_to_v >= walk_limit {
                break;
            }
            let mut nxt = self.straightest_next(cur_idx, 55.0, Some(&visited));
            if nxt.is_none() && spec.ordinary_turn && dist_to_v < maneuver_dist {
                nxt = self.through_bend(cur_idx, &visited);
                through_bend = true;
            }
            let Some(nxt_idx) = nxt else {
                break;
            };
            visited.insert(nxt_idx);
            dist_to_v += self.edges[nxt_idx].length;
            cur_idx = nxt_idx;
        }

        self.turn_candidates = !candidates.is_empty();
        let (mut chosen_prefix, branch_idx, junction_pt) = best_choice?;
        if candidates
            .iter()
            .any(|&(score, idx)| idx != branch_idx && score <= best_score + TURN_SCORE_MARGIN)
        {
            return None;
        }
        let branch = &self.edges[branch_idx];
        let post_pts =
            self.trace_straight(branch_idx, branch.p0, branch.length, POST_TURN_TRACE_M, false);
        chosen_prefix.extend_from_slice(&post_pts[1..]);
        Some((chosen_prefix, junction_pt, branch_idx))
    }

    fn link_at(&self, pt: [f64; 2]) -> bool {
        let mut best: Option<usize> = None;
        let mut best_d = RAMP_CURVE_EDGE_MATCH_M;
        for e in &self.edges {
            let ab = [e.p1[0] - e.p0[0], e.p1[1] - e.p0[1]];
            let len2 = (e.length * e.length).max(1e-12);
            let t = (((pt[0] - e.p0[0]) * ab[0] + (pt[1] - e.p0[1]) * ab[1]) / len2).clamp(0.0, 1.0);
            let proj = [e.p0[0] + t * ab[0], e.p0[1] + t * ab[1]];
            let dist = (pt[0] - proj[0]).hypot(pt[1] - proj[1]);
            if dist <= best_d {
                best = Some(e.idx);
                best_d = dist;
            }
        }
        best.is_some_and(|i| self.edges[i].is_link)
    }

    // Three actual map points define a circle. Verify both independent tangents
    // and only tighten the speed. Never split a sharp corner to create a radius.
    fn short_city_radius(
        chords: &[(f64, f64)],
        incoming: &Edge,
        outgoing: f64,
        side: f64,
    ) -> Option<f64> {
        let &[(a, first), (b, last)] = chords else {
            return None;
        };
        let bend = side * angle_diff_deg(first, last);
        let entry = side * angle_diff_deg(incoming.heading, first);
        let exit = side * angle_diff_deg(last, outgoing);
        if a.min(b).min(incoming.length) < 6.
            || !(10. ..=76.).contains(&bend)
            || !(4. ..=38.).contains(&entry)
            || !(4. ..=38.).contains(&exit)
            || (entry + exit - bend).abs() > 5.
        {
            return None;
        }
        let angle = bend.to_radians();
        let radius = (a * a + b * b + 2. * a * b * angle.cos()).sqrt() / (2. * angle.sin());
        ((5. ..=20.).contains(&radius)
            && (2. * radius * entry.to_radians().sin() - a).abs() <= 0.15 * a
            && (2. * radius * exit.to_radians().sin() - b).abs() <= 0.15 * b)
            .then_some(radius)
    }

    /// Tightest sustained curvature on the first unbranched arc of a city turn.
    fn city_curve_radius(
        &self,
        incoming: &Edge,
        branch: &Edge,
        side: f64,
        spec: TurnSpec,
        min_chord: f64,
    ) -> Option<f64> {
        if incoming.is_minor || incoming.is_link || incoming.rank >= 5 {
            return None;
        }
        // Resampling a single junction corner would manufacture a radius.
        let mut cur = branch;
        let mut origin = branch.p0;
        let mut visited = HashSet::new();
        let mut chords: Vec<(f64, f64)> = Vec::new();
        let mut length = 0.;
        let mut tighten_only = false;
        let mut short = None;
        let mut exit_heading = incoming.heading;
        while length < 120.
            && visited.insert(cur.idx)
            && !(cur.is_minor || cur.is_link || cur.rank >= 5)
        {
            length += cur.length;
            let chord = (cur.p1[0] - origin[0]).hypot(cur.p1[1] - origin[1]);
            let heading = segment_heading_deg(origin, cur.p1);
            if chord > 20. {
                // Require two original edges and the exit tangent. Skipping a
                // vertex can hide a reversal or a tighter result from the 3 m pass.
                if chords.len() == 2 && visited.len() == 3 && cur.length > 20. && origin == cur.p0 {
                    if let Some(r) = Self::short_city_radius(&chords, incoming, heading, side) {
                        short = Some(r);
                        exit_heading = heading;
                        tighten_only = true;
                    }
                }
                // The tangent itself never contributes to a measured arc length.
                if !chords.is_empty() && angle_diff_deg(exit_heading, heading).abs() <= 15. {
                    exit_heading = heading;
                }
                break;
            }
            if chord >= min_chord {
                let bend = side * angle_diff_deg(exit_heading, heading);
                if chords.is_empty() {
                    if !(-5. ..=38.).contains(&bend) {
                        return None;
                    }
                    tighten_only = bend > 25.;
                } else if bend < -5. {
                    // An opposing bend must not erase the preceding tight arc.
                    tighten_only = true;
                    break;
                } else if bend > 80. {
                    return None;
                } else if bend > 60. {
                    tighten_only = true;
                }
                chords.push((chord, heading));
                exit_heading = heading;
                origin = cur.p1;
            }
            let mut exits = self.outgoing[cur.v]
                .iter()
                .map(|&id| &self.edges[id])
                .filter(|e| e.v != cur.u);
            match (exits.next(), exits.next()) {
                (Some(only), None) => cur = only,
                _ => break,
            }
        }
        let mut radius = short.unwrap_or(f64::INFINITY);
        for (i, span) in chords.windows(3).enumerate() {
            // Midpoint spacing / signed heading change, supported by two consecutive bends.
            let (a, b, c) = (span[0], span[1], span[2]);
            let first = side * angle_diff_deg(a.1, b.1);
            let second = side * angle_diff_deg(b.1, c.1);
            if first.min(second) >= 3. && first + second >= 10. {
                radius = radius.min((0.5 * a.0 + b.0 + 0.5 * c.0) / (first + second).to_radians());
            } else if i >= 1 && !radius.is_finite() {
                return None;
            }
        }
        // Clock-face labels can understate the full deflection. Require the exact
        // turn class for any relaxation, and always reject U-turns.
        let angle = angle_diff_deg(incoming.heading, exit_heading);
        if !(5. ..=150.).contains(&radius) || !(10. ..=160.).contains(&(angle * side)) {
            return None;
        }
        if tighten_only || !(spec.min_angle..=spec.max_angle).contains(&angle) {
            return (radius < 25. && angle * side >= 25.).then_some(radius);
        }
        Some(radius)
    }

    fn measure_city_turn(
        &self,
        start_idx: usize,
        initial_remaining: f64,
        maneuver_dist: f64,
        side: i8,
        spec: Option<TurnSpec>,
    ) -> (Option<f64>, Option<CityCurve>, Option<usize>) {
        let mut candidates = Vec::new();
        let lo = maneuver_dist - TURN_MEASURE_WINDOW_M;
        let hi = maneuver_dist + TURN_MEASURE_WINDOW_M;
        let mut cur_idx = start_idx;
        let mut dist_to_v = initial_remaining;
        let mut visited = HashSet::from([cur_idx]);
        let mut best: Option<f64> = None;
        loop {
            let cur = &self.edges[cur_idx];
            if (lo..=hi).contains(&dist_to_v) {
                let outs: Vec<usize> = self.outgoing[cur.v]
                    .iter()
                    .copied()
                    .filter(|&eid| Some(eid) != cur.reverse_idx)
                    .collect();
                if outs.len() >= 2 {
                    for eid in outs {
                        let cand = &self.edges[eid];
                        if cand.is_minor && !cur.is_minor {
                            continue;
                        }
                        let ang = angle_diff_deg(
                            cur.heading,
                            self.branch_heading(eid, BRANCH_HEADING_LOOKAHEAD_M),
                        ) * f64::from(side);
                        if (TURN_MEASURE_MIN_DEG..=TURN_MEASURE_MAX_DEG).contains(&ang) {
                            best = Some(best.map_or(ang, |prev| prev.max(ang)));
                            candidates.push((cur, cand, dist_to_v));
                        }
                    }
                }
            }
            if dist_to_v >= hi {
                break;
            }
            let Some(nxt_idx) = self.straightest_next(cur_idx, 55.0, Some(&visited)) else {
                break;
            };
            visited.insert(nxt_idx);
            dist_to_v += self.edges[nxt_idx].length;
            cur_idx = nxt_idx;
        }
        if let ([(incoming, branch, entry)], Some(spec)) = (candidates.as_slice(), spec) {
            // The caller checks the entry against the instruction before publishing it.
            if maneuver_dist > 0. && maneuver_dist <= TURN_LOOKAHEAD_M {
                // Short chords preserve compact turns. Quantization must never relax ATC.
                let measure =
                    |span| self.city_curve_radius(incoming, branch, f64::from(side), spec, span);
                if let Some(radius) = measure(6.).or_else(|| measure(3.).filter(|&r| r <= 20.)) {
                    return (
                        best,
                        Some(CityCurve {
                            branch: branch.idx,
                            entry: *entry,
                            radius,
                            incoming_heading: incoming.heading,
                        }),
                        Some(branch.idx),
                    );
                }
                return (best, None, Some(branch.idx));
            }
        }
        (best, None, None)
    }
}

fn interp_1d(x: f64, xp: &[f64], fp: &[f64]) -> f64 {
    if x <= xp[0] {
        return fp[0];
    }
    let last = xp.len() - 1;
    if x >= xp[last] {
        return fp[last];
    }
    let idx = xp.partition_point(|&v| v <= x);
    let t = (x - xp[idx - 1]) / (xp[idx] - xp[idx - 1]);
    fp[idx - 1] + t * (fp[idx] - fp[idx - 1])
}

/// Curve apexes `(arc_length_m, radius_m, enu_point)` with radius below `RAMP_CURVE_MAX_RADIUS_M`.
pub fn route_curves(route_enu: &[[f64; 2]]) -> Vec<(f64, f64, [f64; 2])> {
    if route_enu.len() < 2 {
        return Vec::new();
    }
    let mut cum = Vec::with_capacity(route_enu.len());
    cum.push(0.0);
    for w in route_enu.windows(2) {
        let seg = (w[1][0] - w[0][0]).hypot(w[1][1] - w[0][1]);
        cum.push(cum[cum.len() - 1] + seg);
    }
    let total = *cum.last().expect("at least 2 points");
    if total < RAMP_CURVE_WINDOW_M + RAMP_CURVE_SAMPLE_M {
        return Vec::new();
    }
    let mut s = Vec::new();
    let mut k = 0usize;
    loop {
        let sv = k as f64 * RAMP_CURVE_SAMPLE_M;
        if sv >= total {
            break;
        }
        s.push(sv);
        k += 1;
    }
    if s.len() < 2 {
        return Vec::new();
    }
    let xs: Vec<f64> = route_enu.iter().map(|p| p[0]).collect();
    let ys: Vec<f64> = route_enu.iter().map(|p| p[1]).collect();
    let xy: Vec<[f64; 2]> = s
        .iter()
        .map(|&sv| [interp_1d(sv, &cum, &xs), interp_1d(sv, &cum, &ys)])
        .collect();
    let d: Vec<[f64; 2]> = xy
        .windows(2)
        .map(|w| [w[1][0] - w[0][0], w[1][1] - w[0][1]])
        .collect();

    let mut heading = Vec::with_capacity(d.len());
    for (i, &[dx, dy]) in d.iter().enumerate() {
        let raw = dx.atan2(dy);
        if i == 0 {
            heading.push(raw);
        } else {
            let prev = heading[i - 1];
            let diff = raw - prev;
            let mut delta =
                (diff + std::f64::consts::PI).rem_euclid(std::f64::consts::TAU) - std::f64::consts::PI;
            if delta == -std::f64::consts::PI && diff > 0.0 {
                delta = std::f64::consts::PI;
            }
            heading.push(prev + delta);
        }
    }

    let half = ((RAMP_CURVE_WINDOW_M / RAMP_CURVE_SAMPLE_M / 2.0).round() as usize).max(1);
    if heading.len() <= 2 * half {
        return Vec::new();
    }

    let mut curves = Vec::new();
    let mut run_best: Option<(f64, f64, [f64; 2])> = None;
    let mut run_start = 0usize;

    let close_run = |end: usize,
                     start: usize,
                     best: (f64, f64, [f64; 2]),
                     out: &mut Vec<(f64, f64, [f64; 2])>| {
        let hi = (end + half).min(heading.len() - 1);
        let lo = start.saturating_sub(half);
        let total_turn = (heading[hi] - heading[lo]).abs();
        if total_turn.to_degrees() >= RAMP_CURVE_MIN_TURN_DEG {
            out.push(best);
        }
    };

    for i in half..heading.len() - half {
        let turn = (heading[i + half] - heading[i - half]).abs();
        let radius = if turn > 1e-6 {
            (2.0 * half as f64 * RAMP_CURVE_SAMPLE_M) / turn
        } else {
            f64::INFINITY
        };
        if radius < RAMP_CURVE_MAX_RADIUS_M {
            if run_best.is_none() {
                run_start = i;
            }
            if run_best.is_none_or(|(_, r, _)| radius < r) {
                run_best = Some((
                    s[i] + RAMP_CURVE_SAMPLE_M / 2.0,
                    radius,
                    [xy[i][0] + d[i][0] / 2.0, xy[i][1] + d[i][1] / 2.0],
                ));
            }
        } else if let Some(best) = run_best.take() {
            close_run(i - 1, run_start, best, &mut curves);
        }
    }
    if let Some(best) = run_best.take() {
        close_run(heading.len() - half - 1, run_start, best, &mut curves);
    }
    curves
}

/// JSON payload written to `/dev/shm/carrot_navi_turn.json` and read by `carrot-man`.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct TurnStatus {
    #[serde(rename = "type")]
    pub maneuver_type: String,
    pub modifier: String,
    pub distance: f64,
    pub angle: f64,
    /// [distance to the matched city turn entry, radius], in metres.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub curve: Option<[f64; 2]>,
    pub mono: f64,
}

/// JSON payload written to `/dev/shm/carrot_navi_ramp.json` and read by `carrot-man`.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct RampStatus {
    pub mono: f64,
    pub curves: Vec<[f64; 2]>,
}

pub fn turn_status_path() -> PathBuf {
    std::env::var_os("CARROT_NAVI_TURN_STATUS")
        .filter(|v| !v.is_empty())
        .map(PathBuf::from)
        .unwrap_or_else(|| PathBuf::from(TURN_STATUS_PATH))
}

pub fn ramp_status_path() -> PathBuf {
    std::env::var_os("CARROT_NAVI_RAMP_STATUS")
        .filter(|v| !v.is_empty())
        .map(PathBuf::from)
        .unwrap_or_else(|| PathBuf::from(RAMP_STATUS_PATH))
}

fn write_json_atomic(path: &Path, bytes: &[u8]) -> io::Result<()> {
    let mut tmp = path.as_os_str().to_os_string();
    tmp.push(format!(".{}.tmp", std::process::id()));
    let tmp = PathBuf::from(tmp);
    if let Err(err) = std::fs::write(&tmp, bytes).and_then(|()| std::fs::rename(&tmp, path)) {
        let _ = std::fs::remove_file(&tmp);
        return Err(err);
    }
    Ok(())
}

pub fn write_turn_status(status: Option<&TurnStatus>, path: &Path) -> io::Result<()> {
    let bytes = match status {
        Some(value) => serde_json::to_vec(value).map_err(io::Error::other)?,
        None => b"{}".to_vec(),
    };
    write_json_atomic(path, &bytes)
}

/// Publish diagnostics in the same atomic write. An absent angle stays absent.
pub fn write_turn_probe(status: Option<&TurnStatus>, reason: u8, path: &Path) -> io::Result<()> {
    if reason == 0 {
        return write_turn_status(status, path);
    }
    #[derive(Serialize)]
    struct Probe<'a> {
        #[serde(flatten)]
        status: Option<&'a TurnStatus>,
        #[serde(rename = "curveReason")]
        reason: u8,
    }
    let bytes = serde_json::to_vec(&Probe { status, reason }).map_err(io::Error::other)?;
    write_json_atomic(path, &bytes)
}

pub fn read_turn_status(path: &Path) -> Option<TurnStatus> {
    let bytes = std::fs::read(path).ok()?;
    let status: TurnStatus = serde_json::from_slice(&bytes).ok()?;
    (status.distance.is_finite() && status.angle.is_finite() && status.mono.is_finite())
        .then_some(status)
}

pub fn write_ramp_status(status: Option<&RampStatus>, path: &Path) -> io::Result<()> {
    let bytes = match status {
        Some(value) => serde_json::to_vec(value).map_err(io::Error::other)?,
        None => b"{}".to_vec(),
    };
    write_json_atomic(path, &bytes)
}

pub fn read_ramp_status(path: &Path) -> Option<RampStatus> {
    let bytes = std::fs::read(path).ok()?;
    let status: RampStatus = serde_json::from_slice(&bytes).ok()?;
    (status.mono.is_finite()
        && status
            .curves
            .iter()
            .all(|pair| pair[0].is_finite() && pair[1].is_finite()))
    .then_some(status)
}

fn dedup_polyline(pts: &[[f64; 2]]) -> Vec<[f64; 2]> {
    if pts.is_empty() {
        return Vec::new();
    }
    let mut out = Vec::with_capacity(pts.len());
    out.push(pts[0]);
    for &p in &pts[1..] {
        let prev = *out.last().expect("non-empty");
        if (p[0] - prev[0]).hypot(p[1] - prev[1]) >= 0.5 {
            out.push(p);
        }
    }
    out
}

#[derive(Clone, Debug, PartialEq)]
pub struct Maneuver {
    pub maneuver_type: String,
    pub modifier: String,
    pub distance: f64,
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct NavInstruction {
    pub maneuver_type: String,
    pub maneuver_modifier: String,
    pub maneuver_distance: f64,
    pub all_maneuvers: Vec<Maneuver>,
}

pub fn extract_primary_maneuver(instruction: Option<&NavInstruction>) -> Option<(&str, &str, f64)> {
    let inst = instruction?;
    if let Some(m0) = inst.all_maneuvers.first() {
        if !m0.maneuver_type.is_empty() && m0.maneuver_type != "invalid" && m0.distance.is_finite()
        {
            return Some((m0.maneuver_type.as_str(), m0.modifier.as_str(), m0.distance));
        }
    }
    if !inst.maneuver_type.is_empty()
        && inst.maneuver_type != "invalid"
        && inst.maneuver_distance.is_finite()
    {
        return Some((
            inst.maneuver_type.as_str(),
            inst.maneuver_modifier.as_str(),
            inst.maneuver_distance,
        ));
    }
    None
}

/// `(longitude, latitude, bearing_deg)`.
pub type RoutePose = (f64, f64, f64);
/// Synthesized `(lon/lat polyline, ego route pose)`.
pub type SynthesizedRoute = (Vec<[f64; 2]>, RoutePose);

/// Road-view abstraction so `VehicleNaviRouteSynthesizer` works with `MapRenderer`
/// and injectable test sources.
pub trait RoadView {
    fn renderer_id(&self) -> u64;
    fn view_roads(
        &mut self,
        longitude: f64,
        latitude: f64,
    ) -> Result<(Vec<MercatorRoad>, bool), Error>;
}

pub struct RendererView<'a> {
    pub renderer: &'a mut MapRenderer,
    pub source: &'a mut dyn TileSource,
}

impl RoadView for RendererView<'_> {
    fn renderer_id(&self) -> u64 {
        self.renderer.id()
    }

    fn view_roads(
        &mut self,
        longitude: f64,
        latitude: f64,
    ) -> Result<(Vec<MercatorRoad>, bool), Error> {
        self.renderer.view_roads(self.source, longitude, latitude)
    }
}

fn round_tenth(v: f64) -> f64 {
    (v * 10.0).round() / 10.0
}

fn build_ramp_status(curves: &[(f64, f64)], progress: f64, now: f64) -> RampStatus {
    let ahead = curves
        .iter()
        .filter(|&&(s_route, _)| s_route - progress > -20.0)
        .map(|&(s_route, radius)| [round_tenth(s_route - progress), round_tenth(radius)])
        .collect();
    RampStatus {
        mono: now,
        curves: ahead,
    }
}

struct LockedRoute {
    maneuver: (String, String),
    route: Vec<[f64; 2]>,
    tracker: RouteTracker,
    junction_progress: f64,
    /// Only a curve that qualified for publishing.
    city_curve: Option<CityCurve>,
    angle_only: bool,
    curve_retry: f64,
    curve_fix: f64,
    junction: [f64; 2],
    last_mdist: f64,
    expires: f64,
    ramp_curves: Vec<(f64, f64)>,
}

struct StraightCache {
    route: Vec<[f64; 2]>,
    tracker: RouteTracker,
    renderer_id: u64,
    expires: f64,
    ramp_curves: Vec<(f64, f64)>,
}

/// Stateful local route synthesizer with temporal junction lock-on for stock navi.
#[derive(Default)]
pub struct VehicleNaviRouteSynthesizer {
    locked: Option<LockedRoute>,
    straight: Option<StraightCache>,
    turn_status: Option<TurnStatus>,
    city_reason: u8, // CarrotMan.atcCityCurveReason, observational only
    city_fix: Option<(f64, f64, f64)>,
    ramp_status: Option<RampStatus>,
    last_failure: Option<&'static str>,
    missing_branch: u8,
}

impl VehicleNaviRouteSynthesizer {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn reset(&mut self) {
        self.locked = None;
        self.straight = None;
        self.turn_status = None;
        self.city_fix = None;
        self.city_reason = 0;
        self.ramp_status = None;
        self.last_failure = None;
        self.missing_branch = 0;
    }

    pub fn turn_status(&self) -> Option<&TurnStatus> {
        self.turn_status.as_ref()
    }

    pub fn turn_probe(
        &self,
        enabled: bool,
        has_fix: bool,
        retrying: bool,
    ) -> (Option<TurnStatus>, u8) {
        if !enabled || !has_fix {
            return (None, if !enabled { 10 } else { 11 });
        }
        let reason = if retrying && self.turn_status.as_ref().is_none_or(|s| s.curve.is_none()) {
            26
        } else if self.turn_status.is_none() && self.city_reason == 0 {
            27
        } else {
            self.city_reason
        };
        (self.turn_status.clone(), reason)
    }

    pub fn ramp_status(&self) -> Option<&RampStatus> {
        self.ramp_status.as_ref()
    }

    pub fn last_failure(&self) -> Option<&'static str> {
        self.last_failure
    }

    pub fn missing_branch(&self) -> u8 {
        self.missing_branch
    }

    pub fn is_locked(&self) -> bool {
        self.locked.is_some()
    }

    pub fn locked_junction_remaining(&self) -> Option<f64> {
        self.locked
            .as_ref()
            .map(|lock| lock.junction_progress - lock.tracker.progress())
    }

    fn update_turn_status(&mut self, mtype: &str, mmod: &str, mdist: f64, angle: Option<f64>, now: f64) {
        let mut chosen_angle = angle;
        if let Some(prev) = self.turn_status.as_ref() {
            if prev.maneuver_type == mtype
                && prev.modifier == mmod
                && mdist <= prev.distance + TURN_MEASURE_RESET_JUMP_M
            {
                if chosen_angle.is_none_or(|a| prev.angle > a) {
                    chosen_angle = Some(prev.angle);
                }
            } else if chosen_angle.is_none() {
                self.turn_status = None;
                return;
            }
        } else if chosen_angle.is_none() {
            self.turn_status = None;
            return;
        }
        let Some(final_angle) = chosen_angle else {
            self.turn_status = None;
            return;
        };
        self.turn_status = Some(TurnStatus {
            maneuver_type: mtype.to_owned(),
            modifier: mmod.to_owned(),
            distance: mdist,
            angle: round_tenth(final_angle),
            curve: None,
            mono: now,
        });
    }

    fn try_straight_cache(
        &mut self,
        gps: &NavigationPosition,
        renderer_id: u64,
        now: f64,
    ) -> Option<SynthesizedRoute> {
        let mut cache = self.straight.take()?;
        if now >= cache.expires || cache.renderer_id != renderer_id {
            return None;
        }
        let dt = if gps.time.is_finite() {
            (now - gps.time).clamp(0.0, 0.5)
        } else {
            0.0
        };
        let advance = if gps.speed.is_finite() {
            (gps.speed * dt).max(0.0)
        } else {
            0.0
        };
        let pose = cache.tracker.update_pose(
            gps.longitude,
            gps.latitude,
            advance,
            MAX_MATCH_DIST_M + advance,
        )?;
        if cache.tracker.total_distance() - (cache.tracker.progress() + advance)
            < STRAIGHT_CACHE_MIN_AHEAD_M
        {
            return None;
        }
        if angle_diff_deg(gps.bearing, pose.2).abs() > STRAIGHT_CACHE_MAX_HEADING_DEG {
            return None;
        }
        self.ramp_status = Some(build_ramp_status(
            &cache.ramp_curves,
            cache.tracker.progress(),
            now,
        ));
        let route = cache.route.clone();
        self.straight = Some(cache);
        Some((route, pose))
    }

    fn branch_reason(angle: Option<f64>, branch: Option<usize>) -> u8 {
        match (angle, branch) {
            (None, _) => 15,
            (Some(_), None) => 16,
            (Some(_), Some(_)) => 17,
        }
    }

    fn publish_city_curve(
        &mut self,
        entry: f64,
        radius: f64,
        gps: &NavigationPosition,
        now: f64,
        lateral_error: f64,
        bearing_error: f64,
    ) {
        if let Some(status) = self.turn_status.as_mut() {
            self.city_reason = if !(status.distance > 0. && status.distance <= TURN_LOOKAHEAD_M) {
                25
            } else if !(0. ..=CITY_CURVE_MAX_FIX_AGE_S).contains(&(now - gps.fix_time)) {
                18
            } else if !(..=CITY_CURVE_MAX_MATCH_M).contains(&lateral_error) {
                19
            } else if !(..=CITY_CURVE_MAX_BEARING_DEG).contains(&bearing_error.abs()) {
                20
            } else if !(entry >= 0.
                && (entry - status.distance).abs() <= CITY_CURVE_MAX_ALIGNMENT_M)
            {
                21
            } else {
                status.curve = Some([round_tenth(entry), round_tenth(radius)]);
                self.city_fix = Some((gps.longitude, gps.latitude, gps.bearing));
                0
            };
        }
    }

    fn keep_final_curve(
        &mut self,
        previous: Option<[f64; 2]>,
        gps: &NavigationPosition,
        now: f64,
        maneuver: (&str, &str, f64),
    ) {
        // A single fix can tie the approach and branch at their shared node.
        // Preserve only an already confirmed tighter turn, without renewing its timestamp.
        let (Some([entry, radius]), Some((x, y, heading)), Some(status)) =
            (previous, self.city_fix, self.turn_status.as_mut())
        else {
            return;
        };
        let (kind, modifier, distance) = maneuver;
        let moved = ((x - gps.longitude) * 111320. * y.to_radians().cos())
            .hypot((y - gps.latitude) * 110540.);
        if radius < 25.
            && status.maneuver_type == kind
            && status.modifier == modifier
            && distance > 0.
            && distance <= 3.5
            && (distance..=10.).contains(&status.distance)
            && (0. ..=0.9).contains(&(now - status.mono))
            && (0. ..=CITY_CURVE_MAX_FIX_AGE_S).contains(&(now - gps.fix_time))
            && moved <= 10.
            && angle_diff_deg(heading, gps.bearing).abs() <= CITY_CURVE_MAX_BEARING_DEG
        {
            status.curve = Some([entry, radius]);
            self.city_reason = 0;
        }
    }

    fn try_locked(
        &mut self,
        gps: &NavigationPosition,
        mtype: &str,
        mmod: &str,
        mdist: f64,
        now: f64,
    ) -> Option<SynthesizedRoute> {
        let mut lock = self.locked.take()?;
        if now >= lock.expires || lock.maneuver.0 != mtype || lock.maneuver.1 != mmod {
            return None;
        }
        // Release lock if TBT jumped forward to a new distant maneuver.
        if mdist > lock.last_mdist + 60.0 {
            return None;
        }
        if lock.last_mdist <= 0. {
            lock.city_curve = None;
            lock.curve_retry = f64::INFINITY;
        } else if mdist > lock.last_mdist + CITY_CURVE_MAX_ALIGNMENT_M {
            lock.city_curve = None;
        }
        let dt = if gps.time.is_finite() {
            (now - gps.time).clamp(0.0, 0.5)
        } else {
            0.0
        };
        let advance = if gps.speed.is_finite() {
            (gps.speed * dt).max(0.0)
        } else {
            0.0
        };
        let pose = lock.tracker.update_pose(
            gps.longitude,
            gps.latitude,
            advance,
            LOCK_MAX_ROUTE_DIST_M + advance,
        )?;
        // Keep locked while approaching or turning through the locked junction.
        if lock.tracker.progress() > lock.junction_progress + LOCK_MAX_PAST_JUNCTION_M {
            return None;
        }
        if angle_diff_deg(gps.bearing, pose.2).abs() > 75.0 {
            return None;
        }
        lock.last_mdist = mdist;
        lock.expires = now + LOCK_TIMEOUT_S;
        self.ramp_status = Some(build_ramp_status(
            &lock.ramp_curves,
            lock.tracker.progress(),
            now,
        ));
        let route = lock.route.clone();
        self.locked = Some(lock);
        Some((route, pose))
    }

    /// The first fix or distance was too far off to publish a radius. Never trust that
    /// measurement later: measure again from this fix, with every check of a first fix,
    /// and only at the junction already locked.
    fn remeasure_city_curve(
        &mut self,
        gps: &NavigationPosition,
        (mtype, mmod, mdist): (&str, &str, f64),
        side: i8,
        spec: TurnSpec,
        view: &mut dyn RoadView,
        now: f64,
    ) -> Result<Option<CityCurve>, Error> {
        let Some((junction, angle_only)) = self
            .locked
            .as_ref()
            .map(|lock| (lock.junction, lock.angle_only))
        else {
            return Ok(None);
        };
        let (merc_roads, complete) = view.view_roads(gps.longitude, gps.latitude)?;
        if !complete || merc_roads.is_empty() {
            self.city_reason = if !complete { 12 } else { 13 };
            return Ok(None);
        }
        let origin_merc = mercator(gps.longitude, gps.latitude);
        let scale = EARTH_CIRCUMFERENCE * gps.latitude.to_radians().cos();
        let enu_roads: Vec<(Vec<[f64; 2]>, Road)> = merc_roads
            .into_iter()
            .map(|(pts, road)| (mercator_to_enu(&pts, origin_merc, scale), road))
            .collect();
        let mut graph = LocalRoadGraph::new(&enu_roads);
        let Some((edge_idx, t_ego, ego_proj)) = graph.match_ego(gps.bearing) else {
            self.city_reason = 14;
            return Ok(None);
        };
        let remaining = (1.0 - t_ego) * graph.edges[edge_idx].length;
        let (angle, curve, branch) =
            graph.measure_city_turn(edge_idx, remaining, mdist, side, turn_spec("turn", mmod));
        self.city_reason = Self::branch_reason(angle, branch);
        // Without a radius nothing tells which junction the angle belongs to.
        let (Some(curve), Some(angle)) = (curve, angle) else {
            return Ok(None);
        };
        self.city_reason = 22;
        // Compare positions: a parallel road can have a junction at the same distance.
        let locked = mercator_to_enu(&[mercator(junction[0], junction[1])], origin_merc, scale)[0];
        let found = graph.edges[curve.branch].p0;
        if (found[0] - locked[0]).hypot(found[1] - locked[1]) > CITY_CURVE_RETRY_JUNCTION_M {
            return Ok(None);
        }
        let turn = graph.trace_with_turn(edge_idx, ego_proj, remaining, spec, mdist);
        if angle_only
            && (curve.radius >= 25.
                || self
                    .turn_status
                    .as_ref()
                    .is_none_or(|s| (s.angle - angle).abs() > 5.))
        {
            return Ok(None);
        }
        if (angle_only || graph.turn_candidates) && turn.is_none_or(|t| t.2 != curve.branch) {
            return Ok(None);
        }
        // The angle of another junction must not touch the one measured for this maneuver.
        self.update_turn_status(mtype, mmod, mdist, Some(angle), now);
        if self
            .turn_status
            .as_ref()
            .is_none_or(|s| s.angle > angle + 5.)
        {
            self.city_reason = 23;
            return Ok(None);
        }
        self.publish_city_curve(
            curve.entry,
            curve.radius,
            gps,
            now,
            ego_proj[0].hypot(ego_proj[1]),
            angle_diff_deg(gps.bearing, graph.edges[edge_idx].heading),
        );
        let published = self.turn_status.as_ref().is_some_and(|s| s.curve.is_some());
        Ok(published.then_some(curve))
    }

    pub fn synthesize_with_renderer(
        &mut self,
        gps: Option<&NavigationPosition>,
        nav_instruction: Option<&NavInstruction>,
        renderer: &mut MapRenderer,
        source: &mut dyn TileSource,
        now: f64,
    ) -> Result<Option<SynthesizedRoute>, Error> {
        let mut view = RendererView { renderer, source };
        self.synthesize(gps, nav_instruction, &mut view, now)
    }

    pub fn synthesize(
        &mut self,
        gps: Option<&NavigationPosition>,
        nav_instruction: Option<&NavInstruction>,
        view: &mut dyn RoadView,
        now: f64,
    ) -> Result<Option<SynthesizedRoute>, Error> {
        self.missing_branch = 0;
        self.last_failure = None;
        self.city_reason = 0;
        // Only the angle is latched. A failed fix/match must never renew a radius.
        let previous = self.turn_status.as_mut().and_then(|s| s.curve.take());
        let Some(gps) = gps else {
            self.reset();
            return Ok(None);
        };
        let Some((mtype, mmod, mdist)) = extract_primary_maneuver(nav_instruction) else {
            self.reset();
            return Ok(None);
        };
        let trace_distance = if mtype == "roundabout" {
            STRAIGHT_TRACE_M.min(mdist - JUNCTION_EARLY_WINDOW_M)
        } else {
            STRAIGHT_TRACE_M
        };
        if mdist < -40.0 || trace_distance <= 0.0 {
            self.reset();
            return Ok(None);
        }

        let (lon, lat, bearing) = (gps.longitude, gps.latitude, gps.bearing);
        if !lon.is_finite() || !lat.is_finite() || !bearing.is_finite() {
            self.city_reason = 11;
            return Ok(None);
        }

        let notice = mtype == "notification" && matches!(mmod, "sharp right" | "slight left");
        let side = turn_side(if notice { "turn" } else { mtype }, mmod);
        if side == 0 {
            self.turn_status = None;
        } else {
            self.city_reason = 25;
        }
        let spec = turn_spec(mtype, mmod);
        if let Some(spec) = spec {
            if let Some(locked_result) = self.try_locked(gps, mtype, mmod, mdist, now) {
                self.straight = None;
                if side != 0 {
                    self.update_turn_status(mtype, mmod, mdist, None, now);
                    self.city_reason = 24;
                    if let Some((entry, curve)) = self.locked.as_ref().and_then(|lock| {
                        Some((
                            lock.junction_progress - lock.tracker.progress(),
                            lock.city_curve?,
                        ))
                    }) {
                        let (x, y, heading) = locked_result.1;
                        let error = ((x - lon) * 111320. * lat.to_radians().cos())
                            .hypot((y - lat) * 110540.);
                        // The renderer's ±50 m chord already points into the turn near the junction.
                        let incoming = if entry <= 30. {
                            curve.incoming_heading
                        } else {
                            heading
                        };
                        self.publish_city_curve(
                            entry,
                            curve.radius,
                            gps,
                            now,
                            error,
                            angle_diff_deg(bearing, incoming),
                        );
                    } else if mdist > 0. && mdist <= TURN_LOOKAHEAD_M {
                        let due = self.locked.as_mut().is_some_and(|lock| {
                            let due = now >= lock.curve_retry && gps.fix_time > lock.curve_fix;
                            if due {
                                lock.curve_retry = if lock.angle_only {
                                    f64::INFINITY
                                } else {
                                    now + CITY_CURVE_RETRY_S
                                };
                                lock.curve_fix = gps.fix_time;
                            }
                            due
                        });
                        if due {
                            let curve = self.remeasure_city_curve(
                                gps,
                                (mtype, mmod, mdist),
                                side,
                                spec,
                                view,
                                now,
                            )?;
                            if let Some(lock) = self.locked.as_mut() {
                                lock.city_curve = curve;
                            }
                        }
                    }
                }
                return Ok(Some(locked_result));
            }
        } else {
            self.locked = None;
        }

        let roundabout_clipping =
            mtype == "roundabout" && mdist <= STRAIGHT_TRACE_M + JUNCTION_EARLY_WINDOW_M;
        let can_cache_straight = !roundabout_clipping
            && !(spec.is_some() && mdist <= TURN_LOOKAHEAD_M)
            && !(side != 0 && mdist <= TURN_LOOKAHEAD_M);
        let renderer_id = view.renderer_id();
        if can_cache_straight {
            if let Some(cached_straight) = self.try_straight_cache(gps, renderer_id, now) {
                if side != 0 {
                    self.update_turn_status(mtype, mmod, mdist, None, now);
                }
                return Ok(Some(cached_straight));
            }
        } else {
            self.straight = None;
        }

        let (merc_roads, complete) = view.view_roads(lon, lat)?;
        if !complete || merc_roads.is_empty() {
            self.last_failure = Some(if !complete { "tiles" } else { "no_roads" });
            self.city_reason = if !complete { 12 } else { 13 };
            return Ok(None);
        }

        let origin_merc = mercator(lon, lat);
        let scale = EARTH_CIRCUMFERENCE * lat.to_radians().cos();
        let enu_roads: Vec<(Vec<[f64; 2]>, Road)> = merc_roads
            .into_iter()
            .map(|(pts, road)| (mercator_to_enu(&pts, origin_merc, scale), road))
            .collect();
        let mut graph = LocalRoadGraph::new(&enu_roads);
        let Some((edge_idx, t_ego, ego_proj)) = graph.match_ego(bearing) else {
            self.last_failure = Some("match_ego");
            self.city_reason = 14;
            self.keep_final_curve(previous, gps, now, (mtype, mmod, mdist));
            return Ok(None);
        };
        let initial_remaining = (1.0 - t_ego) * graph.edges[edge_idx].length;

        let mut curve = None;
        let mut measured_angle = None;
        let mut unique_branch = None;
        if side != 0 {
            let (angle, measured, branch) = if mdist <= TURN_LOOKAHEAD_M {
                graph.measure_city_turn(
                    edge_idx,
                    initial_remaining,
                    mdist,
                    side,
                    turn_spec("turn", mmod),
                )
            } else {
                (None, None, None)
            };
            unique_branch = branch;
            if mdist > 0. && mdist <= TURN_LOOKAHEAD_M {
                self.city_reason = Self::branch_reason(angle, branch);
            }
            measured_angle = angle;
            self.update_turn_status(mtype, mmod, mdist, angle, now);
            if let (Some(candidate), Some(angle)) = (measured, angle) {
                if self
                    .turn_status
                    .as_ref()
                    .is_some_and(|s| s.angle <= angle + 5.)
                {
                    self.publish_city_curve(
                        candidate.entry,
                        candidate.radius,
                        gps,
                        now,
                        ego_proj[0].hypot(ego_proj[1]),
                        angle_diff_deg(bearing, graph.edges[edge_idx].heading),
                    );
                    curve = Some(candidate);
                } else {
                    self.city_reason = 23;
                }
            }
        }
        if notice {
            self.ramp_status = None;
            return Ok(None); // A speed-only notification never supplies a model route.
        }

        let back_pts = graph.trace_backward(edge_idx, t_ego, BACK_TRACE_M);
        let mut junction_pt: Option<[f64; 2]> = None;
        let mut angle_only = false;
        let fwd_pts = if let Some(spec) = spec.filter(|_| mdist <= TURN_LOOKAHEAD_M) {
            let result = graph.trace_with_turn(edge_idx, ego_proj, initial_remaining, spec, mdist);
            // One retry for a partial street, only when the renderer and
            // the angle measurement agreed on a single matching branch.
            angle_only =
                curve.is_none() && result.as_ref().is_some_and(|r| Some(r.2) == unique_branch);
            // A gradual arc can be shallower than the renderer's short heading test.
            // An ambiguous or contradictory renderer match still vetoes the curve.
            if graph.turn_candidates
                && curve.is_some_and(|c| result.as_ref().is_none_or(|r| r.2 != c.branch))
            {
                if let Some(status) = self.turn_status.as_mut() {
                    status.curve = None;
                    self.city_reason = 22;
                }
                curve = None;
            }
            if let Some((pts, jpt, _)) = result {
                junction_pt = Some(jpt);
                pts
            } else if mdist <= TURN_FAIL_CLOSED_M {
                if spec.ordinary_turn
                    && mdist > 0.0
                    && mdist <= 25.0
                    && !graph.turn_candidates
                    && graph.isolated_street(edge_idx, ego_proj, mdist)
                {
                    self.missing_branch = if spec.ideal_angle > 0.0 { 2 } else { 1 };
                }
                self.last_failure = Some("unmatched_turn");
                return Ok(None);
            } else {
                graph.trace_straight(
                    edge_idx,
                    ego_proj,
                    initial_remaining,
                    (mdist - 15.0).max(60.0),
                    spec.ordinary_turn,
                )
            }
        } else {
            graph.trace_straight(
                edge_idx,
                ego_proj,
                initial_remaining,
                trace_distance,
                mtype == "roundabout",
            )
        };

        let mut combined = Vec::with_capacity(back_pts.len() + fwd_pts.len());
        combined.extend_from_slice(&back_pts);
        combined.extend_from_slice(&fwd_pts);
        let route_enu = dedup_polyline(&combined);
        if route_enu.len() < 2 {
            self.last_failure = Some("short_route");
            return Ok(None);
        }
        let total_len: f64 = route_enu
            .windows(2)
            .map(|w| (w[1][0] - w[0][0]).hypot(w[1][1] - w[0][1]))
            .sum();
        if total_len < MIN_ROUTE_LENGTH_M {
            self.last_failure = Some("short_route");
            return Ok(None);
        }

        let route_lonlat = enu_to_lonlat(&route_enu, origin_merc, scale);
        if !route_lonlat
            .iter()
            .all(|p| p[0].is_finite() && p[1].is_finite())
        {
            self.last_failure = Some("invalid_route");
            return Ok(None);
        }

        let Some(mut tracker) = RouteTracker::new(route_lonlat.clone()) else {
            self.last_failure = Some("invalid_route");
            return Ok(None);
        };
        let dt = if gps.time.is_finite() {
            (now - gps.time).clamp(0.0, 0.5)
        } else {
            0.0
        };
        let advance = if gps.speed.is_finite() {
            (gps.speed * dt).max(0.0)
        } else {
            0.0
        };
        let Some(pose) = tracker.update_pose(lon, lat, advance, MAX_MATCH_DIST_M + advance) else {
            self.last_failure = Some("pose");
            return Ok(None);
        };
        if angle_diff_deg(bearing, pose.2).abs() > 75.0 {
            self.last_failure = Some("heading");
            return Ok(None);
        }
        self.last_failure = None;

        let ramp_curves: Vec<(f64, f64)> = route_curves(&route_enu)
            .into_iter()
            .filter(|&(_, _, apex)| graph.link_at(apex))
            .map(|(s_route, radius, _)| (s_route, radius))
            .collect();
        self.ramp_status = Some(build_ramp_status(&ramp_curves, tracker.progress(), now));

        if let (Some(_), Some(jpt)) = (spec, junction_pt) {
            let j_lonlat = enu_to_lonlat(&[jpt], origin_merc, scale)[0];
            if let Some(j_tracker) = RouteTracker::new(route_lonlat.clone()) {
                let j_progress = j_tracker.project_full(j_lonlat[0], j_lonlat[1]);
                self.locked = Some(LockedRoute {
                    maneuver: (mtype.to_owned(), mmod.to_owned()),
                    route: route_lonlat.clone(),
                    tracker,
                    junction_progress: j_progress,
                    // A poor first fix or distance publishes no radius. Measure it again
                    // from a later one, unless this one already found an ambiguous or
                    // contradicting junction.
                    angle_only,
                    curve_retry: if curve.is_some() || measured_angle.is_none() || angle_only {
                        now + CITY_CURVE_RETRY_S
                    } else {
                        f64::INFINITY
                    },
                    curve_fix: gps.fix_time,
                    junction: j_lonlat,
                    city_curve: curve
                        .filter(|_| self.turn_status.as_ref().is_some_and(|s| s.curve.is_some())),
                    last_mdist: mdist,
                    expires: now + LOCK_TIMEOUT_S,
                    ramp_curves,
                });
                self.straight = None;
                return Ok(Some((route_lonlat, pose)));
            }
        }
        if can_cache_straight
            && tracker.total_distance() - (tracker.progress() + advance)
                >= STRAIGHT_CACHE_MIN_AHEAD_M
        {
            self.straight = Some(StraightCache {
                route: route_lonlat.clone(),
                tracker,
                renderer_id,
                expires: now + STRAIGHT_CACHE_TIMEOUT_S,
                ramp_curves,
            });
        } else {
            self.straight = None;
        }

        Ok(Some((route_lonlat, pose)))
    }
}

/// Snapshot of SubMaster signals used by `stock_navi_map_active` and `stock_area_requested`.
#[derive(Clone, Debug, Default)]
pub struct StockNaviInput {
    pub carrot_navi_connected: bool,
    pub carrot_man_valid: bool,
    pub carrot_man_recv_time: f64,
    pub vehicle_navi_available: bool,
    pub x_turn_info: i32,
    pub n_go_pos_dist: i32,
    pub n_go_pos_time: i32,
    /// `Some(flag)` when `externalRouteActive` is present, `None` for legacy fallback.
    pub external_route_active: Option<bool>,
    pub remote: String,
    pub active_carrot: i32,
    pub car_state_valid: bool,
    pub car_state_recv_time: f64,
    pub can_valid: bool,
    pub vehicle_navi_turn_info: i8,
    pub vehicle_navi_turn_source: u8,
    pub vehicle_navi_turn_display_type: u8,
    pub can_timeout: bool,
    pub turn_distance_unconfirmed: bool,
    pub turn_notice_speed_valid: bool,
}

fn stock_owner(
    input: &StockNaviInput,
    route_id: u64,
    has_tracker: bool,
    fresh_tbt: bool,
    enabled: bool,
) -> bool {
    if !(enabled && !has_tracker && route_id != 0 && fresh_tbt) {
        return false;
    }
    if input.carrot_navi_connected {
        return false;
    }
    if !input.carrot_man_valid {
        return false;
    }
    if !input.vehicle_navi_available {
        return false;
    }
    if input.n_go_pos_dist > 0 || input.n_go_pos_time > 0 {
        return false;
    }
    match input.external_route_active {
        Some(active) => !active,
        None => input.remote.is_empty() && !matches!(input.active_carrot, 1..=3),
    }
}

/// True when stock-navi 0x2A3 TBT should synthesize a local Mapbox-tile route.
pub fn stock_navi_map_active(
    input: &StockNaviInput,
    route_id: u64,
    has_tracker: bool,
    fresh_tbt: bool,
    enabled: bool,
) -> bool {
    let guidance_only = input.car_state_valid && matches!(input.vehicle_navi_turn_info, 9 | 10);
    stock_owner(input, route_id, has_tracker, fresh_tbt, enabled)
        && (input.x_turn_info > 0 || guidance_only)
}

pub fn stock_notice_probe_active(
    input: &StockNaviInput,
    route_id: u64,
    has_tracker: bool,
    fresh_tbt: bool,
    enabled: bool,
) -> bool {
    stock_owner(input, route_id, has_tracker, fresh_tbt, enabled)
        && input.car_state_valid
        && input.can_valid
        && !input.can_timeout
        && input.vehicle_navi_turn_source == 1
        && !input.turn_distance_unconfirmed
        && match (
            input.vehicle_navi_turn_info,
            input.vehicle_navi_turn_display_type,
        ) {
            (12, 0x44) => true,
            (-1, 0x45) => input.turn_notice_speed_valid,
            _ => false,
        }
}

/// Allow a display-only map for stock guidance, including EV4 off-route 0x02.
pub fn stock_area_requested(
    input: &StockNaviInput,
    now: f64,
    has_tracker: bool,
    enabled: bool,
    display: bool,
    stock_mode: bool,
) -> bool {
    if !display || !enabled || has_tracker {
        return false;
    }
    if stock_mode {
        return true;
    }
    let fresh = |valid: bool, recv: f64| valid && (0.0..0.5).contains(&(now - recv));
    if !fresh(input.car_state_valid, input.car_state_recv_time)
        || !fresh(input.carrot_man_valid, input.carrot_man_recv_time)
    {
        return false;
    }
    input.can_valid
        && input.vehicle_navi_turn_source == 1
        && input.vehicle_navi_turn_display_type == 0x02
        && input.vehicle_navi_available
        && !input.external_route_active.unwrap_or(false)
        && input.n_go_pos_dist <= 0
        && input.n_go_pos_time <= 0
        && !input.carrot_navi_connected
}

/// At most 10 Hz / approximately 10% of one CPU (`mapsd.py::render_interval`).
pub fn render_interval(cpu_seconds: f64) -> f64 {
    (cpu_seconds * 10.0).max(0.1)
}

/// Pacing between renders; confirmed missing branches refresh at 5 Hz when opted in.
pub fn next_render_interval(
    cpu_seconds: f64,
    valid: bool,
    missing_branch: bool,
    experimental: bool,
) -> f64 {
    let interval = render_interval(cpu_seconds);
    if valid {
        interval
    } else {
        interval.max(if experimental && missing_branch {
            0.2
        } else {
            1.0
        })
    }
}

#[cfg(test)]
pub(crate) mod test_support {
    use super::*;
    use crate::renderer::ZOOM;

    pub const ORIGIN_LAT: f64 = 37.6611;
    pub const ORIGIN_LON: f64 = 126.8412;
    const EXTENT: u32 = 4096;

    pub type RoadSpec = (Vec<[f64; 2]>, &'static str, &'static str, i8);

    fn encode_varint(mut v: u64, out: &mut Vec<u8>) {
        loop {
            let byte = (v & 127) as u8;
            v >>= 7;
            if v == 0 {
                out.push(byte);
                return;
            }
            out.push(byte | 128);
        }
    }

    fn field_bytes(number: u64, data: &[u8], out: &mut Vec<u8>) {
        encode_varint((number << 3) | 2, out);
        encode_varint(data.len() as u64, out);
        out.extend_from_slice(data);
    }

    fn field_varint(number: u64, val: u64, out: &mut Vec<u8>) {
        encode_varint(number << 3, out);
        encode_varint(val, out);
    }

    fn zigzag(value: i32) -> u64 {
        u64::from(((value << 1) ^ (value >> 31)) as u32)
    }

    fn encode_mvt_line(points_xy: &[[f64; 2]]) -> Vec<u8> {
        let mut cmds = Vec::new();
        let (mut x, mut y) = (0i32, 0i32);
        for (i, &[px, py]) in points_xy.iter().enumerate() {
            let (ix, iy) = (px.round() as i32, py.round() as i32);
            if i == 0 {
                cmds.push(9u64);
                cmds.push(zigzag(ix - x));
                cmds.push(zigzag(iy - y));
            } else {
                if i == 1 {
                    cmds.push((((points_xy.len() - 1) as u64) << 3) | 2);
                }
                cmds.push(zigzag(ix - x));
                cmds.push(zigzag(iy - y));
            }
            x = ix;
            y = iy;
        }
        let mut out = Vec::new();
        for v in cmds {
            encode_varint(v, &mut out);
        }
        out
    }

    fn enu_to_tile_xy(points_enu: &[[f64; 2]], tile_x: u64, tile_y: u64) -> Vec<[f64; 2]> {
        let origin_m = mercator(ORIGIN_LON, ORIGIN_LAT);
        let scale = EARTH_CIRCUMFERENCE * ORIGIN_LAT.to_radians().cos();
        let n = (1u64 << ZOOM) as f64;
        points_enu
            .iter()
            .map(|&[east, north]| {
                let mx = origin_m[0] + east / scale;
                let my = origin_m[1] - north / scale;
                [
                    (mx * n - tile_x as f64) * f64::from(EXTENT),
                    (my * n - tile_y as f64) * f64::from(EXTENT),
                ]
            })
            .collect()
    }

    pub fn enu_point_to_lonlat(east: f64, north: f64) -> (f64, f64) {
        let origin_m = mercator(ORIGIN_LON, ORIGIN_LAT);
        let scale = EARTH_CIRCUMFERENCE * ORIGIN_LAT.to_radians().cos();
        let mx = origin_m[0] + east / scale;
        let my = origin_m[1] - north / scale;
        let lon = mx * 360.0 - 180.0;
        let lat = (std::f64::consts::PI * (1.0 - 2.0 * my))
            .sinh()
            .atan()
            .to_degrees();
        (lon, lat)
    }

    pub fn build_mapbox_tile(tile_x: u64, tile_y: u64, road_specs: &[RoadSpec]) -> Vec<u8> {
        let keys = ["class", "structure", "oneway"];
        let mut values: Vec<&str> = Vec::new();
        let mut val_idx = |v: &'static str| -> u64 {
            if let Some(pos) = values.iter().position(|&existing| existing == v) {
                pos as u64
            } else {
                values.push(v);
                (values.len() - 1) as u64
            }
        };

        let mut features = Vec::new();
        for (pts_enu, road_class, structure, oneway) in road_specs {
            let txy = enu_to_tile_xy(pts_enu, tile_x, tile_y);
            let oneway_str = match oneway {
                1 => "true",
                -1 => "-1",
                _ => "false",
            };
            let tags = [
                0u64,
                val_idx(road_class),
                1,
                val_idx(structure),
                2,
                val_idx(oneway_str),
            ];
            let mut tag_bytes = Vec::new();
            for t in tags {
                encode_varint(t, &mut tag_bytes);
            }
            let geom = encode_mvt_line(&txy);
            let mut feature = Vec::new();
            field_bytes(2, &tag_bytes, &mut feature);
            field_varint(3, 2, &mut feature);
            field_bytes(4, &geom, &mut feature);
            field_bytes(2, &feature, &mut features);
        }

        let mut layer = Vec::new();
        field_varint(15, 2, &mut layer);
        field_bytes(1, b"road", &mut layer);
        layer.extend_from_slice(&features);
        for k in keys {
            field_bytes(3, k.as_bytes(), &mut layer);
        }
        for v in values {
            let mut val = Vec::new();
            field_bytes(1, v.as_bytes(), &mut val);
            field_bytes(4, &val, &mut layer);
        }
        field_varint(5, u64::from(EXTENT), &mut layer);

        let mut tile = Vec::new();
        field_bytes(3, &layer, &mut tile);
        tile
    }

    pub struct FakeMapboxSource {
        pub road_specs: Vec<RoadSpec>,
        pub missing: bool,
    }

    impl FakeMapboxSource {
        pub fn new(road_specs: Vec<RoadSpec>) -> Self {
            Self {
                road_specs,
                missing: false,
            }
        }
    }

    impl TileSource for FakeMapboxSource {
        fn tile(&mut self, z: u8, x: u64, y: u64) -> Result<Option<Vec<u8>>, Error> {
            assert_eq!(z, ZOOM);
            if self.missing {
                return Ok(None);
            }
            Ok(Some(build_mapbox_tile(x, y, &self.road_specs)))
        }
    }

    pub fn gps(east: f64, north: f64, bearing: f64, speed: f64, t: f64) -> NavigationPosition {
        let (lon, lat) = enu_point_to_lonlat(east, north);
        NavigationPosition {
            latitude: lat,
            longitude: lon,
            bearing,
            speed,
            time: t,
            fix_time: t,
        }
    }

    pub fn gps_origin() -> NavigationPosition {
        gps(0.0, 0.0, 0.0, 10.0, 10.0)
    }

    pub fn inst(mtype: &str, modifier: &str, distance: f64) -> NavInstruction {
        NavInstruction {
            maneuver_type: mtype.to_owned(),
            maneuver_modifier: modifier.to_owned(),
            maneuver_distance: distance,
            all_maneuvers: vec![Maneuver {
                maneuver_type: mtype.to_owned(),
                modifier: modifier.to_owned(),
                distance,
            }],
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::renderer::{Position, ROUTE_INTENSITY};
    use test_support::{
        enu_point_to_lonlat, gps, gps_origin, inst, FakeMapboxSource, RoadSpec, ORIGIN_LON,
    };

    fn cross_roads() -> Vec<RoadSpec> {
        vec![
            (
                vec![[0.0, -150.0], [0.0, 80.0], [0.0, 320.0]],
                "primary",
                "none",
                0,
            ),
            (
                vec![[-220.0, 80.0], [0.0, 80.0], [220.0, 80.0]],
                "secondary",
                "none",
                0,
            ),
        ]
    }

    fn fork_roads(branch_deg: f64) -> Vec<RoadSpec> {
        let rad = branch_deg.to_radians();
        let end = [240.0 * rad.sin(), 80.0 + 240.0 * rad.cos()];
        vec![
            (
                vec![[0.0, -150.0], [0.0, 80.0], [0.0, 320.0]],
                "primary",
                "none",
                0,
            ),
            (vec![[0.0, 80.0], end], "secondary", "none", 0),
        ]
    }

    fn loop_ramp_roads() -> Vec<RoadSpec> {
        let mut ramp = vec![[0.0, 100.0], [15.0, 140.0]];
        for t in (10..=90i32).step_by(10) {
            let rad = f64::from(t).to_radians();
            ramp.push([75.0 - 60.0 * rad.cos(), 140.0 + 60.0 * rad.sin()]);
        }
        ramp.push([200.0, 200.0]);
        vec![
            (
                vec![[0.0, -150.0], [0.0, 100.0], [0.0, 350.0]],
                "motorway",
                "none",
                1,
            ),
            (ramp, "motorway_link", "none", 1),
        ]
    }

    struct CountingView<'a> {
        renderer: &'a mut MapRenderer,
        source: &'a mut dyn TileSource,
        calls: usize,
    }

    impl RoadView for CountingView<'_> {
        fn renderer_id(&self) -> u64 {
            self.renderer.id()
        }

        fn view_roads(
            &mut self,
            longitude: f64,
            latitude: f64,
        ) -> Result<(Vec<MercatorRoad>, bool), Error> {
            self.calls += 1;
            self.renderer.view_roads(self.source, longitude, latitude)
        }
    }

    #[test]
    fn ambiguous_parallel_roads_do_not_synthesize_a_route() {
        let roads = vec![
            (vec![[-4.0, -150.0], [-4.0, 350.0]], "primary", "none", 1),
            (vec![[4.0, -150.0], [4.0, 350.0]], "primary", "none", 1),
        ];
        let mut renderer = MapRenderer::default();
        let mut source = FakeMapboxSource::new(roads);
        let mut synth = VehicleNaviRouteSynthesizer::new();
        assert!(synth
            .synthesize_with_renderer(
                Some(&gps_origin()),
                Some(&inst("turn", "right", 450.0)),
                &mut renderer,
                &mut source,
                10.0,
            )
            .unwrap()
            .is_none());
        assert_eq!(synth.last_failure(), Some("match_ego"));
    }

    #[test]
    fn segmented_single_road_vertices_do_not_self_reject_match_ego() {
        let roads = vec![(
            vec![
                [-1.5, -150.0],
                [-1.5, -3.0],
                [-1.5, 2.8],
                [-1.2, 8.0],
                [-1.0, 350.0],
            ],
            "primary",
            "none",
            0,
        )];
        let mut renderer = MapRenderer::default();
        let mut source = FakeMapboxSource::new(roads);
        let mut synth = VehicleNaviRouteSynthesizer::new();
        let res = synth
            .synthesize_with_renderer(
                Some(&gps_origin()),
                Some(&inst("continue", "straight", 300.0)),
                &mut renderer,
                &mut source,
                10.0,
            )
            .unwrap();
        assert!(res.is_some());
        assert_eq!(synth.last_failure(), None);
    }

    #[test]
    fn s_bend_before_turn_reaches_the_actual_junction_and_holds_through_it() {
        let roads = vec![
            (
                vec![
                    [-100.0, -80.0],
                    [0.0, 0.0],
                    [46.0, 32.0],
                    [46.0, 46.0],
                    [35.0, 58.0],
                    [34.0, 66.0],
                    [42.0, 75.0],
                    [59.0, 84.0],
                    [53.0, 106.0],
                    [55.0, 160.0],
                ],
                "street",
                "none",
                0,
            ),
            (
                vec![
                    [59.0, 84.0],
                    [72.0, 76.0],
                    [85.0, 72.0],
                    [109.0, 74.0],
                    [170.0, 90.0],
                ],
                "street",
                "none",
                0,
            ),
        ];
        let mut renderer = MapRenderer::default();
        let mut source = FakeMapboxSource::new(roads);
        let mut synth = VehicleNaviRouteSynthesizer::new();
        let (route, _) = synth
            .synthesize_with_renderer(
                Some(&gps(0.0, 0.0, 55.0, 10.0, 10.0)),
                Some(&inst("turn", "right", 124.0)),
                &mut renderer,
                &mut source,
                10.0,
            )
            .unwrap()
            .expect("s-bend turn should synthesize");
        assert!(route.last().unwrap()[0] > ORIGIN_LON + 0.0014);
        let rem = synth.locked_junction_remaining().unwrap();
        assert!((rem - 126.0).abs() <= 3.0, "rem={rem}");
        for (t, x, y, heading, dist) in [
            (15.0, 46.0, 46.0, 325.0, 55.0),
            (20.0, 34.0, 66.0, 15.0, 30.0),
            (26.0, 72.0, 76.0, 114.0, 0.0),
        ] {
            let held = synth
                .synthesize_with_renderer(
                    Some(&gps(x, y, heading, 10.0, t)),
                    Some(&inst("turn", "right", dist)),
                    &mut renderer,
                    &mut source,
                    t,
                )
                .unwrap()
                .expect("must stay locked");
            assert_eq!(held.0, route);
        }
    }

    #[test]
    fn sharp_approach_does_not_cross_unverified_connections() {
        for case in ["different_road", "junction", "hairpin"] {
            let corner = if case == "hairpin" {
                [-50.0, 50.0]
            } else {
                [-50.0, 90.0]
            };
            let approach = vec![[0.0, -100.0], [0.0, 80.0]];
            let exit_road = vec![corner, [corner[0], corner[1] + 80.0]];
            let mut lines = if case != "different_road" {
                let mut combined = approach;
                combined.push(corner);
                vec![combined]
            } else {
                vec![approach, vec![[0.0, 80.0], corner]]
            };
            if case == "junction" {
                lines.push(vec![[0.0, 150.0], [0.0, 80.0]]);
            }
            lines.push(exit_road);
            lines.push(vec![corner, [-120.0, corner[1]]]);
            let roads: Vec<RoadSpec> = lines
                .into_iter()
                .map(|line| (line, "street", "none", 1))
                .collect();
            let mut renderer = MapRenderer::default();
            let mut source = FakeMapboxSource::new(roads);
            let mut synth = VehicleNaviRouteSynthesizer::new();
            assert!(
                synth
                    .synthesize_with_renderer(
                        Some(&gps_origin()),
                        Some(&inst("turn", "right", 135.0)),
                        &mut renderer,
                        &mut source,
                        10.0,
                    )
                    .unwrap()
                    .is_none(),
                "case={case}"
            );
        }
    }

    #[test]
    fn unmapped_turn_clips_long_approach_then_withholds_route() {
        let mut renderer = MapRenderer::default();
        let mut source =
            FakeMapboxSource::new(vec![(vec![[0.0, -100.0], [0.0, 350.0]], "street", "none", 0)]);
        let mut synth = VehicleNaviRouteSynthesizer::new();
        let (route, _) = synth
            .synthesize_with_renderer(
                Some(&gps_origin()),
                Some(&inst("turn", "right", 200.0)),
                &mut renderer,
                &mut source,
                10.0,
            )
            .unwrap()
            .expect("clipped approach");
        let expected_lat = gps(0.0, 185.0, 0.0, 10.0, 10.0).latitude;
        assert!((route.last().unwrap()[1] - expected_lat).abs() < 1e-5);
        assert!(!synth.is_locked());
        assert!(synth
            .synthesize_with_renderer(
                Some(&gps_origin()),
                Some(&inst("turn", "right", 170.0)),
                &mut renderer,
                &mut source,
                11.0,
            )
            .unwrap()
            .is_none());
        assert_eq!(synth.last_failure(), Some("unmatched_turn"));
    }

    #[test]
    fn two_shape_points_alone_do_not_establish_a_turn_after_a_sharp_bend() {
        let roads = vec![(
            vec![[0.0, -100.0], [0.0, 80.0], [-50.0, 90.0], [-50.0, 170.0]],
            "street",
            "none",
            0,
        )];
        let mut renderer = MapRenderer::default();
        let mut source = FakeMapboxSource::new(roads);
        let mut synth = VehicleNaviRouteSynthesizer::new();
        assert!(synth
            .synthesize_with_renderer(
                Some(&gps_origin()),
                Some(&inst("turn", "right", 130.0)),
                &mut renderer,
                &mut source,
                10.0,
            )
            .unwrap()
            .is_none());
    }

    #[test]
    fn nearby_fork_or_merge_is_not_a_single_road() {
        for direction in [1.0, -1.0] {
            let mut branch = vec![[-1.5, 2.8 * direction], [5.0, 350.0 * direction]];
            if direction < 0.0 {
                branch.reverse();
            }
            let roads = vec![
                (
                    vec![[-1.5, -150.0], [-1.5, 2.8 * direction], [-1.5, 350.0]],
                    "primary",
                    "none",
                    1,
                ),
                (branch, "primary", "none", 1),
            ];
            let mut renderer = MapRenderer::default();
            let mut source = FakeMapboxSource::new(roads);
            let mut synth = VehicleNaviRouteSynthesizer::new();
            assert!(synth
                .synthesize_with_renderer(
                    Some(&gps_origin()),
                    Some(&inst("continue", "straight", 300.0)),
                    &mut renderer,
                    &mut source,
                    10.0,
                )
                .unwrap()
                .is_none());
            assert_eq!(synth.last_failure(), Some("match_ego"));
        }
    }

    #[test]
    fn missing_tiles_distinguished_from_empty_map() {
        let mut synth = VehicleNaviRouteSynthesizer::new();
        for (missing, expected) in [(true, "tiles"), (false, "no_roads")] {
            let mut renderer = MapRenderer::default();
            let mut source = FakeMapboxSource::new(Vec::new());
            source.missing = missing;
            assert!(synth
                .synthesize_with_renderer(
                    Some(&gps_origin()),
                    Some(&inst("continue", "straight", 300.0)),
                    &mut renderer,
                    &mut source,
                    10.0,
                )
                .unwrap()
                .is_none());
            assert_eq!(synth.last_failure(), Some(expected));
        }
        synth.reset();
        assert_eq!(synth.last_failure(), None);
    }

    #[test]
    fn equally_plausible_nearby_turns_do_not_choose_arbitrarily() {
        let roads = vec![
            (vec![[0.0, -150.0], [0.0, 350.0]], "primary", "none", 1),
            (vec![[0.0, 70.0], [220.0, 70.0]], "secondary", "none", 1),
            (vec![[0.0, 90.0], [220.0, 90.0]], "secondary", "none", 1),
        ];
        let mut renderer = MapRenderer::default();
        let mut source = FakeMapboxSource::new(roads);
        let mut synth = VehicleNaviRouteSynthesizer::new();
        assert!(synth
            .synthesize_with_renderer(
                Some(&gps_origin()),
                Some(&inst("turn", "right", 80.0)),
                &mut renderer,
                &mut source,
                10.0,
            )
            .unwrap()
            .is_none());
    }

    #[test]
    fn straight_distant_maneuver_renders_valid_nav_map() {
        let mut renderer = MapRenderer::default();
        let mut source = FakeMapboxSource::new(cross_roads());
        let mut synth = VehicleNaviRouteSynthesizer::new();
        let (route, (lon, lat, brg)) = synth
            .synthesize_with_renderer(
                Some(&gps(0.0, 0.0, 0.0, 10.0, 10.0)),
                Some(&inst("turn", "right", 450.0)),
                &mut renderer,
                &mut source,
                10.0,
            )
            .unwrap()
            .expect("straight distant route");
        let hdg_err = angle_diff_deg(0.0, brg).abs();
        assert!(hdg_err < 2.0, "brg={brg}");
        assert!(route.iter().all(|p| (p[0] - ORIGIN_LON).abs() < 0.0002));
        let rendered = renderer
            .render(
                &mut source,
                Position {
                    latitude: lat,
                    longitude: lon,
                    bearing: brg,
                },
                Some(&route),
            )
            .unwrap();
        assert!(rendered.valid());
        assert!(rendered.image.contains(&ROUTE_INTENSITY));
    }

    #[test]
    fn right_turn_selects_east_branch_and_locks_through_intersection() {
        let mut renderer = MapRenderer::default();
        let mut source = FakeMapboxSource::new(cross_roads());
        let mut synth = VehicleNaviRouteSynthesizer::new();
        let (route, (lon, lat, brg)) = synth
            .synthesize_with_renderer(
                Some(&gps(0.0, 0.0, 0.0, 10.0, 10.0)),
                Some(&inst("turn", "right", 80.0)),
                &mut renderer,
                &mut source,
                10.0,
            )
            .unwrap()
            .expect("right turn");
        assert!(route.last().unwrap()[0] > ORIGIN_LON + 0.0012);
        assert!(renderer
            .render(
                &mut source,
                Position {
                    latitude: lat,
                    longitude: lon,
                    bearing: brg,
                },
                Some(&route),
            )
            .unwrap()
            .valid());

        let (route_hold, pose_hold) = synth
            .synthesize_with_renderer(
                Some(&gps(5.0, 80.0, 45.0, 10.0, 14.0)),
                Some(&inst("turn", "right", -10.0)),
                &mut renderer,
                &mut source,
                14.0,
            )
            .unwrap()
            .expect("locked through intersection");
        assert_eq!(route_hold, route);
        assert!(renderer
            .render(
                &mut source,
                Position {
                    latitude: pose_hold.1,
                    longitude: pose_hold.0,
                    bearing: pose_hold.2,
                },
                Some(&route_hold),
            )
            .unwrap()
            .valid());
    }

    #[test]
    fn left_turn_selects_west_branch() {
        let mut renderer = MapRenderer::default();
        let mut source = FakeMapboxSource::new(cross_roads());
        let mut synth = VehicleNaviRouteSynthesizer::new();
        let (route, _) = synth
            .synthesize_with_renderer(
                Some(&gps(0.0, 0.0, 0.0, 10.0, 10.0)),
                Some(&inst("turn", "left", 80.0)),
                &mut renderer,
                &mut source,
                10.0,
            )
            .unwrap()
            .expect("left turn");
        assert!(route.last().unwrap()[0] < ORIGIN_LON - 0.0012);
    }

    #[test]
    fn highway_off_ramp_right_prefers_motorway_link() {
        let roads = vec![
            (
                vec![[0.0, -150.0], [0.0, 100.0], [0.0, 350.0]],
                "motorway",
                "none",
                1,
            ),
            (
                vec![[0.0, 100.0], [25.0, 160.0], [70.0, 220.0], [140.0, 260.0]],
                "motorway_link",
                "none",
                1,
            ),
        ];
        let mut renderer = MapRenderer::default();
        let mut source = FakeMapboxSource::new(roads);
        let mut synth = VehicleNaviRouteSynthesizer::new();
        let (route, (lon, lat, brg)) = synth
            .synthesize_with_renderer(
                Some(&gps(0.0, 0.0, 0.0, 25.0, 10.0)),
                Some(&inst("off ramp", "right", 100.0)),
                &mut renderer,
                &mut source,
                10.0,
            )
            .unwrap()
            .expect("off ramp");
        assert!(route.last().unwrap()[0] > ORIGIN_LON + 0.0008);
        assert!(renderer
            .render(
                &mut source,
                Position {
                    latitude: lat,
                    longitude: lon,
                    bearing: brg,
                },
                Some(&route),
            )
            .unwrap()
            .valid());
    }

    #[test]
    fn bridge_overpass_never_turns_onto_road_underneath() {
        let roads = vec![
            (
                vec![[0.0, -150.0], [0.0, 80.0], [0.0, 320.0]],
                "motorway",
                "bridge",
                1,
            ),
            (
                vec![[-200.0, 80.0], [0.0, 80.0], [200.0, 80.0]],
                "secondary",
                "none",
                0,
            ),
        ];
        let mut renderer = MapRenderer::default();
        let mut source = FakeMapboxSource::new(roads);
        let mut synth = VehicleNaviRouteSynthesizer::new();
        assert!(synth
            .synthesize_with_renderer(
                Some(&gps_origin()),
                Some(&inst("turn", "right", 80.0)),
                &mut renderer,
                &mut source,
                10.0,
            )
            .unwrap()
            .is_none());
    }

    #[test]
    fn oneway_street_blocks_wrong_way_turn_and_supports_reverse_oneway() {
        let roads = vec![
            (
                vec![[0.0, -150.0], [0.0, 80.0], [0.0, 320.0]],
                "primary",
                "none",
                0,
            ),
            // One-way going WEST only (east -> west): turning right (east) is illegal.
            (
                vec![[220.0, 80.0], [0.0, 80.0], [-220.0, 80.0]],
                "secondary",
                "none",
                1,
            ),
        ];
        let mut renderer = MapRenderer::default();
        let mut source = FakeMapboxSource::new(roads);
        let mut synth = VehicleNaviRouteSynthesizer::new();
        assert!(synth
            .synthesize_with_renderer(
                Some(&gps_origin()),
                Some(&inst("turn", "right", 80.0)),
                &mut renderer,
                &mut source,
                10.0,
            )
            .unwrap()
            .is_none());
        let (left_route, _) = synth
            .synthesize_with_renderer(
                Some(&gps_origin()),
                Some(&inst("turn", "left", 80.0)),
                &mut renderer,
                &mut source,
                10.0,
            )
            .unwrap()
            .expect("legal left turn");
        assert!(left_route.last().unwrap()[0] < ORIGIN_LON - 0.0012);

        // Now mark the same east->west geometry as oneway = -1 (traffic flows west -> east).
        let reverse_roads = vec![
            (
                vec![[0.0, -150.0], [0.0, 80.0], [0.0, 320.0]],
                "primary",
                "none",
                0,
            ),
            (
                vec![[220.0, 80.0], [0.0, 80.0], [-220.0, 80.0]],
                "secondary",
                "none",
                -1,
            ),
        ];
        let mut renderer_rev = MapRenderer::default();
        let mut source_rev = FakeMapboxSource::new(reverse_roads);
        let mut synth_rev = VehicleNaviRouteSynthesizer::new();
        assert!(synth_rev
            .synthesize_with_renderer(
                Some(&gps_origin()),
                Some(&inst("turn", "left", 80.0)),
                &mut renderer_rev,
                &mut source_rev,
                10.0,
            )
            .unwrap()
            .is_none());
        let (right_route, _) = synth_rev
            .synthesize_with_renderer(
                Some(&gps_origin()),
                Some(&inst("turn", "right", 80.0)),
                &mut renderer_rev,
                &mut source_rev,
                10.0,
            )
            .unwrap()
            .expect("legal right turn on reverse oneway");
        assert!(right_route.last().unwrap()[0] > ORIGIN_LON + 0.0012);
    }

    #[test]
    fn fail_closed_when_off_road_or_missing_turn() {
        let mut renderer = MapRenderer::default();
        let mut source = FakeMapboxSource::new(vec![(
            vec![[0.0, -150.0], [0.0, 320.0]],
            "primary",
            "none",
            0,
        )]);
        let mut synth = VehicleNaviRouteSynthesizer::new();
        assert!(synth
            .synthesize_with_renderer(
                Some(&gps(50.0, 0.0, 0.0, 10.0, 10.0)),
                Some(&inst("turn", "right", 400.0)),
                &mut renderer,
                &mut source,
                10.0,
            )
            .unwrap()
            .is_none());
        assert!(synth
            .synthesize_with_renderer(
                Some(&gps_origin()),
                Some(&inst("turn", "right", 90.0)),
                &mut renderer,
                &mut source,
                10.0,
            )
            .unwrap()
            .is_none());
    }

    #[test]
    fn stock_navi_map_active_gating_and_carplay_guidance() {
        let mut input = StockNaviInput {
            carrot_man_valid: true,
            vehicle_navi_available: true,
            x_turn_info: 2,
            active_carrot: 5,
            ..StockNaviInput::default()
        };
        assert!(stock_navi_map_active(&input, 777, false, true, true));
        assert!(!stock_navi_map_active(&input, 777, false, true, false));
        input.remote = "192.168.1.10".into();
        assert!(!stock_navi_map_active(&input, 777, false, true, true));
        input.remote.clear();
        input.carrot_navi_connected = true;
        assert!(!stock_navi_map_active(&input, 777, false, true, true));
        input.carrot_navi_connected = false;

        // With externalRouteActive present, stale remote IP / Waze (2) / rear-camera (3) do not block.
        input.external_route_active = Some(false);
        input.remote = "192.168.1.10".into();
        input.active_carrot = 2;
        assert!(stock_navi_map_active(&input, 777, false, true, true));
        input.active_carrot = 3;
        assert!(stock_navi_map_active(&input, 777, false, true, true));
        input.external_route_active = Some(true);
        assert!(!stock_navi_map_active(&input, 777, false, true, true));

        // CarPlay/TMAP guidance-only turn_info 9 or 10 enables mapsd NOO even when xTurnInfo < 0.
        for turn_info in [9i8, 10] {
            let mut cp = StockNaviInput {
                carrot_man_valid: true,
                vehicle_navi_available: true,
                x_turn_info: -1,
                car_state_valid: true,
                vehicle_navi_turn_info: turn_info,
                ..StockNaviInput::default()
            };
            assert!(stock_navi_map_active(&cp, 777, false, true, true));
            cp.vehicle_navi_turn_info = -1;
            assert!(!stock_navi_map_active(&cp, 777, false, true, true));
        }
    }

    #[test]
    fn stock_navi_roundabout_renders_approach_without_inventing_exit() {
        let mut renderer = MapRenderer::default();
        let mut source = FakeMapboxSource::new(cross_roads());
        let mut synth = VehicleNaviRouteSynthesizer::new();
        assert!(synth
            .synthesize_with_renderer(
                Some(&gps_origin()),
                Some(&inst("roundabout", "left", 450.0)),
                &mut renderer,
                &mut source,
                10.0,
            )
            .unwrap()
            .is_some());
        let (route, _) = synth
            .synthesize_with_renderer(
                Some(&gps_origin()),
                Some(&inst("roundabout", "left", 80.0)),
                &mut renderer,
                &mut source,
                10.1,
            )
            .unwrap()
            .expect("clipped roundabout approach");
        let max_lat = route.iter().map(|p| p[1]).fold(f64::NEG_INFINITY, f64::max);
        let expected_lat = enu_point_to_lonlat(0.0, 30.0).1;
        assert!((max_lat - expected_lat).abs() < 0.00002);
        assert!(synth
            .synthesize_with_renderer(
                Some(&gps_origin()),
                Some(&inst("roundabout", "left", 40.0)),
                &mut renderer,
                &mut source,
                10.2,
            )
            .unwrap()
            .is_none());
        assert!(synth
            .synthesize_with_renderer(
                Some(&gps_origin()),
                Some(&inst("continue", "straight", 80.0)),
                &mut renderer,
                &mut source,
                10.3,
            )
            .unwrap()
            .is_some());
    }

    fn city_arc(radius: f64, degrees: f64, side: f64) -> Vec<RoadSpec> {
        let steps = ((radius * degrees.to_radians() / 7.).round() as i32).max(3);
        city_arc_steps(radius, degrees, side, steps)
    }

    fn city_arc_steps(radius: f64, degrees: f64, side: f64, steps: i32) -> Vec<RoadSpec> {
        let mut pts: Vec<_> = (0..=steps)
            .map(|n| {
                let a = degrees.to_radians() * f64::from(n) / f64::from(steps);
                [side * radius * (1. - a.cos()), 80. + radius * a.sin()]
            })
            .collect();
        let end = *pts.last().unwrap();
        pts.push([
            end[0] + side * 130. * degrees.to_radians().sin(),
            end[1] + 130. * degrees.to_radians().cos(),
        ]);
        vec![cross_roads().remove(0), (pts, "secondary", "none", 1)]
    }

    #[test]
    fn short_city_arc_never_skips_an_intermediate_map_vertex() {
        for offset in [-2.5, 2.5] {
            let mut roads = city_arc_steps(12., 90., 1., 2);
            let pts = &mut roads[1].0;
            let (a, b) = (pts[1], pts[2]);
            let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
            let scale = offset / dx.hypot(dy);
            pts.insert(
                2,
                [
                    (a[0] + b[0]) / 2. - scale * dy,
                    (a[1] + b[1]) / 2. + scale * dx,
                ],
            );
            let mut synth = VehicleNaviRouteSynthesizer::new();
            synth
                .synthesize_with_renderer(
                    Some(&gps_origin()),
                    Some(&inst("turn", "right", 80.)),
                    &mut MapRenderer::default(),
                    &mut FakeMapboxSource::new(roads),
                    10.,
                )
                .unwrap();
            let curve = synth.turn_status().and_then(|s| s.curve);
            if offset < 0. {
                assert!(curve.is_none()); // intervening edge reverses the bend
            } else {
                // Keep the tighter result from the 3 m pass, not the joined 12 m estimate.
                assert!((curve.unwrap()[1] - 9.6).abs() < 0.6);
            }
        }
    }

    #[test]
    fn short_city_arc_needs_both_tangents() {
        for (kind, modifier, side, degrees, radius) in [
            ("turn", "right", 1., 90., 15.),
            ("notification", "slight left", -1., 60., 16.),
            ("notification", "sharp right", 1., 120., 12.),
        ] {
            for edit in [
                "full",
                "no exit",
                "wrong exit",
                "single",
                "wide",
                "ambiguous",
            ] {
                let mut roads = city_arc_steps(
                    if edit == "wide" { 32. } else { radius },
                    degrees,
                    side,
                    if edit == "single" { 1 } else { 2 },
                );
                let pts = &mut roads[1].0;
                match edit {
                    "no exit" => {
                        pts.pop();
                    }
                    "wrong exit" => {
                        let end = pts[pts.len() - 2];
                        *pts.last_mut().unwrap() = [end[0] + side * 120., end[1] - 120.];
                    }
                    "ambiguous" => {
                        roads.push((vec![[0., 80.], [side * 100., 100.]], "secondary", "none", 1))
                    }
                    _ => {}
                }
                let mut synth = VehicleNaviRouteSynthesizer::new();
                let result = synth
                    .synthesize_with_renderer(
                        Some(&gps_origin()),
                        Some(&inst(kind, modifier, 80.)),
                        &mut MapRenderer::default(),
                        &mut FakeMapboxSource::new(roads),
                        10.,
                    )
                    .unwrap();
                if kind == "notification" {
                    assert!(result.is_none());
                }
                let curve = synth.turn_status().and_then(|s| s.curve);
                let expected = match edit {
                    "full" => 0,
                    "ambiguous" => 16,
                    _ => 17,
                };
                assert_eq!(
                    synth.turn_probe(true, true, false).1,
                    expected,
                    "{modifier} {edit}"
                );
                if edit == "full" {
                    let [entry, r] = curve.unwrap_or_else(|| panic!("{modifier}"));
                    assert!((entry - 80.).abs() < 1. && (r / radius - 1.).abs() < 0.15);
                } else {
                    assert!(curve.is_none(), "{modifier} {edit}");
                }
            }
        }
    }

    #[test]
    fn city_curves_track_real_vertices_and_keep_notifications_out_of_the_model() {
        for (kind, modifier, side, degrees, tight) in [
            ("turn", "right", 1., 90., 12.),
            ("turn", "left", -1., 90., 12.),
            ("notification", "sharp right", 1., 120., 16.),
            ("notification", "slight left", -1., 60., 15.),
        ] {
            for radius in [tight, 45.] {
                let mut renderer = MapRenderer::default();
                let mut source = FakeMapboxSource::new(city_arc(radius, degrees, side));
                let mut synth = VehicleNaviRouteSynthesizer::new();
                for (distance, north, now) in [(87., 0., 10_f64), (48., 37., 11.), (48., 37., 15.)]
                {
                    let mut nav = inst(kind, modifier, distance);
                    if kind == "notification" {
                        nav.all_maneuvers.clear();
                    }
                    let fix = gps(0., north, 0., 10., now.min(11.));
                    let result = synth
                        .synthesize_with_renderer(
                            Some(&fix),
                            Some(&nav),
                            &mut renderer,
                            &mut source,
                            now,
                        )
                        .unwrap();
                    if kind == "notification" {
                        assert!(result.is_none() && synth.ramp_status().is_none());
                        assert_eq!(synth.missing_branch(), 0);
                    }
                    let status = synth.turn_status().unwrap();
                    if now == 15. {
                        assert!(status.curve.is_none());
                    } else {
                        let [entry, measured] = status.curve.expect("supported city curve");
                        assert!((entry - (80. - north)).abs() < 1.);
                        assert!((measured / radius - 1.).abs() < 0.18);
                    }
                }
            }
        }
    }

    #[test]
    fn city_curves_reject_sparse_opposite_ambiguous_and_link_roads() {
        let mut ambiguous = city_arc(42., 90., 1.);
        ambiguous.push((vec![[0., 105.], [170., 105.]], "secondary", "none", 0));
        let mut link = city_arc(42., 90., 1.);
        link[1].1 = "primary_link";
        for (roads, distance) in [
            (cross_roads(), 80.),
            (fork_roads(15.), 80.),
            (ambiguous, 80.),
            (city_arc(42., 90., -1.), 80.),
            (city_arc(42., 90., 1.), 108.),
            (link, 80.),
        ] {
            let mut renderer = MapRenderer::default();
            let mut source = FakeMapboxSource::new(roads);
            let mut synth = VehicleNaviRouteSynthesizer::new();
            synth
                .synthesize_with_renderer(
                    Some(&gps_origin()),
                    Some(&inst("turn", "right", distance)),
                    &mut renderer,
                    &mut source,
                    10.,
                )
                .unwrap();
            assert!(synth.turn_status().is_none_or(|s| s.curve.is_none()));
        }
    }

    #[test]
    fn speed_probe_requires_confirmed_notice_and_exclusive_stock_route() {
        for (info, display, valid) in [(12, 0x44, false), (-1, 0x45, true)] {
            let mut input = StockNaviInput {
                carrot_man_valid: true,
                vehicle_navi_available: true,
                car_state_valid: true,
                can_valid: true,
                vehicle_navi_turn_source: 1,
                vehicle_navi_turn_info: info,
                vehicle_navi_turn_display_type: display,
                turn_notice_speed_valid: valid,
                ..StockNaviInput::default()
            };
            assert!(!stock_navi_map_active(&input, 777, false, true, true));
            assert!(stock_notice_probe_active(&input, 777, false, true, true));
            assert!(!stock_notice_probe_active(&input, 777, true, true, true));
            assert!(!stock_notice_probe_active(&input, 777, false, false, true));
            assert!(!stock_notice_probe_active(&input, 777, false, true, false));
            for bad in [
                StockNaviInput {
                    can_timeout: true,
                    ..input.clone()
                },
                StockNaviInput {
                    turn_distance_unconfirmed: true,
                    ..input.clone()
                },
                StockNaviInput {
                    vehicle_navi_turn_source: 2,
                    ..input.clone()
                },
                StockNaviInput {
                    external_route_active: Some(true),
                    ..input.clone()
                },
                StockNaviInput {
                    carrot_navi_connected: true,
                    ..input.clone()
                },
            ] {
                assert!(!stock_notice_probe_active(&bad, 777, false, true, true));
            }
            if valid {
                input.turn_notice_speed_valid = false;
                assert!(!stock_notice_probe_active(&input, 777, false, true, true));
            }
        }
    }

    #[test]
    fn city_curve_clock_label_and_following_reverse_bend_only_allow_tighter_targets() {
        for radius in [14., 45.] {
            for notice in [false, true] {
                let (mut roads, nav) = if notice {
                    (
                        city_arc(radius, 115., -1.),
                        inst("notification", "slight left", 80.),
                    )
                } else {
                    (city_arc(radius, 90., 1.), inst("turn", "right", 80.))
                };
                if !notice {
                    roads[1].0.pop();
                    let [x, y] = *roads[1].0.last().unwrap();
                    roads[1].0.extend([
                        [x + 7., y],
                        [x + 13., y + 3.],
                        [x + 18., y + 8.],
                        [x + 30., y + 40.],
                    ]);
                }
                let mut renderer = MapRenderer::default();
                let mut source = FakeMapboxSource::new(roads);
                let mut synth = VehicleNaviRouteSynthesizer::new();
                synth
                    .synthesize_with_renderer(
                        Some(&gps_origin()),
                        Some(&nav),
                        &mut renderer,
                        &mut source,
                        10.,
                    )
                    .unwrap();
                assert_eq!(synth.turn_status().unwrap().curve.is_some(), radius < 25.);
            }
        }
    }

    #[test]
    fn city_curve_tracks_the_incoming_road_then_disarms_on_a_new_distance() {
        let mut renderer = MapRenderer::default();
        let mut source = FakeMapboxSource::new(city_arc(15., 90., 1.));
        let mut synth = VehicleNaviRouteSynthesizer::new();
        for (north, dist, confirmed) in [
            (0., 80., true),
            (60., 20., true),
            (79., 1., true),
            (79., 27., false),
            (79., 2., false),
        ] {
            let now = 10. + north / 10.;
            synth
                .synthesize_with_renderer(
                    Some(&gps(0., north, 0., 10., now)),
                    Some(&inst("turn", "right", dist)),
                    &mut renderer,
                    &mut source,
                    now,
                )
                .unwrap();
            assert_eq!(
                synth.turn_status().and_then(|s| s.curve).is_some(),
                confirmed
            );
        }
    }

    /// Feed (east, north, bearing, distance) samples one second apart; the last curve wins.
    fn right_turn_curves(
        roads: Vec<RoadSpec>,
        samples: &[(f64, f64, f64, f64)],
    ) -> (VehicleNaviRouteSynthesizer, Vec<Option<[f64; 2]>>) {
        let mut renderer = MapRenderer::default();
        let mut source = FakeMapboxSource::new(roads);
        let mut synth = VehicleNaviRouteSynthesizer::new();
        let mut curves = Vec::new();
        for (i, &(east, north, bearing, distance)) in samples.iter().enumerate() {
            let now = 10. + i as f64;
            synth
                .synthesize_with_renderer(
                    Some(&gps(east, north, bearing, 10., now)),
                    Some(&inst("turn", "right", distance)),
                    &mut renderer,
                    &mut source,
                    now,
                )
                .unwrap();
            curves.push(synth.turn_status().and_then(|s| s.curve));
        }
        (synth, curves)
    }

    #[test]
    fn city_curve_recovers_after_a_poor_first_fix_or_distance() {
        for (east, distance) in [(13., 80.), (0., 100.), (0., 120.), (0., 55.)] {
            let samples = [
                (east, 0., 0., distance),
                (0., 10., 0., 70.),
                (13., 20., 0., 60.),
            ];
            let (_, curves) = right_turn_curves(city_arc(16., 90., 1.), &samples);
            assert!(curves[0].is_none(), "{east} {distance}");
            let [entry, radius] = curves[1].unwrap_or_else(|| panic!("{east} {distance}"));
            assert!((entry - 70.).abs() < 1. && (radius / 16. - 1.).abs() < 0.18);
            // Every later fix still has to qualify by itself.
            assert!(curves[2].is_none());
        }
    }

    #[test]
    fn city_angle_only_lock_gets_one_same_junction_retry() {
        let mut sparse = city_arc(16., 90., 1.);
        for (first_y, radius, recover) in [
            (190., 16., true),
            (160., 16., false),
            (210., 16., false),
            (190., 45., false),
        ] {
            sparse[1].0 = vec![[0., 80.], [110., first_y]];
            let (mut synth, curves) = right_turn_curves(sparse.clone(), &[(0., 0., 0., 80.)]);
            assert!(synth.locked.is_some() && synth.turn_status().is_some() && curves[0].is_none());
            let mut renderer = MapRenderer::default();
            let mut source = FakeMapboxSource::new(city_arc(radius, 90., 1.));
            for (t, north) in [(10.5, 5.), (11., 10.)] {
                synth
                    .synthesize_with_renderer(
                        Some(&gps(0., north, 0., 10., t)),
                        Some(&inst("turn", "right", 80. - north)),
                        &mut renderer,
                        &mut source,
                        t,
                    )
                    .unwrap();
                let curve = synth.turn_status().unwrap().curve;
                assert_eq!(curve.is_some(), t == 11. && recover);
                if let Some([entry, measured]) = curve {
                    assert!((entry - 70.).abs() < 1. && (measured - radius).abs() < 3.);
                }
            }
            assert!(synth.locked.unwrap().curve_retry.is_infinite());
        }
    }

    #[test]
    fn city_curve_never_moves_to_another_junction() {
        // The first distance selected the far turn at 80 m, the corrected one means 65 m.
        let mut roads = city_arc(12., 90., 1.);
        roads.push((vec![[0., 65.], [170., 65.]], "secondary", "none", 0));
        let samples: Vec<_> = (0..5)
            .map(|i| {
                let i = f64::from(i);
                (0., 10. * i, 0., if i == 0. { 105. } else { 66. - 10. * i })
            })
            .collect();
        assert!(right_turn_curves(roads, &samples).1.iter().all(Option::is_none));

        // A parallel road 18 m away has its own turn at the same distance.
        let mut roads = city_arc(16., 90., 1.);
        roads.extend(city_arc(12., 90., 1.).into_iter().map(|(pts, class, detail, oneway)| {
            (pts.into_iter().map(|[x, y]| [x + 18., y]).collect(), class, detail, oneway)
        }));
        let (synth, _) = right_turn_curves(roads, &[(0., 0., 0., 100.), (18., 10., 0., 70.)]);
        assert!(synth.locked.is_none_or(|lock| lock.city_curve.is_none()));
    }

    #[test]
    fn city_turn_angle_never_comes_from_an_earlier_fork() {
        let (sin, cos) = 15_f64.to_radians().sin_cos();
        let mut roads = cross_roads();
        roads.push((vec![[0., 60.], [240. * sin, 60. + 240. * cos]], "secondary", "none", 0));
        let samples: Vec<_> = (0..5)
            .map(|i| {
                let i = f64::from(i);
                (0., 10. * i, 0., if i == 0. { 120. } else { 65. - 10. * i })
            })
            .collect();
        for n in 1..=samples.len() {
            let (synth, _) = right_turn_curves(roads.clone(), &samples[..n]);
            assert!(synth.turn_status().is_none_or(|s| (s.angle - 90.).abs() < 1.), "{n}");
        }
    }

    #[test]
    fn city_turn_angle_never_comes_from_a_parallel_road() {
        let mut roads = city_arc(16., 60., 1.);
        roads.extend(city_arc(12., 120., 1.).into_iter().map(|(pts, class, detail, oneway)| {
            (pts.into_iter().map(|[x, y]| [x + 18., y]).collect(), class, detail, oneway)
        }));
        let first = (0., 0., 0., 100.);
        let alone = right_turn_curves(roads.clone(), &[first]).0.turn_status().unwrap().angle;
        let (synth, _) = right_turn_curves(roads, &[first, (18., 10., 0., 70.)]);
        assert!(synth.turn_status().is_none_or(|s| s.angle == alone));
    }

    #[test]
    fn city_curve_retry_needs_a_new_fix_and_a_plausible_heading() {
        let bad = [(0., 48., 35., 32.); 4];
        let (_, curves) = right_turn_curves(city_arc(16., 90., 1.), &bad);
        assert!(curves.iter().all(Option::is_none));

        let mut renderer = MapRenderer::default();
        let mut source = FakeMapboxSource::new(city_arc(16., 90., 1.));
        let mut synth = VehicleNaviRouteSynthesizer::new();
        for (now, distance) in [(10., 100.), (11., 80.), (11.1, 70.), (11.2, 89.), (11.4, 80.)] {
            synth
                .synthesize_with_renderer(
                    Some(&gps(0., 0., 0., 10., 10.)),
                    Some(&inst("turn", "right", distance)),
                    &mut renderer,
                    &mut source,
                    now,
                )
                .unwrap();
            assert!(synth.turn_status().unwrap().curve.is_none(), "{now}");
        }
    }

    #[test]
    fn final_fix_tie_cannot_raise_a_target_or_renew_measurement_time() {
        for (radius, age, north, keep) in [
            (15., 0.6, 77., true),
            (45., 0.6, 77., false),
            (15., 0.95, 77., false),
            (15., 0.6, 99., false),
        ] {
            let mut renderer = MapRenderer::default();
            let mut source = FakeMapboxSource::new(city_arc(radius, 120., 1.));
            let mut synth = VehicleNaviRouteSynthesizer::new();
            synth
                .synthesize_with_renderer(
                    Some(&gps(0., 75., 0., 6., 10.)),
                    Some(&inst("notification", "sharp right", 5.)),
                    &mut renderer,
                    &mut source,
                    10.,
                )
                .unwrap();
            let previous = synth.turn_status.as_mut().unwrap().curve.take();
            assert!(previous.is_some());
            synth.keep_final_curve(
                previous,
                &gps(0., north, 0., 6., 10. + age),
                10. + age,
                ("notification", "sharp right", 3.),
            );
            let status = synth.turn_status().unwrap();
            assert_eq!(status.curve.is_some(), keep);
            assert_eq!(status.mono, 10.);
        }
    }

    #[test]
    fn city_turn_status_reports_real_junction_angle_and_atomic_round_trip() {
        let cases = [
            (cross_roads(), "turn", "right", 80.0, 90.0),
            (cross_roads(), "turn", "left", 80.0, 90.0),
            (fork_roads(20.0), "turn", "right", 80.0, 20.0),
            (fork_roads(45.0), "turn", "right", 95.0, 45.0),
        ];
        let dir = std::env::temp_dir().join(format!("mapsd-turn-status-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("turn.json");
        let synth = VehicleNaviRouteSynthesizer::new();
        for (enabled, fix, retry, expected) in [
            (false, true, false, 10),
            (true, false, false, 11),
            (true, true, true, 26),
            (true, true, false, 27),
        ] {
            let (status, reason) = synth.turn_probe(enabled, fix, retry);
            assert_eq!((status, reason), (None, expected));
            write_turn_probe(None, reason, &path).unwrap();
            assert_eq!(read_turn_status(&path), None);
            let data: serde_json::Value =
                serde_json::from_slice(&std::fs::read(&path).unwrap()).unwrap();
            assert_eq!(data, serde_json::json!({"curveReason": expected}));
        }
        for (roads, mtype, mmod, mdist, expected) in cases {
            let mut renderer = MapRenderer::default();
            let mut source = FakeMapboxSource::new(roads);
            let mut synth = VehicleNaviRouteSynthesizer::new();
            let _ = synth
                .synthesize_with_renderer(
                    Some(&gps_origin()),
                    Some(&inst(mtype, mmod, mdist)),
                    &mut renderer,
                    &mut source,
                    10.0,
                )
                .unwrap();
            let status = synth.turn_status().expect("turn status populated");
            assert_eq!(status.modifier, mmod);
            assert_eq!(status.mono, 10.0);
            assert!(
                (status.angle - expected).abs() <= 3.0,
                "angle={} expected={expected}",
                status.angle
            );
            write_turn_status(Some(status), &path).unwrap();
            assert_eq!(read_turn_status(&path).as_ref(), Some(status));
            assert_eq!(synth.turn_probe(true, true, false).1, 17);
            write_turn_probe(Some(status), 17, &path).unwrap();
            assert_eq!(read_turn_status(&path).as_ref(), Some(status));
            let data: serde_json::Value =
                serde_json::from_slice(&std::fs::read(&path).unwrap()).unwrap();
            assert_eq!(data["curveReason"], 17);
            write_turn_status(None, &path).unwrap();
            assert_eq!(read_turn_status(&path), None);
        }
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn city_turn_status_keeps_sharpest_and_clears_for_other_maneuvers() {
        let mut roads = fork_roads(20.0);
        roads.push((vec![[0.0, 110.0], [200.0, 110.0]], "secondary", "none", 0));
        let mut renderer = MapRenderer::default();
        let mut source = FakeMapboxSource::new(roads);
        let mut synth = VehicleNaviRouteSynthesizer::new();
        let _ = synth
            .synthesize_with_renderer(
                Some(&gps_origin()),
                Some(&inst("turn", "right", 80.0)),
                &mut renderer,
                &mut source,
                10.0,
            )
            .unwrap();
        assert!((synth.turn_status().unwrap().angle - 90.0).abs() <= 3.0);
        let _ = synth
            .synthesize_with_renderer(
                Some(&gps_origin()),
                Some(&inst("turn", "right", 400.0)),
                &mut renderer,
                &mut source,
                11.0,
            )
            .unwrap();
        assert!(synth.turn_status().is_none());
        let _ = synth
            .synthesize_with_renderer(
                Some(&gps_origin()),
                Some(&inst("fork", "right", 80.0)),
                &mut renderer,
                &mut source,
                12.0,
            )
            .unwrap();
        assert!(synth.turn_status().is_none());
    }

    #[test]
    fn straight_cruise_caches_route_and_invalidates_for_turns_or_heading() {
        let roads = vec![
            (
                vec![[0.0, -150.0], [0.0, 80.0], [0.0, 500.0]],
                "primary",
                "none",
                0,
            ),
            (
                vec![[-220.0, 80.0], [0.0, 80.0], [220.0, 80.0]],
                "secondary",
                "none",
                0,
            ),
        ];
        let mut renderer = MapRenderer::default();
        let mut source = FakeMapboxSource::new(roads);
        let mut view = CountingView {
            renderer: &mut renderer,
            source: &mut source,
            calls: 0,
        };
        let mut synth = VehicleNaviRouteSynthesizer::new();

        let r0 = synth
            .synthesize(
                Some(&gps(0.0, 0.0, 0.0, 10.0, 10.0)),
                Some(&inst("turn", "right", 600.0)),
                &mut view,
                10.0,
            )
            .unwrap()
            .expect("initial straight");
        assert_eq!(view.calls, 1);

        let r1 = synth
            .synthesize(
                Some(&gps(0.0, 40.0, 0.0, 10.0, 12.0)),
                Some(&inst("turn", "right", 560.0)),
                &mut view,
                12.0,
            )
            .unwrap()
            .expect("cached 1");
        let r2 = synth
            .synthesize(
                Some(&gps(0.0, 80.0, 0.0, 10.0, 14.0)),
                Some(&inst("continue", "straight", 500.0)),
                &mut view,
                14.0,
            )
            .unwrap()
            .expect("cached 2");
        assert_eq!(r1.0, r0.0);
        assert_eq!(r2.0, r0.0);
        assert_eq!(view.calls, 1);

        // Heading deviation > 35 deg invalidates cache.
        let _ = synth
            .synthesize(
                Some(&gps(0.0, 80.0, 50.0, 10.0, 15.0)),
                Some(&inst("continue", "straight", 500.0)),
                &mut view,
                15.0,
            )
            .unwrap();
        assert_eq!(view.calls, 2);

        // Entering TURN_LOOKAHEAD_M invalidates straight cache.
        let r_turn = synth
            .synthesize(
                Some(&gps(0.0, 0.0, 0.0, 10.0, 16.0)),
                Some(&inst("turn", "right", 80.0)),
                &mut view,
                16.0,
            )
            .unwrap()
            .expect("turn matched");
        assert!(r_turn.0.last().unwrap()[0] > ORIGIN_LON + 0.0012);
        assert!((synth.turn_status().unwrap().angle - 90.0).abs() <= 3.0);
        assert_eq!(view.calls, 3);
    }

    #[test]
    fn carplay_roundabout_far_approach_caches_and_clips_when_close() {
        let roads = vec![
            (
                vec![[0.0, -150.0], [0.0, 80.0], [0.0, 500.0]],
                "primary",
                "none",
                0,
            ),
            (
                vec![[-220.0, 80.0], [0.0, 80.0], [220.0, 80.0]],
                "secondary",
                "none",
                0,
            ),
        ];
        let mut renderer = MapRenderer::default();
        let mut source = FakeMapboxSource::new(roads);
        let mut view = CountingView {
            renderer: &mut renderer,
            source: &mut source,
            calls: 0,
        };
        let mut synth = VehicleNaviRouteSynthesizer::new();

        let r0 = synth
            .synthesize(
                Some(&gps(0.0, 0.0, 0.0, 10.0, 10.0)),
                Some(&inst("roundabout", "left", 900.0)),
                &mut view,
                10.0,
            )
            .unwrap()
            .expect("far roundabout 0");
        let r1 = synth
            .synthesize(
                Some(&gps(0.0, 40.0, 0.0, 10.0, 12.0)),
                Some(&inst("roundabout", "left", 860.0)),
                &mut view,
                12.0,
            )
            .unwrap()
            .expect("far roundabout 1");
        assert_eq!(r1.0, r0.0);
        assert_eq!(view.calls, 1);

        let r2 = synth
            .synthesize(
                Some(&gps(0.0, 0.0, 0.0, 10.0, 13.0)),
                Some(&inst("roundabout", "left", 80.0)),
                &mut view,
                13.0,
            )
            .unwrap()
            .expect("clipped roundabout");
        assert_eq!(view.calls, 2);
        let max_lat = r2.0.iter().map(|p| p[1]).fold(f64::NEG_INFINITY, f64::max);
        assert!((max_lat - enu_point_to_lonlat(0.0, 30.0).1).abs() < 0.00002);
    }

    #[test]
    fn route_curves_finds_apex_radius() {
        let mut pts = vec![[0.0, -100.0]];
        for deg in (0..=90i32).step_by(5) {
            let t = f64::from(deg).to_radians();
            pts.push([60.0 - 60.0 * t.cos(), 60.0 * t.sin()]);
        }
        pts.push([160.0, 60.0]);
        let curves = route_curves(&pts);
        assert_eq!(curves.len(), 1);
        let (s_apex, radius, _) = curves[0];
        assert!((radius - 60.0).abs() <= 9.0, "radius={radius}");
        assert!(100.0 < s_apex && s_apex < 100.0 + 0.5 * std::f64::consts::PI * 60.0);
        assert!(route_curves(&[[0.0, 0.0], [0.0, 300.0]]).is_empty());
    }

    #[test]
    fn off_ramp_reports_link_curves_ahead_and_follows_progress() {
        let mut renderer = MapRenderer::default();
        let mut source = FakeMapboxSource::new(loop_ramp_roads());
        let mut synth = VehicleNaviRouteSynthesizer::new();
        let res = synth
            .synthesize_with_renderer(
                Some(&gps(0.0, 0.0, 0.0, 25.0, 10.0)),
                Some(&inst("off ramp", "right", 100.0)),
                &mut renderer,
                &mut source,
                10.0,
            )
            .unwrap();
        assert!(res.is_some());
        let status = synth.ramp_status().expect("ramp status");
        assert_eq!(status.mono, 10.0);
        assert_eq!(status.curves.len(), 1);
        let [dist, radius] = status.curves[0];
        assert!((radius - 60.0).abs() <= 12.0, "radius={radius}");
        assert!(140.0 < dist && dist < 230.0, "dist={dist}");

        let dir = std::env::temp_dir().join(format!("mapsd-ramp-status-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("ramp.json");
        write_ramp_status(Some(status), &path).unwrap();
        assert_eq!(read_ramp_status(&path).as_ref(), Some(status));
        write_ramp_status(None, &path).unwrap();
        assert_eq!(read_ramp_status(&path), None);
        let _ = std::fs::remove_dir_all(&dir);

        let _ = synth
            .synthesize_with_renderer(
                Some(&gps(0.0, 60.0, 0.0, 25.0, 12.0)),
                Some(&inst("off ramp", "right", 40.0)),
                &mut renderer,
                &mut source,
                12.0,
            )
            .unwrap();
        let next_dist = synth.ramp_status().unwrap().curves[0][0];
        assert!((next_dist - (dist - 60.0)).abs() <= 8.0, "next_dist={next_dist}");
    }

    #[test]
    fn main_road_curves_are_not_ramp_curves() {
        let mut line = vec![[0.0, -150.0], [0.0, 120.0]];
        for deg in (10..=90i32).step_by(10) {
            let a = f64::from(deg).to_radians();
            line.push([150.0 - 150.0 * a.cos(), 120.0 + 150.0 * a.sin()]);
        }
        line.push([400.0, 270.0]);
        let mut renderer = MapRenderer::default();
        let mut source = FakeMapboxSource::new(vec![(line, "motorway", "none", 1)]);
        let mut synth = VehicleNaviRouteSynthesizer::new();
        assert!(synth
            .synthesize_with_renderer(
                Some(&gps(0.0, 0.0, 0.0, 25.0, 10.0)),
                Some(&inst("off ramp", "right", 600.0)),
                &mut renderer,
                &mut source,
                10.0,
            )
            .unwrap()
            .is_some());
        assert!(synth.ramp_status().unwrap().curves.is_empty());
    }

    #[test]
    fn lock_releases_on_expiry_reroute_jump_or_past_junction() {
        let mut renderer = MapRenderer::default();
        let mut source = FakeMapboxSource::new(cross_roads());
        let mut synth = VehicleNaviRouteSynthesizer::new();
        let _ = synth
            .synthesize_with_renderer(
                Some(&gps(0.0, 0.0, 0.0, 10.0, 10.0)),
                Some(&inst("turn", "right", 80.0)),
                &mut renderer,
                &mut source,
                10.0,
            )
            .unwrap()
            .expect("locked");
        assert!(synth.is_locked());

        // TBT jump > 60 m releases the old lock and synthesizes straight for the distant turn.
        let (rerouted, _) = synth
            .synthesize_with_renderer(
                Some(&gps(0.0, 10.0, 0.0, 10.0, 11.0)),
                Some(&inst("turn", "right", 400.0)),
                &mut renderer,
                &mut source,
                11.0,
            )
            .unwrap()
            .expect("rerouted straight");
        assert!(!synth.is_locked());
        assert!(rerouted.iter().all(|p| (p[0] - ORIGIN_LON).abs() < 0.0002));

        // Re-lock and check expiry after LOCK_TIMEOUT_S.
        let _ = synth
            .synthesize_with_renderer(
                Some(&gps(0.0, 0.0, 0.0, 10.0, 20.0)),
                Some(&inst("turn", "right", 80.0)),
                &mut renderer,
                &mut source,
                20.0,
            )
            .unwrap()
            .expect("re-locked");
        assert!(synth.is_locked());
        // Beyond lock expiry at 35s with unmatched turn -> fails closed instead of holding stale lock.
        let mut empty_renderer = MapRenderer::default();
        let mut straight_only = FakeMapboxSource::new(vec![(
            vec![[0.0, -150.0], [0.0, 320.0]],
            "primary",
            "none",
            0,
        )]);
        assert!(synth
            .synthesize_with_renderer(
                Some(&gps(0.0, 10.0, 0.0, 10.0, 35.0)),
                Some(&inst("turn", "right", 70.0)),
                &mut empty_renderer,
                &mut straight_only,
                35.0,
            )
            .unwrap()
            .is_none());
        assert!(!synth.is_locked());
    }
}
