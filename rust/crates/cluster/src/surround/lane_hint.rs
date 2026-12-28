//! Lane number estimated for the lane card when the car does not report one.
//! Fills gaps in the display only, never `StockLanes` or the planner.
use super::lines::STOP_KPH;
use crate::{
    config::YELLOW,
    models::{ClusterUiState, ObjectKind, StockLanes},
    scene::RADAR_CROSS_TRAFFIC_MIN_LATERAL_SPEED_MPS,
};
use num_traits::ToPrimitive;

const CONFIRM_S: f64 = 0.65;
const CROSS_CONFIRM_S: f64 = 0.15;
const HOLD_S: f64 = 2.0;
const NEVER: f64 = f64::NEG_INFINITY;

pub struct LaneHint {
    total: i64,
    shown: i64,
    pending: i64,
    last: f64,
    seen: f64,
    since: f64,
    approach: i64,
    crossed: i64,
    near_at: f64,
    crossed_at: f64,
    extra: i64,
    checking: i64,
    checking_since: f64,
    supported: f64,
    changing_at: f64,
    wide_at: f64,
}
impl Default for LaneHint {
    fn default() -> Self {
        Self {
            total: 0,
            shown: 0,
            pending: 0,
            last: NEVER,
            seen: NEVER,
            since: NEVER,
            approach: 0,
            crossed: 0,
            near_at: NEVER,
            crossed_at: NEVER,
            extra: 0,
            checking: 0,
            checking_since: NEVER,
            supported: NEVER,
            changing_at: NEVER,
            wide_at: NEVER,
        }
    }
}

fn number(lane: i64) -> f64 {
    lane.to_f64().unwrap_or(0.0)
}

/// Every row up to `lane` holds moving traffic, and the far row is occupied.
fn traffic_rows(state: &ClusterUiState, lane: i64) -> (bool, bool) {
    let mut rows = 0_i64;
    let mut far = false;
    let (mut nearest, mut furthest) = (f64::INFINITY, 0.0_f64);
    for point in &state.radar_points {
        let Some(speed) = point
            .absolute_speed_kph
            .filter(|speed| (0.0..f64::INFINITY).contains(speed))
        else {
            continue;
        };
        if point.source != "cornerRadar"
            || point.valid != Some(1)
            || point.promotion_held
            || point.motion_consistent == Some(false)
            || !matches!(
                point.object_kind,
                None | Some(ObjectKind::Car | ObjectKind::Truck)
            )
            || !(0.0..=30.0).contains(&point.longitudinal_m)
            || point.lateral_speed_mps.unwrap_or(0.0).abs()
                >= RADAR_CROSS_TRAFFIC_MIN_LATERAL_SPEED_MPS
        {
            continue;
        }
        let side = -point.lateral_m / state.lane_width_m;
        if !(0.55..=number(lane) + 0.45).contains(&side) {
            continue;
        }
        let Some(row) = side.round_ties_even().to_i64() else {
            continue;
        };
        if (side - number(row)).abs() > 0.45 || !(1..=62).contains(&row) {
            continue;
        }
        far |= row == lane;
        if speed >= 3.0 {
            rows |= 1 << (row - 1);
            nearest = nearest.min(side);
            furthest = furthest.max(side);
        }
    }
    // Two tracks straddling a rounding boundary need not be in two rows.
    (
        rows == (1 << lane) - 1 && furthest - nearest >= number(lane) - 1.25,
        far,
    )
}

/// The stock camera can still see a solid yellow centre line when vision
/// measures the opposing carriageway as more room on the left.
fn left_centerline(state: &ClusterUiState) -> bool {
    state.lanes.iter().any(|line| {
        line.visible
            && (-0.75..=-0.25).contains(&line.offset)
            && line.color == YELLOW
            && line.style == "solid"
    })
}

impl LaneHint {
    pub fn reset(&mut self) {
        *self = Self::default();
    }

    /// The lane centre moves away from the car, then jumps across it when the
    /// model starts following the adjacent lane.
    fn crossing(&mut self, state: &ClusterUiState, now: f64) -> i64 {
        let direction = i64::from(state.right_signal) - i64::from(state.left_signal);
        let width = state.lane_width_m;
        let offset = state
            .camera_lane_center_offset_m
            .filter(|offset| offset.is_finite());
        let (Some(offset), true) = (
            offset,
            direction != 0 && state.speed_kph >= 5.0 && (2.4..=4.6).contains(&width),
        ) else {
            self.approach = 0;
            self.crossed = 0;
            return 0;
        };
        if self.crossed != direction || now - self.crossed_at > 1.0 {
            self.crossed = 0;
        }
        if self.approach != direction || now - self.near_at > 0.6 {
            self.approach = 0;
        }
        let shift = number(direction) * offset;
        let side = if direction > 0 { "right" } else { "left" };
        if state.lane_change_phase == "changing"
            && state.lane_change.as_deref() == Some(side)
            && shift <= -0.25 * width
        {
            self.approach = direction;
            self.near_at = now;
        } else if self.approach != 0 && shift >= 0.12 * width {
            self.crossed = direction;
            self.crossed_at = now;
            self.approach = 0;
        }
        self.crossed
    }

    /// A turn pocket can add a row to the left of the mapped through lanes.
    fn extra_row(&mut self, state: &ClusterUiState, now: f64) -> i64 {
        let lane = self.shown;
        if self.extra != lane + 1 {
            self.extra = 0;
        }
        if state.speed_kph <= STOP_KPH {
            self.checking = 0;
            return self.extra;
        }
        let width = state.lane_width_m;
        if !(2..=4).contains(&lane)
            || !(2.4..=4.6).contains(&width)
            || (self.extra == 0 && !state.extra_left_lane_visible)
            || left_centerline(state)
        {
            self.extra = 0;
            self.checking = 0;
            return 0;
        }
        if state.lane_change_phase == "changing" {
            self.changing_at = now;
        }
        // Keep the shown row while the driver signals or the camera is briefly
        // between markings.
        let left = state
            .left_road_edge_distance_m
            .filter(|left| ((number(lane) - 1.25) * width..=20.0).contains(left));
        let (Some(left), true) = (
            left,
            state.steering_angle_deg.unwrap_or(0.0).abs() <= 10.0 && now - self.changing_at >= 0.35,
        ) else {
            self.checking = 0;
            if self.crossed != 0 || now - self.supported > HOLD_S + 0.35 {
                self.extra = 0;
            }
            return self.extra;
        };
        // Require a visible neighbouring lane and separate rows of moving
        // traffic. Neither shoulder width nor parked cars can add a lane.
        let (moving, far) = traffic_rows(state, lane);
        if self.extra != 0 && far {
            self.supported = now;
        }
        // In a queue the next car may take several seconds to become visible.
        // Allow the extra time only while the camera still sees enough road.
        if left >= (number(lane) - 0.5) * width {
            self.wide_at = now;
        }
        let queued = state.speed_kph < 15.0 && now - self.wide_at <= CONFIRM_S;
        if now - self.supported > if queued { 2.0 * HOLD_S } else { HOLD_S } {
            self.extra = 0;
        }
        if state.extra_left_lane_visible
            && moving
            && (lane < self.total || left >= (number(lane) - 0.4) * width)
        {
            if self.checking != lane {
                self.checking = lane;
                self.checking_since = now;
            } else if now - self.checking_since >= CONFIRM_S {
                self.extra = lane + 1;
                self.supported = now;
            }
        } else {
            self.checking = 0;
        }
        self.extra
    }

    fn candidate(&self, state: &ClusterUiState, total: i64) -> i64 {
        if total == 1 || left_centerline(state) {
            return 1;
        }
        // These are margins outside the ego lane, not distances from the
        // vehicle centre. Normalizing both sides helps on narrower roads.
        let margin = |value: Option<f64>| value.filter(|value| (0.0..=20.0).contains(value));
        let width = if (2.4..=4.6).contains(&state.lane_width_m) {
            state.lane_width_m
        } else {
            3.5
        };
        let (mut low, mut high) = (
            1 + i64::from(state.extra_left_lane_visible),
            total - i64::from(state.extra_right_lane_visible),
        );
        if low > high {
            (low, high) = (1, total);
        }
        if low == high {
            return low;
        }
        let slots = match (
            margin(state.left_road_edge_distance_m),
            margin(state.right_road_edge_distance_m),
        ) {
            (Some(left), Some(right)) => {
                if left + right < 0.5 * width {
                    return 0;
                }
                number(total - 1) * left / (left + right)
            }
            (Some(left), None) => left / width,
            (None, Some(right)) => number(total - 1) - right / width,
            (None, None) => return 0,
        };
        // Allow some jitter around the midpoint between two lane numbers.
        if (low..=high).contains(&self.shown) && (slots - number(self.shown - 1)).abs() < 0.7 {
            return self.shown;
        }
        (1 + (slots + 0.5).floor().to_i64().unwrap_or(0)).clamp(low, high)
    }

    /// Estimated lane to show, or zero to show the reported one.
    pub fn update(
        &mut self,
        state: &ClusterUiState,
        lanes: Option<StockLanes>,
        now: Option<f64>,
    ) -> i64 {
        let (Some(now), true) = (
            now,
            lanes.is_none_or(|lanes| (1..15).contains(&lanes.total)),
        ) else {
            self.reset();
            return 0;
        };
        let Some(lanes) = lanes else {
            // Hide immediately on missing CAN, but keep the previous position
            // across a single dropped frame. Do not advance its timestamp.
            self.pending = 0;
            self.checking = 0;
            self.approach = 0;
            self.crossed = 0;
            return 0;
        };
        if (1..=lanes.total).contains(&lanes.current) && !lanes.estimated {
            self.reset();
            self.last = now;
            self.total = lanes.total;
            self.shown = lanes.current;
            self.seen = now;
            return 0;
        }
        if self.total != lanes.total || !(0.0..=0.4).contains(&(now - self.last)) {
            self.reset();
        }
        self.last = now;
        self.total = lanes.total;
        let hint = self.position(state, lanes, now);
        match self.extra_row(state, now) {
            0 => hint,
            extra => extra,
        }
    }

    fn position(&mut self, state: &ClusterUiState, lanes: StockLanes, now: f64) -> i64 {
        let crossing = self.crossing(state, now);
        if (1..=lanes.total).contains(&lanes.current) {
            self.shown = lanes.current;
            self.pending = 0;
            self.seen = now;
            // Use the boundary estimate unless an extra row is verified.
            return 0;
        }
        if self.shown != 0 && (0.0..=STOP_KPH).contains(&state.speed_kph) {
            self.pending = 0;
            self.seen = now;
            return self.shown;
        }
        let candidate = self.candidate(state, lanes.total);
        if candidate == 0 {
            self.pending = 0;
            if now - self.seen > HOLD_S {
                self.shown = 0;
            }
            return self.shown;
        }
        self.seen = now;
        if candidate != self.pending {
            self.pending = candidate;
            self.since = now;
        }
        let fast = crossing != 0
            && candidate == self.shown + crossing
            && now - self.since.max(self.crossed_at) >= CROSS_CONFIRM_S;
        if self.shown == 0 || now - self.since >= CONFIRM_S || fast {
            if self.shown != candidate {
                self.crossed = 0;
            }
            self.shown = candidate;
        }
        self.shown
    }
}
