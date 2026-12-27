//! Stock lane strip and selected turn for the display, never a control input
//! (`cluster_stock_guidance.py`).
use super::{Data, Projection};
use crate::models::{
    AssistActivity, ForkCurves, ModelPathPoint, RearLamps, StockFork, StockLanes, StockTurn,
};
use std::collections::VecDeque;

const NEVER: f64 = f64::NEG_INFINITY;

/// Clock inputs of one displayed frame.
#[derive(Clone, Copy)]
pub(crate) struct FrameClock {
    /// `carState` time.
    pub event: f64,
    /// When the HUD draws it. Replay uses the event time.
    pub display: f64,
    pub valid: bool,
    /// `CLOCK_BOOTTIME - CLOCK_MONOTONIC` of this host.
    pub can_offset: f64,
}
impl FrameClock {
    pub fn replay(event: f64, valid: bool) -> Self {
        Self {
            event,
            display: event,
            valid,
            can_offset: 0.0,
        }
    }
    fn age(self) -> f64 {
        self.display - self.event
    }
}

fn within(age: f64, limit: f64) -> bool {
    (0.0..=limit).contains(&age)
}

/// Short history: logs interleave services out of timestamp order, so a newer
/// carControl must not leak into an earlier carState.
pub(super) struct Activity {
    samples: VecDeque<(f64, Option<AssistActivity>)>,
    active: f64,
    output: f64,
    accel: Option<f64>,
}
impl Default for Activity {
    fn default() -> Self {
        Self {
            samples: VecDeque::with_capacity(32),
            active: NEVER,
            output: NEVER,
            accel: None,
        }
    }
}
impl Activity {
    pub fn control(&mut self, control: Data<'_>, time: f64, valid: bool) {
        let sample = control
            .field("latActive")
            .boolean()
            .zip(control.field("longActive").boolean())
            .filter(|_| valid)
            .map(|(lateral, longitudinal)| AssistActivity {
                lateral,
                longitudinal,
            });
        if self.samples.len() == 32 {
            self.samples.pop_front();
        }
        self.samples.push_back((time, sample));
    }
    pub fn selfdrive(&mut self, drive: Data<'_>, time: f64, valid: bool) {
        let active = valid && drive.flag("enabled", false) && drive.flag("active", false);
        self.active = if active { time } else { NEVER };
    }
    pub fn output(&mut self, output: Data<'_>, time: f64, valid: bool) {
        self.output = time;
        self.accel = output
            .field("actuatorsOutput")
            .field("accel")
            .float()
            .filter(|_| valid);
    }
    fn assist(&self, clock: FrameClock) -> Option<AssistActivity> {
        if !within(clock.age(), 0.30) {
            return None;
        }
        let (stamp, sample) = self
            .samples
            .iter()
            .rev()
            .find(|(stamp, _)| *stamp <= clock.display)?;
        sample.filter(|_| clock.display - stamp <= 0.30)
    }
    /// Suppress the display instead of substituting a planned or measured value.
    fn sent_accel(&self, now: f64) -> Option<f64> {
        let (stamp, _) = self.samples.back()?;
        (within(now - self.active, 0.20)
            && within(now - self.output, 0.10)
            && within(now - stamp, 0.10))
        .then_some(self.accel)
        .flatten()
    }
}

struct LaneView {
    stamp: f64,
    left: f64,
    right: f64,
    edge: [bool; 2],
    room: [bool; 2],
    neighbor: [bool; 2],
}

/// Read-only lane strip. A navigation count alone says nothing about the car's lane.
pub(super) struct LaneDisplay {
    last: f64,
    candidate: i64,
    since: f64,
    total: i64,
    view: Option<LaneView>,
    outer_lock: bool,
}
impl Default for LaneDisplay {
    fn default() -> Self {
        Self {
            last: NEVER,
            candidate: 0,
            since: 0.0,
            total: 0,
            view: None,
            outer_lock: false,
        }
    }
}
/// One valid `modelV2` sample of the near field.
pub(super) struct ModelLanes<'a> {
    pub lines: &'a [Vec<ModelPathPoint>],
    pub edges: &'a [Vec<ModelPathPoint>],
    pub probabilities: Data<'a>,
    pub deviations: Data<'a>,
}
impl LaneDisplay {
    const CONFIRM_S: f64 = 0.35;

    pub fn model(&mut self, stamp: f64, model: Option<&ModelLanes<'_>>) {
        self.view = model.and_then(|model| lane_view(stamp, model));
    }
    fn unlock(&mut self) {
        self.candidate = 0;
        self.outer_lock = false;
    }
    pub fn read(&mut self, car: Data<'_>, clock: FrameClock) -> Option<StockLanes> {
        if !within(clock.event - self.last, 0.30) {
            self.unlock();
        }
        self.last = clock.event;
        if !clock.valid
            || !within(clock.age(), 0.30)
            || !car.flag("canValid", false)
            || car.flag("canTimeout", false)
        {
            self.unlock();
            return None;
        }
        let count_of = |name: &str| car.field(name).int().unwrap_or(0);
        // Use a lane and its count from the same producer. Never pair a partial
        // display estimate with the independent navigation camera estimate.
        let mut lane = count_of("stockDisplayCurrentLane");
        let mut count = count_of("stockDisplayLaneCount");
        if lane == 0 && count == 0 {
            lane = count_of("vehicleNaviCurrentLane");
            count = count_of("vehicleNaviLaneCount");
        }
        let total = match count_of("stockMapLaneCount") {
            0 => count_of("vehicleNaviMappedLaneCount"),
            total => total,
        };
        if 1 <= lane && lane <= count && count < 15 && (total == 0 || count == total) {
            self.candidate = 0;
            self.outer_lock = count == 3 && lane != 2;
            return Some(self.snapshot(count, lane, false));
        }
        if !(1..15).contains(&total) {
            self.unlock();
            return None;
        }
        // Vision is on the HUD's monotonic clock. Only the CAN stamps use the offset.
        let view = self
            .view
            .as_ref()
            .filter(|view| within(clock.display - view.stamp, 0.25));
        // Never reinterpret a conflicting or malformed estimate as a valid lane.
        let edge = if lane != 0 || count != 0 {
            None
        } else {
            boundary_lane(car, total, clock.display + clock.can_offset, view)
        };
        if edge.is_none() || total != 3 {
            self.outer_lock = false;
        }
        // A centerline changing colour without any lateral movement need
        // not mean a lane change. Avoid counting opposing traffic as lane 1.
        let edge = edge
            .filter(|edge| !(self.outer_lock && *edge == 2))
            .unwrap_or(0);
        if edge != self.candidate || self.total != total {
            self.candidate = edge;
            self.since = clock.event;
        }
        if edge != 0 && clock.event - self.since >= Self::CONFIRM_S {
            self.outer_lock = total == 3 && edge != 2;
            return Some(self.snapshot(total, edge, true));
        }
        Some(self.snapshot(total, 0, false))
    }
    fn snapshot(&mut self, total: i64, current: i64, estimated: bool) -> StockLanes {
        self.total = total;
        StockLanes {
            total,
            current,
            estimated,
        }
    }
}

fn lane_view(stamp: f64, model: &ModelLanes<'_>) -> Option<LaneView> {
    let probabilities = model.probabilities.items();
    let deviations = model.deviations.items();
    if model.lines.len() != 4
        || model.edges.len() != 2
        || probabilities.len() != 4
        || deviations.len() != 2
    {
        return None;
    }
    let near = |line: &[ModelPathPoint]| {
        line.first()
            .filter(|point| point.forward_m <= 2.0)
            .map(|point| point.lateral_m)
    };
    let outer_left = near(&model.lines[0])?;
    let left = near(&model.lines[1])?;
    let right = near(&model.lines[2])?;
    let outer_right = near(&model.lines[3])?;
    let edges = [near(&model.edges[0])?, near(&model.edges[1])?];
    let deviation = [deviations[0].float()?, deviations[1].float()?];
    if deviation.iter().any(|value| *value < 0.0) {
        return None;
    }
    let probability = |index: usize| probabilities[index].float().unwrap_or(f64::NAN);
    let sure = 0.55..=1.0;
    if !(left < 0.0
        && 0.0 < right
        && (2.4..=4.6).contains(&(right - left))
        && sure.contains(&probability(1))
        && sure.contains(&probability(2)))
    {
        return None;
    }
    // A shoulder alone is not a lane. Look for a second lane marking at a
    // plausible spacing and enough pavement on the same side.
    let margins = [left - edges[0], edges[1] - right];
    let spacing = [left - outer_left, outer_right - right];
    let outer = [probability(0), probability(3)];
    let mut view = LaneView {
        stamp,
        left,
        right,
        edge: [false; 2],
        room: [false; 2],
        neighbor: [false; 2],
    };
    for side in 0..2 {
        // The far edge of a wide road can be poorly localized even when the next
        // lane marking is clear. Keep the near-edge check strict.
        let next = (0.35..=1.0).contains(&outer[side]) && (2.4..=4.6).contains(&spacing[side]);
        view.room[side] = (2.5..=24.0).contains(&margins[side])
            && (deviation[side] <= 2.5 || (next && outer[side] >= 0.55));
        view.edge[side] = (-0.3..=1.8).contains(&margins[side])
            && deviation[side] <= 0.8
            && (0.0..=0.20).contains(&outer[side]);
        view.neighbor[side] = view.room[side] && next;
    }
    Some(view)
}

/// `None` breaks continuity. Zero means geometry is still reliable but the
/// markings are insufficient to assign a lane number.
fn boundary_lane(car: Data<'_>, total: i64, now: f64, view: Option<&LaneView>) -> Option<i64> {
    let speed = car.number("vEgo", 0.0);
    if car.flag("leftBlinker", false)
        || car.flag("rightBlinker", false)
        || speed < 2.8
        || car.number("steeringAngleDeg", 0.0).abs() >= 30.0
    {
        return None;
    }
    let recent = |stamp: Data<'_>| {
        stamp
            .float()
            .is_some_and(|stamp| stamp > 0.0 && within(now - stamp / 1e9, 0.25))
    };
    let geometry = car.field("stockLaneGeometry");
    if !recent(car.field("laneLineInfoMonoTime"))
        || !recent(geometry.field("receivedMonoTime"))
        || !geometry.flag("leftValid", false)
        || !geometry.flag("rightValid", false)
    {
        return None;
    }
    let left = geometry.field("leftPositionM").float()?;
    let right = geometry.field("rightPositionM").float()?;
    if !(left < 0.0
        && 0.0 < right
        && (2.4..=4.6).contains(&(right - left))
        && (left + right).abs() <= 1.2)
    {
        return None;
    }
    let left_line = car.field("leftLaneLine").int().unwrap_or(0);
    let right_line = car.field("rightLaneLine").int().unwrap_or(0);
    let left_edge = matches!(left_line, 21 | 24) || matches!(left_line.rem_euclid(10), 3 | 8);
    let right_edge = matches!(right_line.rem_euclid(10), 3 | 8);
    if total > 1 && left_edge && right_line == 10 {
        return Some(1);
    }
    if total > 1 && right_edge && left_line == 10 {
        return Some(total);
    }
    // White solid lines can also be interior. Require independent vision
    // evidence for the edge and the lane on the other side of the car.
    let Some(view) =
        view.filter(|view| (view.left - left).abs() <= 0.55 && (view.right - right).abs() <= 0.55)
    else {
        return Some(0);
    };
    if total == 1 {
        return Some(i64::from(
            view.edge[0]
                && view.edge[1]
                && (left_edge || left_line == 11)
                && (right_edge || right_line == 11),
        ));
    }
    let open = |line: i64, side: usize| {
        (line == 10 && view.room[side]) || (matches!(line, 11 | 14) && view.neighbor[side])
    };
    if (left_edge || matches!(left_line, 11 | 14)) && view.edge[0] && open(right_line, 1) {
        return Some(1);
    }
    if (right_edge || matches!(right_line, 11 | 14 | 21 | 24)) && view.edge[1] && open(left_line, 0)
    {
        return Some(total);
    }
    let middle =
        total == 3 && left_line == 10 && right_line == 10 && view.neighbor[0] && view.neighbor[1];
    Some(if middle { 2 } else { 0 })
}

fn display_fork(car: Data<'_>, info: i64, path_fresh: bool) -> Option<StockTurn> {
    let fork = car.field("stockDisplayFork");
    let distance = fork.field("distanceM").float()?;
    if distance <= 0.0 || distance > 2000.0 {
        return None;
    }
    let selected_deg = fork.field("selectedDeg").float()?;
    let other_deg = fork.field("otherDeg").float()?;
    let side = if selected_deg < other_deg { 3 } else { 4 };
    // A selected highway exit can leave a perfectly straight main road.
    // Require the live route for this display-only case, including on replay.
    let exit = other_deg == 0.0
        && info == -1
        && car.flag("vehicleNaviControlledAccessRoad", false)
        && car.field("vehicleNaviCurveRouteState").int() == Some(1)
        && car.flag("vehicleNaviCurveRouteActive", false);
    if !((selected_deg * other_deg < 0.0 || exit)
        && (5.0..45.0).contains(&(selected_deg - other_deg).abs())
        && (info == -1 || info == side))
    {
        return None;
    }
    if info == side {
        let turn = car.number("vehicleNaviTurnDistance", 0.0);
        if turn <= 0.0 || (turn - distance).abs() >= 1.0 {
            return None;
        }
    }
    let curve = |name: &str| -> Option<[i32; 10]> {
        let values = fork.field(name).items();
        let values: Vec<i32> = values
            .into_iter()
            .map(|value| {
                value
                    .int()
                    .and_then(|value| i32::try_from(value).ok())
                    .filter(|value| value.abs() <= 4000)
            })
            .collect::<Option<_>>()?;
        values.try_into().ok()
    };
    Some(StockTurn {
        info: side,
        distance_m: distance,
        path_fresh,
        fork: Some(StockFork {
            selected_deg,
            other_deg,
            curves: curve("selectedCurve")
                .zip(curve("otherCurve"))
                .filter(|_| path_fresh)
                .map(|(selected, other)| ForkCurves { selected, other }),
        }),
        ..StockTurn::default()
    })
}

fn stock_turn(car: Data<'_>, clock: FrameClock, path_fresh: bool) -> Option<StockTurn> {
    if !clock.valid
        || !within(clock.age(), 0.30)
        || !car.flag("canValid", false)
        || car.flag("canTimeout", false)
    {
        return None;
    }
    let source = car.field("vehicleNaviTurnSource").int().unwrap_or(0);
    let info = car.field("vehicleNaviTurnInfo").int().unwrap_or(-1);
    if source == 1 && car.flag("vehicleNaviTurnDistanceUnconfirmed", false) {
        // The new icon can arrive one CAN update before its own distance.
        return None;
    }
    let route = car.field("vehicleNaviCurveRouteState").int().unwrap_or(0);
    let selected = route == 1 && car.flag("vehicleNaviCurveRouteActive", false);
    match (source, info) {
        // The display pair comes from its own calculated-route receiver. A curve speed
        // source can be unavailable (3) between sparse segment messages.
        (2, -1) => {
            return (route == 3 || selected)
                .then(|| display_fork(car, info, path_fresh))
                .flatten();
        }
        // City turns and selected branches both need a calculated route.
        (2 | 3, _) if !selected => return None,
        (3, 3 | 4) => {
            if let Some(branch) = display_fork(car, info, path_fresh) {
                return Some(branch);
            }
        }
        (2, 1 | 2) | (1, 1..=4 | 6..=10) => {}
        _ => return None,
    }
    // The controller may retain a turn for 35 m past the node. Don't show a passed turn.
    let distance = car
        .field("vehicleNaviTurnDistance")
        .float()
        .filter(|distance| *distance > 0.0)?;
    let angle = if source == 2 {
        car.number("vehicleNaviTurnAngle", 0.0)
    } else {
        0.0
    };
    let signed = if info == 2 { angle } else { -angle };
    Some(StockTurn {
        info,
        distance_m: distance,
        display_type: if source == 1 {
            car.field("vehicleNaviTurnDisplayType").int().unwrap_or(0)
        } else {
            0
        },
        path_fresh,
        fork: None,
        angle_deg: if (45.0..=135.0).contains(&signed) {
            angle
        } else {
            0.0
        },
    })
}

impl Projection {
    /// Everything the Surround screens need beyond the ordinary car frame.
    pub(super) fn stock_frame(&mut self, car: Data<'_>, clock: FrameClock) {
        let can_valid = car.flag("canValid", false);
        let lamps = car.field("rearLamps");
        self.state.rear_lamps = (can_valid && lamps.flag("available", false)).then(|| RearLamps {
            left: lamps.flag("leftTurn", false),
            right: lamps.flag("rightTurn", false),
            brake: lamps.flag("brake", false),
        });
        let trusted = clock.valid && can_valid;
        let fresh = trusted && !car.flag("canTimeout", false) && within(clock.age(), 0.30);
        self.state.blindspot_data_valid = fresh;
        self.state.assist_activity = trusted.then(|| self.activity.assist(clock)).flatten();
        self.state.sent_accel_mps2 = self
            .state
            .assist_activity
            .filter(|assist| fresh && assist.longitudinal)
            .and_then(|_| self.activity.sent_accel(clock.display));
        let moving_gear = !matches!(self.state.gear_text.as_deref(), Some("P" | "R" | "N"));
        self.state.stock_lanes = self.lane_display.read(
            car,
            FrameClock {
                valid: clock.valid && moving_gear,
                ..clock
            },
        );
        let path_fresh = within(clock.display - self.stock_path_time, 0.25);
        self.state.stock_turn = stock_turn(car, clock, path_fresh);
    }
}
