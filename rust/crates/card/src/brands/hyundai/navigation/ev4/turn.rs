use super::*;
use openpilot_can::parser::Parser;

#[derive(Default)]
pub(in crate::brands::hyundai) struct Turn {
    anchor: Option<(i8, u8, u32, bool)>,
    distance: f64,
    odometer: f64,
    carplay_key: Option<(u8, u32)>,
    stamp: u64,
    confirm_after: u64,
    fork_distance_pending: bool,
    turn_distance_unconfirmed: bool,
    projected_turn: Option<ProjectedTurn>,
    exit_wait: Option<(u64, u32)>,
    zero_since: Option<(u64, f64)>,
    roundabout_expired: bool,
    last_roundabout_sign: u64,
    adasis: NaviTurn,
}

#[derive(Clone, Copy)]
struct ProjectedTurn {
    icon: u8,
    meters: u32,
    changed: u64,
    odometer: f64,
    confirmed: bool,
    notice_limit: f64,
    speed_point: Option<f64>, // odometer + raw distance at the start of the approach
    speed_origin: Option<f64>, // first confirmed point of this notice, kept while its speed is rejected
    passed: bool, // the car already covered a confirmed 0x44 distance; never slow for this notice again
}

impl ProjectedTurn {
    fn live_speed_point(self, now: u64, odom: f64) -> Option<f64> {
        // Near the stop line the HU can repeat a distance for several seconds
        // while creeping. Bound time and travel from the last verified drop.
        let travel = odom - self.odometer;
        let creeping = self.meters <= 20 && travel <= 10.;
        let timeout = if creeping {
            8_000_000_000
        } else {
            2_000_000_000
        };
        let age = now.checked_sub(self.changed)?;
        self.speed_point
            .filter(|_| age <= timeout && (0.0..f64::from(self.meters)).contains(&travel))
    }

    fn notice_distance(self, odom: f64) -> f64 {
        // Even a decreasing raw distance may exceed our previous estimate.
        // Cap the display without accumulating more than one step of error.
        let moved = (odom - self.odometer).clamp(0., 5.);
        (f64::from(self.meters) - moved).clamp(0., self.notice_limit)
    }
}

fn maneuver(icon: u8, dir: u8, carplay: bool, link: u8, ev4: bool) -> Option<i8> {
    let highway = (1..=3).contains(&link);
    Some(match icon {
        0x46 => 1,
        0x47 => {
            if highway {
                3
            } else {
                1
            }
        }
        0x60 | 0x61 | 0x68 | 0x69 | 0x6b if !carplay => 10,
        // EV4 CarPlay also sends 0x44/0x45 at ordinary intersections. An unknown
        // maneuver keeps explicit TBT ownership without requesting a turn.
        0x44 | 0x45 if carplay && ev4 && link != 6 => return None,
        0x44 | 0x45 | 0x66 if carplay => 10,
        0x43 | 0x63 => 2,
        0x51 => {
            if highway {
                4
            } else {
                2
            }
        }
        0x2c if dir == 12 => {
            if highway {
                4
            } else {
                2
            }
        }
        0x41 => {
            if carplay {
                9
            } else {
                3
            }
        }
        0x42 => {
            if carplay && !highway {
                2
            } else {
                4
            }
        }
        0x95 if carplay => 11,
        0x93 | 0x95 | 0xa1 | 0xa4 | 0x11 => 4,
        0x0d => match dir {
            0 => 3,
            0x20..=0x2f => {
                if highway {
                    3
                } else {
                    1
                }
            }
            3 => 4,
            _ => 9,
        },
        0xb2 | 0x30 => 6,
        0x48 => {
            if highway {
                9
            } else {
                7
            }
        }
        0x70 | 0x72 => 8,
        0x2c | 0x2e | 0x4c | 0x54 | 0x58 | 0x5b | 0x73 | 0x77 | 0xb7 => 9,
        _ => return None,
    })
}

fn distance(raw: u32, scale: u8, decimal: u8) -> Option<u32> {
    if raw == 65535 {
        return None;
    }
    match scale {
        0 => Some(raw),
        1 if decimal < 10 => Some(raw * 1000 + u32::from(decimal) * 100),
        _ => None,
    }
}

impl Turn {
    pub(super) fn anchor(&self) -> Option<(i8, u8, u32, bool)> {
        self.anchor
    }

    pub(in crate::brands::hyundai) fn tbt_anchor(&self) -> Option<((i8, u8, u32, bool), f64)> {
        self.anchor.map(|key| (key, self.odometer))
    }
    /// The selected route `(path, reset time)`, while the stream is live and the car has
    /// never sent an explicit turn.
    pub(in crate::brands::hyundai) fn implicit_route(&self) -> Option<(u8, u64)> {
        let route = &self.adasis;
        (route.live && !route.explicit_tbt_seen)
            .then_some(route.path.map(|path| (path, route.reset_time)))
            .flatten()
    }

    pub(super) fn anchor_odometer(&self) -> f64 {
        self.odometer
    }

    fn reset_tbt(&mut self) {
        self.anchor = None;
        self.carplay_key = None;
        self.fork_distance_pending = false;
        self.turn_distance_unconfirmed = false;
        self.projected_turn = None;
        self.exit_wait = None;
        self.zero_since = None;
        self.roundabout_expired = false;
    }

    // Count both time and travel past interpolated zero. Missing sign or road
    // data is not evidence of passage. Preserve the anchor until the HU moves on.
    fn passed_roundabout(
        &mut self,
        now: u64,
        odom: f64,
        link: Option<u8>,
        sign: Option<bool>,
    ) -> bool {
        match self.zero_since {
            Some((time, distance)) if now >= time && odom >= distance => {
                if sign == Some(true) || link == Some(6) {
                    self.roundabout_expired = false;
                } else if link.is_some()
                    && sign == Some(false)
                    && now - time >= 8_000_000_000
                    && odom - distance > 60.
                    && now.saturating_sub(self.last_roundabout_sign) > 2_000_000_000
                {
                    self.roundabout_expired = true;
                }
            }
            _ => {
                self.zero_since = Some((now, odom));
                self.roundabout_expired = false;
            }
        }
        self.roundabout_expired
    }

    /// Decode explicit 24-byte `0x2A3` TBT frames from `inputs.pt` (EV4).
    pub(super) fn update_tbt(
        &mut self,
        inputs: &Inputs,
        link: Option<u8>,
        odom: f64,
        out: car_state::Builder<'_>,
    ) -> Result<bool, Error> {
        if !inputs.captures.contains_key("navi_tbt") {
            let mut out = out;
            out.set_vehicle_navi_turn_info(-1);
            out.set_vehicle_navi_turn_distance(0.);
            out.set_vehicle_navi_turn_notice_distance(-1.);
            out.set_vehicle_navi_turn_notice_speed_valid(false);
            out.set_vehicle_navi_turn_next_distance(0.);
            out.set_vehicle_navi_turn_display_type(0);
            out.set_vehicle_navi_turn_source(0);
            out.set_vehicle_navi_stock_tbt_mono_time(0);
            out.set_vehicle_navi_turn_distance_unconfirmed(false);
            self.reset_tbt();
            return Ok(false);
        }
        let sign = if inputs.captures.contains_key("ccnc_0x162")
            && inputs.message_fresh(
                Channel::Cam,
                "CCNC_0x162",
                32,
                inputs.pt.last_update,
                150_000_000,
            ) {
            Some(inputs.cam.signal("CCNC_0x162", "SIGNS")? == 24.)
        } else {
            None
        };
        self.update_tbt_from_parser(&inputs.pt, true, link, sign, odom, out)
    }

    // A fresh LinkClass 0 can accompany an entire EV4 0x45 countdown.
    // The 0x44 approach still needs a city road.
    fn update_projected_turn(
        &mut self,
        (icon, raw): (u8, u32),
        stamp: u64,
        now: u64,
        odom: f64,
        link: u8,
    ) -> Option<ProjectedTurn> {
        const FINAL_M: u32 = 10;
        let left = icon == 0x45;
        let approach = left || link == 5;
        let mut sample = ProjectedTurn {
            icon,
            meters: raw,
            changed: stamp,
            odometer: odom,
            confirmed: false,
            notice_limit: f64::from(raw),
            speed_point: None,
            speed_origin: None,
            passed: false,
        };
        if let Some(mut prev) = self.projected_turn.take().filter(|p| p.icon == icon) {
            let travel = odom - prev.odometer;
            if travel >= -1. && raw <= prev.meters + if left { 5 } else { 0 } {
                // Still the same notice, whatever its next anchor. The odometer can step
                // back slightly at standstill.
                prev.passed |= !left && prev.confirmed && travel >= f64::from(prev.meters);
                sample.passed = prev.passed;
                sample.speed_origin = prev.speed_origin;
            }
            let age = now.checked_sub(prev.changed)?;
            let live_hold =
                prev.confirmed && age <= 8_000_000_000 && (0.0..=35.0).contains(&travel);
            // A projected left can briefly back up one step (551 -> 556 -> 549).
            // Keep the original anchor and deadline, just like a final 2 -> 10 m rebound.
            let final_hold = raw.max(prev.meters) <= FINAL_M && (!approach || raw >= prev.meters);
            if live_hold && (final_hold || (left && raw > prev.meters && raw <= prev.meters + 5)) {
                let kept = ProjectedTurn {
                    speed_point: prev.speed_point.filter(|_| raw == prev.meters),
                    ..prev
                };
                self.projected_turn = Some(kept);
                return Some(kept);
            }
            if approach
                && (age <= 2_000_000_000 || (left && live_hold))
                && (0.0..=f64::from(prev.meters + FINAL_M)).contains(&travel)
            {
                if raw == prev.meters {
                    self.projected_turn = Some(prev);
                    return prev.confirmed.then_some(prev);
                }
                // Require a full 5 m step to acquire a left notice. Once
                // confirmed, allow one extra step of distance update jitter.
                let drop = prev.meters.saturating_sub(raw);
                let progress = if left {
                    drop >= 5 && travel >= 5.
                } else {
                    travel >= 1.
                };
                let tolerance = match (left, prev.confirmed) {
                    (true, false) => 5.,
                    (true, true) => 15.,
                    (false, _) => f64::from(FINAL_M),
                };
                if stamp > prev.changed
                    && travel > 0.
                    && drop > 0
                    && (f64::from(drop) - travel).abs() <= tolerance
                    && (prev.confirmed || (progress && raw > FINAL_M))
                {
                    // Match both this step and the original turn point. Small
                    // corrections cannot accumulate into a false approach.
                    let mut speed_point = None;
                    if left && raw <= 100 && (f64::from(drop) - travel).abs() <= 5. {
                        let point = odom + f64::from(raw);
                        if prev.live_speed_point(now, odom).is_some()
                            || (age <= 2_000_000_000 && progress && raw > FINAL_M)
                        {
                            // A rejected countdown can only return to its first
                            // point, never restart from a drifted one.
                            let origin = *sample.speed_origin.get_or_insert(point);
                            speed_point =
                                ((point - origin).abs() <= f64::from(FINAL_M)).then_some(origin);
                        }
                    }
                    self.projected_turn = Some(ProjectedTurn {
                        confirmed: true,
                        speed_point,
                        notice_limit: if left && prev.confirmed {
                            prev.notice_distance(odom)
                        } else {
                            f64::from(raw)
                        },
                        ..sample
                    });
                    return self.projected_turn;
                }
            }
        }
        self.projected_turn = (approach && raw > FINAL_M).then_some(sample);
        None
    }

    /// Decode explicit 24-byte `0x2A3` TBT frames from any parser carrying
    /// `CANFD_NAVI_TBT_2A3` (EV4/PV5 PT overlay or dedicated `navi_tbt` parser).
    pub(in crate::brands::hyundai) fn update_tbt_from_parser(
        &mut self,
        parser: &Parser,
        allow_stock_roundabout: bool,
        road: Option<u8>,
        sign: Option<bool>,
        odom: f64,
        mut out: car_state::Builder<'_>,
    ) -> Result<bool, Error> {
        out.set_vehicle_navi_turn_info(-1);
        out.set_vehicle_navi_turn_distance(0.);
        out.set_vehicle_navi_turn_notice_distance(-1.);
        out.set_vehicle_navi_turn_notice_speed_valid(false);
        out.set_vehicle_navi_turn_next_distance(0.);
        out.set_vehicle_navi_turn_display_type(0);
        out.set_vehicle_navi_turn_source(0);
        out.set_vehicle_navi_stock_tbt_mono_time(0);
        out.set_vehicle_navi_turn_distance_unconfirmed(false);
        let stamp = parser
            .states
            .get(&0x2a3)
            .and_then(|s| s.timestamps.back().copied())
            .unwrap_or_default();
        let now = parser.last_update;
        let link = road.unwrap_or_default();
        if parser.bus_timeout()
            || stamp == 0
            || now < stamp
            || now - stamp > 2_000_000_000
            || !parser
                .raw
                .get(&0x2a3)
                .is_some_and(|d| d.len() == 24 && d[3..8] == [0; 5] && d[22..24] == [0; 2])
        {
            self.reset_tbt();
            return Ok(false);
        }
        let message = parser.dbc.message("CANFD_NAVI_TBT_2A3")?;
        let state = parser
            .states
            .get(&message.address)
            .ok_or_else(|| openpilot_can::Error::Message("CANFD_NAVI_TBT_2A3".into()))?;
        let mut v = Values::new();
        for (signal, value) in message.signals.iter().zip(&state.values) {
            v.insert(std::sync::Arc::from(signal.name.as_str()), *value);
        }
        let icon = get(&v, "TBT_DISPLAY_TYPE")? as u8;
        let raw = get(&v, "TBT_DISTANCE_TURN_POINT")? as u32;
        let scale = get(&v, "TBT_SCALE")? as u8;
        let carplay = get(&v, "TBT_SIDE_STREET")? == 65535.;
        let limit = if allow_stock_roundabout && icon == 0x45 {
            999
        } else {
            100
        };
        let key = (carplay && scale == 0 && raw <= limit && !matches!(icon, 0 | 2 | 3 | 8 | 9))
            .then_some((icon, raw));
        let fresh = stamp
            .checked_sub(self.stamp)
            .is_some_and(|dt| dt <= 2_000_000_000);
        if !fresh && allow_stock_roundabout && self.anchor.is_some_and(|a| a.0 == 10) {
            self.anchor = None;
        }
        if key != self.carplay_key || !fresh {
            let reused_distance = key.is_some()
                && self.carplay_key.is_some_and(|(_, d)| d == raw)
                && stamp > self.stamp
                && stamp - self.stamp <= 2_000_000_000;
            self.fork_distance_pending = reused_distance && matches!(icon, 0x93 | 0x95);
            self.turn_distance_unconfirmed = reused_distance
                && raw <= 10
                && stamp >= self.confirm_after
                && self
                    .carplay_key
                    .is_some_and(|(prev_icon, _)| matches!(prev_icon, 0x41 | 0x43 | 0x46 | 0x47))
                && matches!(icon, 0x43 | 0x46);
            self.confirm_after = if reused_distance {
                stamp + 150_000_000
            } else {
                0
            };
            self.carplay_key = key;
        }
        self.stamp = stamp;
        let pending = key.is_some() && (self.fork_distance_pending || stamp < self.confirm_after);
        // Explicit TBT owns even unknown/cancel/pending icons.
        out.set_vehicle_navi_turn_source(1);

        let mut dist = if matches!(icon, 0 | 2 | 3 | 8 | 9) {
            None
        } else {
            distance(raw, scale, get(&v, "TBT_DIST_DECIMAL")? as u8)
        };
        let mut turn = if matches!(icon, 0 | 2 | 3 | 8 | 9) {
            None
        } else {
            maneuver(
                icon,
                get(&v, "TBT_DIRECTION")? as u8,
                carplay,
                link,
                allow_stock_roundabout,
            )
        };
        if !allow_stock_roundabout
            && !carplay
            && matches!(icon, 0x60 | 0x61 | 0x68 | 0x69 | 0x6b)
        {
            turn = None;
        }
        if sign == Some(true) {
            self.last_roundabout_sign = now;
        }
        if !fresh {
            self.projected_turn = None;
        }
        let mut sharp_right_passed = false;
        if allow_stock_roundabout
            && matches!(key, Some((0x44 | 0x45, _)))
            && !pending
            && matches!(road, Some(0 | 5))
            && sign == Some(false)
            && (self.last_roundabout_sign == 0
                || now.saturating_sub(self.last_roundabout_sign) > 2_000_000_000)
        {
            if let Some(anchor) = self.update_projected_turn((icon, raw), stamp, now, odom, link) {
                if icon == 0x45 {
                    // Keep directional inputs neutral, including the narrow-road turn guard.
                    let distance = anchor.notice_distance(odom) as f32;
                    out.set_vehicle_navi_turn_notice_distance(distance);
                    out.set_vehicle_navi_turn_notice_speed_valid(
                        anchor.live_speed_point(now, odom).is_some() && distance > 0.,
                    );
                } else {
                    turn = Some(12); // Guidance and approach speed only.
                    dist = Some(anchor.meters);
                    // The icon may stay for a few seconds after its last confirmed
                    // drop. Once the car has covered that remaining distance, keep
                    // it on screen without a slowdown.
                    sharp_right_passed =
                        anchor.passed || odom - anchor.odometer >= f64::from(anchor.meters);
                }
            }
        } else {
            self.projected_turn = None;
        }
        let decoded = dist.zip(turn);
        if pending || decoded.is_none() {
            self.anchor = None;
            out.set_vehicle_navi_turn_display_type(icon);
            if pending && self.fork_distance_pending && decoded.is_some() {
                out.set_vehicle_navi_turn_info(11);
                out.set_vehicle_navi_turn_distance_unconfirmed(true);
            }
            return Ok(pending);
        }
        let (dist, mut turn) = decoded.unwrap();
        out.set_vehicle_navi_turn_distance_unconfirmed(
            (self.carplay_key.is_some() && self.turn_distance_unconfirmed)
                || (turn == 12 && (link == 0 || sharp_right_passed || raw != dist)),
        );
        let wait = self.exit_wait.take();
        let prev = self.anchor.filter(|a| a.3 == carplay);
        if !carplay && icon == 0x43 && dist <= 60 {
            if let Some((10, prev_icon, prev_dist, _)) = prev {
                // The first signed exit frame can lead the HDA link by one cycle.
                // Repeated 0x43 receipts must not move the deadline.
                const WAIT_NS: u64 = 200_000_000;
                let approach = matches!(prev_icon, 0x60 | 0x61 | 0x68 | 0x69 | 0x6b);
                let timely = wait.is_none_or(|(start, first_dist)| {
                    sign == Some(true)
                        && now.checked_sub(start).is_some_and(|age| age <= WAIT_NS)
                        && dist < first_dist + 20
                });
                if timely
                    && approach
                    && prev_dist <= 5
                    && dist > 0
                    && sign == Some(true)
                    && link == 5
                {
                    let first = wait.unwrap_or((stamp, dist));
                    if now.checked_sub(first.0).is_some_and(|age| age < WAIT_NS) {
                        self.exit_wait = Some(first);
                        out.set_vehicle_navi_turn_display_type(icon);
                        return Ok(true);
                    }
                }
                let entering = approach && prev_dist <= 35 && link == 6;
                let zero_exit = prev_icon == 0x61 && prev_dist <= 5 && link == 0 && dist == 0;
                let exiting = prev_icon == 0x43
                    && (prev_dist > 0 || dist == 0)
                    && dist < prev_dist + 20;
                if timely && (entering || zero_exit || exiting) {
                    turn = 10;
                }
            }
        }
        if !carplay {
            out.set_vehicle_navi_stock_tbt_mono_time(stamp);
        }
        let next = (turn, icon, dist, carplay);
        if prev != Some(next) {
            self.zero_since = None;
            self.roundabout_expired = false;
            let stepped = prev.is_some_and(|(t, i, d, _)| t == turn && i == icon && d > dist);
            let bias = if carplay || !stepped {
                0.
            } else if dist >= 1000 {
                25.
            } else if dist >= 300 {
                (50. - 0.6 * f64::from(out.reborrow_as_reader().get_v_ego()).max(0.)).max(30.)
            } else if dist >= 10 {
                4.5
            } else {
                0.
            };
            self.anchor = Some(next);
            self.distance = f64::from(dist) + bias;
            self.odometer = odom;
        }
        let step: f64 = if scale == 1 {
            100.
        } else if carplay {
            5.
        } else if dist >= 300 {
            100.
        } else if dist >= 10 {
            10.
        } else {
            5.
        };
        let travel = (odom - self.odometer).max(0.);
        let floor = if carplay && travel > (2. * step).max(60.) {
            0.
        } else {
            (f64::from(dist) - step).max(0.)
        };
        let remaining = floor.max(self.distance - travel);
        if allow_stock_roundabout
            && carplay
            && icon == 0x66
            && remaining <= 0.
            && self.passed_roundabout(now, odom, road, sign)
        {
            out.set_vehicle_navi_turn_display_type(icon);
            return Ok(false);
        }
        out.set_vehicle_navi_turn_info(turn);
        out.set_vehicle_navi_turn_distance(remaining as f32);
        out.set_vehicle_navi_turn_next_distance(
            distance(
                get(&v, "TBT_NEXT_DISTANCE")? as u32,
                get(&v, "TBT_NEXT_SCALE")? as u8,
                get(&v, "TBT_NEXT_DIST_DECIMAL")? as u8,
            )
            .unwrap_or_default() as f32,
        );
        out.set_vehicle_navi_turn_display_type(icon);
        out.set_vehicle_navi_available(true);
        Ok(false)
    }

    /// Selected-route ADASIS fallback (`0x099`/`0x09A`/`0x363` wrapped or
    /// `0x4B9`/`0x4BF`/`0x4B4` legacy) and native right-branch corroboration
    /// (`carstate.py:3223-3234`, `navi_turn.py`).
    pub(in crate::brands::hyundai) fn update_adasis_fallback(
        &mut self,
        inputs: &Inputs,
        wrapped: bool,
        hda_fresh: bool,
        link: u8,
        odom: f64,
        mut out: car_state::Builder<'_>,
    ) {
        let (turn_source, turn_info, display_type, stock_tbt_mono_time, turn_distance) = {
            let r = out.reborrow_as_reader();
            (
                r.get_vehicle_navi_turn_source(),
                r.get_vehicle_navi_turn_info(),
                r.get_vehicle_navi_turn_display_type(),
                r.get_vehicle_navi_stock_tbt_mono_time(),
                f64::from(r.get_vehicle_navi_turn_distance()),
            )
        };
        let adasis_turn =
            self.adasis
                .update(&inputs.pt, wrapped, odom, hda_fresh, link, turn_source == 1);
        out.set_vehicle_navi_right_branch_confirmed(
            turn_source == 1
                && turn_info == 2
                && display_type == 0x43
                && stock_tbt_mono_time != 0
                && self.adasis.confirms_right_branch(turn_distance, link),
        );
        if turn_source == 0 {
            out.set_vehicle_navi_turn_source(2);
            if let Some((side, dist)) = adasis_turn {
                out.set_vehicle_navi_turn_info(side);
                out.set_vehicle_navi_turn_distance(dist as f32);
            }
        }
    }
}

struct AdasisPoint {
    target: f64,
    offset: f64,
    side: u8,
    angle: f64,
    created: u64,
    passed: Option<u64>,
}

/// Port of `navi_turn.py:NaviTurn` for wrapped (`0x099`/`0x09A`/`0x363`) and
/// legacy (`0x4B9`/`0x4BF`/`0x4B4`) protocols.
#[derive(Default)]
struct NaviTurn {
    seen_segment: u64,
    seen_stub: u64,
    path: Option<u8>,
    route_time: u64,
    reset_time: u64,
    points: Vec<AdasisPoint>,
    last_time: Option<u64>,
    last_distance: Option<f64>,
    explicit_tbt_seen: bool,
    live: bool,
}

enum AdasisPacket {
    Segment([u8; 8]),
    Stub {
        branch_type: u8,
        sub_path_flags: u8,
        path_index: u8,
        road_attr: u8,
        offset: f64,
        angle: f64,
    },
}

fn parser_signal(pt: &Parser, address: u32, name: &str) -> Option<f64> {
    let message = pt.dbc.messages.get(&address)?;
    let index = message.signals.iter().position(|s| s.name == name)?;
    pt.states.get(&address)?.values.get(index).copied()
}

fn signal_index(pt: &Parser, address: u32, name: &str) -> Option<usize> {
    pt.dbc
        .messages
        .get(&address)?
        .signals
        .iter()
        .position(|s| s.name == name)
}

impl NaviTurn {
    fn reset_unalignable(&mut self, now: u64) {
        self.path = None;
        self.points.clear();
        self.reset_time = now;
        self.seen_segment = now;
        self.seen_stub = now;
    }

    fn update(
        &mut self,
        pt: &Parser,
        wrapped: bool,
        distance: f64,
        hda_fresh: bool,
        link_class: u8,
        tbt_present: bool,
    ) -> Option<(i8, f64)> {
        let (seg_addr, stub_addr, pos_addr) = if wrapped {
            (0x099u32, 0x09au32, 0x363u32)
        } else {
            (0x4b9u32, 0x4bfu32, 0x4b4u32)
        };
        let now = pt.last_update;
        self.live = false;
        self.explicit_tbt_seen |= tbt_present;
        let tbt_present = self.explicit_tbt_seen;
        if !distance.is_finite() {
            self.path = None;
            self.points.clear();
            return None;
        }
        if self.last_time.is_some_and(|t| now < t)
            || self.last_distance.is_some_and(|d| distance < d - 0.5)
        {
            self.reset_unalignable(now);
            self.last_distance = Some(distance);
        }
        self.last_time = Some(now);
        let distance = self.last_distance.map_or(distance, |d| d.max(distance));
        self.last_distance = Some(distance);

        let position_time = pt
            .states
            .get(&pos_addr)
            .and_then(|s| s.timestamps.back().copied())
            .unwrap_or(0);
        let pos_offset = parser_signal(pt, pos_addr, "POS_OFFSET").unwrap_or(8191.) as i32;
        let pos_range_avg =
            parser_signal(pt, pos_addr, "POS_RANGE_AVG_SPEED").unwrap_or(511.) as i32;
        let live = hda_fresh
            && position_time > 0
            && now
                .checked_sub(position_time)
                .is_some_and(|age| age <= 1_000_000_000)
            && pos_offset != 8191
            && pos_range_avg < 510;
        self.live = live;
        if !live {
            self.points.clear();
        }

        let mut packets: Vec<(u64, bool, AdasisPacket)> = Vec::new();
        // Segment (`0x099` or `0x4B9`) burst
        if let (Some(state), Some(byte1_idx)) =
            (pt.states.get(&seg_addr), signal_index(pt, seg_addr, "BYTE_1"))
        {
            let count = state.all_values.get(byte1_idx).map_or(0, Vec::len);
            if count > 0 {
                if count > state.timestamps.len()
                    || state.all_values.iter().any(|v| v.len() != count)
                {
                    self.reset_unalignable(now);
                    return None;
                }
                let byte_indices: Option<[usize; 8]> = [
                    "BYTE_1", "BYTE_2", "BYTE_3", "BYTE_4", "BYTE_5", "BYTE_6", "BYTE_7", "BYTE_8",
                ]
                .into_iter()
                .map(|name| signal_index(pt, seg_addr, name))
                .collect::<Option<Vec<_>>>()
                .and_then(|v| v.try_into().ok());
                if let Some(indices) = byte_indices {
                    let start = state.timestamps.len() - count;
                    for i in 0..count {
                        let ts = state.timestamps[start + i];
                        if ts > 0
                            && now.checked_sub(ts).is_some_and(|age| age <= 2_000_000_000)
                            && ts > self.seen_segment
                        {
                            let mut bytes = [0u8; 8];
                            for (b, idx) in bytes.iter_mut().zip(indices) {
                                *b = state.all_values[idx][i] as u8;
                            }
                            packets.push((ts, false, AdasisPacket::Segment(bytes)));
                        }
                    }
                }
            }
        }
        // Stub (`0x09A` or `0x4BF`) burst
        if let (Some(state), Some(off_idx)) = (
            pt.states.get(&stub_addr),
            signal_index(pt, stub_addr, "STUB_OFFSET"),
        ) {
            let count = state.all_values.get(off_idx).map_or(0, Vec::len);
            if count > 0 {
                if count > state.timestamps.len()
                    || state.all_values.iter().any(|v| v.len() != count)
                {
                    self.reset_unalignable(now);
                    return None;
                }
                if let (
                    Some(path_idx),
                    Some(spf_idx),
                    Some(btype_idx),
                    Some(attr_idx),
                    Some(ang_idx),
                ) = (
                    signal_index(pt, stub_addr, "STUB_PATH_INDEX"),
                    signal_index(pt, stub_addr, "STUB_SUB_PATH_FLAGS"),
                    signal_index(pt, stub_addr, "STUB_BRANCH_TYPE"),
                    signal_index(pt, stub_addr, "STUB_ROAD_ATTR"),
                    signal_index(pt, stub_addr, "STUB_TURN_ANGLE"),
                ) {
                    let start = state.timestamps.len() - count;
                    for i in 0..count {
                        let ts = state.timestamps[start + i];
                        if ts > 0
                            && now.checked_sub(ts).is_some_and(|age| age <= 2_000_000_000)
                            && ts > self.seen_stub
                        {
                            packets.push((
                                ts,
                                true,
                                AdasisPacket::Stub {
                                    branch_type: state.all_values[btype_idx][i] as u8,
                                    sub_path_flags: state.all_values[spf_idx][i] as u8,
                                    path_index: state.all_values[path_idx][i] as u8,
                                    road_attr: state.all_values[attr_idx][i] as u8,
                                    offset: state.all_values[off_idx][i],
                                    angle: state.all_values[ang_idx][i],
                                },
                            ));
                        }
                    }
                }
            }
        }
        packets.sort_by_key(|&(ts, is_stub, _)| (ts, is_stub));

        for (ts, _, packet) in packets {
            match packet {
                AdasisPacket::Segment(data) => {
                    self.seen_segment = self.seen_segment.max(ts);
                    if data == [0xff; 8] {
                        continue;
                    }
                    let raw = u64::from_le_bytes(data);
                    let mut route = ((raw >> 22) & 3) as u8;
                    let path = ((raw >> 13) & 63) as u8;
                    if (raw & 8191) == 8191 {
                        route = 3;
                    }
                    if route != 1 || matches!(path, 0 | 63) || Some(path) != self.path {
                        self.points.clear();
                        self.reset_time = ts;
                    }
                    self.path = (route == 1 && !matches!(path, 0 | 63)).then_some(path);
                    self.route_time = ts;
                }
                AdasisPacket::Stub {
                    branch_type,
                    sub_path_flags,
                    path_index,
                    road_attr,
                    offset,
                    angle,
                } => {
                    self.seen_stub = self.seen_stub.max(ts);
                    if !live || ts <= self.reset_time || self.path.is_none() {
                        continue;
                    }
                    if branch_type != 0xa9 || sub_path_flags != 0 || Some(path_index) != self.path {
                        continue;
                    }
                    if (road_attr & 8) == 0 {
                        self.points.clear();
                        self.path = None;
                        self.reset_time = ts;
                        continue;
                    }
                    if !(offset > 0. && offset <= 2000. && (45. ..=135.).contains(&angle.abs())) {
                        continue;
                    }
                    let target = distance + offset;
                    let side = if angle < 0. { 1 } else { 2 };
                    if let Some(near) = self
                        .points
                        .iter_mut()
                        .find(|p| (p.target - target).abs() < 15.)
                    {
                        if near.side != side {
                            near.side = 0;
                        }
                        continue;
                    }
                    let mut point = AdasisPoint {
                        target,
                        offset,
                        side,
                        angle,
                        created: ts,
                        passed: None,
                    };
                    for other in &mut self.points {
                        if (other.target - target).abs() < 60. && (other.angle + angle).abs() > 135.
                        {
                            other.side = 0;
                            point.side = 0;
                        }
                    }
                    self.points.push(point);
                    self.points.sort_by(|a, b| a.target.total_cmp(&b.target));
                    self.points.truncate(32);
                }
            }
        }

        if self.path.is_none()
            || !now
                .checked_sub(self.route_time)
                .is_some_and(|age| age <= 600_000_000_000)
        {
            self.path = None;
            self.points.clear();
        }
        if !live {
            return None;
        }
        self.points.retain_mut(|p| {
            let offset = p.target - distance;
            if offset <= 0. && p.passed.is_none() {
                p.passed = Some(now);
            }
            offset > -35. && p.passed.is_none_or(|t| now.saturating_sub(t) < 8_000_000_000)
        });
        if tbt_present
            || !matches!(link_class, 0 | 5)
            || self.points.is_empty()
            || self.points[0].side == 0
        {
            return None;
        }
        let point = &self.points[0];
        if now.saturating_sub(point.created) < 1_000_000_000 {
            return None;
        }
        Some((point.side as i8, point.target - distance))
    }

    fn confirms_right_branch(&self, remaining: f64, link_class: u8) -> bool {
        if !matches!(link_class, 0 | 5)
            || self.points.is_empty()
            || !(remaining > 0. && remaining <= 60.)
        {
            return false;
        }
        let (Some(last_time), Some(last_distance)) = (self.last_time, self.last_distance) else {
            return false;
        };
        let point = &self.points[0];
        point.side == 2
            && (70. ..=110.).contains(&point.angle)
            && point.passed.is_none()
            && last_time.saturating_sub(point.created) >= 1_000_000_000
            && (point.target - last_distance - remaining).abs() <= 5. + 0.01 * point.offset
            && (self.points.len() == 1 || self.points[1].target - point.target >= 60.)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::brands::hyundai::{bus::CanBus, config::CarConfig, flags as f};
    use capnp::message::Builder;
    use openpilot_can::{Frame, Packet};
    use std::path::Path;

    fn ev4_inputs() -> Inputs {
        let path = Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../../opendbc_repo/opendbc/dbc/hyundai_canfd_generated.dbc");
        let cfg = CarConfig {
            candidate: "KIA_EV4".into(),
            flags: f::CANFD,
            ext_flags: 0,
            bsm: true,
            longitudinal: true,
            pcm: false,
            wheel_speed_factor: 1.,
            wheelbase: 2.756,
            steer_ratio: 16.,
            bus: CanBus {
                ecan: 0,
                acan: 1,
                cam: 2,
            },
            kick: false,
            kick_no_lever: false,
            kick_alt_stalk: false,
            kick_no_stock: false,
            classic_cgw: false,
        };
        Inputs::new(&path, &cfg, 0).unwrap()
    }

    fn crc16_fd(address: u32, data: &[u8]) -> u16 {
        let mut crc: u16 = 0;
        for byte in data
            .iter()
            .skip(2)
            .copied()
            .chain(address.to_le_bytes().into_iter().take(2))
        {
            crc ^= u16::from(byte) << 8;
            for _ in 0..8 {
                crc = crc.wrapping_shl(1) ^ if crc & 0x8000 != 0 { 0x1021 } else { 0 };
            }
        }
        crc ^ match data.len() {
            8 => 0x5f29,
            16 => 0x041d,
            24 => 0x819d,
            32 => 0x9f5b,
            _ => 0,
        }
    }

    fn tbt_frame(icon: u8, raw_dist: u16, scale: u8, carplay: bool) -> Frame {
        let mut data = vec![0u8; 24];
        data[8] = icon;
        if carplay {
            data[9] = 0xff;
            data[10] = 0xff;
        }
        data[12..14].copy_from_slice(&raw_dist.to_le_bytes());
        data[14] = scale & 0x0f;
        data[17] = 0xf0; // next_scale invalid
        data[20..22].copy_from_slice(&0xffffu16.to_le_bytes());
        let crc = crc16_fd(0x2a3, &data);
        data[0..2].copy_from_slice(&crc.to_le_bytes());
        Frame {
            address: 0x2a3,
            bus: 0,
            data,
        }
    }

    fn pos_frame(offset: u16, range_avg: u16) -> Frame {
        let mut data = vec![0u8; 16];
        let payload = u64::from(offset & 0x1fff) | (u64::from(range_avg & 0x1ff) << 21);
        data[8..16].copy_from_slice(&payload.to_le_bytes());
        Frame {
            address: 0x363,
            bus: 0,
            data,
        }
    }

    fn seg_frame(offset: u16, path: u8, calc: u8) -> Frame {
        let mut data = vec![0u8; 24];
        let payload = u64::from(offset & 0x1fff)
            | (u64::from(path & 0x3f) << 13)
            | (u64::from(calc & 3) << 22);
        data[8..16].copy_from_slice(&payload.to_le_bytes());
        Frame {
            address: 0x099,
            bus: 0,
            data,
        }
    }

    fn stub_a9_frame(offset: u16, path: u8, route_bit: bool, angle_deg: f64) -> Frame {
        let mut data = vec![0u8; 24];
        let raw_angle = ((angle_deg / 1.40625).round() as i8) as u8;
        let road_attr = if route_bit { 8u64 } else { 0u64 };
        let payload = u64::from(offset & 0x1fff)
            | (u64::from(path & 0x3f) << 13)
            | (0xa9u64 << 24)
            | (road_attr << 32)
            | (u64::from(raw_angle) << 40);
        data[8..16].copy_from_slice(&payload.to_le_bytes());
        Frame {
            address: 0x09a,
            bus: 0,
            data,
        }
    }

    #[test]
    fn carplay_ambiguous_turns_require_ev4_roundabout_link() {
        for link in [0, 1, 5, 6] {
            let expected = if link == 6 { Some(10) } else { None };
            assert_eq!(maneuver(0x45, 15, true, link, true), expected);
            assert_eq!(maneuver(0x45, 15, true, link, false), Some(10));
            assert_eq!(maneuver(0x45, 15, false, link, true), None);
            assert_eq!(maneuver(0x66, 15, true, link, true), Some(10));
            assert_eq!(maneuver(0x44, 9, true, link, true), expected);
            assert_eq!(maneuver(0x44, 9, true, link, false), Some(10));
            assert_eq!(maneuver(0x46, 15, true, link, true), Some(1));
        }
    }

    // Turn code, control distance, unconfirmed flag, separate display distance.
    type TurnSample = (i8, f32, bool, f32);

    fn turn_steps() -> impl FnMut(u64, u8, u16, Option<u8>, Option<bool>, f64) -> TurnSample {
        let mut step = turn_steps_with_speed();
        move |ms, icon, meters, road, sign, odo| step(ms, icon, meters, road, sign, odo).0
    }

    fn turn_steps_with_speed(
    ) -> impl FnMut(u64, u8, u16, Option<u8>, Option<bool>, f64) -> (TurnSample, bool) {
        let mut inputs = ev4_inputs();
        let mut turn = Turn::default();
        move |ms: u64, icon, meters, road, signed, odo| {
            inputs
                .update(&[Packet {
                    mono_time: ms * 1_000_000,
                    frames: vec![tbt_frame(icon, meters, 0, true)],
                }])
                .unwrap();
            let mut msg = Builder::new_default();
            let mut ret = msg.init_root::<car_state::Builder>();
            turn.update_tbt_from_parser(&inputs.pt, true, road, signed, odo, ret.reborrow())
                .unwrap();
            let r = ret.into_reader();
            assert_eq!(r.get_vehicle_navi_turn_source(), 1);
            let sample = (
                r.get_vehicle_navi_turn_info(),
                r.get_vehicle_navi_turn_distance(),
                r.get_vehicle_navi_turn_distance_unconfirmed(),
                r.get_vehicle_navi_turn_notice_distance(),
            );
            (sample, r.get_vehicle_navi_turn_notice_speed_valid())
        }
    }

    #[test]
    fn ten_oclock_speed_requires_live_near_travel_and_releases_on_rebound() {
        for link in [0, 5] {
            let mut step = turn_steps_with_speed();
            for (ms, raw, odo, shown, live) in [
                (1000, 112, 0., -1., false),
                (2000, 101, 11., 101., false),
                (2600, 101, 17., 96., false),
                (3000, 90, 22., 90., true),
                (3700, 90, 27., 85., true),
                (4000, 87, 29., 85., true),
                (4200, 90, 30., 85., false),
                (5000, 80, 36., 80., true),
                (6000, 80, 40., 76., true),
                (7100, 80, 43., 75., false),
                (7300, 71, 45., 71., false),
                (8300, 63, 53., 63., true),
                (9300, 54, 62., 54., true),
                (10300, 47, 69., 47., true),
                (11300, 37, 79., 37., true),
                (12300, 30, 86., 30., true),
                (13300, 21, 95., 21., true),
                (14300, 14, 102., 14., true),
                (15300, 5, 111., 5., true),
                (16300, 2, 114., 2., true),
                (16500, 5, 115., 1., false),
                (16700, 2, 116., 0., false),
            ] {
                assert_eq!(
                    step(ms, 0x45, raw, Some(link), Some(false), odo),
                    ((-1, 0., false, shown), live),
                    "link={link} t={ms}"
                );
            }
            assert!(!step(16800, 0x46, 2, Some(link), Some(false), 117.).1);
            assert_eq!(
                step(16900, 0x46, 159, Some(link), Some(false), 118.),
                ((1, 159., false, -1.), false)
            );
        }
    }

    #[test]
    fn ten_oclock_live_crawl_requires_receipts_and_has_a_deadline() {
        let mut step = turn_steps_with_speed();
        let mut live = |ms, raw, odo| step(ms, 0x45, raw, Some(0), Some(false), odo).1;
        assert!(!live(1000, 23, 0.));
        assert!(live(2000, 16, 7.));
        assert!(live(3000, 16, 10.));
        assert!(live(4050, 12, 11.4));
        for sec in 5..10 {
            assert!(live(sec * 1000, 12, 11.4 + (sec - 4) as f64 * 0.8));
        }
        assert!(live(10000, 9, 16.1));
        assert!(live(11000, 9, 19.));
        assert!(live(12050, 2, 23.5));
        assert!(!live(12200, 5, 24.));
        assert!(!live(12300, 2, 24.2));
        assert!(!live(13000, 23, 30.));
        assert!(live(14000, 16, 37.));
        for sec in 15..23 {
            assert!(live(sec * 1000, 16, 38.));
        }
        assert!(!live(22010, 16, 38.));
    }

    #[test]
    fn ten_oclock_rejects_one_jump_and_cumulative_drift_after_confirmation() {
        for distances in [vec![81], vec![86, 82, 78]] {
            let mut step = turn_steps_with_speed();
            let mut live = |ms, raw, odo| step(ms, 0x45, raw, Some(0), Some(false), odo).1;
            assert!(!live(1000, 100, 0.));
            assert!(live(2000, 90, 10.));
            let mut moving = true;
            for (i, raw) in distances.into_iter().enumerate() {
                moving = live(3000 + i as u64 * 1000, raw, 10.1 + i as f64 * 0.1);
            }
            assert!(!moving);
        }
    }

    #[test]
    fn ten_oclock_speed_cannot_restart_from_a_drifted_point() {
        // 10 m driven for every 6 m counted down.
        let mut step = turn_steps_with_speed();
        let live: Vec<_> = (0..9u16)
            .map(|i| {
                let (ms, odo) = (1000 + u64::from(i) * 1000, f64::from(i) * 10.);
                step(ms, 0x45, 100 - 6 * i, Some(0), Some(false), odo).1
            })
            .collect();
        assert_eq!(live, [false, true, true, true, false, false, false, false, false]);

        // Nor after a correction at standstill, where the odometer can step back slightly.
        let mut step = turn_steps_with_speed();
        for i in 0..5u16 {
            let (ms, odo) = (1000 + u64::from(i) * 1000, f64::from(i) * 10.);
            step(ms, 0x45, 100 - 6 * i, Some(0), Some(false), odo);
        }
        for (ms, raw, odo) in [(6000, 75, 39.999), (7000, 70, 45.), (8000, 65, 50.)] {
            assert!(!step(ms, 0x45, raw, Some(0), Some(false), odo).1);
        }
    }

    #[test]
    fn sharp_right_stops_slowing_once_its_last_distance_is_covered() {
        let mut step = turn_steps();
        let mut at = |ms, raw, odo| {
            let (turn, _, unconfirmed, _) = step(ms, 0x44, raw, Some(5), Some(false), odo);
            (turn, unconfirmed)
        };
        for (i, raw) in [25u16, 20, 15, 10].into_iter().enumerate() {
            at(1000 + i as u64 * 1000, raw, f64::from(25 - raw));
        }
        assert_eq!(at(4500, 10, 24.), (12, false));
        assert_eq!(at(5000, 10, 25.), (12, true));
        // A late countdown step does not bring the slowdown back.
        assert_eq!(at(5200, 5, 27.), (12, true));
        // A longer distance is another turn.
        at(6000, 60, 30.);
        at(7000, 55, 35.);
        assert_eq!(at(8000, 50, 40.), (12, false));
    }

    #[test]
    fn ten_oclock_speed_cannot_survive_a_passed_point_or_bad_context() {
        for (road, sign, odo) in [
            (None, Some(false), 13.),
            (Some(1), Some(false), 13.),
            (Some(6), Some(false), 13.),
            (Some(0), None, 13.),
            (Some(0), Some(true), 13.),
            (Some(0), Some(false), 4.),
            (Some(0), Some(false), 21.),
        ] {
            let mut step = turn_steps_with_speed();
            assert!(!step(1000, 0x45, 21, Some(0), Some(false), 0.).1);
            assert!(step(2000, 0x45, 14, Some(0), Some(false), 7.).1);
            assert!(!step(3000, 0x45, 14, road, sign, odo).1);
            assert!(!step(3100, 0x45, 5, Some(0), Some(false), 22.).1);
            assert!(!step(4000, 0x45, 2, Some(0), Some(false), 25.).1);
        }
    }

    #[test]
    fn carplay_ten_oclock_left_needs_its_own_countdown() {
        let mut step = turn_steps();
        let road = Some(0);
        let clear = Some(false);
        assert_eq!(step(1000, 0x47, 0, road, clear, 0.).0, 1);
        assert_eq!(step(1100, 0x45, 0, road, clear, 0.), (-1, 0., false, -1.));
        assert_eq!(step(1300, 0x45, 569, road, clear, 0.), (-1, 0., false, -1.));
        assert_eq!(step(1700, 0x45, 569, road, clear, 4.), (-1, 0., false, -1.));
        assert_eq!(
            step(2300, 0x45, 558, road, clear, 11.),
            (-1, 0., false, 558.)
        );
        assert_eq!(
            step(2600, 0x45, 558, road, clear, 14.),
            (-1, 0., false, 555.)
        );
        assert_eq!(
            step(2800, 0x45, 558, Some(6), clear, 16.),
            (10, 558., false, -1.)
        );
        assert_eq!(
            step(2900, 0x45, 553, road, clear, 17.),
            (-1, 0., false, -1.)
        );

        let city = Some(5);
        assert_eq!(step(3000, 0x44, 94, city, clear, 18.), (-1, 0., false, -1.));
        assert_eq!(step(4000, 0x45, 88, city, clear, 24.), (-1, 0., false, -1.));
        assert_eq!(step(5000, 0x45, 82, city, clear, 30.), (-1, 0., false, 82.));
        assert_eq!(step(6000, 0x44, 74, city, clear, 38.), (-1, 0., false, -1.));
        assert_eq!(step(7000, 0x45, 21, road, clear, 43.), (-1, 0., false, -1.));
        assert!(step(8000, 0x45, 14, road, clear, 50.).3 >= 0.);
        assert!(step(9500, 0x45, 14, road, clear, 56.).3 >= 0.);
        assert!(step(10100, 0x45, 5, road, clear, 59.).3 >= 0.);
        assert_eq!(step(11000, 0x45, 2, road, clear, 62.).3, 2.);
        assert_eq!(step(11500, 0x45, 5, road, clear, 63.).3, 1.);
        assert_eq!(step(11600, 0x46, 5, road, clear, 63.), (-1, 0., false, -1.));
        assert_eq!(step(11700, 0x46, 159, road, clear, 64.).0, 1);
    }

    #[test]
    fn ten_oclock_small_distance_rebound_neither_blanks_nor_restarts_a_notice() {
        let mut step = turn_steps();
        let mut left = |ms, raw, odo| step(ms, 0x45, raw, Some(0), Some(false), odo);
        assert_eq!(left(1000, 556, 0.), (-1, 0., false, -1.));
        assert!(left(2000, 551, 5.5).3 >= 0.);
        let before = left(2900, 551, 8.);
        let rebound = left(3000, 556, 8.1);
        assert_eq!(rebound.0, -1);
        assert!(rebound.3 > 0. && rebound.3 <= before.3);
        assert!(left(4000, 549, 10.7).3 >= 0.);
        assert_eq!(left(5000, 555, 13.5), (-1, 0., false, -1.));
        assert_eq!(left(6000, 551, 16.5), (-1, 0., false, -1.));
        assert_eq!(left(7000, 530, 19.), (-1, 0., false, -1.));
    }

    #[test]
    fn ten_oclock_distance_does_not_backtrack_after_interpolation() {
        let mut step = turn_steps();
        let mut left = |ms, raw, odo| step(ms, 0x45, raw, Some(0), Some(false), odo).3;
        assert_eq!(left(1000, 100, 0.), -1.);
        assert_eq!(left(2000, 90, 10.), 90.);
        assert_eq!(left(2800, 90, 15.), 85.);
        assert_eq!(left(3000, 87, 16.), 85.);
        assert_eq!(left(3100, 86, 17.), 85.);
        assert_eq!(left(3900, 86, 23.), 81.);
        assert_eq!(left(4000, 76, 24.), 76.);
        assert_eq!(left(5000, 500, 30.), -1.);
        assert_eq!(left(6000, 492, 38.), 492.);
    }

    #[test]
    fn carplay_ten_oclock_left_rejects_missing_or_contradictory_evidence() {
        let mut step = turn_steps();
        let road = Some(0);
        let clear = Some(false);
        assert_eq!(step(1000, 0x45, 142, road, clear, 0.), (-1, 0., false, -1.));
        assert_eq!(step(2000, 0x45, 85, road, clear, 6.), (-1, 0., false, -1.));
        assert_eq!(step(3000, 0x45, 80, None, clear, 11.), (-1, 0., false, -1.));
        assert_eq!(step(4000, 0x45, 74, road, clear, 17.), (-1, 0., false, -1.));
        assert_eq!(step(5000, 0x45, 65, road, None, 26.), (-1, 0., false, -1.));
        assert_eq!(step(6000, 0x45, 56, road, clear, 35.), (-1, 0., false, -1.));
        assert_eq!(
            step(7000, 0x45, 47, Some(1), clear, 44.),
            (-1, 0., false, -1.)
        );
        assert_eq!(step(8000, 0x45, 37, road, clear, 54.), (-1, 0., false, -1.));
        assert_eq!(
            step(9000, 0x45, 30, road, Some(true), 61.),
            (-1, 0., false, -1.)
        );
        assert_eq!(
            step(10000, 0x45, 21, road, clear, 70.),
            (-1, 0., false, -1.)
        );
        assert_eq!(
            step(11001, 0x45, 17, road, clear, 74.),
            (-1, 0., false, -1.)
        );
        assert_eq!(
            step(13100, 0x45, 12, road, clear, 79.),
            (-1, 0., false, -1.)
        );
    }

    #[test]
    fn carplay_sharp_right_requires_progress_and_never_owns_the_next_turn() {
        let mut step = turn_steps();
        let city = Some(5);
        let clear = Some(false);
        assert_eq!(step(1000, 0x42, 0, city, clear, 0.).0, 2);
        assert_eq!(step(1100, 0x44, 0, city, clear, 0.).0, -1);
        assert_eq!(step(1200, 0x44, 94, city, clear, 0.).0, -1);
        assert_eq!(step(1500, 0x44, 94, city, clear, 2.).0, -1);
        assert_eq!(step(2200, 0x44, 88, city, clear, 7.), (12, 88., false, -1.));
        assert_eq!(step(2400, 0x44, 88, city, clear, 9.).1, 86.);
        for (index, m) in [80, 70, 63, 53, 42, 32, 22, 12, 7, 2]
            .into_iter()
            .enumerate()
        {
            let now = 3200 + index as u64 * 1000;
            assert_eq!(
                step(now, 0x44, m, city, clear, 95. - f64::from(m)),
                (12, f32::from(m), false, -1.)
            );
        }
        assert_eq!(step(13200, 0x44, 10, city, clear, 96.), (12, 0., true, -1.));
        assert_eq!(
            step(14200, 0x44, 10, Some(0), clear, 100.),
            (12, 0., true, -1.)
        );
        assert_eq!(step(14300, 0x42, 10, Some(0), clear, 100.).0, -1);
        assert_eq!(
            step(14330, 0x42, 572, Some(0), clear, 100.),
            (2, 572., false, -1.)
        );

        assert_eq!(step(16000, 0x44, 94, city, clear, 100.).0, -1);
        assert_eq!(step(17000, 0x44, 88, city, clear, 106.).0, 12);
        assert_eq!(step(17200, 0x44, 88, Some(6), clear, 107.).0, 10);
        assert_eq!(step(17400, 0x44, 86, city, clear, 108.).0, -1);
        assert_eq!(step(17500, 0x44, 85, city, Some(true), 109.).0, -1);
        assert_eq!(step(18400, 0x44, 80, city, clear, 114.).0, -1);
        assert_eq!(step(18500, 0x44, 79, city, clear, 115.).0, -1);
        assert_eq!(step(20000, 0x44, 70, city, clear, 124.).0, -1);
        assert_eq!(step(20500, 0x44, 65, city, None, 129.).0, -1);
        assert_eq!(step(21000, 0x44, 60, city, clear, 134.).0, -1);
        assert_eq!(step(21500, 0x44, 55, None, clear, 139.).0, -1);
        assert_eq!(step(22000, 0x44, 50, city, clear, 144.).0, -1);
        assert_eq!(step(24100, 0x44, 30, city, clear, 164.).0, -1);
        assert_eq!(step(24200, 0x44, 3, city, clear, 165.).0, -1);
    }

    #[test]
    fn sharp_right_needs_real_travel_and_a_bounded_live_tail() {
        let mut turn = Turn::default();
        let mut step = |meters, sec: u64, now: u64, odom, link| {
            turn.update_projected_turn(
                (0x44, meters),
                sec * 1_000_000_000,
                now * 1_000_000_000,
                odom,
                link,
            )
            .map(|anchor| anchor.meters)
        };
        assert_eq!(step(40, 1, 1, 0., 5), None);
        assert_eq!(step(39, 2, 2, 0.02, 5), None);
        assert_eq!(step(16, 3, 3, 1., 5), None);
        assert_eq!(step(12, 4, 4, 5., 5), Some(12));
        assert_eq!(step(2, 5, 5, 15., 5), Some(2));
        for sec in 6..=13 {
            assert_eq!(step(10, sec, sec, 20., 0), Some(2));
        }
        assert_eq!(step(10, 13, 14, 20., 0), None);
        assert_eq!(step(10, 15, 15, 20., 5), None);
    }

    #[test]
    fn signed_stock_exit_waits_for_link_and_never_extends_its_deadline() {
        for (age_ms, link, sign, distance, expected) in [
            (26u64, 6, Some(true), 50, 10),
            (200, 6, Some(true), 50, 10),
            (200, 5, Some(true), 50, 2),
            (201, 6, Some(true), 50, 2),
            (60, 5, None, 50, 2),
            (60, 6, Some(false), 50, 2),
            (60, 6, Some(true), 70, 2),
        ] {
            let mut inputs = ev4_inputs();
            let mut turn = Turn::default();
            let mut step = |now: u64, icon, meters, road, signed| {
                inputs
                    .update(&[Packet {
                        mono_time: now,
                        frames: vec![tbt_frame(icon, meters, 0, false)],
                    }])
                    .unwrap();
                let mut msg = Builder::new_default();
                let mut ret = msg.init_root::<car_state::Builder>();
                let pending = turn
                    .update_tbt_from_parser(
                        &inputs.pt,
                        true,
                        Some(road),
                        signed,
                        10.,
                        ret.reborrow(),
                    )
                    .unwrap();
                let r = ret.into_reader();
                assert_eq!(r.get_vehicle_navi_turn_source(), 1);
                assert_eq!(r.get_vehicle_navi_turn_display_type(), icon);
                assert_eq!(
                    r.get_vehicle_navi_stock_tbt_mono_time(),
                    if pending { 0 } else { now }
                );
                (pending, r.get_vehicle_navi_turn_info())
            };
            assert_eq!(step(1_000_000_000, 0x69, 5, 5, Some(true)), (false, 10));
            assert_eq!(step(1_200_000_000, 0x43, 50, 5, Some(true)), (true, -1));
            assert_eq!(step(1_220_000_000, 0x43, 50, 5, Some(true)), (true, -1));
            assert_eq!(
                step(
                    1_200_000_000 + age_ms * 1_000_000,
                    0x43,
                    distance,
                    link,
                    sign
                ),
                (false, expected)
            );
        }
    }

    #[test]
    fn passed_carplay_roundabout_expires_only_with_live_negative_evidence() {
        let mut inputs = ev4_inputs();
        let mut turn = Turn::default();
        let mut step = |seconds: u64, distance, odom, link, sign| {
            inputs
                .update(&[Packet {
                    mono_time: seconds * 1_000_000_000u64,
                    frames: vec![tbt_frame(0x66, distance, 0, true)],
                }])
                .unwrap();
            let mut msg = Builder::new_default();
            let mut ret = msg.init_root::<car_state::Builder>();
            assert!(!turn
                .update_tbt_from_parser(&inputs.pt, true, link, sign, odom, ret.reborrow())
                .unwrap());
            let r = ret.into_reader();
            assert_eq!(r.get_vehicle_navi_turn_source(), 1);
            assert_eq!(r.get_vehicle_navi_turn_display_type(), 0x66);
            r.get_vehicle_navi_turn_info()
        };
        assert_eq!(step(1, 46, 0., Some(0), Some(true)), 10);
        for t in 2..=10 {
            assert_eq!(step(t, 46, 65., Some(0), Some(false)), 10);
        }
        assert_eq!(step(11, 46, 125., Some(0), Some(false)), 10);
        assert_eq!(step(12, 46, 130., Some(6), Some(false)), 10);
        assert_eq!(step(13, 46, 135., None, Some(false)), 10);
        assert_eq!(step(14, 46, 140., Some(0), None), 10);
        assert_eq!(step(15, 46, 150., Some(0), Some(true)), 10);
        assert_eq!(step(16, 46, 155., Some(0), Some(false)), 10);
        assert_eq!(step(17, 46, 160., Some(0), Some(false)), 10);
        assert_eq!(step(18, 46, 165., Some(0), Some(false)), -1);
        assert_eq!(step(19, 46, 170., Some(0), None), -1);
        assert_eq!(step(20, 100, 175., Some(0), Some(false)), 10);
    }

    #[test]
    fn explicit_tbt_sets_source_1_and_stock_mono_time_only_for_native() {
        let mut inputs = ev4_inputs();
        inputs
            .captures
            .insert("navi_tbt", (Channel::Pt, "CANFD_NAVI_TBT_2A3"));
        let mut turn = Turn::default();

        // Stock right turn (0x43) at 40m
        inputs
            .update(&[Packet {
                mono_time: 1_000_000_000,
                frames: vec![tbt_frame(0x43, 40, 0, false)],
            }])
            .unwrap();
        let mut msg = Builder::new_default();
        let mut ret = msg.init_root::<car_state::Builder>();
        assert!(!turn
            .update_tbt(&inputs, Some(5), 100., ret.reborrow())
            .unwrap());
        let r = ret.into_reader();
        assert_eq!(r.get_vehicle_navi_turn_source(), 1);
        assert_eq!(r.get_vehicle_navi_stock_tbt_mono_time(), 1_000_000_000);
        assert_eq!(r.get_vehicle_navi_turn_info(), 2);
        assert!(!r.get_vehicle_navi_turn_distance_unconfirmed());

        // CarPlay 0x95 emits turn_info=11 and stock_tbt_mono_time=0
        inputs
            .update(&[Packet {
                mono_time: 1_100_000_000,
                frames: vec![tbt_frame(0x95, 200, 0, true)],
            }])
            .unwrap();
        let mut msg = Builder::new_default();
        let mut ret = msg.init_root::<car_state::Builder>();
        assert!(!turn
            .update_tbt(&inputs, Some(1), 100., ret.reborrow())
            .unwrap());
        let r = ret.into_reader();
        assert_eq!(r.get_vehicle_navi_turn_source(), 1);
        assert_eq!(r.get_vehicle_navi_stock_tbt_mono_time(), 0);
        assert_eq!(r.get_vehicle_navi_turn_info(), 11);
    }

    #[test]
    fn carplay_reused_final_distance_marks_unconfirmed() {
        let mut inputs = ev4_inputs();
        inputs
            .captures
            .insert("navi_tbt", (Channel::Pt, "CANFD_NAVI_TBT_2A3"));
        let mut turn = Turn::default();
        // Initial CarPlay straight (0x41) at 8m
        inputs
            .update(&[Packet {
                mono_time: 1_000_000_000,
                frames: vec![tbt_frame(0x41, 8, 0, true)],
            }])
            .unwrap();
        let mut msg = Builder::new_default();
        turn.update_tbt(&inputs, Some(5), 0., msg.init_root::<car_state::Builder>())
            .unwrap();

        // Switches to right turn (0x43) reusing raw distance 8m -> pending during 150ms confirm
        inputs
            .update(&[Packet {
                mono_time: 1_100_000_000,
                frames: vec![tbt_frame(0x43, 8, 0, true)],
            }])
            .unwrap();
        let mut msg = Builder::new_default();
        let mut ret = msg.init_root::<car_state::Builder>();
        assert!(turn
            .update_tbt(&inputs, Some(5), 0., ret.reborrow())
            .unwrap());
        assert_eq!(ret.into_reader().get_vehicle_navi_turn_source(), 1);

        // After 150ms, still reusing 8m -> emits turn with unconfirmed=true
        inputs
            .update(&[Packet {
                mono_time: 1_260_000_000,
                frames: vec![tbt_frame(0x43, 8, 0, true)],
            }])
            .unwrap();
        let mut msg = Builder::new_default();
        let mut ret = msg.init_root::<car_state::Builder>();
        assert!(!turn
            .update_tbt(&inputs, Some(5), 0., ret.reborrow())
            .unwrap());
        let r = ret.into_reader();
        assert_eq!(r.get_vehicle_navi_turn_info(), 2);
        assert!(r.get_vehicle_navi_turn_distance_unconfirmed());
    }

    #[test]
    fn adasis_stub_fallback_and_right_branch_confirmation() {
        // Without explicit TBT: ADASIS 0x09A publishes after 1s disambiguation with source=2.
        // Per navi_turn.py, a stub at the exact route-reset timestamp is discarded; stubs
        // arriving strictly after the route segment are accepted.
        let mut inputs = ev4_inputs();
        let mut turn = Turn::default();
        inputs
            .update(&[
                Packet {
                    mono_time: 1_000_000_000,
                    frames: vec![pos_frame(10, 0), seg_frame(0, 8, 1)],
                },
                Packet {
                    mono_time: 1_010_000_000,
                    frames: vec![stub_a9_frame(50, 8, true, 90.)],
                },
            ])
            .unwrap();
        let mut msg = Builder::new_default();
        let mut ret = msg.init_root::<car_state::Builder>();
        turn.update_tbt(&inputs, Some(5), 0., ret.reborrow())
            .unwrap();
        turn.update_adasis_fallback(&inputs, true, true, 5, 0., ret.reborrow());
        let r = ret.into_reader();
        assert_eq!(r.get_vehicle_navi_turn_source(), 2);
        assert_eq!(r.get_vehicle_navi_turn_info(), -1); // waiting 1s

        inputs
            .update(&[Packet {
                mono_time: 2_100_000_000,
                frames: vec![pos_frame(20, 0)],
            }])
            .unwrap();
        let mut msg = Builder::new_default();
        let mut ret = msg.init_root::<car_state::Builder>();
        turn.update_tbt(&inputs, Some(5), 10., ret.reborrow())
            .unwrap();
        turn.update_adasis_fallback(&inputs, true, true, 5, 10., ret.reborrow());
        let r = ret.into_reader();
        assert_eq!(r.get_vehicle_navi_turn_source(), 2);
        assert_eq!(r.get_vehicle_navi_turn_info(), 2);
        assert!((r.get_vehicle_navi_turn_distance() - 40.).abs() < 1e-3);
        assert!(!r.get_vehicle_navi_right_branch_confirmed());

        // Now enable explicit native 0x2A3 right turn (0x43) matching the 40m right stub:
        // confirms right branch!
        inputs
            .captures
            .insert("navi_tbt", (Channel::Pt, "CANFD_NAVI_TBT_2A3"));
        inputs
            .update(&[Packet {
                mono_time: 2_200_000_000,
                frames: vec![pos_frame(20, 0), tbt_frame(0x43, 40, 0, false)],
            }])
            .unwrap();
        let mut msg = Builder::new_default();
        let mut ret = msg.init_root::<car_state::Builder>();
        turn.update_tbt(&inputs, Some(5), 10., ret.reborrow())
            .unwrap();
        turn.update_adasis_fallback(&inputs, true, true, 5, 10., ret.reborrow());
        let r = ret.into_reader();
        assert_eq!(r.get_vehicle_navi_turn_source(), 1);
        assert!(r.get_vehicle_navi_right_branch_confirmed());
    }

    fn candidate_inputs(candidate: &str) -> Inputs {
        let path = Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../../opendbc_repo/opendbc/dbc/hyundai_canfd_generated.dbc");
        let cfg = CarConfig {
            candidate: candidate.into(),
            flags: f::CANFD,
            ext_flags: 0,
            bsm: true,
            longitudinal: true,
            pcm: false,
            wheel_speed_factor: 1.,
            wheelbase: 2.9,
            steer_ratio: 15.,
            bus: CanBus {
                ecan: 0,
                acan: 1,
                cam: 2,
            },
            kick: false,
            kick_no_lever: false,
            kick_alt_stalk: false,
            kick_no_stock: false,
            classic_cgw: false,
        };
        Inputs::new(&path, &cfg, 0).unwrap()
    }

    fn legacy_pos_frame(offset: u16, range_avg: u16) -> Frame {
        let payload = u64::from(offset & 0x1fff) | (u64::from(range_avg & 0x1ff) << 21);
        Frame {
            address: 0x4b4,
            bus: 0,
            data: payload.to_le_bytes().to_vec(),
        }
    }

    fn legacy_seg_frame(offset: u16, path: u8, calc: u8) -> Frame {
        let payload = u64::from(offset & 0x1fff)
            | (u64::from(path & 0x3f) << 13)
            | (u64::from(calc & 3) << 22);
        Frame {
            address: 0x4b9,
            bus: 0,
            data: payload.to_le_bytes().to_vec(),
        }
    }

    fn legacy_stub_a9_frame(offset: u16, path: u8, route_bit: bool, angle_deg: f64) -> Frame {
        let raw_angle = ((angle_deg / 1.40625).round() as i8) as u8;
        let road_attr = if route_bit { 8u64 } else { 0u64 };
        let payload = u64::from(offset & 0x1fff)
            | (u64::from(path & 0x3f) << 13)
            | (0xa9u64 << 24)
            | (road_attr << 32)
            | (u64::from(raw_angle) << 40);
        Frame {
            address: 0x4bf,
            bus: 0,
            data: payload.to_le_bytes().to_vec(),
        }
    }

    #[test]
    fn non_ev4_legacy_4b9_4bf_4b4_selected_route_adasis_turn_enforces_gates_and_explicit_priority() {
        let mut inputs = candidate_inputs("HYUNDAI_IONIQ_5");
        let mut turn = Turn::default();

        // Malformed 4-byte 0x4BF stub is rejected by enforce_size=true; valid 8-byte left turn (-90 deg) accepted.
        inputs
            .update(&[
                Packet {
                    mono_time: 1_000_000_000,
                    frames: vec![legacy_pos_frame(10, 0), legacy_seg_frame(0, 8, 1)],
                },
                Packet {
                    mono_time: 1_010_000_000,
                    frames: vec![
                        Frame {
                            address: 0x4bf,
                            bus: 0,
                            data: vec![0; 4],
                        },
                        legacy_stub_a9_frame(120, 8, true, -90.),
                    ],
                },
            ])
            .unwrap();
        let mut msg = Builder::new_default();
        let mut ret = msg.init_root::<car_state::Builder>();
        ret.set_vehicle_navi_turn_info(-1);
        turn.update_adasis_fallback(&inputs, false, true, 5, 0., ret.reborrow());
        let r = ret.into_reader();
        assert_eq!(r.get_vehicle_navi_turn_source(), 2);
        assert_eq!(r.get_vehicle_navi_turn_info(), -1); // waiting 1 s disambiguation

        // After 1.1 s on ordinary road (link=5), emits left turn (1) at 110 m with source=2.
        inputs
            .update(&[Packet {
                mono_time: 2_100_000_000,
                frames: vec![legacy_pos_frame(20, 0)],
            }])
            .unwrap();
        let mut msg = Builder::new_default();
        let mut ret = msg.init_root::<car_state::Builder>();
        ret.set_vehicle_navi_turn_info(-1);
        turn.update_adasis_fallback(&inputs, false, true, 5, 10., ret.reborrow());
        let r = ret.into_reader();
        assert_eq!(r.get_vehicle_navi_turn_source(), 2);
        assert_eq!(r.get_vehicle_navi_turn_info(), 1);
        assert!((r.get_vehicle_navi_turn_distance() - 110.).abs() < 1e-3);

        // Once explicit 24B 0x2A3 TBT has been seen, dropping explicit TBT never falls back to ADASIS.
        let mut msg = Builder::new_default();
        let mut ret = msg.init_root::<car_state::Builder>();
        ret.set_vehicle_navi_turn_source(1);
        ret.set_vehicle_navi_turn_info(2);
        ret.set_vehicle_navi_turn_distance(80.);
        turn.update_adasis_fallback(&inputs, false, true, 5, 15., ret.reborrow());
        assert_eq!(ret.into_reader().get_vehicle_navi_turn_source(), 1);

        let mut msg = Builder::new_default();
        let mut ret = msg.init_root::<car_state::Builder>();
        ret.set_vehicle_navi_turn_source(0);
        ret.set_vehicle_navi_turn_info(-1);
        turn.update_adasis_fallback(&inputs, false, true, 5, 20., ret.reborrow());
        let r = ret.into_reader();
        assert_eq!(r.get_vehicle_navi_turn_source(), 2);
        assert_eq!(r.get_vehicle_navi_turn_info(), -1);

        // Unguided MPP (road_attr bit3 = 0) clears the route and never publishes a turn.
        let mut turn_mpp = Turn::default();
        let mut inputs_mpp = candidate_inputs("HYUNDAI_IONIQ_5");
        inputs_mpp
            .update(&[
                Packet {
                    mono_time: 1_000_000_000,
                    frames: vec![legacy_pos_frame(10, 0), legacy_seg_frame(0, 8, 1)],
                },
                Packet {
                    mono_time: 1_010_000_000,
                    frames: vec![legacy_stub_a9_frame(120, 8, false, 90.)],
                },
            ])
            .unwrap();
        let mut msg = Builder::new_default();
        let mut ret = msg.init_root::<car_state::Builder>();
        ret.set_vehicle_navi_turn_info(-1);
        turn_mpp.update_adasis_fallback(&inputs_mpp, false, true, 5, 0., ret.reborrow());
        inputs_mpp
            .update(&[Packet {
                mono_time: 2_200_000_000,
                frames: vec![legacy_pos_frame(20, 0)],
            }])
            .unwrap();
        let mut msg = Builder::new_default();
        let mut ret = msg.init_root::<car_state::Builder>();
        ret.set_vehicle_navi_turn_info(-1);
        turn_mpp.update_adasis_fallback(&inputs_mpp, false, true, 5, 10., ret.reborrow());
        assert_eq!(ret.into_reader().get_vehicle_navi_turn_info(), -1);
    }
}
