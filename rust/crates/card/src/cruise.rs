//! Source-equivalent VCruiseCarrot state tail from selfdrive/car/cruise.py.
mod assistant_speed;
mod buttons;
mod integer;
mod number;
mod pedals;
mod state;
pub mod toyota_pcm;
use crate::{
    brands::hyundai::{flags::safety, parameters::setting_int, settings_float},
    core::{Error, StateTail},
};
use num_traits::ToPrimitive;
use number::Number;
use openpilot_cereal::car_capnp::car_state::button_event::Type as Button;
use openpilot_cereal::{
    car_capnp::{car_params, car_state},
    log_capnp::event,
};
use openpilot_desire::command::CommandReader;
use openpilot_messaging::state::State;
use openpilot_params::Params;
use std::path::Path;

const NAVI_TIMEOUT: f64 = 2.0;
const ROAD_TIMEOUT: f64 = 10.0;

fn navi_motorway(sm: &State, now: f64) -> Option<bool> {
    let topic = sm.topic("carrotNavi").ok()?;
    if !(topic.seen && topic.valid && topic.alive) {
        return None;
    }
    if !(0.0..=NAVI_TIMEOUT).contains(&(now - topic.receive_time)) {
        return None;
    }
    let event::Which::CarrotNavi(navi) = topic.event().ok()?.which().ok()? else {
        return None;
    };
    let navi = navi.ok()?;
    let session_ok = navi
        .get_session_id()
        .ok()
        .and_then(|s| s.to_str().ok())
        .is_some_and(|s| !s.is_empty());
    if navi.get_schema_version() != 1 || !navi.get_connected() || !session_ok {
        return None;
    }
    if let Ok(nav_status) = navi.get_navigation_status() {
        if nav_status.get_meta().ok().is_some_and(|m| m.get_present())
            && nav_status.get_off_route()
        {
            return None;
        }
    }
    let lane = navi.get_lane_current().ok()?;
    let meta = lane.get_meta().ok()?;
    let received_ns = meta.get_received_mono_time_nanos();
    if !(meta.get_present() && lane.get_road_category_valid() && received_ns > 0) {
        return None;
    }
    let road_age = now - (received_ns as f64 * 1e-9);
    if !(0.0..=ROAD_TIMEOUT).contains(&road_age) {
        return None;
    }
    Some(matches!(lane.get_road_category(), 0 | 1))
}

fn signal_detection_suspended(sm: &State, now: f64, cs: car_state::Reader<'_>) -> bool {
    if let Some(motorway) = navi_motorway(sm, now) {
        return motorway;
    }
    cs.get_can_valid() && cs.get_navi_motorway()
}

/// Startup permission and cruise request tagging must select the same harness.
pub(crate) fn is_ev4_alt2(cp: car_params::Reader<'_>) -> Result<bool, capnp::Error> {
    Ok(cp.get_car_fingerprint()?.to_str() == Ok("KIA_EV4")
        && cp.get_safety_configs()?.iter().any(|cfg| {
            cfg.get_safety_model() == Ok(car_params::SafetyModel::HyundaiCanfd)
                && cfg.get_safety_param() & safety::CANFD_EV4_ALT2 != 0
        }))
}

/// Mirror physical MAIN; CANCEL ends cruise only, as on origin/main.
/// Removing this lock never enables steering by itself.
#[derive(Default)]
struct Ev4LateralLock {
    keep_on_gas: bool,
    locked: bool,
    pending: Option<(Button, u64)>,
    last_stamp: u64,
}

impl Ev4LateralLock {
    fn update(&mut self, cs: car_state::Reader<'_>) -> Result<(), Error> {
        let events = cs.get_button_events()?;
        if events
            .iter()
            .any(|b| matches!(b.get_type(), Ok(Button::MainCruise)))
        {
            self.locked = true;
            self.pending = None;
        }
        if !self.locked {
            return Ok(());
        }
        let batch = cs.get_radar_input()?;
        let stamp = batch.get_last_can_mono_time();
        let previous = std::mem::replace(&mut self.last_stamp, stamp);
        if !cs.get_can_valid()
            || cs.get_can_timeout()
            || cs.get_gear_shifter()? != car_state::GearShifter::Drive
            || cs.get_brake_pressed()
            || cs.get_regen_braking()
            || (cs.get_gas_pressed() && !self.keep_on_gas)
            || batch.get_can_packet_count() == 0
            || batch.get_receive_mono_time().wrapping_sub(stamp) >= 120_000_000
            || !(1..120_000_000).contains(&stamp.wrapping_sub(previous))
        {
            self.pending = None;
        } else if !events.is_empty() {
            let event = events.get(0);
            let kind = event.get_type()?;
            if events.len() != 1
                || !matches!(
                    kind,
                    Button::AccelCruise | Button::DecelCruise | Button::LfaButton
                )
            {
                self.pending = None;
            } else if event.get_pressed() {
                self.pending = Some((kind, stamp));
            } else if self.pending.take().is_some_and(|(button, start)| {
                button == kind && (1..3_000_000_000).contains(&stamp.wrapping_sub(start))
            }) {
                self.locked = false;
            }
        }
        Ok(())
    }
}

pub struct CruiseCarrot {
    s: state::CruiseState,
    ev4_lateral_lock: Option<Ev4LateralLock>,
    params: Params,
    pcm_cruise: bool,
    brand: String,
    fingerprint: String,
    openpilot_longitudinal: bool,
    commands: CommandReader,
    assistant_speed: assistant_speed::AssistantSpeed,
    assistant_speed_valid: bool,
    long_active: bool,
    writes: Vec<(String, Vec<u8>)>,
    prints: Vec<String>,
}
impl CruiseCarrot {
    pub fn new(
        cp: car_params::Reader<'_>,
        params: Params,
        root: &Path,
        started: f64,
    ) -> Result<Self, Error> {
        let s = state::CruiseState::new(
            setting_int(&params, "AutoEngage")?,
            params.get_bool("DisengageOnAccelerator")?,
            params.get_bool("SoftHoldOnCancel")?,
        );
        let ev4_alt2 = is_ev4_alt2(cp)?;
        Ok(Self {
            s,
            ev4_lateral_lock: ev4_alt2.then_some(Ev4LateralLock {
                keep_on_gas: cp.get_alternative_experience() & 1 != 0,
                ..Ev4LateralLock::default()
            }),
            params,
            pcm_cruise: cp.get_pcm_cruise(),
            brand: cp.get_brand()?.to_str()?.to_owned(),
            fingerprint: cp.get_car_fingerprint()?.to_str()?.to_owned(),
            openpilot_longitudinal: cp.get_openpilot_longitudinal_control(),
            commands: CommandReader::new(root, "cruise", started),
            assistant_speed: assistant_speed::AssistantSpeed::new(started),
            assistant_speed_valid: false,
            long_active: false,
            writes: Vec::new(),
            prints: Vec::new(),
        })
    }
    pub fn set_speedcam_gas_tok_consumed(&mut self, consumed: bool) {
        self.s.speedcam_gas_tok_consumed = consumed;
    }
    pub fn snapshot(&self) -> impl serde::Serialize + '_ {
        &self.s
    }
    pub fn take_param_writes(&mut self) -> Vec<(String, Vec<u8>)> {
        std::mem::take(&mut self.writes)
    }
    pub fn take_prints(&mut self) -> Vec<String> {
        std::mem::take(&mut self.prints)
    }
    fn put(&mut self, key: &str, value: String) {
        self.writes.push((key.to_owned(), value.into_bytes()));
    }
    fn int(&self, key: &str) -> Result<i32, Error> {
        Ok(setting_int(&self.params, key)?)
    }
    fn float(&self, key: &str) -> Result<f64, Error> {
        Ok(settings_float::read(&self.params, key)?)
    }
    fn add_log(&mut self, log: &str) {
        if log.is_empty() {
            self.s._log_timer = (self.s._log_timer - 1).max(0);
            if self.s._log_timer <= 0 {
                self.s.log.clear();
            }
        } else {
            self.s.log = log.to_owned();
            self.s._log_timer = self.s._log_timeout;
        }
    }
    fn update_params(&mut self, is_metric: bool) -> Result<(), Error> {
        if !self.s.frame.is_multiple_of(10) {
            return Ok(());
        }
        let unit = if is_metric { 1. } else { 1.609344 };
        self.s.auto_cruise_control = f64::from(self.int("AutoCruiseControl")?) * unit;
        self.s.soft_hold_on_cancel = self.params.get_bool("SoftHoldOnCancel")?;
        self.s.auto_gas_tok_speed = 0.;
        self.s.auto_gas_cancel_speed = f64::from(self.int("AutoGasCancelSpeed")?) * unit;
        self.s.auto_gas_sync_speed = self.int("AutoGasSyncSpeed")?;
        self.s.apply_model_speed = self.float("ApplyModelSpeed")? * 0.01;
        self.s.auto_speed_upto_road_speed_limit = self.float("AutoSpeedUptoRoadSpeedLimit")? * 0.01;
        self.s.auto_road_speed_adjust = self.float("AutoRoadSpeedAdjust")? * 0.01;
        self.s.use_lane_line_speed = 0.;
        self.s.use_lane_line_speed_apply = 0.;
        self.s.speed_from_pcm = self.int("SpeedFromPCM")?;
        self.s._cruise_speed_unit = self.int("CruiseSpeedUnit")?;
        self.s._cruise_button_long_delay = self.int("CruiseButtonLongDelay")?;
        self.s._cruise_speed_unit_basic = self.int("CruiseSpeedUnitBasic")?;
        self.s._paddle_mode = self.int("PaddleMode")?;
        self.s._cruise_button_mode = 0;
        self.s._cancel_button_mode = self.int("CancelButtonMode")?;
        self.s._lfa_button_mode = self.int("LfaButtonMode")?;
        self.s.disengage_on_accelerator = self.params.get_bool("DisengageOnAccelerator")?;
        self.s.auto_road_speed_limit_offset = self.int("AutoRoadSpeedLimitOffset")?;
        self.s.auto_navi_speed_safety_factor = self.float("AutoNaviSpeedSafetyFactor")? * 0.01;
        self.s.cruise_on_dist = self.float("CruiseOnDist")? * 0.01;
        self.s._cruise_speed_table = [0.; 5];
        Ok(())
    }
    pub fn update_at(
        &mut self,
        cs: car_state::Reader<'_>,
        sm: &State,
        is_metric: bool,
        now: f64,
    ) -> Result<(), Error> {
        let prior_speed = self.s.v_cruise_kph.value;
        self.add_log("");
        self.update_params(is_metric)?;
        self.s.frame += 1;
        if cs.get_gear_shifter()? != car_state::GearShifter::Drive {
            self.s.auto_cruise_control_cancel_timer = 2000;
        } else {
            self.s.auto_cruise_control_cancel_timer =
                (self.s.auto_cruise_control_cancel_timer - 1).max(0);
        }
        let event::Which::CarControl(cc) = sm.topic("carControl")?.event()?.which()? else {
            return Err(Error::Event("carControl"));
        };
        let cc = cc?;
        let control = sm.topic("carControl")?;
        self.assistant_speed_valid =
            control.valid && control.alive && (0. ..0.35).contains(&(now - control.receive_time));
        self.long_active = cc.get_long_active();
        self.update_inputs(sm, now)?;
        self.s._paddle_highway = signal_detection_suspended(sm, now, cs);
        self.s.v_cruise_kph_last = self.s.v_cruise_kph;
        self.s.is_metric = is_metric;
        self.s._cancel_timer = (self.s._cancel_timer - 1).max(0);
        self.s.v_ego_kph_set = (f64::from(cs.get_v_ego_cluster()) * 3.6 + 0.5).trunc();
        self.s._activate_cruise = 0;
        let cruise = cs.get_cruise_state()?;
        self.s._cruise_available = cruise.get_available();
        if !self.s._cruise_available {
            self.s._cruise_ready = false;
            self.s._paddle_decel_active = false;
            self.s._soft_hold_count = 0;
            self.s._soft_hold_active = 0;
        }
        self.s._hold_interlock_active = cs.get_brake_hold_active() || cs.get_parking_brake();
        self.s._steering_interlock_active = cs.get_steering_angle_deg().abs() >= 70.;
        if self.s._hold_interlock_active {
            self.s._cruise_ready = false;
            self.s._paddle_decel_active = false;
            self.s._soft_hold_active = 0;
        }
        self.prepare_brake_gas(cs)?;
        if cc.get_enabled() {
            self.s._cruise_ready = false;
        }
        let previous_lat_enabled = self.s._lat_enabled;
        if let Some(lock) = &mut self.ev4_lateral_lock {
            lock.update(cs)?;
        }
        let mut speed = self.update_buttons(cs, cc.get_enabled(), self.s.v_cruise_kph, now)?;
        if self.assistant_speed.active() {
            // A speed request must not enable lateral control.
            self.s._lat_enabled = previous_lat_enabled;
        }
        let eligible = self.fingerprint == "TOYOTA_RAV4_TSS2_2022"
            && self.brand == "toyota"
            && self.pcm_cruise
            && self.openpilot_longitudinal
            && self.s.speed_from_pcm == 0;
        let pcm_speed = self.s.toyota_pcm_speed_sync.update(
            eligible,
            cs,
            (speed.value - prior_speed).abs() > 1e-3,
        )?;
        if self.s._activate_cruise > 0 {
            self.s._cruise_ready = false;
        } else if self.s._activate_cruise < 0 {
            self.s._cruise_ready = self.s._activate_cruise == -2;
        }
        if cruise.get_available() {
            if !self.s.cruise_state_available_last {
                self.s._lat_enabled = true;
                speed = Number::int(self.s.v_ego_kph_set);
            }
            // carrot PR580 `_adopt_stock_cruise`: the device restarted while
            // the camera's stock SCC cruised; take it over at the stock set
            // speed. Interlocks and the cancel latch still apply; re-request
            // every 0.5 s since engage needs a rising edge.
            if self.s.stock_adopt_kph > 0. && !cc.get_enabled() {
                if self.s.frame.is_multiple_of(50) {
                    self.control(
                        1,
                        pedals::CancelTimer::Bypass,
                        "Cruise on (stock SCC)",
                        false,
                        true,
                    );
                }
                speed = Number::float(self.s.stock_adopt_kph);
            }
            if !self.pcm_cruise {
                self.s.v_cruise_kph =
                    speed.clip(self.s._cruise_speed_min, self.s._cruise_speed_max);
                self.s.v_cruise_cluster_kph = self.s.v_cruise_kph;
            } else if self.s.speed_from_pcm == 1
                || (self.s.speed_from_pcm == 3 && self.brand == "toyota")
            {
                self.s.v_cruise_kph = Number::float(f64::from(cruise.get_speed()) * 3.6);
                self.s.v_cruise_cluster_kph =
                    Number::float(f64::from(cruise.get_speed_cluster()) * 3.6);
            } else {
                if let Some([value, _]) = pcm_speed {
                    speed = Number::float(value);
                }
                self.s.v_cruise_kph = speed.clip(30., self.s._cruise_speed_max);
                self.s.v_cruise_cluster_kph = pcm_speed
                    .map_or(self.s.v_cruise_kph, |[_, cluster]| {
                        Number::float(cluster).clip(30., self.s._cruise_speed_max)
                    });
            }
        } else {
            self.s.v_cruise_kph = speed.clip(self.s._cruise_speed_min, self.s._cruise_speed_max);
            self.s.v_cruise_cluster_kph = self.s.v_cruise_kph;
        }
        if self
            .ev4_lateral_lock
            .as_ref()
            .is_some_and(|lock| lock.locked)
        {
            self.s._lat_enabled = false;
        }
        self.s.cruise_state_available_last = cruise.get_available();
        self.s.enabled_last = cc.get_enabled();
        if cc.get_enabled() && !self.s._paddle_decel_active {
            self.s._last_engaged_kph = if self.s._paddle_resume_kph > 0. {
                self.s._paddle_resume_kph
            } else {
                self.s.v_cruise_kph.value
            };
        }
        let gap = self.int("LongitudinalPersonality").ok().map(|p| p + 1);
        self.assistant_speed
            .finish(now, self.s.v_cruise_kph.value, gap);
        Ok(())
    }
    fn update_inputs(&mut self, sm: &State, now: f64) -> Result<(), Error> {
        let topic = sm.topic("carrotMan")?;
        let age = now - topic.receive_time;
        let event::Which::CarrotMan(cm) = topic.event()?.which()? else {
            return Err(Error::Event("carrotMan"));
        };
        let cm = cm?;
        if topic.seen
            && topic.alive
            && topic.valid
            && (0.0..=1.).contains(&age)
            && cm.get_desired_speed() > 0
            && cm.get_desired_speed() <= 250
        {
            self.s.n_road_limit_speed = f64::from(cm.get_n_road_limit_speed());
            self.s.desired_speed = f64::from(cm.get_desired_speed());
            self.s.carrot_cmd_index = cm.get_carrot_cmd_index();
            self.s.carrot_cmd = cm
                .get_carrot_cmd()?
                .to_str()
                .map_err(|_| Error::Numeric)?
                .to_owned();
            self.s.carrot_arg = cm
                .get_carrot_arg()?
                .to_str()
                .map_err(|_| Error::Numeric)?
                .to_owned();
        } else {
            self.s.n_road_limit_speed = 0.;
            self.s.desired_speed = 250.;
            self.s.carrot_cmd.clear();
            self.s.carrot_arg.clear();
        }
        if sm.topic("longitudinalPlan")?.alive {
            let event::Which::LongitudinalPlan(lp) =
                sm.topic("longitudinalPlan")?.event()?.which()?
            else {
                return Err(Error::Event("longitudinalPlan"));
            };
            let lp = lp?;
            self.s.x_state = lp.get_x_state();
            self.s.traffic_state = lp.get_traffic_state();
            self.s.a_target = f64::from(lp.get_a_target());
        }
        if sm.topic("radarState")?.alive {
            let event::Which::RadarState(r) = sm.topic("radarState")?.event()?.which()? else {
                return Err(Error::Event("radarState"));
            };
            let l = r?.get_lead_one()?;
            self.s.d_rel = if l.get_status() {
                f64::from(l.get_d_rel())
            } else {
                0.
            };
            self.s.v_rel = if l.get_status() {
                f64::from(l.get_v_rel())
            } else {
                0.
            };
            self.s.v_lead_kph = if l.get_status() {
                f64::from(l.get_v_lead_k()) * 3.6
            } else {
                0.
            };
        }
        if sm.topic("drivingModelData")?.alive {
            let event::Which::DrivingModelData(m) =
                sm.topic("drivingModelData")?.event()?.which()?
            else {
                return Err(Error::Event("drivingModelData"));
            };
            self.s.model_v_kph = f64::from(m?.get_action()?.get_desired_velocity()) * 3.6;
        }
        Ok(())
    }
    pub fn project(&self, mut cs: car_state::Builder<'_>) -> Result<(), Error> {
        cs.set_log_carrot(self.s.log.as_str());
        cs.set_v_cruise(if self.s._paddle_decel_active {
            0.
        } else {
            self.s.v_cruise_kph.value.to_f32().ok_or(Error::Numeric)?
        });
        cs.set_v_cruise_cluster(if self.s._paddle_decel_active {
            0.
        } else {
            self.s
                .v_cruise_cluster_kph
                .value
                .to_f32()
                .ok_or(Error::Numeric)?
        });
        cs.set_soft_hold_active(self.s._soft_hold_active);
        cs.set_cruise_cancel_state(self.s._cruise_cancel_state);
        cs.set_activate_cruise(self.s._activate_cruise);
        cs.set_lat_enabled(self.s._lat_enabled);
        cs.set_use_lane_line_speed(0.);
        cs.set_carrot_cruise(i16::from(self.s.carrot_cruise_active));
        cs.set_paddle_stop_active(self.s._paddle_decel_active || self.s._paddle_resume_kph > 0.);
        Ok(())
    }
}
impl StateTail for CruiseCarrot {
    fn cruise_speed_kph(&self) -> f64 {
        self.s.v_cruise_kph.value
    }
    fn set_speedcam_gas_tok_consumed(&mut self, consumed: bool) {
        self.s.speedcam_gas_tok_consumed = consumed;
    }
    fn set_stock_adopt_kph(&mut self, kph: f64) {
        self.s.stock_adopt_kph = kph;
    }
    fn update(
        &mut self,
        cs: car_state::Builder<'_>,
        sm: &State,
        is_metric: bool,
        now: f64,
    ) -> Result<(), Error> {
        self.update_at(cs.reborrow_as_reader(), sm, is_metric, now)
    }
    fn initialize(
        &mut self,
        _previous: car_state::Reader<'_>,
        _experimental: bool,
    ) -> Result<(), Error> {
        Ok(())
    }
    fn project(&self, cs: car_state::Builder<'_>) -> Result<(), Error> {
        self.project(cs)
    }
    fn take_prints(&mut self) -> Vec<String> {
        self.take_prints()
    }
    fn take_param_writes(&mut self) -> Vec<(String, Vec<u8>)> {
        self.take_param_writes()
    }
}

#[cfg(test)]
mod ev4_lateral_tests {
    use super::*;

    fn lock_tick(lock: &mut Ev4LateralLock, ms: u64, kind: Button, pressed: bool) -> bool {
        let mut msg = capnp::message::Builder::new_default();
        let mut cs = msg.init_root::<car_state::Builder<'_>>();
        cs.set_can_valid(true);
        cs.set_gear_shifter(car_state::GearShifter::Drive);
        let mut batch = cs.reborrow().init_radar_input();
        batch.set_can_packet_count(1);
        batch.set_last_can_mono_time(ms * 1_000_000);
        batch.set_receive_mono_time(ms * 1_000_000 + 1);
        let mut event = cs.reborrow().init_button_events(1).get(0);
        event.set_type(kind);
        event.set_pressed(pressed);
        lock.update(cs.reborrow_as_reader()).unwrap();
        lock.locked
    }

    #[test]
    fn physical_cancel_ends_cruise_only_and_keeps_lateral() {
        // origin/main parity: only MAIN locks always-on steering.
        let mut lock = Ev4LateralLock::default();
        assert!(!lock_tick(&mut lock, 10, Button::Cancel, true));
        assert!(!lock_tick(&mut lock, 50, Button::Cancel, false));
        assert!(lock_tick(&mut lock, 90, Button::MainCruise, true));
        // A later CANCEL neither releases nor extends the MAIN lock.
        assert!(lock_tick(&mut lock, 130, Button::Cancel, true));
    }

    #[test]
    fn physical_main_needs_a_fresh_paired_release() {
        for cancel in [Button::MainCruise] {
            for resume in [Button::AccelCruise, Button::DecelCruise, Button::LfaButton] {
                let mut lock = Ev4LateralLock::default();
                let mut tick = |ms: u64, kind, pressed, brake| {
                    let mut msg = capnp::message::Builder::new_default();
                    let mut cs = msg.init_root::<car_state::Builder<'_>>();
                    cs.set_can_valid(true);
                    cs.set_gear_shifter(car_state::GearShifter::Drive);
                    cs.set_brake_pressed(brake);
                    let mut batch = cs.reborrow().init_radar_input();
                    batch.set_can_packet_count(1);
                    batch.set_last_can_mono_time(ms * 1_000_000);
                    batch.set_receive_mono_time(ms * 1_000_000 + 1);
                    let mut event = cs.reborrow().init_button_events(1).get(0);
                    event.set_type(kind);
                    event.set_pressed(pressed);
                    lock.update(cs.reborrow_as_reader()).unwrap();
                    lock.locked
                };
                assert!(tick(10, cancel, true, false));
                assert!(tick(50, cancel, false, false));
                assert!(tick(90, resume, false, false));
                assert!(tick(130, resume, true, false));
                assert!(tick(250, resume, false, false)); // missing CAN batches
                assert!(tick(290, resume, true, false));
                assert!(tick(330, resume, false, true));
                assert!(tick(370, resume, true, false));
                assert!(!tick(410, resume, false, false));
            }
        }
    }

    fn make_navi_state(
        now: f64,
        connected: bool,
        road_category: i16,
        road_category_valid: bool,
        off_route: bool,
        received_ns: u64,
    ) -> State {
        let mut sm = State::new(&crate::core::SERVICES, Default::default()).unwrap();
        let mut msg = capnp::message::Builder::new_default();
        {
            let mut ev = msg.init_root::<event::Builder>();
            ev.set_log_mono_time((now * 1e9) as u64);
            ev.set_valid(true);
            let mut navi = ev.init_carrot_navi();
            navi.set_schema_version(1);
            navi.set_connected(connected);
            navi.set_session_id("session-1");
            let mut status = navi.reborrow().init_navigation_status();
            status.set_off_route(off_route);
            status.init_meta().set_present(true);
            let mut lane = navi.init_lane_current();
            lane.set_road_category(road_category);
            lane.set_road_category_valid(road_category_valid);
            let mut meta = lane.init_meta();
            meta.set_present(true);
            meta.set_received_mono_time_nanos(received_ns);
        }
        let words = capnp::serialize::write_message_to_words(&msg);
        sm.update(now, &[words]).unwrap();
        sm
    }

    #[test]
    fn signal_detection_suspended_prefers_carrot_navi_and_falls_back_to_navi_motorway() {
        let mut cs_msg = capnp::message::Builder::new_default();
        {
            let mut cs = cs_msg.init_root::<car_state::Builder>();
            cs.set_can_valid(true);
            cs.set_navi_motorway(false);
        }
        let cs_city = cs_msg.get_root_as_reader::<car_state::Reader>().unwrap();

        let mut cs_hw_msg = capnp::message::Builder::new_default();
        {
            let mut cs = cs_hw_msg.init_root::<car_state::Builder>();
            cs.set_can_valid(true);
            cs.set_navi_motorway(true);
        }
        let cs_hw = cs_hw_msg.get_root_as_reader::<car_state::Reader>().unwrap();

        let sm_motorway = make_navi_state(100.0, true, 1, true, false, 99_000_000_000);
        assert!(signal_detection_suspended(&sm_motorway, 100.5, cs_city));

        // Explicit carrotNavi non-motorway overrides HDA naviMotorway.
        let sm_city = make_navi_state(100.0, true, 3, true, false, 99_000_000_000);
        assert!(!signal_detection_suspended(&sm_city, 100.5, cs_hw));

        // Off-route or stale carrotNavi falls back to CarState.naviMotorway when CAN valid.
        let sm_off_route = make_navi_state(100.0, true, 3, true, true, 99_000_000_000);
        assert!(signal_detection_suspended(&sm_off_route, 100.5, cs_hw));
        assert!(!signal_detection_suspended(&sm_off_route, 100.5, cs_city));
        assert!(signal_detection_suspended(&sm_city, 105.0, cs_hw));

        // Invalid CAN never trusts HDA naviMotorway fallback.
        let mut cs_invalid_msg = capnp::message::Builder::new_default();
        {
            let mut cs = cs_invalid_msg.init_root::<car_state::Builder>();
            cs.set_can_valid(false);
            cs.set_navi_motorway(true);
        }
        let cs_invalid = cs_invalid_msg.get_root_as_reader::<car_state::Reader>().unwrap();
        assert!(!signal_detection_suspended(&sm_off_route, 100.5, cs_invalid));
    }

    #[test]
    fn project_sets_paddle_stop_active_and_update_tracks_last_engaged_kph() {
        let mut c = pedals::tests::cruise();
        let mut cs_msg = capnp::message::Builder::new_default();
        {
            let mut cs = cs_msg.init_root::<car_state::Builder>();
            cs.set_can_valid(true);
            cs.set_v_ego(10.0);
            cs.set_gear_shifter(car_state::GearShifter::Drive);
            cs.reborrow().init_cruise_state().set_available(true);
        }
        c.project(cs_msg.get_root::<car_state::Builder>().unwrap())
            .unwrap();
        assert!(!cs_msg
            .get_root_as_reader::<car_state::Reader>()
            .unwrap()
            .get_paddle_stop_active());

        c.s._paddle_decel_active = true;
        c.project(cs_msg.get_root::<car_state::Builder>().unwrap())
            .unwrap();
        assert!(cs_msg
            .get_root_as_reader::<car_state::Reader>()
            .unwrap()
            .get_paddle_stop_active());

        c.s._paddle_decel_active = false;
        c.s._paddle_resume_kph = 72.;
        c.project(cs_msg.get_root::<car_state::Builder>().unwrap())
            .unwrap();
        assert!(cs_msg
            .get_root_as_reader::<car_state::Reader>()
            .unwrap()
            .get_paddle_stop_active());

        // update_at records _paddle_resume_kph (or v_cruise_kph) into _last_engaged_kph when enabled.
        let mut sm = State::new(&crate::core::SERVICES, Default::default()).unwrap();
        let mut cc_ev = capnp::message::Builder::new_default();
        {
            let mut ev = cc_ev.init_root::<event::Builder>();
            ev.set_log_mono_time(10_000_000_000);
            ev.set_valid(true);
            let mut cc = ev.init_car_control();
            cc.set_enabled(true);
        }
        sm.update(10.0, &[capnp::serialize::write_message_to_words(&cc_ev)])
            .unwrap();
        c.s.v_cruise_kph = Number::int(50.);
        c.s.x_state = 3;
        c.s.cruise_state_available_last = true;
        c.update_at(
            cs_msg.get_root_as_reader::<car_state::Reader>().unwrap(),
            &sm,
            true,
            10.0,
        )
        .unwrap();
        assert_eq!(c.s._last_engaged_kph, 72.);

        c.s._paddle_resume_kph = 0.;
        c.s.v_cruise_kph = Number::int(88.);
        c.update_at(
            cs_msg.get_root_as_reader::<car_state::Reader>().unwrap(),
            &sm,
            true,
            10.01,
        )
        .unwrap();
        assert_eq!(c.s._last_engaged_kph, 88.);
    }
}
