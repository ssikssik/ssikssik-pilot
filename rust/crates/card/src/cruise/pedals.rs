use super::{CruiseCarrot, Number};
use crate::core::Error;
use openpilot_cereal::car_capnp::car_state;

#[derive(Clone, Copy)]
pub(super) enum CancelTimer {
    Bypass,
    Immediate,
    Traffic,
    Braking,
}
/// 1 km/h per 0.4 s, about 0.7 m/s².
const ROAD_LIMIT_EASE_FRAMES: i64 = 40;

impl CancelTimer {
    fn frames(self) -> i64 {
        match self {
            Self::Bypass => -100,
            Self::Immediate => 0,
            Self::Traffic => 300,
            Self::Braking => 500,
        }
    }
}

impl CruiseCarrot {
    pub(super) fn control(
        &mut self,
        enable: i16,
        timer: CancelTimer,
        reason: &str,
        allow_cancel: bool,
        manual: bool,
    ) {
        if enable > 0 && !self.s._cruise_available {
            self.s._activate_cruise = 0;
            self.add_log(&format!("{reason} > Cruise unavailable"));
            return;
        }
        if enable > 0 && self.s._steering_interlock_active {
            self.s._activate_cruise = 0;
            self.add_log(&format!("{reason} > Steering angle interlock active"));
            return;
        }
        if enable > 0 && self.s._hold_interlock_active {
            self.s._activate_cruise = 0;
            self.add_log(&format!("{reason} > Brake hold interlock active"));
            return;
        }
        if self.s._cruise_cancel_state && !allow_cancel {
            self.add_log(&format!("{reason} > Cancel state"));
        } else if enable > 0 && self.s._cancel_timer > 0 && timer.frames() >= 0 {
            self.add_log(&format!("{reason} > Canceled"));
        } else {
            if !manual && self.s.auto_cruise_control == 0. && enable != 0 {
                self.s._soft_hold_active = 0;
                return;
            }
            if !manual && self.s.auto_cruise_control_cancel_timer > 0 && enable != 0 {
                self.add_log(&format!("{reason} > timer Canceled"));
                self.s._soft_hold_active = 0;
                return;
            }
            self.s._activate_cruise = enable;
            self.s._cancel_timer = timer.frames();
            self.add_log(reason);
        }
    }
    fn soft_hold_stationary(&self, cs: car_state::Reader<'_>) -> Result<bool, Error> {
        if !self.ev4_alt2 {
            return Ok(cs.get_v_ego() < 0.1);
        }
        // EV4 standstill can include creep. Match the CAN-FD stopping speed inputs.
        if !cs.get_can_valid()
            || cs.get_can_timeout()
            || !cs.get_standstill()
            || cs.get_gear_shifter()? != car_state::GearShifter::Drive
            || cs.get_gas_pressed()
            || cs.get_parking_brake()
            || cs.get_brake_hold_active()
            || !cs.has_wheel_speeds()
        {
            return Ok(false);
        }
        let wheels = cs.get_wheel_speeds()?;
        Ok([
            cs.get_v_ego(),
            cs.get_v_ego_raw(),
            wheels.get_fl(),
            wheels.get_fr(),
            wheels.get_rl(),
            wheels.get_rr(),
        ]
        .into_iter()
        .all(|v| v.abs() <= 0.05_f32))
    }
    pub(super) fn prepare_brake_gas(&mut self, cs: car_state::Reader<'_>) -> Result<(), Error> {
        if cs.get_gas_pressed() {
            let start = self.s._gas_pressed_count <= 0;
            let cancel = start && self.s._soft_hold_active > 0 && self.s._cruise_cancel_state;
            self.s._paddle_decel_active = false;
            self.s._paddle_resume_kph = 0.;
            self.s._gas_pressed_count = (self.s._gas_pressed_count + 1).max(1);
            self.s._gas_pressed_count_last = self.s._gas_pressed_count;
            self.s._gas_pressed_value = if self.s._gas_pressed_count > 1 {
                f64::from(cs.get_gas()).max(self.s._gas_pressed_value)
            } else {
                f64::from(cs.get_gas())
            };
            self.s._gas_tok = false;
            self.s._soft_hold_active = 0;
            if cancel {
                self.s._cruise_ready = false;
                self.s.carrot_cruise_active = false;
                self.control(
                    -1,
                    CancelTimer::Bypass,
                    "Cruise off (cancel soft hold released)",
                    true,
                    false,
                );
            } else if start && self.s.disengage_on_accelerator {
                self.s._cruise_ready = false;
                self.s.carrot_cruise_active = false;
                self.control(
                    -1,
                    CancelTimer::Immediate,
                    "Cruise off (gas pressed)",
                    false,
                    false,
                );
            }
        } else {
            self.s._gas_tok = 0 < self.s._gas_pressed_count
                && self.s._gas_pressed_count < self.s._gas_tok_timer
                && !self.s.speedcam_gas_tok_consumed;
            self.s._gas_pressed_count = (self.s._gas_pressed_count - 1).min(-1);
            if self.s._gas_pressed_count < -1 {
                self.s._gas_pressed_count_last = 0;
                self.s._gas_tok = false;
            }
        }
        if cs.get_brake_pressed() {
            self.s._cruise_ready = false;
            self.s._paddle_decel_active = false;
            self.s._paddle_resume_kph = 0.;
            self.s._brake_pressed_count = (self.s._brake_pressed_count + 1).max(1);
            if self.s._brake_pressed_count == 1 && self.s.enabled_last {
                self.s._v_cruise_kph_at_brake = self.s.v_cruise_kph;
                if self.s._road_limit_ease_target > 0. {
                    self.s._v_cruise_kph_at_brake = self
                        .s
                        .v_cruise_kph
                        .min(Number::float(self.s._road_limit_ease_target));
                }
                self.add_log(&format!(
                    "{} Cruise speed at brake",
                    self.s._v_cruise_kph_at_brake
                ));
            }
            let available = cs.get_cruise_state()?.get_available()
                && self.s.auto_cruise_control != 0.
                && !self.pcm_cruise
                && self.s.auto_cruise_control_cancel_timer == 0
                && (!self.s._cruise_cancel_state || self.s.soft_hold_on_cancel);
            self.s._soft_hold_count = if available
                && self.soft_hold_stationary(cs)?
                && cs.get_gear_shifter()? == car_state::GearShifter::Drive
            {
                self.s._soft_hold_count + 1
            } else {
                0
            };
            self.s._soft_hold_active = if available && self.s._soft_hold_count > 60 {
                1
            } else {
                0
            };
        } else {
            self.s._soft_hold_count = 0;
            self.s._brake_pressed_count = (self.s._brake_pressed_count - 1).min(-1);
            // Only a pending handoff needs rechecking. Preserve engaged holds.
            if self.s._soft_hold_active == 1
                && self.ev4_alt2
                && (!self.soft_hold_stationary(cs)? || self.s._steering_interlock_active)
            {
                self.s._soft_hold_active = 0;
            }
        }
        Ok(())
    }
    pub(super) fn update_cruise_state(
        &mut self,
        cs: car_state::Reader<'_>,
        enabled: bool,
        mut speed: Number,
    ) -> Result<Number, Error> {
        let ego = Number::int(self.s.v_ego_kph_set);
        let v = f64::from(cs.get_v_ego());
        if !enabled {
            self.s._paddle_resume_kph = 0.;
        }
        if !enabled {
            if self.s._brake_pressed_count == -1 && self.s._soft_hold_active > 0 {
                self.s._soft_hold_active = 2;
                self.control(
                    1,
                    CancelTimer::Bypass,
                    "Cruise on (soft hold)",
                    self.s.soft_hold_on_cancel,
                    false,
                );
            } else if self.params.get_bool("ActivateCruiseAfterBrake")? {
                self.put("ActivateCruiseAfterBrake", "0".to_owned());
                self.control(1, CancelTimer::Bypass, "Cruise on (brake)", false, false);
            } else if self.s.v_cruise_kph.value < ego.value {
                self.s.v_cruise_kph = ego;
            }
        }
        if !self.s.disengage_on_accelerator && self.s._gas_tok && ego.value >= 0. {
            if !enabled {
                self.control(1, CancelTimer::Bypass, "Cruise on (gas tok)", false, false);
                if ego.value > speed.value {
                    speed = ego;
                }
            } else {
                speed = self.desired(speed);
            }
        } else if self.s._gas_pressed_count == -1 {
            if 0. < self.s.d_rel && self.s.d_rel < v * 0.8 {
                if v < 1. {
                    self.control(
                        1,
                        if self.s.a_target > 0. {
                            CancelTimer::Bypass
                        } else {
                            CancelTimer::Immediate
                        },
                        "Cruise on (safe speed)",
                        false,
                        false,
                    );
                } else {
                    self.control(
                        -1,
                        CancelTimer::Immediate,
                        "Cruise off (lead car too close)",
                        false,
                        false,
                    );
                }
            } else if ego.value < self.s.auto_gas_cancel_speed {
                self.control(
                    -1,
                    CancelTimer::Immediate,
                    "Cruise off (gas speed)",
                    false,
                    false,
                );
            } else if self.s.x_state == 3 {
                speed = ego.min(speed);
                self.control(
                    -1,
                    CancelTimer::Traffic,
                    "Cruise off (traffic sign)",
                    false,
                    false,
                );
            } else if !cs.get_left_blinker()
                && !cs.get_right_blinker()
                && !self.s.disengage_on_accelerator
                && ego.value >= 0.
                && !enabled
            {
                speed = ego.min(speed);
                self.control(
                    1,
                    if self.s.a_target > 0. {
                        CancelTimer::Bypass
                    } else {
                        CancelTimer::Immediate
                    },
                    "Cruise on (gas pressed)",
                    false,
                    false,
                );
            }
        } else if self.s._brake_pressed_count == -1 && self.s._soft_hold_active == 0 {
            if !cs.get_left_blinker() && !cs.get_right_blinker() {
                if ego.value > 0. {
                    speed = ego;
                    self.control(
                        1,
                        if self.s.a_target > 0. {
                            CancelTimer::Bypass
                        } else {
                            CancelTimer::Immediate
                        },
                        "Cruise on (speed)",
                        false,
                        false,
                    );
                } else if cs.get_steering_angle_deg().abs() < 20. {
                    if [3, 5].contains(&self.s.x_state) {
                        if self.s.x_state == 3 {
                            speed = ego;
                        }
                        self.control(
                            1,
                            CancelTimer::Immediate,
                            "Cruise on (traffic sign)",
                            false,
                            false,
                        );
                    } else if 0. < self.s.d_rel && self.s.d_rel < 20. {
                        self.control(
                            1,
                            if ego.value < 1. {
                                CancelTimer::Bypass
                            } else {
                                CancelTimer::Immediate
                            },
                            "Cruise on (lead car)",
                            false,
                            false,
                        );
                    }
                }
            }
        } else if self.s._brake_pressed_count < 0 && self.s._gas_pressed_count < 0 {
            if !enabled {
                if self.s.d_rel > 0. && v > 0.02 {
                    let safe = self.s.d_rel - v.powi(2) / 3. - self.s.v_rel.powi(2) / 3.;
                    if cs.get_steering_angle_deg().abs() <= 70. {
                        if safe < 4. {
                            self.control(1, CancelTimer::Bypass, "Cruise on (fcw)", false, false);
                        } else if self.s.d_rel < self.s.cruise_on_dist {
                            self.control(
                                1,
                                CancelTimer::Immediate,
                                "Cruise on (fcw dist)",
                                false,
                                false,
                            );
                        } else if self.preview_accel.is_some() && self.s._activate_cruise == 0 {
                            self.control(
                                1,
                                CancelTimer::Immediate,
                                "Cruise on (lead preview)",
                                false,
                                false,
                            );
                        } else {
                            self.add_log(&format!(
                                "leadCar d={:.1},v={:.1},{v:.1}, {safe:.1}",
                                self.s.d_rel, self.s.v_rel
                            ));
                        }
                    }
                }
                if !cs.get_left_blinker() && !cs.get_right_blinker() {
                    if self.s.desired_speed < ego.value {
                        self.control(
                            1,
                            CancelTimer::Bypass,
                            "Cruise on (desired speed)",
                            false,
                            false,
                        );
                    }
                    if self.s._cruise_ready {
                        if self.s.x_state == 3 {
                            self.control(
                                1,
                                CancelTimer::Immediate,
                                "Cruise on (traffic sign)",
                                false,
                                false,
                            );
                        } else if self.s.d_rel > 0. {
                            self.control(
                                1,
                                CancelTimer::Immediate,
                                "Cruise on (lead car)",
                                false,
                                false,
                            );
                        }
                    }
                }
            } else if self.s._paddle_decel_active && self.s._paddle_mode == 2 {
                // PaddleMode 2: hand the paddle stop to the traffic-light
                // stop (xState 3 slowing, 5 stopped) or to a (nearly) stopped
                // lead and keep the driver's set speed; a hand-off at a stop
                // otherwise left the 5 km/h floor, and any moving lead
                // cancelled the stop request.
                if matches!(self.s.x_state, 3 | 5) || (self.s.d_rel > 0. && v + self.s.v_rel < 1.) {
                    self.s._paddle_decel_active = false;
                    if v > 0.5 {
                        // Still rolling: hold the current speed into the
                        // stop; the set speed returns once stopped.
                        self.s._paddle_resume_kph = speed.value;
                        self.s._paddle_resume_cnt = 0;
                        speed = ego;
                    }
                }
            } else if self.s._paddle_decel_active && (self.s.x_state == 3 || self.s.d_rel > 0.) {
                self.s._paddle_decel_active = false;
                speed = ego;
            } else if self.s._paddle_resume_kph > 0. {
                // Give the set speed back once stopped, or when the light has
                // not asked for a stop for 1 s (green before we stopped).
                self.s._paddle_resume_cnt = if matches!(self.s.x_state, 3 | 5) {
                    0
                } else {
                    self.s._paddle_resume_cnt + 1
                };
                if v < 0.1 || self.s._paddle_resume_cnt > 100 {
                    if self.s._paddle_resume_kph > speed.value {
                        speed = Number::int(self.s._paddle_resume_kph);
                    }
                    self.s._paddle_resume_kph = 0.;
                }
            }
        }
        if self.s._gas_pressed_count > self.s._gas_tok_timer {
            if cs.get_a_ego() < -0.5 {
                self.control(
                    -1,
                    CancelTimer::Braking,
                    "Cruise off (gas pressed while braking)",
                    false,
                    false,
                );
            }
            if ego.value > speed.value && self.s.auto_gas_sync_speed != 0 {
                speed = ego;
            }
        }
        if self.s._gas_pressed_count == 1 || v < 0.1 {
            self.s._pause_auto_speed_up = false;
            if self.s._gas_pressed_count == 1 && v < 0.1 {
                self.control(
                    -1,
                    CancelTimer::Bypass,
                    "Cruise off (gasPressed)",
                    false,
                    false,
                );
            }
        } else if self.s._brake_pressed_count > 0 {
            self.s._pause_auto_speed_up = true;
        }
        Ok(self.auto_speed_up(speed))
    }
    /// Whether a road limit may lower the set speed. On an IC/JC ramp the curve
    /// control slows the car instead. The ramp counts for 1 s after its last
    /// frame: carrotMan is up to 0.1 s behind the road class, which can drop out.
    /// Then the current limit applies, even one kept from the ramp.
    /// Returns (hold, just left a held ramp).
    fn hold_ramp_limit(&mut self, speed: f64, target: f64) -> (bool, bool) {
        let s = &mut self.s;
        s._ramp_limit_frames = if s._on_curve_controlled_ramp {
            100
        } else if s._road_limit_live {
            0 // a navigation app has switched the curve control off
        } else {
            (s._ramp_limit_frames - 1).max(0)
        };
        if s._ramp_limit_frames == 0 || s.auto_road_speed_adjust == 0. {
            let held = s._ramp_limit_held > 0.;
            s._ramp_limit_held = 0.;
            return (false, held);
        }
        // Judge each ramp limit once, so a later button press does not apply it.
        let limit = s.n_road_limit_speed;
        if limit != s.n_road_limit_speed_last && limit != s._ramp_limit_held {
            s._ramp_limit_held = if target < speed { limit } else { 0. };
        }
        (s._ramp_limit_held > 0., false)
    }
    /// A lower limit used to drop the set speed at once and brake at up to
    /// 1.3 m/s². Start from the current speed instead.
    fn start_road_limit_ease(&mut self, speed: Number, target: Number) -> Number {
        let ego = Number::int(self.s.v_ego_kph_set);
        let from = if ego.value < speed.value { ego } else { speed };
        let easing = from.value > target.value;
        let start = if easing { from } else { target };
        self.s._road_limit_ease_target = if easing { target.value } else { 0. };
        self.s._road_limit_ease_speed = start.value;
        self.s._road_limit_ease_frames = 0;
        start
    }
    /// A later resume must not bring back a speed from halfway down.
    fn limit_resume_speeds(&mut self, limit: Number) {
        self.s._v_cruise_kph_at_brake = self.s._v_cruise_kph_at_brake.min(limit);
        self.s._last_engaged_kph = self.s._last_engaged_kph.min(limit.value);
        self.s._paddle_resume_kph = self.s._paddle_resume_kph.min(limit.value);
    }
    fn ease_to_road_limit(&mut self, speed: Number) -> Number {
        let button = std::mem::take(&mut self.s._road_limit_ease_button);
        let target = self.s._road_limit_ease_target;
        if target <= 0. {
            return speed;
        }
        let limit = if target.fract() == 0. {
            Number::int(target)
        } else {
            Number::float(target)
        };
        if speed.value <= target {
            self.s._road_limit_ease_target = 0.;
            if self.s._road_limit_ease_speed > target {
                self.limit_resume_speeds(limit);
            }
            return speed;
        }
        let change = speed.value - self.s._road_limit_ease_speed;
        if !self.s.enabled_last || change < -0.01 {
            // Disengaged or lowered by the driver: straight to the limit.
            self.s._road_limit_ease_target = 0.;
            self.limit_resume_speeds(limit);
            return limit;
        }
        if change > 0.01
            || button
            || self.s.auto_road_speed_adjust >= 0.
            || self.s.auto_speed_upto_road_speed_limit <= 0.
        {
            // Raised or confirmed by the driver, or the setting was turned off.
            self.s._road_limit_ease_target = 0.;
            return speed;
        }
        if self.s._gas_pressed_count > 0 || self.s.button_cnt > 0 {
            return speed; // The pedal and a held button work on a steady set speed.
        }
        self.s._road_limit_ease_frames += 1;
        if self.s._road_limit_ease_frames < ROAD_LIMIT_EASE_FRAMES {
            return speed;
        }
        self.s._road_limit_ease_frames = 0;
        let next = speed.sub_int(1.);
        let next = if next.value > target {
            next
        } else {
            self.s._road_limit_ease_target = 0.;
            limit
        };
        self.s._road_limit_ease_speed = next.value;
        next
    }
    pub(super) fn auto_speed_up(&mut self, speed: Number) -> Number {
        // A limit that changes as the easing ends must still apply.
        let easing = self.s._road_limit_ease_target > 0.;
        let mut speed = self.ease_to_road_limit(speed);
        if !self.s._pause_auto_speed_up && self.s.apply_model_speed != 0. {
            let model = self.s.model_v_kph * self.s.apply_model_speed.abs();
            if self.s.apply_model_speed < 0. {
                // Keep the existing model-only fallback when no limit is available.
                speed = Number::float(if self.s.n_road_limit_speed > 0. {
                    model.min(self.s.n_road_limit_speed * 1.1)
                } else {
                    model
                });
            } else if self.s._speed_up_limit > 0. {
                let apply = model.min(self.s._speed_up_limit * 1.1);
                if speed.value < apply {
                    speed = Number::float(apply);
                }
            }
            // Not a change by the driver.
            self.s._road_limit_ease_speed = speed.value;
        }
        let limit = self.s.n_road_limit_speed * self.s.auto_speed_upto_road_speed_limit;
        if self.s.n_road_limit_speed < 1. {
            self.s._road_speed_drop_target = 0.;
            self.s._road_speed_drop_count = 0;
            return speed;
        }
        let (offset, factor) = (
            self.s.auto_road_speed_limit_offset,
            self.s.auto_navi_speed_safety_factor,
        );
        let target_for = |base: f64| -> Number {
            if offset >= 0 {
                Number::int(base + f64::from(offset))
            } else if factor > 0. {
                Number::float(base * factor)
            } else {
                Number::float(base)
            }
        };
        let engaged = self.s.enabled_last;
        let (ramp_hold, left_ramp) =
            self.hold_ramp_limit(speed.value, target_for(self.s.n_road_limit_speed).value);
        if !ramp_hold && limit >= 1. && self.s.auto_road_speed_limit_offset > 0 {
            self.s._v_cruise_kph_at_brake = Number::int(
                self.s.n_road_limit_speed + f64::from(self.s.auto_road_speed_limit_offset),
            );
        }
        let mut drop_pending = false;
        if !self.s._pause_auto_speed_up
            && self.s.v_lead_kph + 5. > speed.value
            && speed.value < limit
            && self.s.d_rel < 60.
            && !easing
        {
            speed = Number::float((speed.value + 5.).min(limit));
            self.s._road_speed_drop_target = 0.;
            self.s._road_speed_drop_count = 0;
        } else if ramp_hold {
            self.s._road_speed_drop_target = 0.;
            self.s._road_speed_drop_count = 0;
        } else if engaged
            && limit >= 1.
            && self.s.auto_road_speed_adjust < 0.
            && (left_ramp || self.s.n_road_limit_speed != self.s.n_road_limit_speed_last)
        {
            let target = target_for(self.s.n_road_limit_speed);
            speed = self.start_road_limit_ease(speed, target);
            self.s._road_speed_drop_target = 0.;
            self.s._road_speed_drop_count = 0;
        } else if engaged
            && self.s.n_road_limit_speed < self.s.n_road_limit_speed_last
            && self.s.auto_road_speed_adjust > 0.
        {
            let count = if self.s._road_speed_drop_count > 0
                && self.s.n_road_limit_speed <= self.s._road_speed_drop_target
            {
                self.s._road_speed_drop_count + 1
            } else {
                1
            };
            if count >= 150 {
                let target = target_for(self.s.n_road_limit_speed).value;
                let adjusted = target * self.s.auto_road_speed_adjust
                    + speed.value * (1. - self.s.auto_road_speed_adjust);
                self.add_log(&format!("AutoSpeed change {speed} -> {adjusted:.1}"));
                speed = speed.min(Number::float(adjusted));
                self.s._road_speed_drop_target = 0.;
                self.s._road_speed_drop_count = 0;
            } else {
                self.s._road_speed_drop_target = self.s.n_road_limit_speed;
                self.s._road_speed_drop_count = count;
                drop_pending = true;
            }
        } else {
            self.s._road_speed_drop_target = 0.;
            self.s._road_speed_drop_count = 0;
        }
        self.s.road_limit_kph = limit;
        if !ramp_hold
            && !drop_pending
            && (engaged || self.s.n_road_limit_speed >= self.s.n_road_limit_speed_last)
        {
            self.s.n_road_limit_speed_last = self.s.n_road_limit_speed;
        }
        speed
    }
    fn desired(&mut self, speed: Number) -> Number {
        let unit = self.s._cruise_speed_unit;
        if !(1..=100).contains(&unit) {
            self.add_log(&format!("Invalid CruiseSpeedUnit={unit}"));
            return speed;
        }
        if speed.value < 30. {
            return Number::int(30.);
        }
        let mut next = 40;
        while next < 160 {
            if speed.value < f64::from(next) {
                return Number::int(f64::from(next));
            }
            next += unit;
        }
        speed
    }
}

#[cfg(test)]
pub(super) mod tests {
    use super::super::{
        assistant_speed::AssistantSpeed, number::Number, state::CruiseState, CruiseCarrot,
    };
    use openpilot_cereal::car_capnp::car_state;
    use openpilot_desire::command::CommandReader;

    pub(in crate::cruise) fn cruise() -> CruiseCarrot {
        let root = std::env::temp_dir().join(format!("card-cruise-{}", std::process::id()));
        std::fs::create_dir_all(&root).unwrap();
        CruiseCarrot {
            parallax: Default::default(),
            auto_state: 0,
            s: CruiseState::new(0, false, false),
            ev4_alt2: false,
            lead_entry: None,
            preview_accel: None,
            params: openpilot_params::Params::open(&root, "d").unwrap(),
            pcm_cruise: false,
            brand: "hyundai".into(),
            fingerprint: String::new(),
            openpilot_longitudinal: true,
            commands: CommandReader::new(&root, "cruise", 0.),
            assistant_speed: AssistantSpeed::new(0.),
            assistant_speed_valid: false,
            long_active: false,
            writes: Vec::new(),
            prints: Vec::new(),
        }
    }

    #[test]
    fn invalid_gas_tap_step_preserves_speed_until_a_valid_setting() {
        let mut c = cruise();
        for (speed, next) in [(29., 30.), (30., 40.), (55.5, 60.)] {
            for unit in [0, -1, 101, i32::MAX] {
                c.s._cruise_speed_unit = unit;
                assert_eq!(c.desired(Number::float(speed)).value, speed);
            }
            c.s._cruise_speed_unit = 10;
            assert_eq!(c.desired(Number::float(speed)).value, next);
        }
    }

    #[test]
    fn brake_release_engages_the_same_on_ev4() {
        for ev4 in [true, false] {
            for stopped in [false, true] {
                let mut c = cruise();
                c.ev4_alt2 = ev4;
                c.s.auto_cruise_control = 1.;
                c.s._cruise_available = true;
                c.s.v_ego_kph_set = if stopped { 0. } else { 41. };
                let mut message = capnp::message::Builder::new_default();
                let mut cs = message.init_root::<car_state::Builder<'_>>();
                cs.reborrow().init_cruise_state().set_available(true);
                cs.set_gear_shifter(car_state::GearShifter::Drive);
                cs.set_v_ego(if stopped { 0. } else { 11.4 });
                cs.set_standstill(stopped);
                cs.set_can_valid(true);
                cs.reborrow().init_wheel_speeds().set_fl(0.05);
                cs.set_brake_pressed(true);
                for _ in 0..61 {
                    c.prepare_brake_gas(cs.reborrow_as_reader()).unwrap();
                }
                cs.set_brake_pressed(false);
                c.prepare_brake_gas(cs.reborrow_as_reader()).unwrap();
                let speed = c
                    .update_cruise_state(cs.reborrow_as_reader(), false, Number::int(70.))
                    .unwrap();
                c.project(cs.reborrow()).unwrap();
                let output = cs.reborrow_as_reader();
                assert_eq!(output.get_activate_cruise(), 1);
                assert_eq!(output.get_soft_hold_active(), if stopped { 2 } else { 0 });
                assert_eq!(speed.value, if stopped { 70. } else { 41. });
                c.s._activate_cruise = 0;
                c.prepare_brake_gas(output).unwrap();
                c.update_cruise_state(output, false, speed).unwrap();
                assert_eq!(c.s._activate_cruise, 0);
            }
        }
    }

    #[test]
    fn ev4_soft_hold_rechecks_all_wheels_and_restarts_after_creep() {
        for at_release in [false, true] {
            for fault in 0..14 {
                let mut c = cruise();
                c.ev4_alt2 = true;
                c.s.auto_cruise_control = 1.;
                c.s._cruise_available = true;
                c.s.x_state = 3;
                c.s.d_rel = 5.;
                let mut message = capnp::message::Builder::new_default();
                let mut cs = message.init_root::<car_state::Builder<'_>>();
                cs.reborrow().init_cruise_state().set_available(true);
                cs.set_gear_shifter(car_state::GearShifter::Drive);
                cs.set_standstill(true);
                cs.set_can_valid(true);
                cs.set_brake_pressed(true);
                assert!(!c.soft_hold_stationary(cs.reborrow_as_reader()).unwrap());
                cs.reborrow().init_wheel_speeds().set_fl(0.05);
                for _ in 0..61 {
                    c.prepare_brake_gas(cs.reborrow_as_reader()).unwrap();
                }
                assert_eq!(c.s._soft_hold_active, 1);
                cs.set_brake_pressed(!at_release);
                match fault {
                    0 => cs.reborrow().get_wheel_speeds().unwrap().set_fl(0.086806),
                    1 => cs.reborrow().get_wheel_speeds().unwrap().set_fr(0.060764),
                    2 => cs.reborrow().get_wheel_speeds().unwrap().set_rl(-0.052083),
                    3 => cs.reborrow().get_wheel_speeds().unwrap().set_rr(f32::NAN),
                    4 => cs.set_v_ego_raw(0.052083),
                    5 => cs.set_v_ego(f32::INFINITY),
                    6 => cs.set_can_timeout(true),
                    7 => cs.set_can_valid(false),
                    8 => cs.set_standstill(false),
                    9 => cs.set_gas_pressed(true),
                    10 => cs.set_parking_brake(true),
                    11 => cs.set_brake_hold_active(true),
                    12 => cs.set_gear_shifter(car_state::GearShifter::Reverse),
                    _ => {
                        cs.set_v_ego(0.4);
                        cs.set_standstill(false);
                        c.s.v_ego_kph_set = 1.;
                    }
                }
                c.prepare_brake_gas(cs.reborrow_as_reader()).unwrap();
                assert_eq!((c.s._soft_hold_active, c.s._soft_hold_count), (0, 0));
                if at_release {
                    c.update_cruise_state(cs.reborrow_as_reader(), false, Number::int(60.))
                        .unwrap();
                    // Without the hold, the release follows the ordinary stopped-traffic rule.
                    assert_eq!(c.s._activate_cruise, if fault == 9 { -1 } else { 1 });
                } else if fault == 1 {
                    cs.reborrow().get_wheel_speeds().unwrap().set_fr(0.);
                    for _ in 0..60 {
                        c.prepare_brake_gas(cs.reborrow_as_reader()).unwrap();
                        assert_eq!(c.s._soft_hold_active, 0);
                    }
                    c.prepare_brake_gas(cs.reborrow_as_reader()).unwrap();
                    assert_eq!(c.s._soft_hold_active, 1);
                    cs.set_brake_pressed(false);
                    c.prepare_brake_gas(cs.reborrow_as_reader()).unwrap();
                    c.update_cruise_state(cs.reborrow_as_reader(), false, Number::int(60.))
                        .unwrap();
                    assert_eq!((c.s._activate_cruise, c.s._soft_hold_active), (1, 2));
                    cs.reborrow().get_wheel_speeds().unwrap().set_rr(0.08);
                    c.prepare_brake_gas(cs.reborrow_as_reader()).unwrap();
                    assert_eq!(c.s._soft_hold_active, 2);
                }
            }
        }
    }

    #[test]
    fn ev4_brake_release_keeps_the_common_interlocks() {
        let mut message = capnp::message::Builder::new_default();
        let cs = message.init_root::<car_state::Builder<'_>>();
        let run = |setup: fn(&mut CruiseState)| {
            let mut c = cruise();
            c.ev4_alt2 = true;
            c.s.auto_cruise_control = 1.;
            c.s._cruise_available = true;
            c.s.v_ego_kph_set = 41.;
            c.s._brake_pressed_count = -1;
            c.s._gas_pressed_count = -2;
            setup(&mut c.s);
            c.update_cruise_state(cs.reborrow_as_reader(), false, Number::int(70.))
                .unwrap();
            c.s._activate_cruise
        };
        assert_eq!(run(|s| s.auto_cruise_control = 0.), 0);
        assert_eq!(run(|s| s.auto_cruise_control_cancel_timer = 1), 0);
        assert_eq!(run(|s| s._cruise_cancel_state = true), 0);
        assert_eq!(run(|s| s._cancel_timer = 1), 0);
        assert_eq!(run(|s| s._steering_interlock_active = true), 0);
        assert_eq!(run(|s| s._hold_interlock_active = true), 0);
        assert_eq!(run(|s| s._cruise_available = false), 0);
        assert_eq!(run(|s| s._gas_pressed_count = -1), 1);
        assert_eq!(run(|s| s._gas_tok = true), 1);
    }

    #[test]
    fn gas_pedal_engages_the_same_on_ev4() {
        // (counted gas frames, speed m/s, expected request) after the release.
        for (held, v_ego, expected) in [
            (10, 0., 1), // a short tap engages even while stopped
            (10, 10., 1),
            (60, 15., 1), // a longer press engages from AutoGasCancelSpeed only
            (60, 5., -1),
            (60, 0., -1),
        ] {
            for ev4 in [false, true] {
                let mut c = cruise();
                c.ev4_alt2 = ev4;
                c.s.auto_cruise_control = 1.;
                c.s.auto_gas_cancel_speed = 30.;
                c.s._cruise_available = true;
                c.s.v_ego_kph_set = (v_ego * 3.6) as _;
                let mut message = capnp::message::Builder::new_default();
                let mut cs = message.init_root::<car_state::Builder<'_>>();
                cs.set_standstill(v_ego == 0.);
                cs.set_can_valid(true);
                cs.set_v_ego(v_ego as f32);
                cs.set_gas_pressed(true);
                for _ in 0..held {
                    c.prepare_brake_gas(cs.reborrow_as_reader()).unwrap();
                }
                cs.set_gas_pressed(false);
                c.prepare_brake_gas(cs.reborrow_as_reader()).unwrap();
                c.update_cruise_state(cs.reborrow_as_reader(), false, Number::int(50.))
                    .unwrap();
                assert_eq!(
                    c.s._activate_cruise, expected,
                    "ev4={ev4} held={held} v={v_ego}"
                );
            }
        }
    }

    #[test]
    fn model_speed_up_requires_a_live_limit_and_respects_an_asynchronous_drop() {
        use openpilot_cereal::log_capnp::event;
        use openpilot_messaging::state::State;

        let mut c = cruise();
        c.s.model_v_kph = 100.;
        c.s.apply_model_speed = 1.1;
        for (active, external, road, stock, expected) in [
            (0, false, 30, 0., 20.),
            (1, false, 40, 0., 44.),
            (2, false, 40, 0., 44.),
            (3, false, 60, 0., 20.),
            (4, false, 60, 0., 20.),
            (5, false, 60, 0., 20.),
            (6, false, 60, 0., 20.),
            (5, true, 40, 0., 44.),
            (4, false, 60, 30., 33.),
            (4, false, 30, 60., 33.),
            (0, false, 0, 60., 20.),
        ] {
            let mut sm = State::new(&crate::core::SERVICES, Default::default()).unwrap();
            let mut msg = capnp::message::Builder::new_default();
            let mut ev = msg.init_root::<event::Builder>();
            ev.set_valid(true);
            let mut cm = ev.init_carrot_man();
            cm.set_desired_speed(250);
            cm.set_active_carrot(active);
            cm.set_external_route_active(external);
            cm.set_n_road_limit_speed(road);
            sm.update(10., &[capnp::serialize::write_message_to_words(&msg)])
                .unwrap();
            c.update_inputs(&sm, 10., stock).unwrap();
            assert!(
                (c.auto_speed_up(Number::int(20.)).value - expected).abs() < 1e-9,
                "active={active}, external={external}, road={road}, stock={stock}"
            );
            c.update_inputs(&sm, 11.1, stock).unwrap();
            assert_eq!(c.auto_speed_up(Number::int(20.)).value, 20.);
        }
    }

    #[test]
    fn a_negative_model_speed_without_a_road_limit_follows_the_model() {
        let mut c = cruise();
        c.s.apply_model_speed = -1.;
        c.s.model_v_kph = 72.;
        c.s.n_road_limit_speed = 0.;
        // carrot computed min(model, 0) here: the set speed collapsed to 0.
        assert_eq!(c.auto_speed_up(Number::float(100.)).value, 72.);
        c.s.n_road_limit_speed = 50.;
        assert!((c.auto_speed_up(Number::float(100.)).value - 55.).abs() < 1e-9);
        // A positive ratio still never raises the speed without a road limit.
        c.s.apply_model_speed = 1.;
        c.s.n_road_limit_speed = 0.;
        assert_eq!(c.auto_speed_up(Number::float(40.)).value, 40.);
    }

    #[test]
    fn road_speed_adjust_debounces_uses_safety_factor_and_ignores_disengaged() {
        // Replays 0000049b--9: disengaged 100->50 must never drop vCruise.
        let mut c = cruise();
        c.s.enabled_last = false;
        c.s.auto_speed_upto_road_speed_limit = 1.1;
        c.s.auto_road_speed_adjust = 1.0;
        c.s.auto_road_speed_limit_offset = -1;
        c.s.auto_navi_speed_safety_factor = 1.1;
        c.s.n_road_limit_speed_last = 100.;
        c.s.n_road_limit_speed = 50.;
        for _ in 0..200 {
            assert_eq!(c.auto_speed_up(Number::float(110.)).value, 110.);
        }

        // Replays 0000049c--18: engaged 100->80 waits 1.5 s (150 frames), then targets 80*1.1=88.
        c.s.enabled_last = true;
        c.s.n_road_limit_speed_last = 100.;
        c.s.n_road_limit_speed = 80.;
        for _ in 0..149 {
            assert_eq!(c.auto_speed_up(Number::float(110.)).value, 110.);
        }
        assert!((c.auto_speed_up(Number::float(110.)).value - 88.).abs() < 1e-9);
        assert_eq!(c.s.n_road_limit_speed_last, 80.);

        // Transient glitch (<1.5 s) cancels cleanly.
        c.s.n_road_limit_speed = 60.;
        for _ in 0..50 {
            assert_eq!(c.auto_speed_up(Number::float(88.)).value, 88.);
        }
        c.s.n_road_limit_speed = 80.;
        assert_eq!(c.auto_speed_up(Number::float(88.)).value, 88.);
        assert_eq!(c.s._road_speed_drop_count, 0);

        // Non-negative offset wins over safety factor, even with AutoSpeedUptoRoadSpeedLimit=0.
        c.s.auto_speed_upto_road_speed_limit = 0.;
        c.s.auto_road_speed_limit_offset = 5;
        c.s.n_road_limit_speed = 60.;
        for _ in 0..149 {
            assert_eq!(c.auto_speed_up(Number::float(88.)).value, 88.);
        }
        assert!((c.auto_speed_up(Number::float(88.)).value - 65.).abs() < 1e-9);
    }

    fn easing_cruise(ego: f64) -> CruiseCarrot {
        let mut c = on_ramp_cruise(-0.01);
        c.s._on_curve_controlled_ramp = false;
        c.s.n_road_limit_speed_last = 80.;
        c.s.v_ego_kph_set = ego;
        c
    }

    #[test]
    fn a_lower_road_limit_eases_the_set_speed_down_from_the_current_speed() {
        // Replays 000004d8--10: 80 -> 60 at 92 km/h dropped 93 to 70 at once and braked at -1.26 m/s².
        let mut c = easing_cruise(92.);
        let mut speed = Number::int(93.);
        let seen: Vec<_> = (0..22 * 40 + 1)
            .map(|_| {
                speed = c.auto_speed_up(speed);
                speed.value
            })
            .collect();
        assert_eq!(
            [seen[0], seen[39], seen[40], seen[80]],
            [92., 92., 91., 90.]
        );
        assert_eq!(seen[seen.len() - 2..], [71., 70.]);
        for _ in 0..200 {
            assert_eq!(c.auto_speed_up(Number::int(70.)).value, 70.);
        }
        assert_eq!(c.auto_speed_up(Number::int(85.)).value, 85.);
        for (ego, set, expected) in [
            (60., 93., 70.),
            (70., 93., 70.),
            (92., 65., 70.),
            (92., 72., 72.),
        ] {
            let mut c = easing_cruise(ego);
            assert_eq!(c.auto_speed_up(Number::int(set)).value, expected);
        }
    }

    #[test]
    fn the_driver_a_disengagement_or_a_new_limit_ends_a_road_limit_ease() {
        for (driver, expected) in [(95., 95.), (88., 70.), (65., 65.)] {
            let mut c = easing_cruise(92.);
            assert_eq!(c.auto_speed_up(Number::int(93.)).value, 92.);
            assert_eq!(c.auto_speed_up(Number::int(driver)).value, expected);
            for _ in 0..200 {
                assert_eq!(c.auto_speed_up(Number::int(expected)).value, expected);
            }
        }
        let mut c = easing_cruise(92.);
        c.auto_speed_up(Number::int(93.));
        // A lost limit does not leave the set speed halfway.
        c.s.n_road_limit_speed = 0.;
        let last = (0..40)
            .map(|_| c.auto_speed_up(Number::int(92.)).value)
            .last();
        assert_eq!(last, Some(91.));
        c.s.n_road_limit_speed = 80.;
        assert_eq!(c.auto_speed_up(Number::int(91.)).value, 91.);
        assert_eq!(c.s._road_limit_ease_target, 90.);
        c.s.enabled_last = false;
        assert_eq!(c.auto_speed_up(Number::int(91.)).value, 90.);
    }

    #[test]
    fn a_road_limit_ease_yields_to_buttons_pedal_settings_and_resume() {
        let ease = || {
            let mut c = easing_cruise(92.);
            assert_eq!(c.auto_speed_up(Number::int(93.)).value, 92.);
            c
        };
        for lowered in [false, true] {
            let mut c = ease();
            c.s._v_cruise_kph_at_brake = Number::int(92.);
            c.s._last_engaged_kph = 92.;
            c.s._paddle_resume_kph = 92.;
            c.s.enabled_last = lowered;
            let set = if lowered { 80. } else { 92. };
            assert_eq!(c.auto_speed_up(Number::int(set)).value, 70.);
            assert_eq!(c.s._v_cruise_kph_at_brake.value, 70.);
            assert_eq!([c.s._last_engaged_kph, c.s._paddle_resume_kph], [70.; 2]);
        }
        let stop: [fn(&mut CruiseState); 3] = [
            |s| s._road_limit_ease_button = true,
            |s| s.auto_road_speed_adjust = 0.,
            |s| s.auto_speed_upto_road_speed_limit = 0.,
        ];
        for change in stop {
            let mut c = ease();
            change(&mut c.s);
            assert!((0..100).all(|_| c.auto_speed_up(Number::int(92.)).value == 92.));
            assert_eq!(c.s._road_limit_ease_target, 0.);
        }
        let mut c = ease();
        c.s._gas_pressed_count = 1;
        assert!((0..100).all(|_| c.auto_speed_up(Number::int(92.)).value == 92.));
        c.s._gas_pressed_count = -1;
        c.s.button_cnt = 5;
        assert!((0..100).all(|_| c.auto_speed_up(Number::int(92.)).value == 92.));
        c.s.button_cnt = 0;
        // A car ahead would raise it by 5 only.
        (c.s.v_lead_kph, c.s.d_rel) = (100., 35.);
        c.s.auto_speed_upto_road_speed_limit = 1.6;
        c.s.n_road_limit_speed = 100.;
        assert_eq!(c.auto_speed_up(Number::int(92.)).value, 110.);
    }

    #[test]
    fn the_end_of_an_ease_keeps_a_new_limit_and_model_raises_are_not_the_driver() {
        let mut c = easing_cruise(61.);
        c.s.auto_road_speed_limit_offset = 0;
        c.s.auto_speed_upto_road_speed_limit = 1.;
        assert!((0..40).all(|_| c.auto_speed_up(Number::int(61.)).value == 61.));
        (c.s.n_road_limit_speed, c.s.v_lead_kph, c.s.d_rel) = (80., 60., 35.);
        assert_eq!(c.auto_speed_up(Number::int(61.)).value, 80.);

        let mut c = easing_cruise(68.);
        c.s.auto_road_speed_limit_offset = 0;
        (c.s.apply_model_speed, c.s.model_v_kph, c.s._speed_up_limit) = (1., 70., 60.);
        let mut speed = Number::int(68.);
        for _ in 0..400 {
            speed = c.auto_speed_up(speed);
        }
        assert!((speed.value - 66.).abs() < 1e-6);
        assert_eq!(c.s._road_limit_ease_target, 60.);
        c.s.model_v_kph = 40.;
        for _ in 0..400 {
            speed = c.auto_speed_up(speed);
        }
        assert_eq!(speed.value, 60.);
    }

    fn on_ramp_cruise(adjust: f64) -> CruiseCarrot {
        let mut c = cruise();
        c.s.enabled_last = true;
        c.s.auto_speed_upto_road_speed_limit = 1.1;
        c.s.auto_road_speed_adjust = adjust;
        c.s.auto_road_speed_limit_offset = 10;
        c.s.n_road_limit_speed_last = 100.;
        c.s.n_road_limit_speed = 60.;
        c.s._on_curve_controlled_ramp = true;
        c
    }

    #[test]
    fn a_ramp_limit_leaves_the_set_speed_and_the_next_road_applies_its_own() {
        // Replays 000004d1--41: 100 -> 60 on a JC ramp dropped 110 to 70 at 105 km/h.
        for next in [100., 60., 50.] {
            let mut c = on_ramp_cruise(-0.01);
            for limit in [60., 40., 50.] {
                c.s.n_road_limit_speed = limit;
                for _ in 0..500 {
                    assert_eq!(c.auto_speed_up(Number::int(110.)).value, 110.);
                }
            }
            // The link class may drop out for a moment on the ramp.
            c.s._on_curve_controlled_ramp = false;
            for _ in 0..99 {
                assert_eq!(c.auto_speed_up(Number::int(110.)).value, 110.);
            }
            c.s._on_curve_controlled_ramp = true;
            c.auto_speed_up(Number::int(110.));
            // carrotMan repeats the ramp's limit just after it.
            c.s._on_curve_controlled_ramp = false;
            for _ in 0..10 {
                assert_eq!(c.auto_speed_up(Number::int(80.)).value, 80.);
            }
            c.s.n_road_limit_speed = next;
            for _ in 0..89 {
                assert_eq!(c.auto_speed_up(Number::int(80.)).value, 80.);
            }
            assert_eq!(c.auto_speed_up(Number::int(80.)).value, next + 10.);
            assert_eq!(c.s.n_road_limit_speed_last, next);
            assert_eq!(c.auto_speed_up(Number::int(95.)).value, 95.);
        }
    }

    #[test]
    fn a_ramp_limit_waits_with_a_gradual_adjustment_and_raises_as_before() {
        let mut c = on_ramp_cruise(1.);
        for _ in 0..500 {
            assert_eq!(c.auto_speed_up(Number::int(110.)).value, 110.);
        }
        c.s._on_curve_controlled_ramp = false;
        for _ in 0..248 {
            assert_eq!(c.auto_speed_up(Number::int(110.)).value, 110.);
        }
        assert_eq!(c.auto_speed_up(Number::int(110.)).value, 70.);

        let mut c = on_ramp_cruise(-0.01);
        c.s.n_road_limit_speed_last = 50.;
        assert_eq!(c.auto_speed_up(Number::int(60.)).value, 70.);
        // Once clear of the ramp every lower limit applies at once, as before.
        c.s._on_curve_controlled_ramp = false;
        for _ in 0..100 {
            c.auto_speed_up(Number::int(70.));
        }
        c.s.n_road_limit_speed = 40.;
        assert_eq!(c.auto_speed_up(Number::int(70.)).value, 50.);
    }

    #[test]
    fn a_ramp_limit_only_blocks_lowering_and_is_judged_once() {
        // A higher set speed stays even when the ramp raises the limit.
        let mut c = on_ramp_cruise(-0.01);
        c.s.n_road_limit_speed_last = 50.;
        assert_eq!(c.auto_speed_up(Number::int(110.)).value, 110.);
        // A lower one still rises to the ramp's limit.
        let mut c = on_ramp_cruise(-0.01);
        assert_eq!(c.auto_speed_up(Number::int(55.)).value, 70.);
        // The driver's own lower speed is kept once the limit was held.
        let mut c = on_ramp_cruise(-0.01);
        c.auto_speed_up(Number::int(110.));
        assert_eq!(c.auto_speed_up(Number::int(55.)).value, 55.);
        // A navigation app takes over: its limit applies at once.
        let mut c = on_ramp_cruise(-0.01);
        c.auto_speed_up(Number::int(110.));
        c.s._on_curve_controlled_ramp = false;
        c.s._road_limit_live = true;
        c.s.n_road_limit_speed = 50.;
        assert_eq!(c.auto_speed_up(Number::int(110.)).value, 60.);
        // The road class drops out in the very frame the limit arrives.
        let mut c = on_ramp_cruise(-0.01);
        c.s.n_road_limit_speed = 100.;
        c.auto_speed_up(Number::int(110.));
        c.s.n_road_limit_speed = 60.;
        c.s._on_curve_controlled_ramp = false;
        assert_eq!(c.auto_speed_up(Number::int(110.)).value, 110.);
    }

    #[test]
    fn a_ramp_limit_does_not_replace_the_speed_kept_for_after_the_brake() {
        let mut c = on_ramp_cruise(-0.01);
        c.s._v_cruise_kph_at_brake = Number::int(110.);
        c.auto_speed_up(Number::int(110.));
        // Braking on the ramp disengages: the kept speed must survive that too.
        c.s.enabled_last = false;
        c.auto_speed_up(Number::int(110.));
        assert_eq!(c.s._v_cruise_kph_at_brake.value, 110.);
        c.s.enabled_last = true;
        assert_eq!(c.auto_speed_up(Number::int(110.)).value, 110.);
        c.s._on_curve_controlled_ramp = false;
        for _ in 0..100 {
            c.auto_speed_up(Number::int(110.));
        }
        assert_eq!(c.s._v_cruise_kph_at_brake.value, 70.);
    }

    #[test]
    fn a_lead_preview_only_adds_a_cruise_request_outside_the_safe_distance_rules() {
        // (preview, gap, cruise-on distance, pending request) -> request, reason
        for (preview, gap, on_dist, pending, expected) in [
            (Some(-0.3), 12., 4., 0, (1, "Cruise on (lead preview)")),
            (None, 12., 4., 0, (0, "")),
            (Some(-0.3), 12., 4., -1, (-1, "")),
            (Some(-0.3), 12., 15., 0, (1, "Cruise on (fcw dist)")),
            (Some(-0.3), 3., 4., 0, (1, "Cruise on (fcw)")),
        ] {
            let mut c = cruise();
            c.s.auto_cruise_control = 1.;
            c.s._cruise_available = true;
            c.s._brake_pressed_count = -10;
            c.s._gas_pressed_count = -10;
            c.s.v_ego_kph_set = 7.;
            c.s.desired_speed = 250.;
            c.s.d_rel = gap;
            c.s.v_rel = -0.6;
            c.s.cruise_on_dist = on_dist;
            c.s._activate_cruise = pending;
            c.preview_accel = preview;
            let mut message = capnp::message::Builder::new_default();
            let mut cs = message.init_root::<car_state::Builder<'_>>();
            cs.reborrow().init_cruise_state().set_available(true);
            cs.set_gear_shifter(car_state::GearShifter::Drive);
            cs.set_v_ego(2.);
            cs.set_can_valid(true);
            c.update_cruise_state(cs.reborrow_as_reader(), false, Number::int(30.))
                .unwrap();
            assert_eq!(
                c.s._activate_cruise, expected.0,
                "{preview:?} {gap} {on_dist}"
            );
            assert_eq!(
                c.s.log.contains("lead preview"),
                expected.1.contains("lead preview"),
                "{}",
                c.s.log
            );
        }
    }
}
