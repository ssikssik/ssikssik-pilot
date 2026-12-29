use super::pedals::CancelTimer;
use super::{CruiseCarrot, Number};
use crate::core::Error;
use openpilot_cereal::car_capnp::car_state::{self, button_event::Type as Button};

const REMOTE_BUTTONS: [&str; 5] = [
    "accelCruise",
    "decelCruise",
    "gapAdjustCruise",
    "lfaButton",
    "cancel",
];
fn remote_button(remote: &str) -> Option<Button> {
    match remote {
        "accelCruise" => Some(Button::AccelCruise),
        "decelCruise" => Some(Button::DecelCruise),
        "gapAdjustCruise" => Some(Button::GapAdjustCruise),
        "lfaButton" => Some(Button::LfaButton),
        "cancel" => Some(Button::Cancel),
        _ => None,
    }
}
fn name(button: Button) -> &'static str {
    match button {
        Button::Unknown => "unknown",
        Button::LeftBlinker => "leftBlinker",
        Button::RightBlinker => "rightBlinker",
        Button::AccelCruise => "accelCruise",
        Button::DecelCruise => "decelCruise",
        Button::Cancel => "cancel",
        Button::Lkas => "lkas",
        Button::AltButton2 => "altButton2",
        Button::MainCruise => "mainCruise",
        Button::SetCruise => "setCruise",
        Button::ResumeCruise => "resumeCruise",
        Button::GapAdjustCruise => "gapAdjustCruise",
        Button::LfaButton => "lfaButton",
        Button::PaddleLeft => "paddleLeft",
        Button::PaddleRight => "paddleRight",
    }
}
/// carrot 80844a266: the stored speed stays km/h; a long press snaps to tens
/// in the driver's selected unit.
fn long_speed(speed: Number, button: Button, is_metric: bool) -> Number {
    if !is_metric {
        const MPH: f64 = 1.609344;
        let selected = (speed.value / MPH * 1e6).round() / 1e6;
        let tens = if button == Button::AccelCruise {
            (selected / 10.).floor() + 1.
        } else {
            (selected / 10.).ceil() - 1.
        };
        return Number::float(tens * 10. * MPH);
    }
    let remainder = speed.value.rem_euclid(10.);
    speed.with_value(if button == Button::AccelCruise {
        speed.value + 10. - remainder
    } else {
        speed.value - 10. + (-remainder).rem_euclid(10.)
    })
}
impl CruiseCarrot {
    fn prepare_buttons(
        &mut self,
        cs: car_state::Reader<'_>,
        speed: Number,
        remote: Option<&str>,
    ) -> Result<(Number, Button, bool), Error> {
        let mut speed = speed;
        let mut button = Button::Unknown;
        if let Some(base) = remote.and_then(|r| r.strip_suffix("Long")) {
            if REMOTE_BUTTONS.contains(&base) {
                let bt = remote_button(base).ok_or(Error::Numeric)?;
                if [Button::AccelCruise, Button::DecelCruise].contains(&bt) {
                    speed = long_speed(speed, bt, self.s.is_metric);
                }
                return Ok((speed, bt, true));
            }
        }
        let events: Vec<(Button, bool)> = if let Some(bt) = remote.and_then(remote_button) {
            vec![(bt, true), (bt, false)]
        } else {
            cs.get_button_events()?
                .iter()
                .map(|b| Ok((b.get_type()?, b.get_pressed())))
                .collect::<Result<_, Error>>()?
        };
        // Discard the pending LFA tap before its release is processed. A
        // switch to CANCEL or MAIN produces the release and press together.
        if self.ev4_alt2
            && self.s.button_cnt > 0
            && self.s.button_prev == u16::from(Button::LfaButton)
            && events
                .iter()
                .any(|&(kind, down)| down && matches!(kind, Button::Cancel | Button::MainCruise))
        {
            self.s.button_cnt = 0;
            self.s.long_pressed = false;
        }
        if self.s.button_cnt > 0 {
            self.s.button_cnt += 1;
            if [
                u16::from(Button::AccelCruise),
                u16::from(Button::DecelCruise),
            ]
            .contains(&self.s.button_prev)
                && cs.get_cruise_speed_big_step()
            {
                self.s.button_big_step = true;
            }
        }
        for &(bt, pressed) in &events {
            if [Button::PaddleLeft, Button::PaddleRight].contains(&bt) && pressed {
                button = bt;
                self.s.long_pressed = false;
                self.s.button_cnt = 0;
                continue;
            }
            if pressed
                && self.s.button_cnt == 0
                && [
                    Button::AccelCruise,
                    Button::DecelCruise,
                    Button::GapAdjustCruise,
                    Button::Cancel,
                    Button::LfaButton,
                ]
                .contains(&bt)
            {
                self.s.button_cnt = 1;
                self.s.button_prev = u16::from(bt);
                self.s.button_big_step = remote.is_none()
                    && [Button::AccelCruise, Button::DecelCruise].contains(&bt)
                    && cs.get_cruise_speed_big_step();
                self.s.button_long_time = i64::from(self.s._cruise_button_long_delay)
                    + if [Button::AccelCruise, Button::DecelCruise].contains(&bt) {
                        0
                    } else {
                        30
                    };
            } else if !pressed && self.s.button_cnt > 0 && u16::from(bt) == self.s.button_prev {
                if bt == Button::Cancel {
                    button = bt;
                } else if self.s.button_big_step
                    && !self.s.long_pressed
                    && [Button::AccelCruise, Button::DecelCruise].contains(&bt)
                {
                    speed = long_speed(speed, bt, self.s.is_metric);
                    button = bt;
                } else if !self.s.long_pressed {
                    if bt == Button::AccelCruise {
                        let unit = f64::from(self.s._cruise_speed_unit_basic)
                            * if self.s.is_metric { 1. } else { 1.609344 };
                        if unit == 0. {
                            return Err(Error::Numeric);
                        }
                        speed = if self.s.is_metric {
                            Number::int(((speed.value + 0.01) / unit).ceil() * unit)
                        } else {
                            Number::float(((speed.value + 0.01) / unit).ceil() * unit)
                        };
                    } else if bt == Button::DecelCruise {
                        let unit = f64::from(self.s._cruise_speed_unit_basic)
                            * if self.s.is_metric { 1. } else { 1.609344 };
                        if unit == 0. {
                            return Err(Error::Numeric);
                        }
                        speed = if self.s.is_metric {
                            Number::int(((speed.value - 0.01) / unit).floor() * unit)
                        } else {
                            Number::float(((speed.value - 0.01) / unit).floor() * unit)
                        };
                    }
                    button = bt;
                }
                self.s.long_pressed = false;
                self.s.button_cnt = 0;
                self.s.button_big_step = false;
            }
        }
        if self.s.button_cnt > self.s.button_long_time {
            self.s.long_pressed = true;
            let bt = Button::try_from(self.s.button_prev)?;
            if [Button::AccelCruise, Button::DecelCruise].contains(&bt) {
                speed = long_speed(speed, bt, self.s.is_metric);
                button = bt;
                if self.s.button_long_time == 0 {
                    return Err(Error::Numeric);
                }
                self.s.button_cnt = self.s.button_cnt.rem_euclid(self.s.button_long_time);
            } else if self.s.button_cnt < self.s.button_long_time + 2 {
                button = bt;
            }
        }
        if button != Button::Cancel {
            for &(bt, pressed) in &events {
                if !pressed && [Button::SetCruise, Button::ResumeCruise].contains(&bt) {
                    return Ok((speed, bt, false));
                }
            }
        }
        Ok((speed, button, self.s.long_pressed))
    }
    fn carrot_command(
        &mut self,
        mut speed: Number,
        mut button: Button,
        mut long: bool,
    ) -> Result<(Number, Button, bool), Error> {
        if self.s.carrot_cmd_index_last != self.s.carrot_cmd_index {
            self.s.carrot_cmd_index_last = self.s.carrot_cmd_index;
            self.prints.push(format!(
                "Carrot command(cruise.py): {} {}",
                self.s.carrot_cmd, self.s.carrot_arg
            ));
            match (self.s.carrot_cmd.as_str(), self.s.carrot_arg.as_str()) {
                ("CRUISE", "OFF") => self.control(
                    -2,
                    CancelTimer::Bypass,
                    "Cruise off (carrot command)",
                    false,
                    false,
                ),
                ("CRUISE", "ON") => self.control(
                    1,
                    CancelTimer::Bypass,
                    "Cruise on (carrot command)",
                    false,
                    false,
                ),
                ("CRUISE", "GO") => {
                    if button == Button::Unknown {
                        button = Button::AccelCruise;
                        long = false;
                        self.add_log("Cruise accelCruise (carrot command)");
                    }
                }
                ("CRUISE", "STOP") => {
                    speed = Number::int(5.);
                    self.s._cruise_speed_initialized = false;
                    self.add_log("Cruise stop (carrot command)");
                }
                ("SPEED", "UP") => {
                    speed = self.auto_speed_up(speed);
                    self.add_log("Cruise speed up (carrot command)");
                }
                ("SPEED", "DOWN") => {
                    if speed.value > 20. {
                        speed = speed.sub_int(10.);
                        self.add_log("Cruise speed downup (carrot command)");
                    }
                }
                ("SPEED", arg) => {
                    // carrot's `int(self.carrot_arg)` raised on a non-numeric
                    // argument and took card (and vehicle control) down; a
                    // malformed remote command is ignored instead.
                    if let Some(value) = super::integer::command_speed(arg).ok().flatten() {
                        speed = Number::int(value);
                        self.add_log(&format!("Cruise speed set to {speed} (carrot command)"));
                    }
                }
                _ => (),
            }
        }
        Ok((speed, button, long))
    }
    pub(super) fn update_buttons(
        &mut self,
        cs: car_state::Reader<'_>,
        enabled: bool,
        speed: Number,
        now: f64,
    ) -> Result<Number, Error> {
        let allowed = cs.get_can_valid()
            && cs.get_cruise_state()?.get_available()
            && cs.get_gear_shifter()? == car_state::GearShifter::Drive
            && cs.get_button_events()?.is_empty()
            && self.s.button_cnt == 0;
        let mut remote = self.commands.read(allowed, now);
        if self.commands.is_repeat && !enabled {
            remote = None;
        }
        let voice = {
            let minimum = self.s._cruise_speed_min.max(if self.pcm_cruise {
                30.
            } else {
                self.s._cruise_speed_min
            });
            let current = speed.value;
            let allowed = self.assistant_speed_valid
                && cs.get_can_valid()
                && enabled
                && self.long_active
                && self.openpilot_longitudinal
                && cs.get_cruise_state()?.get_available()
                && cs.get_gear_shifter()? == car_state::GearShifter::Drive
                && !(cs.get_brake_pressed()
                    || cs.get_gas_pressed()
                    || !cs.get_button_events()?.is_empty()
                    || remote.is_some()
                    || self.s.button_cnt != 0
                    || self.s._hold_interlock_active)
                && self.s._soft_hold_active == 0
                && !(self.s._paddle_decel_active || self.s._paddle_resume_kph > 0.)
                && minimum <= current
                && current <= self.s._cruise_speed_max
                && !(self.pcm_cruise
                    && (self.s.speed_from_pcm == 1
                        || (self.s.speed_from_pcm == 3 && self.brand == "toyota")))
                && self.s.carrot_cmd_index_last == self.s.carrot_cmd_index;
            let gap_state = match (self.int("LongitudinalPersonality"), self.gap_levels()) {
                (Ok(p), Ok(levels)) => Some((p + 1, levels)),
                _ => None,
            };
            self.assistant_speed.read(
                now,
                allowed,
                current,
                minimum,
                self.s._cruise_speed_max,
                gap_state,
            )
        };
        if let Some(gap) = voice.as_ref().and_then(|v| v.gap_target) {
            // carrot 5a745f058: a voice gap level, verified by finish().
            self.put("LongitudinalPersonality", (gap - 1).to_string());
        }
        if voice.as_ref().is_some_and(|v| v.action == "speed_up") {
            // Same RES/+ handling, without driver-attention input.
            remote = Some("accelCruise".to_owned());
        }
        let (button_speed, button, long) = self.prepare_buttons(cs, speed, remote.as_deref())?;
        let remote_enable = remote.as_deref().is_some_and(|r| {
            [
                "accelCruise",
                "decelCruise",
                "accelCruiseLong",
                "decelCruiseLong",
            ]
            .contains(&r)
        }) && !enabled
            && !(remote.as_deref() == Some("decelCruise") && self.s._soft_hold_active > 0);
        let (mut speed, button, long) = self.carrot_command(speed, button, long)?;
        if let Some(target) = voice.as_ref().and_then(|v| v.target) {
            speed = Number::float(target);
            self.s._pause_auto_speed_up = true;
            self.s._v_cruise_kph_at_brake = Number::int(0.);
            self.s._road_limit_ease_button = true;
        }
        if [
            Button::AccelCruise,
            Button::DecelCruise,
            Button::SetCruise,
            Button::ResumeCruise,
        ]
        .contains(&button)
        {
            self.s._road_limit_ease_button = true;
            self.s._paddle_decel_active = false;
            self.s._paddle_resume_kph = 0.;
            if self.s.auto_cruise_control_cancel_timer > 0 {
                self.add_log(&format!(
                    "AutoCruiseControl cancel timer RESET {}",
                    name(button)
                ));
                self.s.auto_cruise_control_cancel_timer = 0;
            }
            if self.s._cruise_cancel_state {
                self.add_log(&format!("Cruise Cancel state RESET {}", name(button)));
                self.s._cruise_cancel_state = false;
            }
        }
        // Speed changes retain an engaged Parallax session, never start one.
        let keep_carrot =
            self.s.carrot_cruise_active && enabled && matches!(self.s._carrot_cruise_mode, 1 | 2);
        if !long {
            // update_inputs already checked freshness and capped asynchronous stock changes.
            let engage_limit =
                (!enabled && self.s.auto_road_speed_on_engage && self.s._speed_up_limit > 0.)
                    .then(|| Number::float(self.s._speed_up_limit));
            match button {
                Button::SetCruise | Button::ResumeCruise => {
                    self.s._lat_enabled = true;
                    self.s._soft_hold_active = 0;
                    self.s._cruise_ready = false;
                    self.s.carrot_cruise_active = keep_carrot;
                    self.s._pause_auto_speed_up = button == Button::SetCruise;
                    if button == Button::SetCruise {
                        speed = Number::int(self.s.v_ego_kph_set.max(self.s._cruise_speed_min));
                    } else if self.s._v_cruise_kph_at_brake.value > 0. {
                        speed = self.s._v_cruise_kph_at_brake;
                    } else if !self.s._cruise_speed_initialized {
                        speed = Number::int(self.s.v_ego_kph_set.max(self.s._cruise_speed_min));
                    }
                    self.s._v_cruise_kph_at_brake = Number::int(0.);
                    self.s._cruise_speed_initialized = true;
                }
                Button::AccelCruise => {
                    self.s._lat_enabled = true;
                    self.s._pause_auto_speed_up = false;
                    if self.s._soft_hold_active > 0 {
                        self.s._soft_hold_active = 0;
                    } else if self.s.carrot_cruise_active
                        && (!keep_carrot
                            || self.s._cruise_ready
                            || cs.get_cruise_state()?.get_standstill())
                    {
                        self.s._v_cruise_kph_at_brake = Number::int(0.);
                    } else if !enabled && self.s._last_engaged_kph > 0. {
                        speed = Number::float(self.s._last_engaged_kph);
                        self.s._v_cruise_kph_at_brake = Number::int(0.);
                    } else if self.s._cruise_ready
                        || !enabled
                        || cs.get_cruise_state()?.get_standstill()
                    {
                        if self.s._v_cruise_kph_at_brake.value > 0. {
                            speed = speed.max(self.s._v_cruise_kph_at_brake);
                            self.s._v_cruise_kph_at_brake = Number::int(0.);
                            self.s._cruise_speed_initialized = true;
                        } else if !self.s._cruise_speed_initialized {
                            speed = Number::int(self.s.v_ego_kph_set.max(self.s._cruise_speed_min));
                            self.s._cruise_speed_initialized = true;
                            self.add_log(&format!("{speed} Cruise resume from current speed"));
                        }
                        // A previously engaged speed takes precedence above, even below the limit.
                        if let Some(limit) = engage_limit {
                            speed = speed.max(limit);
                        }
                    } else {
                        self.s._v_cruise_kph_at_brake = Number::int(0.);
                        speed = button_speed;
                    }
                    self.s._cruise_speed_initialized = true;
                    self.s.carrot_cruise_active = keep_carrot;
                }
                Button::DecelCruise => {
                    self.s._lat_enabled = true;
                    self.s._pause_auto_speed_up = true;
                    if self.s._soft_hold_active > 0 {
                        self.control(
                            -1,
                            CancelTimer::Bypass,
                            "Cruise off,softhold mode (decelCruise)",
                            false,
                            false,
                        );
                    } else if self.s._cruise_ready {
                        self.s._paddle_decel_active = true;
                    } else if !enabled {
                        speed = engage_limit.unwrap_or_else(|| {
                            Number::int(self.s.v_ego_kph_set.max(self.s._cruise_speed_min))
                        });
                    } else {
                        speed = button_speed;
                    }
                    self.s._v_cruise_kph_at_brake = Number::int(0.);
                    self.s._cruise_speed_initialized = true;
                }
                Button::GapAdjustCruise => {
                    let levels = self.gap_levels()?;
                    // The camera gap still describes the previous level on release.
                    // Only stock ACC follows that value. OP long cycles its own gap.
                    let personality = if self.openpilot_longitudinal
                        || remote.as_deref() == Some("gapAdjustCruise")
                        || cs.get_pcm_cruise_gap() == 0
                    {
                        let current = self.int("LongitudinalPersonality")?;
                        if 0 < current && current < levels {
                            current - 1
                        } else {
                            levels - 1
                        }
                    } else {
                        (i32::from(cs.get_pcm_cruise_gap()) - 1).clamp(0, levels - 1)
                    };
                    self.put("LongitudinalPersonality", personality.to_string());
                }
                Button::LfaButton => {
                    match self.s._lfa_button_mode {
                        0 => {
                            self.s._lat_enabled = !self.s._lat_enabled;
                            // carrot's `"Lateral " + "enabled" if ... else "disabled"`
                            // dropped the prefix by precedence.
                            self.add_log(if self.s._lat_enabled {
                                "Lateral enabled"
                            } else {
                                "Lateral disabled"
                            });
                        }
                        2 => match self.s._carrot_cruise_mode {
                            3 => self.parallax.toggle(),
                            1 | 2 => self.s.carrot_cruise_active = !self.s.carrot_cruise_active,
                            _ => self.s.carrot_cruise_active = true,
                        },
                        _ => self.s._paddle_decel_active = true,
                    };
                    self.prints.push("lfaButton".to_owned());
                }
                Button::Cancel => {
                    self.s._paddle_decel_active = false;
                    if self.s._cancel_button_mode == 1 {
                        self.s._lat_enabled = false;
                        self.add_log("Lateral disabled");
                    }
                    self.s._cruise_cancel_state = true;
                }
                Button::Unknown
                | Button::LeftBlinker
                | Button::RightBlinker
                | Button::Lkas
                | Button::AltButton2
                | Button::MainCruise
                | Button::PaddleLeft
                | Button::PaddleRight => (),
            }
        } else {
            match button {
                Button::AccelCruise => {
                    speed = button_speed;
                    self.s._v_cruise_kph_at_brake = Number::int(0.);
                }
                Button::DecelCruise => {
                    self.s._pause_auto_speed_up = true;
                    speed = button_speed;
                    self.s._v_cruise_kph_at_brake = Number::int(0.);
                }
                Button::GapAdjustCruise => {
                    let value = self.int("MyDrivingMode")?.rem_euclid(4) + 1;
                    self.put("MyDrivingMode", value.to_string());
                }
                Button::Cancel => {
                    self.s._cruise_cancel_state = true;
                    self.s._lat_enabled = false;
                    self.s._paddle_decel_active = false;
                    self.add_log("Lateral disabled");
                }
                Button::Unknown
                | Button::LeftBlinker
                | Button::RightBlinker
                | Button::Lkas
                | Button::AltButton2
                | Button::MainCruise
                | Button::SetCruise
                | Button::ResumeCruise
                | Button::LfaButton
                | Button::PaddleLeft
                | Button::PaddleRight => (),
            }
        }
        if remote.as_deref() == Some("carrotCruise") {
            self.s.carrot_cruise_active = true;
        } else if remote.as_deref() == Some("paddleDecel") {
            if self.s._paddle_highway {
                self.add_log("Paddle stop ignored (highway)");
            } else {
                self.control(
                    -2,
                    CancelTimer::Bypass,
                    "Cruise off & Ready (Bluetooth paddle)",
                    false,
                    false,
                );
                self.s._paddle_decel_active = true;
            }
        } else if self.s._paddle_mode > 0
            && [Button::PaddleLeft, Button::PaddleRight].contains(&button)
        {
            if self.s._paddle_mode == 3 {
                self.s.carrot_cruise_active = true;
            } else if self.s._paddle_mode == 2 && self.s._paddle_highway {
                self.add_log("Paddle stop ignored (highway)");
            } else if self.s._paddle_mode == 2 && button == Button::PaddleRight {
                speed = self.cancel_paddle_stop(enabled, speed);
            } else {
                self.control(
                    -2,
                    CancelTimer::Bypass,
                    "Cruise off & Ready (paddle)",
                    false,
                    false,
                );
                if self.s._paddle_mode == 2 {
                    self.s._paddle_decel_active = true;
                }
            }
        } else if self.s._paddle_decel_active && !enabled {
            self.control(
                1,
                CancelTimer::Bypass,
                "Cruise on (paddle decel)",
                false,
                false,
            );
        }
        if self.s._carrot_cruise_mode == 3 {
            self.s.carrot_cruise_active = false;
        }
        let updated = self.update_cruise_state(cs, enabled, speed)?;
        if ![Button::SetCruise, Button::ResumeCruise].contains(&button) {
            speed = updated;
        }
        if remote
            .as_deref()
            .is_some_and(|r| ["cancel", "cancelLong"].contains(&r))
        {
            self.control(
                -3,
                CancelTimer::Bypass,
                "Cruise off (Bluetooth cancel)",
                true,
                true,
            );
        } else if remote_enable
            && !cs.get_brake_pressed()
            && !cs.get_gas_pressed()
            && self.s._activate_cruise >= 0
        {
            self.control(
                1,
                CancelTimer::Bypass,
                "Cruise on (Bluetooth button)",
                false,
                true,
            );
            if self.s._activate_cruise > 0 {
                self.s._lat_enabled = true;
            }
        }
        Ok(speed)
    }

    fn cancel_paddle_stop(&mut self, enabled: bool, mut speed: Number) -> Number {
        if !(self.s._paddle_decel_active || self.s._paddle_resume_kph > 0.) {
            return speed;
        }
        if self.s._paddle_resume_kph > 0. {
            speed = speed.max(Number::float(self.s._paddle_resume_kph));
        }
        self.s._paddle_decel_active = false;
        self.s._paddle_resume_kph = 0.;
        if !enabled {
            self.control(
                1,
                CancelTimer::Bypass,
                "Cruise on (paddle cancel)",
                false,
                true,
            );
        }
        self.add_log("Paddle stop canceled");
        speed
    }
}

#[cfg(test)]
mod tests {
    use super::{Button, Number};
    use openpilot_cereal::car_capnp::car_state;

    fn cs_with_button(
        kind: Option<(Button, bool)>,
    ) -> capnp::message::Builder<capnp::message::HeapAllocator> {
        let mut msg = capnp::message::Builder::new_default();
        {
            let mut cs = msg.init_root::<car_state::Builder>();
            cs.set_can_valid(true);
            cs.set_gear_shifter(car_state::GearShifter::Drive);
            cs.reborrow().init_cruise_state().set_available(true);
            if let Some((bt, pressed)) = kind {
                let mut ev = cs.init_button_events(1).get(0);
                ev.set_type(bt);
                ev.set_pressed(pressed);
            }
        }
        msg
    }

    #[test]
    fn road_speed_on_engage_uses_live_limits_only_and_preserves_resume_priority() {
        use Button::{AccelCruise as Res, DecelCruise as Set};
        for (button, option, enabled, ego, last, initialized, limit, expected) in [
            (Set, false, false, 80., 0., false, 60., 80.),
            (Res, false, false, 0., 0., false, 60., 5.),
            (Set, true, false, 80., 64., false, 60., 60.),
            (Set, true, false, 0., 0., false, 60., 60.),
            (Set, true, false, 100., 0., false, 0., 100.),
            (Res, true, false, 0., 0., false, 0., 5.),
            (Res, true, false, 0., 0., false, 50., 50.),
            (Res, true, false, 0., 40., false, 60., 40.),
            (Res, true, false, 0., 0., true, 60., 80.),
            (Set, true, true, 70., 0., true, 60., 79.),
            (Res, true, true, 70., 0., true, 100., 81.),
        ] {
            let root = tempfile::tempdir().unwrap();
            let mut c = super::super::pedals::tests::cruise();
            c.params = openpilot_params::Params::open(root.path(), "d").unwrap();
            if option {
                c.params.put_bool("AutoRoadSpeedOnEngage", true).unwrap();
            }
            c.params.put("CruiseButtonLongDelay", b"40").unwrap();
            c.params.put("CruiseSpeedUnitBasic", b"1").unwrap();
            c.update_params(true).unwrap();
            assert_eq!(c.s.auto_road_speed_on_engage, option);
            c.s.v_ego_kph_set = ego;
            c.s._last_engaged_kph = last;
            c.s._cruise_speed_initialized = initialized;
            c.s.n_road_limit_speed = 60.; // May be stale. Only the prechecked value below is usable.
            c.s._speed_up_limit = limit;
            let mut speed = Number::int(80.);
            for pressed in [true, false] {
                let msg = cs_with_button(Some((button, pressed)));
                speed = c
                    .update_buttons(msg.get_root_as_reader().unwrap(), enabled, speed, 1.)
                    .unwrap();
            }
            assert_eq!(
                speed.value, expected,
                "{button:?}, enabled={enabled}, option={option}, limit={limit}"
            );
        }
    }

    #[test]
    fn gap_release_uses_our_level_for_op_long_and_the_vehicle_level_for_stock_acc() {
        let root = tempfile::tempdir().unwrap();
        for (op_long, levels, pcm_gap, current, expected) in [
            (true, 4, 4, 3, 2),
            (true, 4, 3, 0, 3),
            (true, 3, 4, 0, 2),
            (false, 4, 3, 0, 2),
            (false, 4, 0, 0, 3),
        ] {
            let mut c = super::super::pedals::tests::cruise();
            c.openpilot_longitudinal = op_long;
            c.pcm_cruise = !op_long;
            c.params = openpilot_params::Params::open(root.path(), "d").unwrap();
            c.params
                .put("LongitudinalPersonalityMax", levels.to_string().as_bytes())
                .unwrap();
            c.params.put("CruiseGapLevels", b"2").unwrap(); // retired value on upgraded devices
            c.params
                .put("LongitudinalPersonality", current.to_string().as_bytes())
                .unwrap();
            for pressed in [true, false] {
                let mut msg = cs_with_button(Some((Button::GapAdjustCruise, pressed)));
                msg.get_root::<car_state::Builder>()
                    .unwrap()
                    .set_pcm_cruise_gap(pcm_gap);
                c.update_buttons(
                    msg.get_root_as_reader().unwrap(),
                    true,
                    Number::int(80.),
                    1.,
                )
                .unwrap();
                if pressed {
                    assert!(c.writes.is_empty());
                }
            }
            assert_eq!(
                c.take_param_writes(),
                vec![(
                    "LongitudinalPersonality".to_owned(),
                    expected.to_string().into_bytes()
                )]
            );
        }
    }

    #[test]
    fn a_malformed_speed_command_is_ignored_instead_of_failing_the_frame() {
        let mut c = super::super::pedals::tests::cruise();
        for (arg, expected) in [("RESET", 80.), ("", 80.), ("120", 120.), ("250", 80.)] {
            c.s.carrot_cmd = "SPEED".into();
            c.s.carrot_arg = arg.into();
            c.s.carrot_cmd_index += 1;
            let (speed, _, _) = c
                .carrot_command(Number::int(80.), Button::Unknown, false)
                .unwrap_or_else(|e| panic!("{arg:?}: {e:?}"));
            assert_eq!(speed.value, expected, "{arg:?}");
        }
    }

    #[test]
    fn paddle_right_in_mode_2_cancels_paddle_stop_instead_of_stopping() {
        let mut c = super::super::pedals::tests::cruise();
        c.s._cruise_available = true;
        c.s.auto_cruise_control = 1.;
        c.s._paddle_mode = 2;

        // Right paddle (+) with no pending paddle stop must NOT command v_cruise = 0.
        let right_msg = cs_with_button(Some((Button::PaddleRight, true)));
        let speed = c
            .update_buttons(
                right_msg.get_root_as_reader().unwrap(),
                true,
                Number::int(60.),
                1.0,
            )
            .unwrap();
        assert!(!c.s._paddle_decel_active);
        assert_eq!(c.s._activate_cruise, 0);
        assert_eq!(speed.value, 60.);

        // Left paddle (-) initiates paddle stop.
        let left_msg = cs_with_button(Some((Button::PaddleLeft, true)));
        c.update_buttons(
            left_msg.get_root_as_reader().unwrap(),
            true,
            Number::int(60.),
            1.1,
        )
        .unwrap();
        assert!(c.s._paddle_decel_active);

        // Right paddle (+) cancels the active paddle stop, restores resume speed, and re-engages if disengaged.
        c.s._paddle_resume_kph = 75.;
        c.s._activate_cruise = 0;
        let speed = c
            .update_buttons(
                right_msg.get_root_as_reader().unwrap(),
                false,
                Number::int(50.),
                1.2,
            )
            .unwrap();
        assert!(!c.s._paddle_decel_active);
        assert_eq!(c.s._paddle_resume_kph, 0.);
        assert_eq!(c.s._activate_cruise, 1);
        assert_eq!(speed.value, 75.);
        assert_eq!(c.s.log, "Paddle stop canceled");
    }

    #[test]
    fn paddle_stop_is_ignored_on_highway() {
        let mut c = super::super::pedals::tests::cruise();
        c.s._cruise_available = true;
        c.s.auto_cruise_control = 1.;
        c.s._paddle_mode = 2;
        c.s._paddle_highway = true;

        let left_msg = cs_with_button(Some((Button::PaddleLeft, true)));
        c.update_buttons(
            left_msg.get_root_as_reader().unwrap(),
            true,
            Number::int(100.),
            1.0,
        )
        .unwrap();
        assert!(!c.s._paddle_decel_active);
        assert_eq!(c.s._activate_cruise, 0);
        assert_eq!(c.s.log, "Paddle stop ignored (highway)");
    }

    #[test]
    fn accel_cruise_resumes_last_engaged_kph_when_disengaged() {
        let mut c = super::super::pedals::tests::cruise();
        c.s.is_metric = true;
        c.s._cruise_speed_unit_basic = 1;
        c.s._cruise_button_long_delay = 25;
        c.s._cruise_available = true;
        c.s._last_engaged_kph = 85.;
        c.s._v_cruise_kph_at_brake = Number::int(60.);

        let press = cs_with_button(Some((Button::AccelCruise, true)));
        c.update_buttons(
            press.get_root_as_reader().unwrap(),
            false,
            Number::int(50.),
            1.0,
        )
        .unwrap();
        let release = cs_with_button(Some((Button::AccelCruise, false)));
        let speed = c
            .update_buttons(
                release.get_root_as_reader().unwrap(),
                false,
                Number::int(50.),
                1.05,
            )
            .unwrap();
        assert_eq!(speed.value, 85.);
        assert_eq!(c.s._v_cruise_kph_at_brake.value, 0.);
    }

    #[test]
    fn cruise_off_interrupts_alt2_lfa_without_toggling_assist() {
        for off in [Button::Cancel, Button::MainCruise] {
            for (ev4, cancel_mode) in [(true, 0), (true, 1), (false, 0)] {
                let mut c = super::super::pedals::tests::cruise();
                c.ev4_alt2 = ev4;
                c.s._cancel_button_mode = cancel_mode;
                c.s._lfa_button_mode = 0;
                c.s._lat_enabled = true;
                let mut tick = |edges: &[(Button, bool)]| {
                    let mut msg = cs_with_button(None);
                    let mut cs = msg.get_root::<car_state::Builder>().unwrap();
                    let mut list = cs
                        .reborrow()
                        .init_button_events(u32::try_from(edges.len()).unwrap());
                    for (index, &(kind, pressed)) in edges.iter().enumerate() {
                        let mut ev = list.reborrow().get(u32::try_from(index).unwrap());
                        ev.set_type(kind);
                        ev.set_pressed(pressed);
                    }
                    c.update_buttons(cs.into_reader(), true, Number::int(80.), 1.)
                        .unwrap();
                    (c.s._lat_enabled, c.s._cruise_cancel_state)
                };
                tick(&[(Button::LfaButton, true)]);
                assert_eq!(tick(&[(Button::LfaButton, false), (off, true)]).0, ev4);
                let cancel = off == Button::Cancel;
                let lat = ev4 && !(cancel && cancel_mode == 1);
                assert_eq!(tick(&[(off, false)]), (lat, cancel));
                tick(&[(Button::LfaButton, true)]);
                assert_eq!(tick(&[(Button::LfaButton, false)]), (!lat, cancel));
            }
        }
    }

    #[test]
    fn short_lfa_toggles_selection_without_legacy_deceleration_in_auto_mode() {
        for mode in 0..=3 {
            let mut c = super::super::pedals::tests::cruise();
            c.s._carrot_cruise_mode = mode;
            c.s._lfa_button_mode = 2;
            c.s._cruise_button_long_delay = 25;
            c.s._cruise_available = true;
            let sm = super::super::State::new(&crate::core::SERVICES, Default::default()).unwrap();
            for press in 0..2 {
                for down in [true, false] {
                    let msg = cs_with_button(Some((Button::LfaButton, down)));
                    let car = msg.get_root_as_reader().unwrap();
                    c.update_buttons(car, false, Number::int(80.), 1. + f64::from(press)).unwrap();
                    if !down && mode == 3 {
                        assert_eq!(c.parallax.state(car, &sm, 2., false), if press == 0 {6} else {2});
                    }
                }
                assert_eq!(c.s.carrot_cruise_active, mode == 0 || (mode != 3 && press == 0));
            }
        }
    }

    #[test]
    fn parallax_speed_adjustment_preserves_only_an_active_session() {
        for mode in [0, 1, 2, 3] {
            let parallax = matches!(mode, 1 | 2);
            for (button, enabled, active, stopped, expected) in [
                (
                    Button::AccelCruise,
                    true,
                    true,
                    false,
                    if parallax || mode == 3 { 81. } else { 80. },
                ),
                (Button::DecelCruise, true, true, false, 79.),
                (Button::SetCruise, true, true, false, 70.),
                (Button::ResumeCruise, true, true, false, 95.),
                (Button::AccelCruise, false, true, false, if mode == 3 {95.} else {80.}),
                (Button::AccelCruise, true, false, false, 81.),
                (Button::AccelCruise, true, true, true, if mode == 3 {95.} else {80.}),
            ] {
                let mut c = super::super::pedals::tests::cruise();
                c.s.is_metric = true;
                c.s._cruise_speed_unit_basic = 1;
                c.s._cruise_button_long_delay = 25;
                c.s._cruise_available = true;
                c.s._carrot_cruise_mode = mode;
                let active = active && mode != 3;
                c.s.carrot_cruise_active = active;
                c.s.v_ego_kph_set = 70.;
                c.s._v_cruise_kph_at_brake = Number::int(95.);
                let press = cs_with_button(Some((button, true)));
                c.update_buttons(
                    press.get_root_as_reader().unwrap(),
                    enabled,
                    Number::int(80.),
                    1.0,
                )
                .unwrap();
                let mut release = cs_with_button(Some((button, false)));
                release
                    .get_root::<car_state::Builder>()
                    .unwrap()
                    .get_cruise_state()
                    .unwrap()
                    .set_standstill(stopped);
                let speed = c
                    .update_buttons(
                        release.get_root_as_reader().unwrap(),
                        enabled,
                        Number::int(80.),
                        1.05,
                    )
                    .unwrap();
                assert_eq!(speed.value, expected, "button={button:?}, mode={mode}");
                // Normal DECEL retains its previous latch behavior.
                let retained = button == Button::DecelCruise || (enabled && parallax);
                assert_eq!(c.s.carrot_cruise_active, active && retained);
                assert_eq!(c.s._v_cruise_kph_at_brake.value, 0.);
            }
        }
    }

    #[test]
    fn retired_cruise_params_remain_normal_mode_zero_and_never_toggle_lane_line_speed() {
        let mut c = super::super::pedals::tests::cruise();
        c.s.is_metric = true;
        c.s._cruise_speed_unit_basic = 1;
        c.s._cruise_speed_unit = 10;
        c.s._cruise_button_long_delay = 25;
        c.s._cruise_available = true;
        c.s.v_ego_kph_set = 60.;
        assert_eq!(c.s._cruise_button_mode, 0);
        assert_eq!(c.s.auto_gas_tok_speed, 0.);
        assert_eq!(c.s.use_lane_line_speed, 0.);
        assert_eq!(c.s.use_lane_line_speed_apply, 0.);

        // Short AccelCruise while engaged steps by basic unit (+1), never CruiseButtonMode desired() (+10).
        let press = cs_with_button(Some((Button::AccelCruise, true)));
        let release = cs_with_button(Some((Button::AccelCruise, false)));
        c.update_buttons(
            press.get_root_as_reader().unwrap(),
            true,
            Number::int(60.),
            1.0,
        )
        .unwrap();
        let up = c
            .update_buttons(
                release.get_root_as_reader().unwrap(),
                true,
                Number::int(60.),
                1.05,
            )
            .unwrap();
        assert_eq!(up.value, 61.);

        // Short DecelCruise while engaged steps by basic unit (-1), never _cruise_speed_unit (-10) or carrot_cruise_active.
        let d_press = cs_with_button(Some((Button::DecelCruise, true)));
        let d_release = cs_with_button(Some((Button::DecelCruise, false)));
        c.update_buttons(
            d_press.get_root_as_reader().unwrap(),
            true,
            Number::int(61.),
            1.1,
        )
        .unwrap();
        let down = c
            .update_buttons(
                d_release.get_root_as_reader().unwrap(),
                true,
                Number::int(61.),
                1.15,
            )
            .unwrap();
        assert_eq!(down.value, 60.);
        assert!(!c.s.carrot_cruise_active);

        // Long LfaButton never toggles retired UseLaneLineSpeed.
        let lfa_press = cs_with_button(Some((Button::LfaButton, true)));
        let empty = cs_with_button(None);
        c.update_buttons(
            lfa_press.get_root_as_reader().unwrap(),
            true,
            Number::int(60.),
            1.2,
        )
        .unwrap();
        for i in 1..=60 {
            c.update_buttons(
                empty.get_root_as_reader().unwrap(),
                true,
                Number::int(60.),
                1.2 + f64::from(i) * 0.01,
            )
            .unwrap();
        }
        assert_eq!(c.s.use_lane_line_speed_apply, 0.);
        let mut out = capnp::message::Builder::new_default();
        c.project(out.init_root::<car_state::Builder>()).unwrap();
        assert_eq!(
            out.get_root_as_reader::<car_state::Reader>()
                .unwrap()
                .get_use_lane_line_speed(),
            0.
        );
    }
}

impl CruiseCarrot {
    fn gap_levels(&self) -> Result<i32, Error> {
        Ok(match self.int("LongitudinalPersonalityMax")? {
            4 => 4,
            _ => 3,
        })
    }
}
