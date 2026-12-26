use super::{effects::Effects, views::Views, Controller, Error};
use crate::helpers::{ActuationInput, ExcessiveActuation, Measurement, Pose};
use openpilot_cereal::{
    car_capnp::car_state,
    log_capnp::{self, onroad_event::EventName as E},
};
use openpilot_messaging::state::State;

impl Controller {
    pub(super) fn hardware_events(&mut self, state: &State) -> Result<(), Error> {
        let views = Views { state };
        let device = views.device()?;
        if u16::from(device.get_thermal_status()?)
            >= u16::from(log_capnp::device_state::ThermalStatus::Red)
        {
            self.events.add(E::Overheat, false);
        }
        if device.get_free_space_percent() < 7.0 && !self.mode.simulation {
            self.events.add(E::OutOfSpace, false);
        }
        if device.get_memory_usage_percent() > 90 && !self.mode.simulation {
            self.events.add(E::LowMemory, false);
        }
        let peripheral = views.peripheral()?;
        if peripheral.get_panda_type()? != log_capnp::panda_state::PandaType::Unknown {
            if peripheral.get_fan_speed_rpm() < 500 && device.get_fan_speed_percent_desired() > 50 {
                if (state.frame() - self.last_functional_fan_frame) as f64 * 0.01 > 15.0 {
                    self.events.add(E::FanMalfunction, false);
                }
            } else {
                self.last_functional_fan_frame = state.frame();
            }
        }
        Ok(())
    }

    pub(super) fn calibration_events(
        &mut self,
        cs: car_state::Reader<'_>,
        state: &State,
        effects: &mut impl Effects,
    ) -> Result<(), Error> {
        use log_capnp::live_calibration_data::Status;
        let views = Views { state };
        let calibration = views.calibration()?;
        let status = calibration.get_cal_status()?;
        match status {
            Status::Calibrated => (),
            Status::Uncalibrated => self.events.add(E::CalibrationIncomplete, false),
            Status::Recalibrating => {
                if !self.recalibrating_seen {
                    effects.offroad("Offroad_Recalibration", None)?;
                }
                self.recalibrating_seen = true;
                self.events.add(E::CalibrationRecalibrating, false);
            }
            Status::Invalid => self.events.add(E::CalibrationInvalid, false),
        }
        if self.is_ldw_enabled && state.topic("driverAssistance")?.valid {
            let assistance = views.assistance()?;
            if assistance.get_left_lane_departure() || assistance.get_right_lane_departure() {
                self.events.add(E::Ldw, false);
            }
        }
        if state.topic("liveCalibration")?.updated {
            let rpy = calibration.get_rpy_calib()?;
            if rpy.len() != 3 {
                return Err(Error::Contract("calibration rpy must contain three values"));
            }
            self.pose_calibrator.feed(
                [
                    f64::from(rpy.get(0)),
                    f64::from(rpy.get(1)),
                    f64::from(rpy.get(2)),
                ],
                status == Status::Calibrated,
            );
        }
        if state.topic("livePose")?.updated {
            let pose = views.pose()?;
            let measurement =
                |input: log_capnp::live_pose::x_y_z_measurement::Reader<'_>| Measurement {
                    xyz: [
                        f64::from(input.get_x()),
                        f64::from(input.get_y()),
                        f64::from(input.get_z()),
                    ],
                    xyz_std: [
                        f64::from(input.get_x_std()),
                        f64::from(input.get_y_std()),
                        f64::from(input.get_z_std()),
                    ],
                };
            let pose = Pose {
                orientation: measurement(pose.get_orientation_n_e_d()?),
                velocity: measurement(pose.get_velocity_device()?),
                acceleration: measurement(pose.get_acceleration_device()?),
                angular_velocity: measurement(pose.get_angular_velocity_device()?),
            };
            self.calibrated_pose = Some(self.pose_calibrator.build(&pose));
        }
        if let Some(pose) = &self.calibrated_pose {
            let control = views.control()?;
            let input = ActuationInput {
                longitudinal_active: control.get_long_active(),
                lateral_active: control.get_lat_active(),
                steering_pressed: cs.get_steering_pressed(),
                ego_acceleration: f64::from(cs.get_a_ego()),
                ego_speed: f64::from(cs.get_v_ego()),
                roll: f64::from(views.parameters()?.get_roll()),
            };
            if let Some(excessive) = self.excessive_actuation_check.update(&input, pose)? {
                if !self.excessive_actuation {
                    let text = match excessive {
                        ExcessiveActuation::Longitudinal => "longitudinal",
                        ExcessiveActuation::Lateral => "lateral",
                    };
                    effects.offroad("Offroad_ExcessiveActuation", Some(text))?;
                    self.excessive_actuation = true;
                }
            }
        }
        if self.excessive_actuation {
            self.events.add(E::ExcessiveActuation, false);
        }
        Ok(())
    }

    pub(super) fn lane_events(
        &mut self,
        cs: car_state::Reader<'_>,
        state: &State,
        effects: &mut impl Effects,
    ) -> Result<(), Error> {
        use log_capnp::{LaneChangeDirection as LCD, LaneChangeState as LCS};
        let views = Views { state };
        // Announce an actual ATC lane start once, including preparation-distance
        // requests and later lanes; a navigation phase change is not a start
        // (carrot 563bcf440, 28827bbf9). Only a change the ATC itself started
        // is announced (carrot 1aebc9dc4).
        let model = state.topic("modelV2")?;
        if !model.alive || !model.valid {
            self.atc_lane_state_previous = None;
            self.lane_notice = None;
            self.lane_notice_chime = false;
        } else if model.updated {
            let meta = views.model()?.get_meta()?;
            let lane_state = meta.get_lane_change_state()?;
            let direction = meta.get_lane_change_direction()?;
            let starting = lane_state == LCS::LaneChangeStarting
                && matches!(
                    self.atc_lane_state_previous,
                    Some(LCS::Off | LCS::PreLaneChange)
                );
            // The model latches the actual initiator. Recover the banner from that
            // snapshot after a lost start frame, but never replay the start sound.
            let notice = if matches!(lane_state, LCS::LaneChangeStarting | LCS::LaneChangeFinishing)
            {
                let auto_overtake = meta.get_auto_overtake_direction()?;
                if meta.get_keep_right_lane_change() && direction == LCD::Right {
                    Some(E::KeepRightLane)
                } else if auto_overtake != LCD::None && auto_overtake == direction {
                    Some(if direction == LCD::Left {
                        E::AutoOvertake
                    } else {
                        E::AutoOvertakeReturn
                    })
                } else {
                    None
                }
            } else {
                None
            };
            if matches!(
                self.atc_lane_state_previous,
                None | Some(LCS::Off | LCS::PreLaneChange)
            ) {
                self.lane_notice = notice;
                self.lane_notice_chime = starting && notice.is_some();
            } else if notice != self.lane_notice {
                // A late or contradictory origin must not relabel a manual change.
                self.lane_notice = None;
                self.lane_notice_chime = false;
            }
            let carrot = state.topic("carrotMan")?;
            if starting
                && self.lane_notice.is_none()
                && meta.get_atc_lane_change()
                && carrot.alive
                && carrot.valid
            {
                let dir_str = match direction {
                    LCD::Left => "left",
                    LCD::Right => "right",
                    LCD::None => "",
                };
                let kind = views.carrot()?.get_atc_type()?.to_str()?;
                let kind = kind.strip_suffix(" prepare").unwrap_or(kind);
                if !dir_str.is_empty()
                    && ["fork", "atc", "turn"]
                        .iter()
                        .any(|prefix| kind == format!("{prefix} {dir_str}"))
                {
                    self.events.add(E::AudioLaneChange, false);
                }
            }
            self.atc_lane_state_previous = Some(lane_state);
        }
        if state.topic("carrotMan")?.alive {
            let kind = views.carrot()?.get_atc_type()?.to_str()?;
            if kind != self.atc_type_previous {
                if !kind.contains("prepare") && self.atc_type_previous.contains("prepare") {
                } else if kind.contains("prepare") {
                } else if kind.contains("turn") && !self.atc_type_previous.contains("turn") {
                    self.events.add(E::AudioTurn, false);
                    let direction = match kind {
                        "turn left" => Some(LCD::Left),
                        "turn right" => Some(LCD::Right),
                        _ => None,
                    };
                    if let Some(direction) = direction {
                        self.atc_turn_start = effects.timestamp()?;
                        self.atc_turn_direction = direction;
                    }
                }
                self.atc_type_previous = kind.to_owned();
            }
        }
        self.refresh_runtime_settings()?;
        if let Some(notice) = &mut self.route_notice {
            let distance = self.route_notice_distance;
            let now = effects.monotonic();
            let carrot = state.topic("carrotMan")?;
            let valid = distance.is_some()
                && self.enabled
                && state.all_checks(&["carrotMan"])?
                && (0.0..=0.25).contains(&(now - carrot.receive_time));
            if let Some(event) = notice.update(
                cs,
                views.carrot()?,
                valid,
                f64::from(distance.unwrap_or(0)),
                now,
            )? {
                self.events.add(event, false);
            }
        }
        let meta = views.model()?.get_meta()?;
        match meta.get_lane_change_state()? {
            LCS::PreLaneChange => {
                if let Some(event) = pre_lane_change_event(cs, meta)? {
                    self.events.add(event, false);
                }
            }
            LCS::LaneChangeStarting | LCS::LaneChangeFinishing => {
                self.events
                    .add_lane_change(self.lane_notice, self.lane_notice_chime);
            }
            LCS::Off => (),
        }
        Ok(())
    }
}

fn pre_lane_change_event(
    cs: car_state::Reader<'_>,
    meta: log_capnp::model_data_v2::meta_data::Reader<'_>,
) -> Result<Option<E>, capnp::NotInSchema> {
    use log_capnp::LaneChangeDirection as LCD;

    let direction = match meta.get_lane_change_alert_direction()? {
        // Older producers only supply the control direction, which can still be unknown.
        LCD::None => meta.get_lane_change_direction()?,
        side => side,
    };
    let (blindspot, event) = match direction {
        LCD::Left => (cs.get_left_blindspot(), E::PreLaneChangeLeft),
        LCD::Right => (cs.get_right_blindspot(), E::PreLaneChangeRight),
        LCD::None => return Ok(None),
    };
    Ok(if blindspot {
        Some(E::LaneChangeBlocked)
    } else if outermost_navi_lane_wait(cs, direction) {
        None
    } else {
        Some(event)
    })
}

/// Suppress idle ATC wait alerts when stock navi confirms ego is already in
/// the outermost lane and the driver did not request a blinker. Keep blind-spot
/// warnings and manual blinker alerts untouched.
pub(crate) fn outermost_navi_lane_wait(
    cs: openpilot_cereal::car_capnp::car_state::Reader<'_>,
    direction: openpilot_cereal::log_capnp::LaneChangeDirection,
) -> bool {
    if !cs.get_vehicle_navi_available() {
        return false;
    }
    let lane = cs.get_vehicle_navi_current_lane();
    let count = cs.get_vehicle_navi_lane_count();
    if !(1..=count).contains(&lane) || count >= 15 {
        return false;
    }
    match direction {
        openpilot_cereal::log_capnp::LaneChangeDirection::Left => {
            lane == 1 && !cs.get_left_blinker()
        }
        openpilot_cereal::log_capnp::LaneChangeDirection::Right => {
            lane == count && !cs.get_right_blinker()
        }
        openpilot_cereal::log_capnp::LaneChangeDirection::None => false,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use openpilot_cereal::{car_capnp::car_state, log_capnp::LaneChangeDirection as LCD};

    fn check(
        available: bool,
        lane: u8,
        count: u8,
        left_blinker: bool,
        right_blinker: bool,
        direction: LCD,
    ) -> bool {
        let mut msg = capnp::message::Builder::new_default();
        let mut cs = msg.init_root::<car_state::Builder<'_>>();
        cs.set_vehicle_navi_available(available);
        cs.set_vehicle_navi_current_lane(lane);
        cs.set_vehicle_navi_lane_count(count);
        cs.set_left_blinker(left_blinker);
        cs.set_right_blinker(right_blinker);
        outermost_navi_lane_wait(cs.into_reader(), direction)
    }

    #[test]
    fn waiting_uses_the_selected_side_and_preserves_legacy_direction_fallback() {
        let mut car = capnp::message::Builder::new_default();
        let mut cs = car.init_root::<car_state::Builder>();
        let mut model = capnp::message::Builder::new_default();
        let mut meta = model.init_root::<log_capnp::model_data_v2::meta_data::Builder>();

        let event = |cs: &car_state::Builder<'_>,
                     meta: &log_capnp::model_data_v2::meta_data::Builder<'_>| {
            pre_lane_change_event(cs.reborrow_as_reader(), meta.reborrow_as_reader()).unwrap()
        };

        // A lamp by itself must not turn an unknown request into a right-hand prompt.
        cs.set_right_blinker(true);
        cs.set_left_blindspot(true);
        assert_eq!(event(&cs, &meta), None);
        cs.set_right_blinker(false);
        for (side, prompt) in [
            (LCD::Left, E::PreLaneChangeLeft),
            (LCD::Right, E::PreLaneChangeRight),
        ] {
            meta.set_lane_change_direction(LCD::None);
            meta.set_lane_change_alert_direction(side);
            cs.set_left_blindspot(side == LCD::Left);
            cs.set_right_blindspot(side == LCD::Right);
            assert_eq!(event(&cs, &meta), Some(E::LaneChangeBlocked));
            cs.set_left_blindspot(side != LCD::Left);
            cs.set_right_blindspot(side != LCD::Right);
            assert_eq!(event(&cs, &meta), Some(prompt));
            meta.set_lane_change_alert_direction(LCD::None);
            meta.set_lane_change_direction(side);
            assert_eq!(event(&cs, &meta), Some(prompt));
        }
    }

    #[test]
    fn suppresses_idle_outermost_navi_lane_wait_only() {
        // Replays 0000049c--21: lane 1/5, fork left, no blinker -> suppressed.
        assert!(check(true, 1, 5, false, false, LCD::Left));
        assert!(check(true, 1, 4, false, false, LCD::Left));
        assert!(check(true, 4, 4, false, false, LCD::Right));
        // Manual blinker keeps the alert.
        assert!(!check(true, 1, 5, true, false, LCD::Left));
        assert!(!check(true, 4, 4, false, true, LCD::Right));
        // Interior lanes keep the alert.
        assert!(!check(true, 2, 4, false, false, LCD::Left));
        assert!(!check(true, 3, 4, false, false, LCD::Right));
        // Unavailable or unknown navi keeps the alert.
        assert!(!check(false, 1, 5, false, false, LCD::Left));
        assert!(!check(true, 0, 0, false, false, LCD::Left));
        assert!(!check(true, 1, 15, false, false, LCD::Left));
        assert!(!check(true, 1, 5, false, false, LCD::None));
    }
}
