use super::{views::Views, Controller, Error};
use crate::{
    callbacks::{Health, Process, Snapshot},
    events::Callback,
};
use openpilot_cereal::{car_capnp::car_state, log_capnp};
use openpilot_messaging::state::State;

impl Controller {
    fn alert_snapshot(
        &self,
        callback: &Callback,
        cs: car_state::Reader<'_>,
        state: &State,
    ) -> Result<Snapshot, Error> {
        let views = Views { state };
        let mut snapshot = Snapshot {
            brand: self.config.car.brand.clone().into(),
            flags: self.config.flags,
            min_enable_speed: self.config.car.min_enable_speed,
            min_steer_speed: self.config.car.min_steer_speed,
            ego_speed: f64::from(cs.get_v_ego()),
            ..Snapshot::default()
        };
        match callback {
            Callback::CalibrationIncompleteAlert => {
                let calibration = views.calibration()?;
                snapshot.calibration_recalibrating = calibration.get_cal_status()?
                    == log_capnp::live_calibration_data::Status::Recalibrating;
                snapshot.calibration_percent = calibration.get_cal_perc();
            }
            Callback::CalibrationInvalidAlert => {
                snapshot.calibration_rpy = views
                    .calibration()?
                    .get_rpy_calib()?
                    .iter()
                    .map(f64::from)
                    .collect()
            }
            Callback::AudioFeedbackAlert => {
                snapshot.feedback_block = views.feedback()?.get_block_num()
            }
            Callback::OutOfSpaceAlert => {
                snapshot.free_space_percent = f64::from(views.device()?.get_free_space_percent())
            }
            Callback::PosenetInvalidAlert => {
                snapshot.model_velocity = views
                    .model()?
                    .get_velocity()?
                    .get_x()?
                    .iter()
                    .map(f64::from)
                    .collect()
            }
            Callback::ProcessNotRunningAlert => {
                snapshot.processes = views
                    .manager()?
                    .get_processes()?
                    .iter()
                    .map(|process| {
                        Ok(Process {
                            name: process.get_name()?.to_str()?.to_owned(),
                            running: process.get_running(),
                            should_be_running: process.get_should_be_running(),
                        })
                    })
                    .collect::<Result<_, Error>>()?
            }
            Callback::CommIssueAlert | Callback::CameraMalfunctionAlert => {
                snapshot.health = state
                    .topics()
                    .iter()
                    .map(|topic| {
                        Ok(Health {
                            service: topic.service.name.into(),
                            all_checks: state.all_checks(&[topic.service.name])?,
                        })
                    })
                    .collect::<Result<_, Error>>()?;
            }
            Callback::ParamsdInvalidAlert => {
                let parameters = views.parameters()?;
                snapshot.angle_offset_valid = parameters.get_angle_offset_valid();
                snapshot.angle_offset = f64::from(parameters.get_angle_offset_deg());
                snapshot.steer_ratio_valid = parameters.get_steer_ratio_valid();
                snapshot.steer_ratio = f64::from(parameters.get_steer_ratio());
                snapshot.stiffness_factor_valid = parameters.get_stiffness_factor_valid();
                snapshot.stiffness_factor = f64::from(parameters.get_stiffness_factor());
            }
            Callback::OverheatAlert => {
                let device = views.device()?;
                snapshot.cpu_temps = device.get_cpu_temp_c()?.iter().map(f64::from).collect();
                snapshot.gpu_temps = device.get_gpu_temp_c()?.iter().map(f64::from).collect();
                snapshot.memory_temp = f64::from(device.get_memory_temp_c());
            }
            Callback::LowMemoryAlert => {
                snapshot.memory_usage_percent = views.device()?.get_memory_usage_percent()
            }
            Callback::ModeldLaggingAlert => {
                snapshot.frame_drop_percent = f64::from(views.model()?.get_frame_drop_perc())
            }
            Callback::JoystickAlert => {
                let actuators = views.control()?.get_actuators()?;
                snapshot.accel = f64::from(actuators.get_accel());
                snapshot.torque = f64::from(actuators.get_torque());
            }
            Callback::LongitudinalManeuverAlert => {
                let debug = views.debug()?;
                snapshot.debug_text_1 = debug.get_alert_text1()?.to_str()?.to_owned();
                snapshot.debug_text_2 = debug.get_alert_text2()?.to_str()?.to_owned();
            }
            Callback::BelowEngageSpeedAlert
            | Callback::BelowSteerSpeedAlert
            | Callback::CarParserResult
            | Callback::InvalidLkasSettingAlert
            | Callback::PersonalityChangedAlert
            | Callback::SoftDisableAlert { .. }
            | Callback::StartupMasterAlert
            | Callback::TorqueNnLoadAlert
            | Callback::UserSoftDisableAlert { .. }
            | Callback::WrongCarModeAlert => (),
        }
        Ok(snapshot)
    }

    pub fn update_alerts(
        &mut self,
        cs: car_state::Reader<'_>,
        state: &State,
        effects: &mut impl super::effects::Effects,
    ) -> Result<(), Error> {
        use crate::{callbacks::Context, events::CreateAlertError, state::EventType};
        self.refresh_runtime_settings()?;
        let mut clear = Vec::new();
        if !self
            .state_machine
            .current_alert_types
            .contains(&EventType::Warning)
        {
            clear.push(EventType::Warning);
        }
        if self.enabled {
            clear.push(EventType::NoEntry);
        }
        let personality = self.personality.wire()?;
        let mut alerts = self
            .events
            .create_alerts_with_presentation(
                &self.state_machine.current_alert_types,
                |callback| {
                    let snapshot = self.alert_snapshot(callback, cs, state)?;
                    Ok::<_, Error>(
                        Context {
                            snapshot: &snapshot,
                            language: &self.language,
                            params: effects,
                            metric: self.is_metric,
                            soft_disable_time: self.state_machine.soft_disable_timer,
                            personality,
                            branch: &self.mode.branch,
                            replay: self.mode.replay,
                            mici: self.mode.device_type == "mici",
                        }
                        .resolve(callback)?,
                    )
                },
                |event, event_name, category| {
                    if self.mode.device_type != "mici" {
                        return (std::collections::BTreeMap::new(), false);
                    }
                    let fields = crate::alert_presentation::format_fields(event_name, category);
                    let values = crate::alert_presentation::format_values(
                        &self.config,
                        state,
                        self.is_metric,
                        &fields,
                    );
                    let angle_offset_invalid = event
                        == log_capnp::onroad_event::EventName::ParamsdTemporaryError
                        && category == EventType::NoEntry
                        && Views { state }
                            .parameters()
                            .is_ok_and(|params| !params.get_angle_offset_valid());
                    (values, angle_offset_invalid)
                },
                |text| self.language.tr(text).to_owned(),
            )
            .map_err(|error| match error {
                CreateAlertError::UndefinedEvent(event) => Error::UndefinedEvent(event),
                CreateAlertError::Callback(error) => error,
            })?;
        if !self.enabled
            && self
                .events
                .names()
                .contains(&log_capnp::onroad_event::EventName::SelfdriveInitializing)
        {
            alerts.retain(|alert| alert.alert_type != "wrongGear/noEntry");
            self.alerts.remove("wrongGear/noEntry");
        }
        if let Some(advisory) = &self.tesla_blindspot {
            use super::tesla_blindspot::ALERT_TYPE;
            use crate::alerts::{Alert, Priority};
            use openpilot_cereal::{
                car_capnp::car_control::h_u_d_control::AudibleAlert,
                log_capnp::selfdrive_state::{AlertSize, AlertStatus},
            };
            let views = Views { state };
            if self.initialized
                && self.car_state_valid
                && advisory.indicated(cs)
                && !alerts
                    .iter()
                    .any(|a| a.alert_type == "laneChangeBlocked/warning")
                && state.all_checks(&["deviceState", "carControl"])?
                && advisory.ready(
                    if self.mode.replay {
                        self.car_state_time_s
                    } else {
                        effects.monotonic()
                    },
                    self.car_state_time_s,
                    state.topic("deviceState")?.log_mono_time,
                    state.topic("carControl")?.log_mono_time,
                    views.device()?.get_started(),
                    views.control()?.get_lat_active(),
                )
            {
                // This is also allowed while lateral control is off in mode 2.
                alerts.push(Alert {
                    alert_type: ALERT_TYPE.into(),
                    alert_text_1: self.language.tr("Car Detected in Blindspot").to_owned(),
                    alert_status: AlertStatus::UserPrompt,
                    alert_size: AlertSize::Small,
                    priority: Priority::Lower,
                    audible_alert: AudibleAlert::Prompt,
                    duration: 10,
                    ..Alert::default()
                });
            } else {
                self.alerts.remove(ALERT_TYPE);
            }
        }
        self.alerts.add_many(state.frame(), alerts);
        self.alerts.process_alerts(state.frame(), &clear);
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        callbacks::{self, AlertParams},
        car_specific::CarSpecificParams,
        controller::{
            car_frame::CarFrame,
            config::{Config, Mode},
            effects::{Effects, Personality},
        },
        state::EventType,
    };
    use openpilot_cereal::{
        car_capnp::car_params,
        log_capnp::onroad_event::EventName as E,
    };
    use openpilot_logging::Fields;
    use openpilot_messaging::state::Options;
    use openpilot_msgq::VisionStream;

    #[derive(Default)]
    struct TestEffects {
        can_parser_result: Option<String>,
        camera_scc_hint: bool,
        metric: bool,
    }

    impl AlertParams for TestEffects {
        fn text(&mut self, key: &str) -> Result<Option<String>, callbacks::Error> {
            Ok(if key == "CanParserResult" {
                self.can_parser_result.clone()
            } else {
                None
            })
        }
        fn integer(&mut self, _: &str) -> Result<i32, callbacks::Error> {
            Ok(0)
        }
        fn boolean(&mut self, key: &str) -> Result<bool, callbacks::Error> {
            Ok(match key {
                "IsMetric" => self.metric,
                "HyundaiCameraSccHint" => self.camera_scc_hint,
                _ => false,
            })
        }
    }

    impl CarSpecificParams for TestEffects {
        type Error = callbacks::Error;
        fn get_bool(&mut self, _: &str) -> Result<bool, Self::Error> {
            Ok(false)
        }
        fn put_bool(&mut self, _: &str, _: bool) -> Result<(), Self::Error> {
            Ok(())
        }
    }

    impl Effects for TestEffects {
        fn presence(&mut self, _: &str) -> Result<bool, Error> {
            Ok(false)
        }
        fn wide_camera(&mut self) -> Result<bool, Error> {
            Ok(false)
        }
        fn personality(&mut self) -> Result<Personality, Error> {
            Ok(Personality::standard())
        }
        fn remove(&mut self, _: &str) -> Result<(), Error> {
            Ok(())
        }
        fn offroad(&mut self, _: &str, _: Option<&str>) -> Result<(), Error> {
            Ok(())
        }
        fn event(&mut self, _: &str, _: Fields) -> Result<(), Error> {
            Ok(())
        }
        fn monotonic(&mut self) -> f64 {
            1.0
        }
        fn timestamp(&mut self) -> Result<u64, Error> {
            Ok(1_000_000_000)
        }
        fn available_streams(&mut self) -> Result<Vec<VisionStream>, Error> {
            Ok(Vec::new())
        }
    }

    fn controller(device: &str, metric: bool) -> (Controller, TestEffects) {
        let mut cp = capnp::message::Builder::new_default();
        {
            let mut b = cp.init_root::<car_params::Builder<'_>>();
            b.set_brand("hyundai");
            b.set_car_fingerprint("KIA_EV4");
            b.set_min_steer_speed(10.0);
            b.set_min_enable_speed(5.0);
        }
        let config = Config::read(cp.get_root_as_reader().unwrap()).unwrap();
        let mode = Mode {
            replay: false,
            simulation: false,
            testing_closet: false,
            device_type: device.into(),
            nvme_present: false,
            branch: "dev-md".into(),
        };
        let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../../openpilot/selfdrive/ui/translations");
        let language =
            openpilot_ui_framework::multilang::Multilang::new(&root, Some("en")).unwrap();
        let mut effects = TestEffects {
            metric,
            ..TestEffects::default()
        };
        let mut c = Controller::new(config, (mode, language), &mut effects).unwrap();
        c.events.clear();
        (c, effects)
    }

    fn build_state(
        angle_offset_valid: bool,
        steer_ratio_valid: bool,
        bad_services: &[&str],
    ) -> State {
        let names = [
            "liveCalibration",
            "liveParameters",
            "deviceState",
            "carControl",
            "modelV2",
            "audioFeedback",
            "roadCameraState",
            "wideRoadCameraState",
            "radarState",
        ];
        let mut state = State::new(
            &names,
            Options {
                ignore_frequency: names.iter().map(|s| (*s).to_owned()).collect(),
                ..Options::default()
            },
        )
        .unwrap();
        let ok = |s: &str| !bad_services.contains(&s);
        let mut batch = Vec::new();
        {
            let mut m = capnp::message::Builder::new_default();
            let mut root = m.init_root::<log_capnp::event::Builder<'_>>();
            root.set_valid(ok("liveCalibration"));
            let mut cal = root.init_live_calibration();
            cal.set_cal_perc(42);
            let mut rpy = cal.init_rpy_calib(3);
            rpy.set(0, 0.0);
            rpy.set(1, 0.02);
            rpy.set(2, -0.03);
            batch.push(capnp::serialize::write_message_to_words(&m));
        }
        {
            let mut m = capnp::message::Builder::new_default();
            let mut root = m.init_root::<log_capnp::event::Builder<'_>>();
            root.set_valid(ok("liveParameters"));
            let mut lp = root.init_live_parameters();
            lp.set_angle_offset_valid(angle_offset_valid);
            lp.set_angle_offset_deg(2.5);
            lp.set_steer_ratio_valid(steer_ratio_valid);
            lp.set_steer_ratio(15.0);
            lp.set_stiffness_factor_valid(true);
            lp.set_stiffness_factor(1.0);
            batch.push(capnp::serialize::write_message_to_words(&m));
        }
        {
            let mut m = capnp::message::Builder::new_default();
            let mut root = m.init_root::<log_capnp::event::Builder<'_>>();
            root.set_valid(ok("deviceState"));
            let mut dev = root.init_device_state();
            dev.set_memory_usage_percent(95);
            dev.reborrow().init_cpu_temp_c(1).set(0, 81.0);
            dev.reborrow().init_gpu_temp_c(1).set(0, 74.0);
            dev.set_memory_temp_c(68.0);
            batch.push(capnp::serialize::write_message_to_words(&m));
        }
        {
            let mut m = capnp::message::Builder::new_default();
            let mut root = m.init_root::<log_capnp::event::Builder<'_>>();
            root.set_valid(ok("carControl"));
            let mut act = root.init_car_control().init_actuators();
            act.set_accel(-2.0);
            act.set_torque(0.25);
            batch.push(capnp::serialize::write_message_to_words(&m));
        }
        {
            let mut m = capnp::message::Builder::new_default();
            let mut root = m.init_root::<log_capnp::event::Builder<'_>>();
            root.set_valid(ok("modelV2"));
            root.init_model_v2().set_frame_drop_perc(14.6);
            batch.push(capnp::serialize::write_message_to_words(&m));
        }
        {
            let mut m = capnp::message::Builder::new_default();
            let mut root = m.init_root::<log_capnp::event::Builder<'_>>();
            root.set_valid(ok("audioFeedback"));
            root.init_audio_feedback().set_block_num(99);
            batch.push(capnp::serialize::write_message_to_words(&m));
        }
        for cam in ["roadCameraState", "wideRoadCameraState", "radarState"] {
            let mut m = capnp::message::Builder::new_default();
            let mut root = m.init_root::<log_capnp::event::Builder<'_>>();
            root.set_valid(ok(cam));
            match cam {
                "roadCameraState" => {
                    root.init_road_camera_state();
                }
                "wideRoadCameraState" => {
                    root.init_wide_road_camera_state();
                }
                _ => {
                    root.init_radar_state();
                }
            }
            batch.push(capnp::serialize::write_message_to_words(&m));
        }
        state.update(1.0, &batch).unwrap();
        state
    }

    #[test]
    fn tesla_advisory_is_presentation_only_and_clears_when_blocked_or_invalid() {
        use super::super::tesla_blindspot::{Advisory, ALERT_TYPE};
        let (mut c, mut effects) = controller("tici", true);
        c.tesla_blindspot = Some(Advisory {
            mode: 2,
            mute_stopped: true,
        });
        c.initialized = true;
        c.car_state_valid = true;
        c.car_state_time_s = 1.;
        let mut car = capnp::message::Builder::new_default();
        let mut cs = car.init_root::<car_state::Builder<'_>>();
        cs.set_gear_shifter(car_state::GearShifter::Drive);
        cs.set_can_valid(true);
        cs.set_left_blinker(true);
        cs.set_left_blindspot(true);
        cs.set_v_ego(10.);
        let mut state = build_state(true, true, &[]);
        let mut device = capnp::message::Builder::new_default();
        let mut dev = device.init_root::<log_capnp::event::Builder<'_>>();
        dev.set_valid(true);
        dev.set_log_mono_time(1_000_000_000);
        dev.init_device_state().set_started(true);
        let mut control = capnp::message::Builder::new_default();
        let mut cc = control.init_root::<log_capnp::event::Builder<'_>>();
        cc.set_valid(true);
        cc.set_log_mono_time(1_000_000_000);
        cc.init_car_control().set_lat_active(false);
        state
            .update(
                1.01,
                &[
                    capnp::serialize::write_message_to_words(&device),
                    capnp::serialize::write_message_to_words(&control),
                ],
            )
            .unwrap();
        c.update_alerts(cs.reborrow_as_reader(), &state, &mut effects)
            .unwrap();
        assert_eq!(c.alerts.current().alert_type, ALERT_TYPE);
        assert!(c.events.names().is_empty());
        c.car_state_valid = false;
        c.update_alerts(cs.reborrow_as_reader(), &state, &mut effects)
            .unwrap();
        assert!(c.alerts.current().alert_type.is_empty());
        c.car_state_valid = true;
        c.state_machine.current_alert_types = vec![EventType::Warning];
        c.events.add(E::LaneChangeBlocked, false);
        c.update_alerts(cs.reborrow_as_reader(), &state, &mut effects)
            .unwrap();
        assert_eq!(c.alerts.current().alert_type, "laneChangeBlocked/warning");
        assert!(!c
            .alerts
            .entries()
            .iter()
            .any(|e| e.alert.alert_type == ALERT_TYPE));
    }

    #[test]
    fn update_alerts_applies_mici_placeholders_special_rules_and_leaves_tici_english() {
        let car = CarFrame::initial().unwrap();
        let cs = car.state().unwrap();

        // 1. Dynamic speed placeholder + 3-service cap on mici vs 4 on tici.
        let state = build_state(
            false,
            true,
            &[
                "modelV2",
                "roadCameraState",
                "wideRoadCameraState",
                "radarState",
            ],
        );
        for (device, expected_t1, expected_t2) in [
            ("mici", "조향 보조 꺼짐", "최소 속도 36 km/h"),
            ("tici", "Steer Assist Unavailable Below 36 km/h", ""),
        ] {
            let (mut c, mut effects) = controller(device, true);
            c.state_machine.current_alert_types = vec![EventType::Warning];
            c.events.add(E::BelowSteerSpeed, false);
            c.update_alerts(cs, &state, &mut effects).unwrap();
            assert_eq!(c.alerts.current().alert_text_1, expected_t1, "device={device}");
            assert_eq!(
                c.alerts.current().alert_text_2.as_deref(),
                Some(expected_t2),
                "device={device}"
            );
        }

        // CommIssue NoEntry caps service names to 3 on mici vs 4 on tici.
        for (device, expected_t1, expected_t2) in [
            (
                "mici",
                "modelV2, roadCameraState, wideRoadCameraState",
                "내부 서비스 통신 오류",
            ),
            (
                "tici",
                "Communication Issue Between Processes",
                "modelV2, roadCameraState, wideRoadCameraState, radarState",
            ),
        ] {
            let (mut c, mut effects) = controller(device, true);
            c.state_machine.current_alert_types = vec![EventType::NoEntry];
            c.events.add(E::CommIssue, false);
            c.update_alerts(cs, &state, &mut effects).unwrap();
            assert_eq!(c.alerts.current().alert_text_1, expected_t1, "device={device}");
            assert_eq!(
                c.alerts.current().alert_text_2.as_deref(),
                Some(expected_t2),
                "device={device}"
            );
        }

        // 2. paramsdTemporaryError/noEntry gates angle-offset override on !angleOffsetValid.
        {
            let (mut c, mut effects) = controller("mici", true);
            c.state_machine.current_alert_types = vec![EventType::NoEntry];
            c.events.add(E::ParamsdTemporaryError, false);
            c.update_alerts(cs, &state, &mut effects).unwrap();
            assert_eq!(c.alerts.current().alert_text_1, "조향 정렬 비정상");
            assert_eq!(
                c.alerts.current().alert_text_2.as_deref(),
                Some("조향 정렬 (Offset: 2.5°)")
            );
        }
        {
            let ratio_state = build_state(true, false, &[]);
            let (mut c, mut effects) = controller("mici", true);
            c.state_machine.current_alert_types = vec![EventType::NoEntry];
            c.events.add(E::ParamsdTemporaryError, false);
            c.update_alerts(cs, &ratio_state, &mut effects).unwrap();
            assert_eq!(
                c.alerts.current().alert_text_1,
                "Steering rack geometry may be off (Ratio: 15.0)"
            );
            assert_eq!(
                c.alerts.current().alert_text_2.as_deref(),
                Some("조향비 불일치")
            );
        }

        // 3. canError/permanent: CameraSCC preserved; non-empty bus diagnosis preserved.
        for (camera_scc_hint, parser_result, expected_t1, expected_t2) in [
            (
                true,
                None,
                "CAN Error: Enable CameraSCC",
                "SCC detected on camera bus",
            ),
            (
                false,
                Some("bus0 timeout".to_owned()),
                "차량 식별 불가",
                "bus0 timeout",
            ),
            (false, None, "차량 식별 불가", ""),
        ] {
            let (mut c, mut effects) = controller("mici", true);
            effects.camera_scc_hint = camera_scc_hint;
            effects.can_parser_result = parser_result;
            c.state_machine.current_alert_types = vec![EventType::Permanent];
            for _ in 0..101 {
                c.events.clear();
                c.events.add(E::CanError, false);
            }
            c.update_alerts(cs, &state, &mut effects).unwrap();
            assert_eq!(c.alerts.current().alert_text_1, expected_t1);
            assert_eq!(
                c.alerts.current().alert_text_2.as_deref(),
                Some(expected_t2)
            );
        }

        // 4. critical SoftDisable retains immediate-takeover wording on mici.
        for (soft_timer, expected_t1) in [(100, "운전자 개입 요구됨"), (10, "즉시 제어하세요")] {
            let (mut c, mut effects) = controller("mici", true);
            c.state_machine.current_alert_types = vec![EventType::SoftDisable];
            c.state_machine.soft_disable_timer = soft_timer;
            c.events.add(E::CalibrationIncomplete, false);
            c.update_alerts(cs, &state, &mut effects).unwrap();
            assert_eq!(c.alerts.current().alert_text_1, expected_t1);
            assert_eq!(
                c.alerts.current().alert_text_2.as_deref(),
                Some("캘리브레이션 미완료")
            );
        }

        // 5. Remaining dynamic placeholders through update_alerts on mici.
        for (event, category, expected_t1, expected_t2) in [
            (
                E::AudioFeedback,
                EventType::Permanent,
                "음성 피드백 녹음 중",
                "5초 남음. 다시 누르면 바로 저장됩니다.",
            ),
            (
                E::Overheat,
                EventType::Permanent,
                "기기 냉각중",
                "81 °C",
            ),
            (
                E::LowMemory,
                EventType::Permanent,
                "메모리 부족",
                "95% 사용됨",
            ),
            (
                E::ModeldLagging,
                EventType::Permanent,
                "시스템 불안정",
                "14.6% 프레임 하락됨",
            ),
            (
                E::JoystickDebug,
                EventType::Warning,
                "원격 제어 모드",
                "가속: -50%, 조향: 25%",
            ),
            (
                E::CameraMalfunction,
                EventType::Permanent,
                "카메라 오류",
                "roadCamera, wideRoadCamera",
            ),
            (
                E::CalibrationIncomplete,
                EventType::Permanent,
                "캘리브레이션 진행 중 42%",
                "24 km/h 이상으로 주행하세요",
            ),
            (
                E::CalibrationInvalid,
                EventType::Permanent,
                "캘리브레이션 필요",
                "기기의 각도를 조정해주세요\n(1.1°, -1.7°)",
            ),
        ] {
            let (mut c, mut effects) = controller("mici", true);
            c.state_machine.current_alert_types = vec![category];
            c.events.add(event, false);
            c.update_alerts(cs, &state, &mut effects).unwrap();
            assert_eq!(c.alerts.current().alert_text_1, expected_t1, "event={event:?}");
            assert_eq!(
                c.alerts.current().alert_text_2.as_deref(),
                Some(expected_t2),
                "event={event:?}"
            );
        }
    }
}
