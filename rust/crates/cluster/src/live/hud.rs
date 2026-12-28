use super::{projection::Data, Error, Input};
use crate::models::{
    ClusterUiState, CruiseDisplayState, EnergyGaugeLabel, LeadStartSample, SteeringOutputKind,
};
use num_traits::ToPrimitive;
use openpilot_ui_core::presentation;

#[derive(Default)]
struct Steering {
    actual: Option<f64>,
    normalized: Option<f64>,
    kind: Option<SteeringOutputKind>,
}

// Only the winning speed constraint may use the current guidance. In
// particular, xTurnInfo never describes the next constraint (atc2).
fn maneuver(source: &str, turn: Option<i64>, atc_type: &str) -> Option<(&'static str, u8)> {
    use presentation::ColorMode::{Apply, External, Vehicle};
    let source = source.trim().to_ascii_lowercase();
    let (base, mode) = match source.rsplit_once(':') {
        Some((base, "v")) => (base, Vehicle),
        Some((base, "n")) => (base, External),
        Some((base, "c")) => (base, Apply),
        _ => (source.as_str(), Apply),
    };
    let (label, mode) = match base {
        "atc" | "hda_atc" => {
            let label = match turn {
                Some(1 | 2) => "turn",
                Some(3 | 4) => "fork",
                Some(7) => "uturn",
                Some(_) => "atc",
                None => {
                    let text = atc_type.to_ascii_lowercase();
                    let mut words = text.split_whitespace();
                    match (words.next(), words.next()) {
                        (Some("uturn"), _) => "uturn",
                        (Some("turn" | "atc"), Some("left" | "right")) => "turn",
                        (Some("fork"), Some("left" | "right")) => "fork",
                        _ => "atc",
                    }
                }
            };
            (
                label,
                if base == "hda_atc" {
                    Vehicle
                } else if source == "atc" {
                    External
                } else {
                    mode
                },
            )
        }
        "atc2" => ("atc2", External),
        "stock_turn" => ("turn", Vehicle),
        "stock_ramp" | "hda_ramp" => ("ramp", Vehicle),
        "hda_curve" => ("curve", Vehicle),
        "vturn" => ("vturn", Apply),
        "model" => ("model", Apply),
        "curve" => ("curve", mode),
        "ramp" => ("ramp", mode),
        "turn" => ("turn", mode),
        "route" => ("route", if source == "route" { External } else { mode }),
        _ => return None,
    };
    Some((label, mode.code()))
}

impl Input {
    #[expect(
        clippy::too_many_lines,
        reason = "Keep the ordered HUD state projection together"
    )]
    pub(super) fn hud(&self, state: &mut ClusterUiState, now: f64) -> Result<(), Error> {
        state.onroad = self.onroad_state()?.unwrap_or(false);
        let car = self.data("carState")?;
        let controls = self.data("controlsState")?;
        let output = self.data("carOutput")?.field("actuatorsOutput");
        state.fuel_gauge = car
            .field("fuelGauge")
            .float()
            .filter(|value| *value > 0.0 && *value <= 1.0);
        state.urea_gauge = car
            .field("ureaGauge")
            .float()
            .filter(|value| *value > 0.0 && *value <= 1.0);
        state.energy_gauge_label = if car.flag("charging", false) {
            EnergyGaugeLabel::Battery
        } else {
            self.energy_label
        };
        let steering = self.steering(car, controls, output)?;
        state.steering_output = steering.actual;
        state.steering_output_normalized = steering.normalized;
        state.steering_output_kind = steering.kind;
        let man = self.data("carrotMan")?;
        let navi = self.subscriber.state.topic("carrotNavi")?;
        let connected = navi.alive && navi.valid && Data(navi.data()?).flag("connected", false);
        let media_connected = state
            .navi_dashboard
            .as_ref()
            .is_some_and(|dashboard| dashboard.connected);
        state.external_nav_active = presentation::external_connected(
            &man.field("remote").text().unwrap_or_default(),
            connected || media_connected,
        );
        self.surround_state(state, now)?;
        state.navi_owner = man.field("naviOwner").text().unwrap_or_default();
        state.navi_lifecycle = man.field("naviLifecycle").text().unwrap_or_default();
        state.vehicle_navi_available = man.flag("vehicleNaviAvailable", false);
        state.weather_position = man
            .field("xPosLat")
            .float()
            .zip(man.field("xPosLon").float())
            .filter(|(lat, lon)| *lat != 0.0 || *lon != 0.0);
        // carrot `VEHICLE_NAVI_CURVE_SPEED_MAX_KPH`.
        state.vehicle_navi_curve_speed_kph = man
            .field("vehicleNaviCurveCurrentSpeed")
            .float()
            .filter(|speed| *speed > 0.0 && *speed < 250.0 && !state.external_nav_active);
        state.vehicle_navi_curve_is_ramp = state.vehicle_navi_curve_speed_kph.is_some()
            && man.flag("vehicleNaviCurveIsRamp", false);
        state.vehicle_navi_junction_badge = if state.external_nav_active {
            String::new()
        } else {
            let badge = presentation::vehicle_navi_junction(
                man.field("vehicleNaviJunctionType").uint().unwrap_or(0),
                man.field("vehicleNaviJunctionSide").uint().unwrap_or(0),
                man.field("vehicleNaviJunctionDistance")
                    .float()
                    .unwrap_or(0.0),
            );
            if badge.is_empty() {
                self.vehicle_navi_fork_preview_badge()?
            } else {
                badge
            }
        };
        let plan = self.subscriber.state.topic("longitudinalPlan")?;
        state.driving_mode = state
            .driving_mode
            .filter(|mode| (1..=4).contains(mode) && plan.alive && plan.valid);
        state.cruise_override_kph = None;
        state.cruise_override_label = None;
        state.cruise_override_color_mode = 0;
        if let Some(cruise) = state
            .cruise_kph
            .filter(|_| state.cruise_display_state != CruiseDisplayState::Off)
        {
            let source = man.field("desiredSource").text().unwrap_or_default();
            let provider = man.field("decelProvider").text().unwrap_or_default();
            let mut result = presentation::SetSpeed {
                cruise_target: Data(plan.data()?).field("cruiseTarget").float(),
                desired_speed: man.field("desiredSpeed").float(),
                source: &source,
                provider: &provider,
                set_speed_kph: cruise.to_f64().ok_or(Error::Clock)?,
                max_label: "",
                vehicle_navi_active: state.vehicle_navi_available && !state.external_nav_active,
            }
            .compute();
            if result.active && result.speed_color_mode != presentation::ColorMode::Eco.code() {
                if let Some((label, mode)) = maneuver(
                    &source,
                    man.field("xTurnInfo").int(),
                    &man.field("atcType").text().unwrap_or_default(),
                ) {
                    let topic = self.subscriber.state.topic("carrotMan")?;
                    result.active = (0.0..1.0).contains(&(now - topic.receive_time));
                    label.clone_into(&mut result.label);
                    result.speed_color_mode = mode;
                }
            }
            if result.active {
                state.cruise_override_kph = Some(result.speed_kph);
                state.cruise_override_label = Some(result.label);
                state.cruise_override_color_mode = i64::from(result.speed_color_mode);
            }
        }
        Ok(())
    }
    /// The Surround screens show nothing from a service that stopped updating.
    fn surround_state(&self, state: &mut ClusterUiState, now: f64) -> Result<(), Error> {
        let car = self.data("carState")?;
        let car_fresh = self.fresh_sensor_time("carState", now)?.is_some();
        state.blindspot_data_valid =
            car_fresh && car.flag("canValid", true) && !car.flag("canTimeout", false);
        if !state.onroad || self.fresh_sensor_time("carControl", now)?.is_none() {
            state.assist_activity = None;
        }
        if !car_fresh
            || !state
                .assist_activity
                .is_some_and(|assist| assist.longitudinal)
            || self.fresh_sensor_time("selfdriveState", now)?.is_none()
            || self.fresh_sensor_time("carOutput", now)?.is_none()
        {
            state.sent_accel_mps2 = None;
        }
        // The lane position describes this road, not the selected navigation route.
        if !state.onroad || !car_fresh {
            state.stock_lanes = None;
            state.stock_turn = None;
        }
        if state.external_nav_active {
            state.stock_turn = None;
        }
        state.lead_start_sample = if state.onroad && car_fresh {
            self.lead_start_sample(car, now)?
        } else {
            None
        };
        Ok(())
    }
    fn lead_start_sample(&self, car: Data<'_>, now: f64) -> Result<Option<LeadStartSample>, Error> {
        let stopped = car.field("gearShifter").text().as_deref() == Some("drive")
            && car.flag("standstill", false)
            && car
                .field("vEgoRaw")
                .float()
                .is_some_and(|speed| speed.abs() * 3.6 <= 0.6);
        if !stopped || self.fresh_sensor_time("radarState", now)?.is_none() {
            return Ok(None);
        }
        let Some(time_s) = self.fresh_sensor_time("liveTracks", now)? else {
            return Ok(None);
        };
        let lead = self.data("radarState")?.field("leadOne");
        let Some(track_id) = lead
            .field("radarTrackId")
            .int()
            .filter(|id| *id >= 0 && lead.flag("status", false) && lead.flag("radar", false))
        else {
            return Ok(None);
        };
        Ok(self
            .data("liveTracks")?
            .field("points")
            .items()
            .into_iter()
            .filter(|point| {
                point.field("trackId").int() == Some(track_id) && point.flag("measured", false)
            })
            .find_map(|point| {
                Some(LeadStartSample {
                    track_id,
                    time_s,
                    distance_m: point.field("dRel").float().filter(|value| *value > 0.0)?,
                    relative_speed_mps: point.field("vRel").float()?,
                })
            }))
    }
    fn fresh_sensor_time(&self, service: &str, now: f64) -> Result<Option<f64>, Error> {
        let topic = self.subscriber.state.topic(service)?;
        if !topic.valid || topic.log_mono_time == 0 {
            return Ok(None);
        }
        let stamp = topic.log_mono_time.to_f64().ok_or(Error::Clock)? / 1e9;
        Ok((0.0..=0.30).contains(&(now - stamp)).then_some(stamp))
    }
    fn steering(
        &self,
        car: Data<'_>,
        controls: Data<'_>,
        output: Data<'_>,
    ) -> Result<Steering, Error> {
        let kind = controls
            .field("lateralControlState")
            .variant()
            .unwrap_or_default();
        if kind == "angleState" {
            let normalized = if self.data("carControl")?.flag("latActive", false) {
                let speed = car.number("vEgo", 0.0).max(0.0);
                let curvature = controls.number("curvature", 0.0);
                let desired = controls
                    .field("desiredCurvature")
                    .float()
                    .filter(|value| *value != 0.0)
                    .unwrap_or(curvature);
                let roll = self.data("liveParameters")?.number("roll", 0.0);
                let compensation = roll * 9.80665 * ((speed - 5.0) / 10.0).clamp(0.0, 1.0);
                ((desired * speed * speed - compensation) / self.max_lateral_accel).clamp(-1.0, 1.0)
            } else {
                0.0
            };
            return Ok(Steering {
                actual: Some(normalized * 100.0),
                normalized: Some(normalized),
                kind: Some(SteeringOutputKind::Angle),
            });
        }
        if matches!(kind.as_str(), "torqueState" | "pidState") {
            let normalized = output
                .field("torque")
                .float()
                .map(|value| value.clamp(-1.0, 1.0));
            let actual = output
                .field("torqueOutputCan")
                .float()
                .filter(|value| value.abs() <= 999.0)
                .or_else(|| normalized.map(|value| value * 100.0));
            return Ok(Steering {
                actual,
                normalized,
                kind: Some(SteeringOutputKind::Torque),
            });
        }
        Ok(Steering::default())
    }

    fn vehicle_navi_fork_preview_badge(&self) -> Result<String, Error> {
        let car_topic = self.subscriber.state.topic("carState")?;
        let man_topic = self.subscriber.state.topic("carrotMan")?;
        if !car_topic.alive || !car_topic.valid || !man_topic.alive || !man_topic.valid {
            return Ok(String::new());
        }
        let man = Data(man_topic.data()?);
        let navi_topic = self.subscriber.state.topic("carrotNavi")?;
        let navi_connected = navi_topic.alive
            && navi_topic.valid
            && Data(navi_topic.data()?).flag("connected", false);
        if man.flag("externalRouteActive", false)
            || presentation::external_connected(
                &man.field("remote").text().unwrap_or_default(),
                navi_connected,
            )
        {
            return Ok(String::new());
        }
        let car = Data(car_topic.data()?);
        if !car.flag("canValid", false) {
            return Ok(String::new());
        }
        let preview = car.field("vehicleNaviForkPreview");
        if !preview.present() {
            return Ok(String::new());
        }
        Ok(format_vehicle_navi_fork_preview(
            preview.field("side").uint().unwrap_or(0),
            preview.field("distance").float().unwrap_or(0.0),
            preview.flag("guidanceMatches", false),
        ))
    }
}

fn format_vehicle_navi_fork_preview(side: u64, distance: f64, guidance_matches: bool) -> String {
    if !matches!(side, 1..=3) || !distance.is_finite() || distance <= 0.0 || distance > 2000.0 {
        return String::new();
    }
    let dist = if distance >= 1000.0 {
        format!("{:.1}km", distance / 1000.0)
    } else {
        let meters = distance.round_ties_even().max(1.0);
        format!("{meters:.0}m")
    };
    match (side, guidance_matches) {
        (3, true) => format!("MAIN {dist}"),
        (1 | 2, false) => format!("FORK {dist}"),
        (1, true) => format!("<- NAV {dist}"),
        (2, true) => format!("NAV -> {dist}"),
        _ => String::new(),
    }
}

#[cfg(test)]
mod tests {
    use super::{format_vehicle_navi_fork_preview, ClusterUiState, Input};
    use capnp::{message::Builder, serialize};
    use openpilot_cereal::log_capnp::event;
    use openpilot_messaging::state::Mirror;

    #[test]
    fn winning_maneuver_expires_without_hiding_ordinary_slowdowns() {
        assert_eq!(
            super::maneuver("atc", None, "Fork right"),
            Some(("fork", 4))
        );
        assert_eq!(
            super::maneuver("atc", Some(0), "Fork right"),
            Some(("atc", 4))
        );
        let mut input = Input::detached(0.0).unwrap();
        for (source, turn, label, mode) in [
            ("atc", 1, "turn", 4),
            ("atc", 2, "turn", 4),
            ("atc", 3, "fork", 4),
            ("hda_atc", 4, "fork", 3),
            ("hda_atc", 7, "uturn", 3),
            ("atc", 8, "atc", 4),
            ("atc2", 7, "atc2", 4),
            ("vturn", 1, "vturn", 2),
            ("model", 3, "model", 2),
            ("route", 4, "route", 4),
            ("hda_curve", 7, "curve", 3),
            ("hda_ramp", 1, "ramp", 3),
            ("turn:v", 3, "turn", 3),
            ("atc:n", 7, "uturn", 4),
            ("cam", 1, "cam", 4),
        ] {
            let mut message = Builder::new_default();
            let mut man = message.init_root::<event::Builder<'_>>().init_carrot_man();
            man.set_desired_source(source);
            man.set_desired_speed(42);
            man.set_x_turn_info(turn);
            let bytes = serialize::write_message_to_words(&message);
            input
                .subscriber
                .state
                .mirror(&[Mirror {
                    name: "carrotMan",
                    event: Some(&bytes),
                    valid: true,
                    alive: true,
                    receive_time: 10.0,
                    log_mono_time: 1,
                }])
                .unwrap();
            let mut state = ClusterUiState {
                cruise_kph: Some(80),
                cruise_display_state: super::CruiseDisplayState::Engaged,
                ..ClusterUiState::default()
            };
            input.hud(&mut state, 10.999).unwrap();
            assert_eq!(state.cruise_override_label.as_deref(), Some(label));
            assert_eq!(state.cruise_override_color_mode, mode);
            assert_eq!(state.cruise_override_kph, Some(42.0));
            input.hud(&mut state, 11.0).unwrap();
            assert_eq!(
                state.cruise_override_label.as_deref(),
                (source == "cam").then_some(label)
            );
            assert_eq!(state.cruise_override_kph, (source == "cam").then_some(42.0));
        }
    }

    #[derive(Clone, Copy)]
    struct ForkPreviewCase {
        can_valid: bool,
        side: u8,
        distance: f32,
        guidance_matches: bool,
    }

    #[derive(Clone, Copy)]
    struct ManCase<'a> {
        remote: &'a str,
        external_route_active: bool,
        junction_type: u8,
        junction_side: u8,
        junction_distance: i32,
    }

    fn car_state_bytes(case: ForkPreviewCase) -> Vec<u8> {
        let mut message = Builder::new_default();
        let mut root = message.init_root::<event::Builder<'_>>();
        root.set_valid(true);
        let mut car = root.init_car_state();
        car.set_can_valid(case.can_valid);
        let mut preview = car.init_vehicle_navi_fork_preview();
        preview.set_side(case.side);
        preview.set_distance(case.distance);
        preview.set_guidance_matches(case.guidance_matches);
        serialize::write_message_to_words(&message)
    }

    fn carrot_man_bytes(case: ManCase<'_>) -> Vec<u8> {
        let mut message = Builder::new_default();
        let mut root = message.init_root::<event::Builder<'_>>();
        root.set_valid(true);
        let mut man = root.init_carrot_man();
        man.set_remote(case.remote);
        man.set_external_route_active(case.external_route_active);
        man.set_vehicle_navi_junction_type(case.junction_type);
        man.set_vehicle_navi_junction_side(case.junction_side);
        man.set_vehicle_navi_junction_distance(case.junction_distance);
        serialize::write_message_to_words(&message)
    }

    fn carrot_navi_bytes(connected: bool) -> Vec<u8> {
        let mut message = Builder::new_default();
        let mut root = message.init_root::<event::Builder<'_>>();
        root.set_valid(true);
        root.init_carrot_navi().set_connected(connected);
        serialize::write_message_to_words(&message)
    }

    fn hud_badge(
        car: ForkPreviewCase,
        car_alive: bool,
        man: ManCase<'_>,
        navi_connected: bool,
    ) -> String {
        let mut input = Input::detached(0.0).unwrap();
        let car_bytes = car_state_bytes(car);
        let man_bytes = carrot_man_bytes(man);
        let navi_bytes = carrot_navi_bytes(navi_connected);
        input
            .subscriber
            .state
            .mirror(&[
                Mirror {
                    name: "carState",
                    event: Some(&car_bytes),
                    valid: true,
                    alive: car_alive,
                    receive_time: 1.0,
                    log_mono_time: 1_000_000_000,
                },
                Mirror {
                    name: "carrotMan",
                    event: Some(&man_bytes),
                    valid: true,
                    alive: true,
                    receive_time: 1.0,
                    log_mono_time: 1_000_000_000,
                },
                Mirror {
                    name: "carrotNavi",
                    event: Some(&navi_bytes),
                    valid: true,
                    alive: true,
                    receive_time: 1.0,
                    log_mono_time: 1_000_000_000,
                },
            ])
            .unwrap();
        let mut state = ClusterUiState::default();
        input.hud(&mut state, 1.0).unwrap();
        state.vehicle_navi_junction_badge
    }

    #[test]
    fn fork_preview_formats_main_fork_and_nav_badges() {
        assert_eq!(
            format_vehicle_navi_fork_preview(2, 2000.0, false),
            "FORK 2.0km"
        );
        assert_eq!(
            format_vehicle_navi_fork_preview(2, 383.0, true),
            "NAV -> 383m"
        );
        assert_eq!(
            format_vehicle_navi_fork_preview(1, 383.0, true),
            "<- NAV 383m"
        );
        assert_eq!(
            format_vehicle_navi_fork_preview(3, 381.0, true),
            "MAIN 381m"
        );
        assert_eq!(format_vehicle_navi_fork_preview(3, 381.0, false), "");
        assert_eq!(format_vehicle_navi_fork_preview(1, 0.2, false), "FORK 1m");
        assert_eq!(
            format_vehicle_navi_fork_preview(2, 1000.0, false),
            "FORK 1.0km"
        );
        assert_eq!(format_vehicle_navi_fork_preview(2, 0.0, false), "");
        assert_eq!(format_vehicle_navi_fork_preview(2, 2000.5, false), "");
        assert_eq!(format_vehicle_navi_fork_preview(0, 500.0, true), "");
    }

    #[test]
    fn hud_falls_back_to_fork_preview_and_respects_priority_and_gates() {
        let empty_man = ManCase {
            remote: "",
            external_route_active: false,
            junction_type: 0,
            junction_side: 0,
            junction_distance: 0,
        };
        let fork = ForkPreviewCase {
            can_valid: true,
            side: 2,
            distance: 2000.0,
            guidance_matches: false,
        };
        assert_eq!(hud_badge(fork, true, empty_man, false), "FORK 2.0km");

        let mainline = ForkPreviewCase {
            can_valid: true,
            side: 3,
            distance: 380.0,
            guidance_matches: true,
        };
        assert_eq!(hud_badge(mainline, true, empty_man, false), "MAIN 380m");

        // Explicit carrotMan junction badge stays ahead of fork preview fallback.
        let merge_man = ManCase {
            junction_type: 2,
            junction_distance: 150,
            ..empty_man
        };
        assert_eq!(hud_badge(mainline, true, merge_man, false), "MERGE 150m");

        // External navigation, external route, invalid CAN, or stale carState suppress preview.
        assert_eq!(hud_badge(fork, true, empty_man, true), "");
        assert_eq!(
            hud_badge(
                fork,
                true,
                ManCase {
                    remote: "external",
                    ..empty_man
                },
                false,
            ),
            ""
        );
        assert_eq!(
            hud_badge(
                mainline,
                true,
                ManCase {
                    external_route_active: true,
                    ..empty_man
                },
                false,
            ),
            ""
        );
        assert_eq!(hud_badge(fork, false, empty_man, false), "");
        assert_eq!(
            hud_badge(
                ForkPreviewCase {
                    can_valid: false,
                    ..fork
                },
                true,
                empty_man,
                false,
            ),
            ""
        );
    }
}
