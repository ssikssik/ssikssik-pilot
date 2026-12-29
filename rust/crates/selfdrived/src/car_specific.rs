//! Native policy port of openpilot/selfdrive/car/car_specific.py (CarSpecificEvents).
//! MockCarState's GPS selection is a separate runtime responsibility.
mod brands;
mod common;
mod input;
pub use common::CommonOptions;

use crate::callbacks::{AlertParams, NativeParams};
use crate::events::Catalog;
pub use input::{
    Brand, Button, ButtonType, CarControl, CarInputs, CarParams, CarState, CruiseState,
    GearShifter, InputError, NetworkLocation,
};
use openpilot_cereal::log_capnp::onroad_event::EventName;
use serde::Serialize;
use std::collections::VecDeque;

pub const HYUNDAI_PREV_BUTTON_SAMPLES: usize = 8;
pub const BLUETOOTH_CANCEL: i16 = -3;
const PARK_SHUTDOWN_HOLD_FRAMES: i64 = 100; // 1 s at DT_CTRL = 10 ms
pub const MAX_CTRL_SPEED: f64 = (145.0 + 4.0) * (1.0 / 3.6);
pub const VW_DEFAULT_MIN_STEER_SPEED: f64 = 0.4;

/// Ordered synchronous effects; reads/writes use the original Params bool semantics.
pub trait CarSpecificParams {
    type Error;
    fn get_bool(&mut self, key: &str) -> Result<bool, Self::Error>;
    fn put_bool(&mut self, key: &str, value: bool) -> Result<(), Self::Error>;
}

impl CarSpecificParams for NativeParams<'_> {
    type Error = crate::callbacks::Error;

    fn get_bool(&mut self, key: &str) -> Result<bool, Self::Error> {
        self.boolean(key)
    }

    fn put_bool(&mut self, key: &str, value: bool) -> Result<(), Self::Error> {
        match self.params.put_bool(key, value) {
            Ok(()) | Err(openpilot_params::Error::Io(_)) => Ok(()),
            Err(error) => Err(error.into()),
        }
    }
}

#[derive(Debug, thiserror::Error)]
pub enum Error<E> {
    #[error("CarSpecificEvents Params effect failed: {0}")]
    Parameter(E),
    #[error("CarSpecificEvents counter exhausted its native range")]
    CounterOverflow,
}

#[derive(Serialize)]
pub struct CarSpecificEvents {
    #[serde(rename = "CP")]
    cp: CarParams,
    #[serde(skip)]
    require_drive_gear: bool,
    steering_unpressed: u64,
    low_speed_alert: bool,
    no_steer_warning: bool,
    silent_steer_warning: u64,
    cruise_buttons: VecDeque<bool>,
    do_shutdown: bool,
    park_cancel_frames: i64,
    frame: u64,
    mute_door: bool,
    mute_seatbelt: bool,
    #[serde(rename = "vCruise_prev")]
    v_cruise_prev: f64,
    #[serde(rename = "carrotCruise_prev")]
    carrot_cruise_prev: i16,
    tesla_lkas_button_prev: bool,
    tesla_standstill_steer_fault_frames: u64,
}

impl CarSpecificEvents {
    pub(crate) fn for_vehicle(cp: CarParams, fingerprint: &str) -> Self {
        Self {
            require_drive_gear: openpilot_drive_profiles::drive_profile(fingerprint)
                .require_drive_gear,
            ..Self::new(cp)
        }
    }

    pub fn new(cp: CarParams) -> Self {
        Self {
            cp,
            require_drive_gear: false,
            steering_unpressed: 0,
            low_speed_alert: false,
            no_steer_warning: false,
            silent_steer_warning: 1,
            cruise_buttons: VecDeque::with_capacity(HYUNDAI_PREV_BUTTON_SAMPLES),
            do_shutdown: false,
            park_cancel_frames: -1,
            frame: 0,
            mute_door: false,
            mute_seatbelt: false,
            v_cruise_prev: 250.0,
            carrot_cruise_prev: 0,
            tesla_lkas_button_prev: false,
            tesla_standstill_steer_fault_frames: 0,
        }
    }

    pub fn update<P: CarSpecificParams>(
        &mut self,
        input: &CarInputs,
        params: &mut P,
        catalog: &Catalog,
    ) -> Result<Vec<EventName>, Error<P::Error>> {
        self.frame = self.frame.checked_add(1).ok_or(Error::CounterOverflow)?;
        self.update_params(params)?;
        let mut events = self.brand_events(input, params, catalog)?;
        let cs = &input.current;
        match &self.cp.brand {
            Brand::Tesla => {
                for button in &cs.button_events {
                    if button.kind == ButtonType::Lkas {
                        if button.pressed && !self.tesla_lkas_button_prev {
                            let value = !params
                                .get_bool("AlwaysLateral")
                                .map_err(Error::Parameter)?;
                            params
                                .put_bool("AlwaysLateral", value)
                                .map_err(Error::Parameter)?;
                        }
                        self.tesla_lkas_button_prev = button.pressed;
                    }
                }
            }
            Brand::Body
            | Brand::Mock
            | Brand::Ford
            | Brand::Nissan
            | Brand::Chrysler
            | Brand::Honda
            | Brand::Toyota
            | Brand::Gm
            | Brand::Volkswagen
            | Brand::Hyundai
            | Brand::Other(_) => {}
        }
        if input.control.enabled && self.v_cruise_prev == 0.0 && cs.v_cruise > 0.0 {
            events.push(EventName::AudioPrompt);
        }
        if self.carrot_cruise_prev != cs.carrot_cruise {
            events.push(EventName::AudioPrompt);
        }
        self.carrot_cruise_prev = cs.carrot_cruise;
        self.v_cruise_prev = cs.v_cruise;
        events.sort_by_key(|event| u16::from(*event));
        Ok(events)
    }

    pub fn update_params<P: CarSpecificParams>(
        &mut self,
        params: &mut P,
    ) -> Result<(), Error<P::Error>> {
        if self.frame.is_multiple_of(100) {
            self.mute_seatbelt = params.get_bool("MuteSeatbelt").map_err(Error::Parameter)?;
            self.mute_door = params.get_bool("MuteDoor").map_err(Error::Parameter)?;
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::state::EventType;
    use std::collections::BTreeMap;

    #[derive(Default)]
    struct MockParams {
        values: BTreeMap<String, bool>,
        writes: Vec<(String, bool)>,
    }

    impl CarSpecificParams for MockParams {
        type Error = ();

        fn get_bool(&mut self, key: &str) -> Result<bool, Self::Error> {
            Ok(*self.values.get(key).unwrap_or(&false))
        }

        fn put_bool(&mut self, key: &str, value: bool) -> Result<(), Self::Error> {
            self.values.insert(key.to_owned(), value);
            self.writes.push((key.to_owned(), value));
            Ok(())
        }
    }

    fn base_cp(brand: Brand, pcm_cruise: bool) -> CarParams {
        CarParams {
            brand,
            min_steer_speed: 0.0,
            min_enable_speed: 0.0,
            pcm_cruise,
            openpilot_longitudinal_control: !pcm_cruise,
            network_location: NetworkLocation::FwdCamera,
        }
    }

    fn base_cs() -> CarState {
        CarState {
            v_ego: 15.0,
            v_cruise: 25.0,
            carrot_cruise: 0,
            door_open: false,
            seatbelt_unlatched: false,
            gear_shifter: GearShifter::Drive,
            cruise_state: CruiseState {
                enabled: true,
                available: true,
                standstill: false,
                non_adaptive: false,
            },
            esp_disabled: false,
            esp_active: false,
            stock_fcw: false,
            stock_aeb: false,
            brake_hold_active: false,
            parking_brake: false,
            acc_faulted: false,
            steering_pressed: false,
            brake_pressed: false,
            brake: 0.0,
            standstill: false,
            gas_pressed: false,
            vehicle_sensors_invalid: false,
            invalid_lkas_setting: false,
            low_speed_alert: false,
            button_enable: false,
            activate_cruise: 0,
            button_events: Vec::new(),
            steer_fault_temporary: false,
            steer_fault_permanent: false,
            soft_hold_active: 0,
        }
    }

    fn inputs(current: CarState, previous: CarState) -> CarInputs {
        CarInputs {
            current,
            previous,
            control: CarControl {
                enabled: true,
                accel: 0.0,
            },
        }
    }

    #[test]
    fn door_and_seatbelt_respect_mute_params_refresh() {
        let catalog = Catalog::load(false).unwrap();
        let mut params = MockParams::default();
        let mut car = CarSpecificEvents::new(base_cp(Brand::Toyota, true));
        let mut cs = base_cs();
        cs.door_open = true;
        cs.seatbelt_unlatched = true;
        let events = car
            .update(&inputs(cs.clone(), cs.clone()), &mut params, &catalog)
            .unwrap();
        assert!(events.contains(&EventName::DoorOpen));
        assert!(events.contains(&EventName::SeatbeltNotLatched));

        params.values.insert("MuteDoor".into(), true);
        params.values.insert("MuteSeatbelt".into(), true);
        // Frames 2..=99 do not refresh mute params yet; frame 100 refreshes them.
        let mut last = Vec::new();
        for frame in 2..=100 {
            last = car
                .update(&inputs(cs.clone(), cs.clone()), &mut params, &catalog)
                .unwrap();
            if frame < 100 {
                assert!(last.contains(&EventName::DoorOpen));
                assert!(last.contains(&EventName::SeatbeltNotLatched));
            }
        }
        assert!(!last.contains(&EventName::DoorOpen));
        assert!(!last.contains(&EventName::SeatbeltNotLatched));

        // Unmuting takes effect on the next 100-frame boundary.
        params.values.insert("MuteDoor".into(), false);
        params.values.insert("MuteSeatbelt".into(), false);
        for _ in 101..=200 {
            last = car
                .update(&inputs(cs.clone(), cs.clone()), &mut params, &catalog)
                .unwrap();
        }
        assert!(last.contains(&EventName::DoorOpen));
        assert!(last.contains(&EventName::SeatbeltNotLatched));
    }

    #[test]
    fn strict_gear_matches_output_gate_without_reclassifying_reverse() {
        let catalog = Catalog::load(false).unwrap();
        for model in ["KIA_EV4", "KIA_EV6", ""] {
            let mut car = CarSpecificEvents::for_vehicle(base_cp(Brand::Hyundai, false), model);
            for gear in [
                GearShifter::Unknown,
                GearShifter::Sport,
                GearShifter::Manumatic,
                GearShifter::Reverse,
                GearShifter::Park,
                GearShifter::Neutral,
                GearShifter::Drive,
            ] {
                let mut cs = base_cs();
                cs.gear_shifter = gear;
                let mut params = MockParams::default();
                let ev = car
                    .update(&inputs(cs, base_cs()), &mut params, &catalog)
                    .unwrap();
                let wrong = matches!(gear, GearShifter::Park | GearShifter::Neutral)
                    || (model == "KIA_EV4"
                        && !matches!(gear, GearShifter::Drive | GearShifter::Reverse));
                assert_eq!(ev.contains(&EventName::WrongGear), wrong);
                assert_eq!(
                    ev.contains(&EventName::ReverseGear),
                    gear == GearShifter::Reverse
                );
            }
        }
    }

    #[test]
    fn gear_events_and_device_categories_match_tici_and_mici() {
        for mici in [false, true] {
            let catalog = Catalog::load(mici).unwrap();
            let mut params = MockParams::default();
            let mut car = CarSpecificEvents::new(base_cp(Brand::Toyota, true));
            for (gear, expected_event) in [
                (GearShifter::Park, EventName::WrongGear),
                (GearShifter::Neutral, EventName::WrongGear),
                (GearShifter::Reverse, EventName::ReverseGear),
            ] {
                let mut cs = base_cs();
                cs.gear_shifter = gear;
                let events = car
                    .update(&inputs(cs.clone(), base_cs()), &mut params, &catalog)
                    .unwrap();
                assert!(events.contains(&expected_event), "mici={mici} gear={gear:?}");
                let categories: Vec<_> = catalog
                    .get(expected_event)
                    .unwrap()
                    .definitions
                    .iter()
                    .map(|d| d.category)
                    .collect();
                match expected_event {
                    EventName::WrongGear => {
                        assert_eq!(categories, vec![EventType::UserDisable, EventType::NoEntry]);
                    }
                    EventName::ReverseGear => {
                        let expected_disable = if mici {
                            EventType::UserDisable
                        } else {
                            EventType::SoftDisable
                        };
                        assert_eq!(
                            categories,
                            vec![EventType::Permanent, expected_disable, EventType::NoEntry],
                            "mici={mici}"
                        );
                    }
                    _ => unreachable!(),
                }
            }
        }
    }

    #[test]
    fn overrides_pre_enable_standstill_and_cruise_cancel_events() {
        let catalog = Catalog::load(false).unwrap();
        let mut params = MockParams::default();
        let mut car = CarSpecificEvents::new(base_cp(Brand::Toyota, true));

        let mut cs = base_cs();
        cs.steering_pressed = true;
        cs.gas_pressed = true;
        cs.brake_pressed = true;
        cs.standstill = true;
        let events = car
            .update(&inputs(cs.clone(), base_cs()), &mut params, &catalog)
            .unwrap();
        assert!(events.contains(&EventName::SteerOverride));
        assert!(events.contains(&EventName::GasPressedOverride));
        assert!(events.contains(&EventName::PreEnableStandstill));

        // Brake while moving must not emit PreEnableStandstill.
        cs.standstill = false;
        let events = car
            .update(&inputs(cs, base_cs()), &mut params, &catalog)
            .unwrap();
        assert!(!events.contains(&EventName::PreEnableStandstill));

        // ACC cancel triggers ButtonCancel immediately but only a park hold shuts down,
        // !cruiseState.available emits WrongCarMode, !cruiseState.enabled emits PcmDisable.
        let mut cs = base_cs();
        cs.gear_shifter = GearShifter::Park;
        cs.cruise_state.available = false;
        cs.cruise_state.enabled = false;
        cs.button_events.push(Button {
            kind: ButtonType::Cancel,
            pressed: true,
        });
        let events = car
            .update(&inputs(cs.clone(), base_cs()), &mut params, &catalog)
            .unwrap();
        assert!(events.contains(&EventName::ButtonCancel));
        assert!(events.contains(&EventName::WrongCarMode));
        assert!(events.contains(&EventName::PcmDisable));
        cs.button_events.clear();
        let held = inputs(cs.clone(), cs);
        for _ in 1..99 {
            car.update(&held, &mut params, &catalog).unwrap();
        }
        assert!(params.writes.is_empty());
        car.update(&held, &mut params, &catalog).unwrap();
        assert_eq!(params.writes, vec![("DoShutdown".into(), true)]);
        for _ in 0..150 {
            car.update(&held, &mut params, &catalog).unwrap();
        }
        assert_eq!(params.writes.len(), 1);
    }

    #[test]
    fn park_shutdown_requires_a_continuous_cancel_hold_started_in_park() {
        let catalog = Catalog::load(false).unwrap();
        for (press_gear, interrupt_gear, release, pcm) in [
            (GearShifter::Park, GearShifter::Park, true, false),
            (GearShifter::Drive, GearShifter::Park, false, false),
            (GearShifter::Park, GearShifter::Drive, false, false),
            (GearShifter::Park, GearShifter::Park, false, true),
        ] {
            let mut car = CarSpecificEvents::new(base_cp(Brand::Hyundai, pcm));
            let mut params = MockParams::default();
            for frame in 0..250 {
                let mut cs = base_cs();
                cs.gear_shifter = match frame {
                    0 => press_gear,
                    50 => interrupt_gear,
                    _ => GearShifter::Park,
                };
                if frame == 0 || (frame == 50 && release) {
                    cs.button_events.push(Button {
                        kind: ButtonType::Cancel,
                        pressed: frame == 0,
                    });
                }
                let events = car
                    .update(&inputs(cs, base_cs()), &mut params, &catalog)
                    .unwrap();
                if frame == 0 || (frame == 50 && release) {
                    assert_eq!(events.contains(&EventName::ButtonCancel), !pcm);
                }
            }
            assert!(params.writes.is_empty());
        }
    }

    #[test]
    fn steer_fault_temporary_debounces_silent_audible_and_tesla_standstill() {
        let catalog = Catalog::load(false).unwrap();
        let mut params = MockParams::default();

        // Non-Tesla: after >= 150 unpressed healthy frames, fault emits SteerTempUnavailable immediately.
        let mut car = CarSpecificEvents::new(base_cp(Brand::Toyota, true));
        let healthy = base_cs();
        for _ in 0..150 {
            car.update(&inputs(healthy.clone(), healthy.clone()), &mut params, &catalog)
                .unwrap();
        }
        let mut fault = base_cs();
        fault.steer_fault_temporary = true;
        let events = car
            .update(&inputs(fault.clone(), healthy.clone()), &mut params, &catalog)
            .unwrap();
        assert!(events.contains(&EventName::SteerTempUnavailable));

        // Non-Tesla with recent steering_pressed (steering_unpressed < 150):
        // silent_steer_warning debounces 20 frames before emitting SteerTempUnavailableSilent.
        let mut car = CarSpecificEvents::new(base_cp(Brand::Toyota, true));
        let mut pressed = base_cs();
        pressed.steering_pressed = true;
        car.update(&inputs(pressed.clone(), healthy.clone()), &mut params, &catalog)
            .unwrap();
        for frame in 1..=21 {
            let prev = if frame == 1 {
                pressed.clone()
            } else {
                fault.clone()
            };
            let events = car
                .update(&inputs(fault.clone(), prev), &mut params, &catalog)
                .unwrap();
            assert_eq!(
                events.contains(&EventName::SteerTempUnavailableSilent),
                frame == 21,
                "frame={frame}"
            );
            assert!(!events.contains(&EventName::SteerTempUnavailable));
        }

        // Tesla at standstill: transient fault is suppressed for < 200 frames, then enters silent debounce.
        let mut tesla = CarSpecificEvents::new(base_cp(Brand::Tesla, false));
        let mut standstill_fault = base_cs();
        standstill_fault.v_ego = 0.0;
        standstill_fault.standstill = true;
        standstill_fault.steer_fault_temporary = true;
        // First clear initial silent_steer_warning = 1 via one healthy frame.
        tesla
            .update(&inputs(healthy.clone(), healthy.clone()), &mut params, &catalog)
            .unwrap();
        for frame in 1..=220 {
            let prev = if frame == 1 {
                healthy.clone()
            } else {
                standstill_fault.clone()
            };
            let events = tesla
                .update(&inputs(standstill_fault.clone(), prev), &mut params, &catalog)
                .unwrap();
            assert_eq!(
                events.contains(&EventName::SteerTempUnavailableSilent),
                frame == 220,
                "tesla standstill frame={frame}"
            );
        }
    }

    #[test]
    fn tesla_lkas_button_toggles_always_lateral_on_rising_edge_without_clobbering_prev() {
        let catalog = Catalog::load(false).unwrap();
        let mut params = MockParams::default();
        params.values.insert("AlwaysLateral".into(), false);
        params.values.insert("ExperimentalMode".into(), false);
        params
            .values
            .insert("ExperimentalModeConfirmed".into(), false);

        let mut car = CarSpecificEvents::new(base_cp(Brand::Tesla, false));
        let prev = base_cs();

        // 1. Rising edge of Lkas toggles AlwaysLateral false -> true (even without ExperimentalModeConfirmed).
        let mut pressed = base_cs();
        pressed.button_events.push(Button {
            kind: ButtonType::Lkas,
            pressed: true,
        });
        car.update(&inputs(pressed.clone(), prev.clone()), &mut params, &catalog)
            .unwrap();
        assert_eq!(params.values.get("AlwaysLateral"), Some(&true));
        assert_eq!(params.writes, vec![("AlwaysLateral".into(), true)]);

        // 2. Frame with no Lkas button event must NOT clobber tesla_lkas_button_prev.
        let no_lkas = base_cs();
        car.update(&inputs(no_lkas.clone(), pressed.clone()), &mut params, &catalog)
            .unwrap();
        assert_eq!(params.writes.len(), 1);

        // 3. Repeated Lkas pressed without an intervening release must NOT re-toggle.
        car.update(&inputs(pressed.clone(), no_lkas.clone()), &mut params, &catalog)
            .unwrap();
        assert_eq!(params.values.get("AlwaysLateral"), Some(&true));
        assert_eq!(params.writes.len(), 1);

        // 4. Release clears tesla_lkas_button_prev without toggling.
        let mut released = base_cs();
        released.button_events.push(Button {
            kind: ButtonType::Lkas,
            pressed: false,
        });
        car.update(&inputs(released.clone(), pressed.clone()), &mut params, &catalog)
            .unwrap();
        assert_eq!(params.writes.len(), 1);

        // 5. Fresh rising edge toggles AlwaysLateral true -> false; ExperimentalMode untouched.
        car.update(&inputs(pressed, released), &mut params, &catalog)
            .unwrap();
        assert_eq!(params.values.get("AlwaysLateral"), Some(&false));
        assert_eq!(
            params.writes,
            vec![
                ("AlwaysLateral".into(), true),
                ("AlwaysLateral".into(), false),
            ]
        );
        assert_eq!(params.values.get("ExperimentalMode"), Some(&false));
    }
}
