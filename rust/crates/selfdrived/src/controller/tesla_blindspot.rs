//! Independent Tesla indicator advisory. It never adds a control event.
use openpilot_cereal::car_capnp::car_state::{GearShifter, Reader};

pub(super) const ALERT_TYPE: &str = "teslaBlindspot/advisory";

pub(super) struct Advisory {
    pub mode: i32,
    pub mute_stopped: bool,
}

impl Advisory {
    pub fn indicated(&self, cs: Reader<'_>) -> bool {
        let left = cs.get_left_blinker();
        let right = cs.get_right_blinker();
        matches!(self.mode, 1 | 2)
            && cs.get_can_valid()
            && !cs.get_can_timeout()
            && !cs.get_vehicle_sensors_invalid()
            && cs.get_gear_shifter() == Ok(GearShifter::Drive)
            && left != right
            && ((left && cs.get_left_blindspot()) || (right && cs.get_right_blindspot()))
            && (!self.mute_stopped || (!cs.get_standstill() && cs.get_v_ego() >= 0.5))
    }

    pub fn ready(
        &self,
        now: f64,
        car: f64,
        device_ns: u64,
        control_ns: u64,
        started: bool,
        lat_active: bool,
    ) -> bool {
        started
            && (self.mode == 2 || (self.mode == 1 && lat_active))
            && car > 0.
            && device_ns != 0
            && control_ns != 0
            && (0. ..=0.2).contains(&(now - car))
            && (0. ..=2.).contains(&(now - device_ns as f64 * 1e-9))
            && (0. ..=0.2).contains(&(now - control_ns as f64 * 1e-9))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use openpilot_cereal::car_capnp::car_state;

    #[test]
    fn one_indicator_same_side_drive_and_healthy_inputs_only() {
        let mut message = capnp::message::Builder::new_default();
        let mut cs = message.init_root::<car_state::Builder<'_>>();
        let mut advisory = Advisory {
            mode: 2,
            mute_stopped: false,
        };
        cs.set_gear_shifter(GearShifter::Drive);
        cs.set_can_valid(true);
        cs.set_left_blinker(true);
        cs.set_right_blindspot(true);
        assert!(!advisory.indicated(cs.reborrow_as_reader()));
        cs.set_left_blindspot(true);
        assert!(advisory.indicated(cs.reborrow_as_reader()));
        cs.set_right_blinker(true);
        assert!(!advisory.indicated(cs.reborrow_as_reader()));
        cs.set_left_blinker(false);
        assert!(advisory.indicated(cs.reborrow_as_reader()));
        cs.set_gear_shifter(GearShifter::Reverse);
        assert!(!advisory.indicated(cs.reborrow_as_reader()));
        cs.set_gear_shifter(GearShifter::Drive);
        cs.set_can_valid(false);
        assert!(!advisory.indicated(cs.reborrow_as_reader()));
        cs.set_can_valid(true);
        cs.set_can_timeout(true);
        assert!(!advisory.indicated(cs.reborrow_as_reader()));
        cs.set_can_timeout(false);
        cs.set_vehicle_sensors_invalid(true);
        assert!(!advisory.indicated(cs.reborrow_as_reader()));
        cs.set_vehicle_sensors_invalid(false);
        advisory.mute_stopped = true;
        cs.set_v_ego(0.499);
        assert!(!advisory.indicated(cs.reborrow_as_reader()));
        cs.set_v_ego(0.5);
        assert!(advisory.indicated(cs.reborrow_as_reader()));
        cs.set_standstill(true);
        assert!(!advisory.indicated(cs.reborrow_as_reader()));
        advisory.mute_stopped = false;
        assert!(advisory.indicated(cs.reborrow_as_reader()));
    }

    #[test]
    fn modes_and_timestamps() {
        let mut advisory = Advisory {
            mode: 1,
            mute_stopped: false,
        };
        let t = 3_000_000_000;
        assert!(!advisory.ready(3., 3., t, t, true, false));
        assert!(advisory.ready(3., 3., t, t, true, true));
        advisory.mode = 2;
        assert!(advisory.ready(3., 3., t, t, true, false));
        assert!(!advisory.ready(3., 3., t, t, false, true));
        assert!(!advisory.ready(3., 2.799, t, t, true, true));
        assert!(!advisory.ready(3., 3.001, t, t, true, true));
        assert!(!advisory.ready(3., 3., t + 1, t, true, true));
        assert!(!advisory.ready(3., 3., t, t + 1, true, true));
        assert!(!advisory.ready(3., 3., 999_999_999, t, true, true));
        assert!(!advisory.ready(3., 3., t, 2_799_999_999, true, true));
        for mode in [0, 3, -1] {
            advisory.mode = mode;
            assert!(!advisory.ready(3., 3., t, t, true, true));
        }
    }
}
