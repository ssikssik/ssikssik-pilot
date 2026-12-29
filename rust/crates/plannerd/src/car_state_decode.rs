use crate::car_state::CarState;
use openpilot_cereal::car_capnp::car_state;

pub fn is_forward_gear(gear: Result<car_state::GearShifter, capnp::NotInSchema>) -> bool {
    use car_state::GearShifter as G;
    matches!(
        gear,
        Ok(G::Drive | G::Sport | G::Low | G::Brake | G::Eco | G::Manumatic)
    )
}

pub fn state(value: car_state::Reader<'_>) -> CarState {
    CarState {
        v_ego: f64::from(value.get_v_ego()),
        a_ego: f64::from(value.get_a_ego()),
        v_ego_cluster: f64::from(value.get_v_ego_cluster()),
        v_clu_ratio: f64::from(value.get_v_clu_ratio()),
        gas_pressed: value.get_gas_pressed(),
        brake_pressed: value.get_brake_pressed(),
        standstill: value.get_standstill(),
        steering_angle_deg: f64::from(value.get_steering_angle_deg()),
        steering_torque: f64::from(value.get_steering_torque()),
        steering_pressed: value.get_steering_pressed(),
        left_blinker: value.get_left_blinker(),
        right_blinker: value.get_right_blinker(),
        left_blindspot: value.get_left_blindspot(),
        right_blindspot: value.get_right_blindspot(),
        soft_hold_active: i32::from(value.get_soft_hold_active()),
        paddle_stop_active: value.get_paddle_stop_active(),
        paddle_pause: value.get_paddle_pause(),
        regen_braking: value.get_regen_braking(),
        drive: value.get_gear_shifter() == Ok(car_state::GearShifter::Drive),
        carrot_cruise: i32::from(value.get_carrot_cruise()),
        use_lane_line_speed: f64::from(value.get_use_lane_line_speed()),
        v_cruise: f64::from(value.get_v_cruise()),
        v_cruise_cluster: f64::from(value.get_v_cruise_cluster()),
        parking_brake: value.get_parking_brake(),
        brake_hold_active: value.get_brake_hold_active(),
        can_valid: value.get_can_valid(),
        non_forward_gear: !is_forward_gear(value.get_gear_shifter()),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn forward_gear_accepts_only_forward_drive_modes() {
        use car_state::GearShifter as G;
        for gear in [G::Drive, G::Sport, G::Low, G::Brake, G::Eco, G::Manumatic] {
            assert!(is_forward_gear(Ok(gear)));
        }
        for gear in [G::Park, G::Reverse, G::Neutral, G::Unknown] {
            assert!(!is_forward_gear(Ok(gear)));
        }
        assert!(!is_forward_gear(Err(capnp::NotInSchema(u16::MAX))));
    }
}
