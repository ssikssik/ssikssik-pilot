use crate::{
    config::Config,
    controller::{Command, Controls},
    inputs::{Inputs, Pose},
};

pub(crate) fn compute_safety_limited(
    config: &Config,
    input: &Inputs,
    command: &Command,
    previous_torque: Option<f32>,
) -> bool {
    if !command.lateral {
        return false;
    }
    if config.meb() {
        (f64::from(command.curvature) - input.output_curvature).abs() * input.car.speed.powi(2)
            > 0.1
    } else if config.angle {
        (f64::from(command.angle) - input.output_angle).abs() > 3.
    } else {
        let ref_torque = previous_torque.unwrap_or(command.torque);
        (f64::from(ref_torque) - input.output_torque).abs() > 1e-2
    }
}

impl Controls {
    pub fn update_pose(&mut self, input: &Inputs) {
        if let Some(calibration) = input.calibration {
            self.calibration = calibration;
        }
        if let Some(pose) = &input.pose {
            let rotation = openpilot_calibrationd::orientation::rotation(self.calibration);
            self.pose = Some(Pose {
                orientation: openpilot_calibrationd::orientation::compose(
                    pose.orientation,
                    self.calibration,
                ),
                angular: std::array::from_fn(|i| {
                    rotation[0][i] * pose.angular[0]
                        + rotation[1][i] * pose.angular[1]
                        + rotation[2][i] * pose.angular[2]
                }),
            });
        }
    }
    pub fn feedback(&mut self, input: &Inputs, command: &Command) {
        self.safety_limited =
            compute_safety_limited(&self.config, input, command, self.last_published_torque);
        self.last_published_torque = command.lateral.then_some(command.torque);
    }
}

#[cfg(test)]
mod tests {
    use super::compute_safety_limited;
    use crate::{config::Config, controller::Command, inputs::Inputs, lateral::Log};
    use openpilot_cereal::car_capnp::car_params;

    fn make_config(brand: &str, angle: bool) -> Config {
        let mut message = capnp::message::Builder::new_default();
        let mut cp = message.init_root::<car_params::Builder<'_>>();
        cp.set_brand(brand);
        cp.set_car_fingerprint(if brand == "volkswagen" {
            "VOLKSWAGEN_ID4"
        } else {
            "KIA_EV4"
        });
        if angle {
            cp.set_steer_control_type(car_params::SteerControlType::Angle);
        } else {
            cp.set_steer_control_type(car_params::SteerControlType::Torque);
        }
        if brand == "volkswagen" {
            cp.set_flags(1 << 4); // VW MEB
        }
        let words = capnp::serialize::write_message_to_words(&message);
        Config::decode(&words).unwrap()
    }

    fn base_command(lateral: bool, torque: f32, angle: f32, curvature: f32) -> Command {
        Command {
            enabled: false,
            lateral,
            longitudinal: false,
            parallax_active: false,
            left: false,
            right: false,
            assistant_id: String::new(),
            accel: 0.,
            target: 0.,
            jerk: 0.,
            curvature,
            torque,
            angle,
            log: Log::default(),
            errors: Vec::new(),
        }
    }

    #[test]
    fn always_lateral_updates_safety_limited_when_selfdrive_inactive() {
        let config = make_config("hyundai", false);
        for (cmd_torque, out_torque, expected) in [
            (0.50_f32, 0.40_f64, true),
            (-0.30, -0.25, true),
            (0.50, 0.495, false),
            (0.50, 0.50, false),
        ] {
            let mut input = Inputs::default();
            input.selfdrive.active = false;
            input.output_torque = out_torque;
            let cmd = base_command(true, cmd_torque, 0., 0.);
            assert_eq!(compute_safety_limited(&config, &input, &cmd, None), expected);
        }
    }

    #[test]
    fn lat_inactive_clears_stale_safety_limited_regardless_of_selfdrive_active() {
        let config = make_config("hyundai", false);
        for sd_active in [false, true] {
            let mut input = Inputs::default();
            input.selfdrive.active = sd_active;
            input.output_torque = 0.20;
            let active_cmd = base_command(true, 0.80, 0., 0.);
            assert!(compute_safety_limited(&config, &input, &active_cmd, None));

            let inactive_cmd = base_command(false, 0.80, 0., 0.);
            assert!(!compute_safety_limited(&config, &input, &inactive_cmd, None));
        }
    }

    #[test]
    fn angle_and_meb_modes_track_and_clear_safety_limited_on_lateral() {
        let angle_config = make_config("hyundai", true);
        let mut input = Inputs::default();
        input.selfdrive.active = false;
        input.output_angle = 1.0;
        assert!(compute_safety_limited(
            &angle_config,
            &input,
            &base_command(true, 0., 5.0, 0.),
            None
        ));
        assert!(!compute_safety_limited(
            &angle_config,
            &input,
            &base_command(false, 0., 5.0, 0.),
            None
        ));

        let meb_config = make_config("volkswagen", true);
        let mut meb_input = Inputs::default();
        meb_input.selfdrive.active = false;
        meb_input.car.speed = 20.0;
        meb_input.output_curvature = 0.001;
        assert!(compute_safety_limited(
            &meb_config,
            &meb_input,
            &base_command(true, 0., 0., 0.002),
            None
        ));
        assert!(!compute_safety_limited(
            &meb_config,
            &meb_input,
            &base_command(false, 0., 0., 0.002),
            None
        ));
    }

    #[test]
    fn safety_limited_compares_against_previous_published_torque() {
        let config = make_config("hyundai", false);
        let mut input = Inputs::default();
        input.output_torque = 0.20;
        // Current command jumped to 0.217, but carOutput reflects previous 0.20 command.
        assert!(!compute_safety_limited(
            &config,
            &input,
            &base_command(true, 0.217, 0., 0.),
            Some(0.20),
        ));
        // Previous 0.217 command limited to 0.18 in carOutput must be detected.
        input.output_torque = 0.18;
        assert!(compute_safety_limited(
            &config,
            &input,
            &base_command(true, 0.230, 0., 0.),
            Some(0.217),
        ));
    }
}
