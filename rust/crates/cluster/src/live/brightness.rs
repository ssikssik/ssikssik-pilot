use super::{Error, Input};
use openpilot_cereal::log_capnp::event;

impl Input {
    /// Sample only while the car service is healthy. Invalid/absent levels reset
    /// both the brightness filter and the pending day/night transition.
    pub(crate) fn ambient_light(&mut self, now: f64) -> Result<Option<(i64, bool)>, Error> {
        let topic = self.subscriber.state.topic("carState")?;
        let sensor = if topic.alive && topic.valid {
            match topic.event()?.which()? {
                event::CarState(data) => {
                    let data = data?;
                    Some((
                        data.get_stock_ambient_level(),
                        data.get_stock_ambient_dark(),
                    ))
                }
                _ => None,
            }
        } else {
            None
        };
        Ok(self.ambient.sample(sensor, now))
    }

    #[cfg(feature = "device")]
    pub(crate) fn automatic_brightness(
        &mut self,
        policy: crate::lighting::Lighting,
        fallback: i32,
        now: f64,
    ) -> Result<i64, Error> {
        if self.onroad_state()? == Some(false) {
            return Ok(0);
        }
        let ambient = if policy.vehicle_brightness {
            self.ambient_light(now)?
        } else {
            None
        };
        let device = if ambient.is_none() {
            self.brightness()?
        } else {
            None
        };
        Ok(policy.brightness(ambient, Some(device.unwrap_or(fallback))))
    }

    /// # Errors
    /// Returns a malformed device event or subscription-state failure.
    pub fn brightness(&self) -> Result<Option<i32>, Error> {
        let device = self.subscriber.state.topic("deviceState")?;
        if !device.alive || !device.valid {
            return Ok(None);
        }
        match device.event()?.which()? {
            event::DeviceState(data) => {
                let percent = i32::from(data?.get_screen_brightness_percent());
                Ok((0..=100).contains(&percent).then_some(percent))
            }
            _ => Ok(None),
        }
    }
}

#[cfg(all(test, feature = "device"))]
mod tests {
    use super::*;
    use crate::lighting::Lighting;
    use capnp::{message::Builder, serialize};
    use openpilot_messaging::state::Mirror;

    fn feed(
        input: &mut Input,
        name: &str,
        valid: bool,
        alive: bool,
        fill: impl FnOnce(event::Builder<'_>),
    ) {
        let mut message = Builder::new_default();
        let mut root = message.init_root::<event::Builder<'_>>();
        root.set_valid(valid);
        fill(root);
        input
            .subscriber
            .state
            .mirror(&[Mirror {
                name,
                event: Some(&serialize::write_message_to_words(&message)),
                valid,
                alive,
                receive_time: 1.0,
                log_mono_time: 1_000_000_000,
            }])
            .unwrap();
    }

    fn device(input: &mut Input, percent: i8, started: bool, valid: bool) {
        feed(input, "deviceState", valid, true, |event| {
            let mut data = event.init_device_state();
            data.set_started(started);
            data.set_screen_brightness_percent(percent);
        });
    }

    fn car(input: &mut Input, level: u16, dark: bool, alive: bool) {
        feed(input, "carState", true, alive, |event| {
            let mut data = event.init_car_state();
            data.set_stock_ambient_level(level);
            data.set_stock_ambient_dark(dark);
        });
    }

    #[test]
    fn device_mode_ignores_camera_and_offroad_wins_over_automatic_minimum() {
        let mut input = Input::detached(0.0).unwrap();
        let policy = Lighting {
            minimum: 10,
            maximum: 90,
            ..Lighting::default()
        };
        feed(&mut input, "wideRoadCameraState", true, true, |event| {
            event
                .init_wide_road_camera_state()
                .set_exposure_val_percent(0.0);
        });
        car(&mut input, 500, false, true);
        for (percent, started, valid, expected) in [
            (42, true, true, 42),
            (0, true, true, 10),
            (101, true, true, 54),
            (-1, true, true, 54),
            (42, true, false, 54),
            (42, false, true, 0),
        ] {
            device(&mut input, percent, started, valid);
            assert_eq!(
                input.automatic_brightness(policy, 54, 1.0).unwrap(),
                expected
            );
        }
    }

    #[test]
    fn vehicle_mode_filters_dark_and_falls_back_without_rescaling_last_output() {
        let mut input = Input::detached(0.0).unwrap();
        let policy = Lighting {
            vehicle_brightness: true,
            minimum: 1,
            maximum: 100,
            scale: 150,
            ..Lighting::default()
        };
        device(&mut input, 24, true, true);
        car(&mut input, 256, false, true);
        assert_eq!(input.automatic_brightness(policy, 30, 0.0).unwrap(), 45);
        car(&mut input, 256, true, true);
        for t in [0.5, 1.5, 2.4] {
            assert_eq!(input.ambient_light(t).unwrap(), Some((30, false)));
        }
        assert_eq!(input.ambient_light(2.5).unwrap(), Some((30, true)));
        car(&mut input, 256, true, false);
        assert_eq!(input.automatic_brightness(policy, 45, 2.6).unwrap(), 24);
        car(&mut input, 1023, true, true);
        device(&mut input, 12, true, false);
        assert_eq!(input.automatic_brightness(policy, 45, 2.7).unwrap(), 45);
        car(&mut input, 500, false, true);
        assert_eq!(input.ambient_light(2.8).unwrap(), Some((100, false)));
        device(&mut input, 50, false, true);
        assert_eq!(input.automatic_brightness(policy, 45, 2.9).unwrap(), 0);
    }
}
