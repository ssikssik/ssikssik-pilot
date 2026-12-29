mod decode;
mod publication;
use crate::{controller::Options, math::maximum, Error};
use capnp::{message::ReaderOptions, serialize};
pub use decode::{display_points, model, points, yaw};
use openpilot_cereal::car_capnp::car_params;
pub use publication::publication;

pub fn configuration(bytes: &[u8], radar_mode: i32, corner_mode: i32) -> Result<Options, Error> {
    let message = serialize::read_message(bytes, ReaderOptions::new())?;
    let cp = message.get_root::<car_params::Reader<'_>>()?;
    let brand = cp.get_brand()?.to_str()?;
    let fingerprint = cp.get_car_fingerprint()?.to_str()?;
    Ok(Options {
        ev4: openpilot_drive_profiles::drive_profile(fingerprint).lane_clear_s > 0.,
        ev4_corner: brand == "hyundai"
            && fingerprint == "KIA_EV4"
            && corner_mode > 0
            && cp.get_ext_flags() & 4096 != 0,
        prefer_corner_radar: brand == "hyundai"
            && corner_mode > 0
            && cp.get_ext_flags() & (4096 | 8192 | 16384) != 0,
        enable_radar_tracks: if brand == "hyundai" {
            radar_mode
        } else if cp.get_radar_unavailable() {
            -2
        } else {
            1
        },
        front_radar_measurement_delay_s: if brand == "volkswagen" && cp.get_flags() & 16 != 0 {
            0.
        } else {
            maximum(0., f64::from(cp.get_radar_delay()))
        },
        production_live_tracks: true,
        ..Options::default()
    })
}

/// Bosch and EV4 subscriptions consume both conflated 20Hz streams so their
/// drifting clocks cannot discard alternating radar publications. Model updates
/// remain the sole controller/publication trigger.
pub fn subscriptions(
    bytes: &[u8],
    radar_mode: i32,
) -> Result<openpilot_messaging::state::Options, Error> {
    let message = serialize::read_message(bytes, ReaderOptions::new())?;
    let cp = message.get_root::<car_params::Reader<'_>>()?;
    let mut options = crate::daemon::options();
    if cp.get_brand()?.to_str()? == "hyundai"
        && radar_mode > 0
        && (cp.get_ext_flags() & (1 << 17) != 0
            || (!cp.get_radar_unavailable()
                && openpilot_drive_profiles::drive_profile(cp.get_car_fingerprint()?.to_str()?)
                    .poll_live_tracks))
    {
        options.poll =
            openpilot_messaging::state::Poll::Many(vec!["modelV2".into(), "liveTracks".into()]);
    }
    Ok(options)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::daemon::{Radar, SERVICES};
    use capnp::{message::Builder, serialize::write_message_to_words};
    use openpilot_cereal::log_capnp::event;
    use openpilot_messaging::state::State;

    fn state(fingerprint: &str, mode: i32, unavailable: bool, flags: u32) -> State {
        let mut message = Builder::new_default();
        let mut cp = message.init_root::<car_params::Builder>();
        cp.set_brand("hyundai");
        cp.set_car_fingerprint(fingerprint);
        cp.set_radar_unavailable(unavailable);
        cp.set_ext_flags(flags);
        let options = subscriptions(&write_message_to_words(&message), mode).unwrap();
        State::new(&SERVICES, options).unwrap()
    }

    #[test]
    fn ev4_dual_poll_requires_registered_available_radar_and_tracks_mode() {
        for (id, mode, unavailable, flags, dual) in [
            ("KIA_EV4", 3, false, 0, true),
            ("KIA_EV4", 0, false, 0, false),
            ("KIA_EV4", 3, true, 0, false),
            ("KIA_EV6", 3, false, 0, false),
            ("GENESIS_GV80", 3, false, 0, false),
            ("OTHER", 1, false, 1 << 17, true),
        ] {
            let s = state(id, mode, unavailable, flags);
            assert!(s.topic("modelV2").unwrap().polled);
            let live = s.topic("liveTracks").unwrap();
            assert_eq!(live.polled, dual);
            assert!((live.tracker.min_frequency - 11.2).abs() < 1e-6);
        }
    }

    #[test]
    fn independent_track_wakes_never_publish_or_hide_a_real_dropout() {
        let mut s = state("KIA_EV4", 3, false, 0);
        let mut radar = Radar::new(Options::default());
        for index in 0..60 {
            let now = 1_000_000_000u64 + index * 50_000_000;
            let mut m = Builder::new_default();
            let mut root = m.init_root::<event::Builder>();
            root.set_log_mono_time(now);
            root.set_valid(index != 50);
            root.init_live_tracks();
            s.update(now as f64 * 1e-9, &[write_message_to_words(&m)])
                .unwrap();
            assert!(radar.process(&s, now).unwrap().is_none());
            if index > 0 {
                assert!(s.topic("liveTracks").unwrap().frequency_ok);
            }
            assert_eq!(s.topic("liveTracks").unwrap().valid, index != 50);
        }
        s.update(4.5, &[]).unwrap();
        assert!(!s.topic("liveTracks").unwrap().alive);
        assert!(!s.all_checks(&SERVICES).unwrap());
    }
}
