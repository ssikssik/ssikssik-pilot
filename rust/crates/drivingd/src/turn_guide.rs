//! Bind the optional observer to the exact model publication and wide image.
//! The observer cannot replace a model action or renew an invalid publication.
use crate::{bus::Inputs, camera, clock, indicator};
use openpilot_cereal::{car_capnp::car_state, log_capnp::model_data_v2};
use openpilot_messaging::state::State;
use openpilot_modeld::{
    camera::{Captured, FrameMeta},
    turn_guide::{hipass::HiPassGuide, Image, Sample, TurnGuide},
};

fn recent(now: u64, stamp: u64, limit: u64) -> bool {
    stamp != 0 && now.checked_sub(stamp).is_some_and(|age| age < limit)
}

fn paired(main: FrameMeta, extra: FrameMeta, now: u64) -> bool {
    [main, extra].iter().all(|f| {
        f.timestamp_sof > 0
            && f.timestamp_sof <= f.timestamp_eof
            && recent(now, f.timestamp_eof, 150_000_000)
    }) && main.timestamp_sof.abs_diff(extra.timestamp_sof) <= 10_000_000
}

fn sample(
    state: &State,
    sources: &Inputs<'_>,
    main: FrameMeta,
    extra: FrameMeta,
    now: u64,
) -> Option<(Sample, f64)> {
    let car = sources.car;
    let heights = sources.calibration.get_height().ok()?;
    if heights.len() != 1
        || !paired(main, extra, now)
        || !car.get_can_valid()
        || car.get_can_timeout()
        || car.get_gear_shifter() != Ok(car_state::GearShifter::Drive)
        || car.get_navi_motorway()
        || car.get_vehicle_navi_controlled_access_road()
        || car.get_navi_roundabout()
    {
        return None;
    }
    let camera_height = f64::from(heights.get(0));
    if !(1.0..=1.9).contains(&camera_height) {
        return None;
    }
    for (key, age) in [
        ("carState", 150_000_000),
        ("carControl", 150_000_000),
        ("liveCalibration", 2_000_000_000),
    ] {
        let topic = state.topic(key).ok()?;
        if !topic.valid || !topic.alive || !recent(now, topic.log_mono_time, age) {
            return None;
        }
    }
    let yaw_rate = indicator::yaw_rate(state, now as f64 * 1e-9).ok()??;
    let mut speed = f64::from(car.get_v_ego());
    if car.get_standstill() && speed > -0.01 {
        speed = speed.max(0.)
    }
    Some((
        Sample {
            frame: main.frame_id,
            stamp: main.timestamp_eof as f64 * 1e-9,
            speed,
            yaw_rate,
            left: car.get_left_blinker(),
            active: sources.control.get_lat_active(),
            blocked: car.get_gas_pressed()
                || car.get_brake_pressed()
                || car.get_left_blindspot()
                || car.get_right_blindspot(),
            driver_override: car.get_steering_pressed() || car.get_right_blinker(),
            steering: f64::from(car.get_steering_angle_deg()),
            standstill: car.get_standstill(),
        },
        camera_height,
    ))
}

pub fn publish(
    tracker: &mut TurnGuide,
    model: model_data_v2::Builder<'_>,
    state: &State,
    sources: &Inputs<'_>,
    main: FrameMeta,
    wide: &Captured<camera::Image>,
    warp: [f64; 9],
) {
    let Some((s, camera_height)) = clock::timestamp()
        .ok()
        .and_then(|now| sample(state, sources, main, wide.metadata, now))
    else {
        if sources.car.get_left_blinker() && sources.car.get_v_ego() <= 9. {
            model.init_turn_guide().set_diagnostic(1);
        }
        tracker.reset();
        return;
    };
    tracker.update(model, s, || {
        let layout = &wide.buffer.layout;
        Image {
            width: layout.width,
            height: layout.height,
            stride: layout.stride,
            uv_offset: layout.uv_offset,
            pixels: wide.buffer.bytes(),
            warp,
            camera_height,
        }
        .scan()
    });
}

pub fn publish_hipass(
    tracker: &mut HiPassGuide,
    model: model_data_v2::Builder<'_>,
    state: &State,
    sources: &Inputs<'_>,
    main: FrameMeta,
    wide: &Captured<camera::Image>,
    warp: [f64; 9],
) {
    let nav = sources.navigation;
    let distance = nav.get_x_dist_to_turn();
    if nav.get_x_turn_info() != 6 || !(1..=300).contains(&distance) {
        tracker.reset();
        return;
    }
    let car = sources.car;
    let speed = f64::from(car.get_v_ego());
    let height = sources
        .calibration
        .get_height()
        .ok()
        .filter(|h| h.len() == 1)
        .map(|h| f64::from(h.get(0)))
        .unwrap_or_default();
    let ready = clock::timestamp().is_ok_and(|now| {
        paired(main, wide.metadata, now)
            && [
                ("carState", 150_000_000),
                ("carControl", 150_000_000),
                ("carrotMan", 350_000_000),
                ("liveCalibration", 2_000_000_000),
            ]
            .iter()
            .all(|&(key, age)| {
                state.topic(key).is_ok_and(|topic| {
                    topic.alive && topic.valid && recent(now, topic.log_mono_time, age)
                })
            })
    }) && (1.0..=1.9).contains(&height)
        && car.get_can_valid()
        && !car.get_can_timeout()
        && car.get_gear_shifter() == Ok(car_state::GearShifter::Drive)
        && !car.get_navi_roundabout()
        && !car.get_standstill()
        && speed > 0.
        && speed <= 120. / 3.6
        && !car.get_left_blinker()
        && !car.get_right_blinker()
        && !car.get_steering_pressed()
        && !car.get_left_blindspot()
        && !car.get_right_blindspot()
        && !car.get_gas_pressed()
        && !car.get_brake_pressed();
    let eligible = ready.then_some(
        sources.control.get_lat_active()
            && speed > tracker.min_speed
            && (15. / 3.6..=70. / 3.6).contains(&speed),
    );
    tracker.update(
        model,
        main.frame_id,
        main.timestamp_eof,
        distance as u16,
        eligible,
        || {
            let layout = &wide.buffer.layout;
            Image {
                width: layout.width,
                height: layout.height,
                stride: layout.stride,
                uv_offset: layout.uv_offset,
                pixels: wide.buffer.bytes(),
                warp,
                camera_height: height,
            }
            .scan_blue()
        },
    );
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn invalid_exposure_old_or_future_pairs_cannot_renew_the_guide() {
        let now = 1_000_000_000;
        let main = FrameMeta {
            frame_id: 1,
            timestamp_sof: 940_000_000,
            timestamp_eof: 970_000_000,
        };
        let skew = |n| FrameMeta {
            timestamp_sof: n,
            ..main
        };
        assert!(paired(main, skew(930_000_000), now));
        assert!(!paired(main, skew(929_999_999), now));
        assert!(!paired(main, skew(950_000_001), now));
        assert!(!paired(skew(0), skew(0), now));
        assert!(!paired(main, main, 1_120_000_000));
        assert!(!paired(main, main, 969_999_999));
        assert!(!paired(
            main,
            FrameMeta {
                timestamp_eof: 939_999_999,
                ..main
            },
            now
        ));
        assert!(!recent(100, 0, 500));
    }
}
