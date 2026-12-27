use crate::{
    controller::{Controller, Input, Options},
    wire, Error,
};
use num_traits::ToPrimitive;
use openpilot_cereal::{car_capnp, log_capnp};
use openpilot_messaging::state::{self, Poll, State};

pub const SERVICES: [&str; 4] = ["modelV2", "carState", "liveTracks", "livePose"];
pub fn options() -> state::Options {
    state::Options {
        poll: Poll::One("modelV2".into()),
        ignore_alive: vec!["livePose".into()],
        ignore_valid: vec!["livePose".into()],
        ..state::Options::default()
    }
}

pub struct Radar {
    pub controller: Controller,
    rear_gaps: [openpilot_can::rear_opening::SignedRearGap; 2],
    return_tracker: Option<crate::ev4_return::ReturnTracker>,
}
impl Radar {
    pub fn new(options: Options) -> Self {
        Self {
            controller: Controller::new(options),
            rear_gaps: Default::default(),
            return_tracker: options.ev4.then(Default::default),
        }
    }
    pub fn process(&mut self, state: &State, now: u64) -> Result<Option<Vec<u8>>, Error> {
        if !state.topic("modelV2")?.updated {
            return Ok(None);
        }
        let views = Views(state);
        let tracks = views.tracks()?;
        let model_ns = state.topic("modelV2")?.log_mono_time;
        let car_ns = state.topic("carState")?.log_mono_time;
        let input = input(state)?;
        let mut output = self.controller.update(&input)?;
        let errors = tracks.get_errors()?;
        let valid = state.all_checks(&SERVICES)?;
        let healthy = valid
            && views.car()?.get_can_valid()
            && !(errors.get_can_error()
                || errors.get_radar_fault()
                || errors.get_wrong_config()
                || errors.get_radar_unavailable_temporary());
        // Never use display points or create longitudinal leads from rear observations.
        let stamp = input.live_tracks_ns;
        for (s, gap) in self.rear_gaps.iter_mut().enumerate() {
            let blocked = if healthy && stamp > 0 && stamp <= now && now - stamp <= 200_000_000 {
                gap.update(
                    stamp,
                    input.points.iter().filter_map(|p| {
                        if !p.measured
                            || !(-80.0..0.).contains(&p.d_rel)
                            || !(0.5..=5.5).contains(&p.y_rel.abs())
                            || (p.y_rel < 0.) != (s == 1)
                        {
                            return None;
                        }
                        let source = match p.source.as_str() {
                            "frontRadar" => 0,
                            "scc" => 1,
                            "corner235" => 2,
                            "corner180" => 3,
                            "corner430" => 4,
                            _ => 7,
                        };
                        let key = if (0..(1_i128 << 60)).contains(&p.track_id.0) {
                            p.track_id.0 as i64 * 8 + source
                        } else {
                            -1
                        };
                        Some((key, p.d_rel, p.y_rel.abs(), p.v_rel))
                    }),
                )
            } else {
                gap.invalidate()
            };
            if blocked {
                output.rear_gap_blocked |= 1 << s;
            }
        }
        if let Some(tracker) = &mut self.return_tracker {
            output.ev4_return_lead = tracker.update(now, model_ns, car_ns, healthy, &input);
        }
        Ok(Some(wire::publication(
            &output, errors, model_ns, car_ns, valid, now,
        )?))
    }
}
/// Shared model/liveTracks input policy for daemon and offline replay.
pub fn input(state: &State) -> Result<Input, Error> {
    let views = Views(state);
    let model = views.model()?;
    let car = views.car()?;
    let tracks = views.tracks()?;
    let model_ns = state.topic("modelV2")?.log_mono_time;
    let eof = model.get_timestamp_eof();
    let measured = if eof > 0 { eof } else { model_ns };
    let model_time = seconds(measured)?;
    let time = if model_time > 0. {
        model_time
    } else {
        seconds(
            state
                .topics()
                .iter()
                .map(|topic| topic.log_mono_time)
                .max()
                .unwrap_or(0),
        )?
    };
    Ok(Input {
        time_s: time,
        v_ego: f64::from(car.get_v_ego()),
        points: wire::points(tracks)?,
        model: wire::model(model)?,
        yaw_rate_rad_s: wire::yaw(views.pose()?)?,
        live_tracks_ns: state.topic("liveTracks")?.log_mono_time,
        radar_to_model_time_s: model_time - seconds(state.topic("liveTracks")?.log_mono_time)?,
    })
}
fn seconds(value: u64) -> Result<f64, Error> {
    Ok(value
        .to_f64()
        .ok_or(Error::Contract("message timestamp range"))?
        * 1e-9)
}
struct Views<'a>(&'a State);
macro_rules! view {
    ($method:ident,$topic:literal,$variant:ident,$reader:ty) => {
        fn $method(&self) -> Result<$reader, Error> {
            match self.0.topic($topic)?.event()?.which()? {
                log_capnp::event::$variant(value) => Ok(value?),
                _ => Err(Error::Contract("radard service/event mismatch")),
            }
        }
    };
}
impl<'a> Views<'a> {
    view!(
        model,
        "modelV2",
        ModelV2,
        log_capnp::model_data_v2::Reader<'a>
    );
    view!(car, "carState", CarState, car_capnp::car_state::Reader<'a>);
    view!(
        tracks,
        "liveTracks",
        LiveTracks,
        car_capnp::radar_data::Reader<'a>
    );
    view!(pose, "livePose", LivePose, log_capnp::live_pose::Reader<'a>);
}
