use crate::{state::State, wire, Error};
use openpilot_cereal::{
    car_capnp::car_state,
    custom_capnp::carrot_man,
    log_capnp::{event, radar_state},
};
use openpilot_desire::{
    helper::DesireHelper,
    types::{Config, Indicator},
};
use openpilot_modeld::{
    action::{self, ActionInputs, PlanActionInput},
    derived_wire::{self, PoseTiming},
    model_wire::{self, ModelFrame, ModelTiming},
    prediction::DrivingPrediction,
    publication::PublishState,
};

#[derive(Default)]
pub struct Publication {
    pub desire: DesireHelper,
    publish: PublishState,
    lane_assist: crate::lane_assist::LaneAssist,
    lane_switch: crate::lane_assist::Switch,
}

impl Publication {
    pub fn new(desire: DesireHelper) -> Self {
        Self {
            desire,
            publish: PublishState::default(),
            lane_assist: Default::default(),
            lane_switch: Default::default(),
        }
    }
}

pub struct Sources<'a> {
    pub params: &'a openpilot_params::Params,
    pub car: car_state::Reader<'a>,
    pub navigation: carrot_man::Reader<'a>,
    /// TMAP lane guidance, when a navigation app sends it.
    pub lane: Option<crate::bus::NavLane>,
    /// The Carrot recognizer's stop line ahead, metres (md).
    pub stop_line: Option<f64>,
    pub radar: radar_state::Reader<'a>,
    pub car_state_ns: u64,
    pub radar_state_ns: u64,
    pub radar_display_fresh: bool,
    /// NOO aux head: solid or yellow line on the left, right (NooLaneLineGuard).
    pub noo_line_block: [bool; 2],
    /// NOO aux head: left yellow centre line, right solid edge (turn desire hold),
    /// None without the head.
    pub noo_turn_lines: Option<[bool; 2]>,
    pub lateral_active: bool,
    pub live_lateral_delay: f64,
    /// Freshness-only observer inputs; `valid` is joined with modelV2 here.
    pub indicator: Indicator,
    /// Per-frame Parallax eligibility/budget context when the active Jetlink model is Parallax.
    pub parallax: Option<crate::parallax::PublishContext<'a>>,
}

pub struct Output<'a> {
    pub prediction: &'a DrivingPrediction,
    pub timing: ModelTiming,
    pub simulation: bool,
    pub dropped: u32,
    pub raw_predictions: Option<&'a [u8]>,
}

pub struct Messages {
    pub model: capnp::message::Builder<capnp::message::HeapAllocator>,
    pub driving: capnp::message::Builder<capnp::message::HeapAllocator>,
    pub pose: capnp::message::Builder<capnp::message::HeapAllocator>,
}

impl Publication {
    pub fn build(
        &mut self,
        state: &mut State,
        output: Output<'_>,
        sources: Sources<'_>,
        config: impl FnMut() -> Config,
        command: impl FnMut(bool) -> Option<String>,
    ) -> Result<Messages, Error> {
        let (lat_action_t, long_action_t) = state.action_times();
        let velocity = f64::from(sources.car.get_v_ego());
        let mut readout = None;
        let mut action = action::from_plan(
            PlanActionInput {
                plan: &output.prediction.plan,
                direct_action: output.prediction.direct_action,
                direct_curvature: output.prediction.direct_curvature,
            },
            state.previous_action,
            ActionInputs {
                lat_action_t,
                long_action_t,
                v_ego: if velocity < 0.0 { 0.0 } else { velocity },
                lat_smooth_seconds: action::dynamic_lat_smooth_seconds(
                    state.settings.lateral_smooth,
                ),
                v_ego_stopping: state.settings.v_ego_stopping,
            },
        );
        if let Some(parallax) = &sources.parallax {
            crate::parallax::publish(
                output.prediction.parallax,
                &mut action,
                parallax,
                crate::clock::monotonic(),
            );
            if let Some((base, steering, actual)) = output.prediction.noo_corrections {
                let base = base.filter(|k| k.is_finite());
                let steering = steering.filter(|k| k.is_finite() && actual == 2 && matches!(action.parallax_mode, 2 | 3));
                let before = (action.desired_curvature, action.parallax_curvature);
                if let Some(k) = base {
                    action.desired_curvature = k;
                }
                if let Some(k) = steering {
                    action.parallax_curvature = k;
                }
                readout = Some((before, base, steering));
            }
            let now = crate::clock::monotonic();
            let fresh = parallax.state.topic("carControl").is_ok_and(|t| {
                t.valid
                    && t.alive
                    && t.log_mono_time != 0
                    && (0.0..0.15).contains(&(now - t.log_mono_time as f64 * 1e-9))
            });
            let enabled =
                self.lane_switch
                    .update(now, || match sources.params.get("ParallaxLaneAssist") {
                        Ok(None) => true,
                        Ok(Some(raw)) => raw == b"1",
                        Err(_) => false,
                    });
            self.lane_assist.apply(
                &mut action,
                crate::lane_assist::Input {
                    frame: parallax.frame.frame_id,
                    enabled,
                    eligible: fresh
                        && sources.lateral_active
                        && sources.car.get_can_valid()
                        && !sources.car.get_steering_pressed()
                        && self.desire.lane_change_state == openpilot_desire::types::State::Off,
                    blink: sources.car.get_left_blinker() || sources.car.get_right_blinker(),
                    speed: velocity,
                    lanes: &output.prediction.lanes.mean,
                    probs: &output.prediction.lane_prob,
                },
            );
        } else {
            self.lane_assist = Default::default();
        }
        let action_valid = state.complete_action(action, sources.live_lateral_delay);
        let mut model = model_wire::build(
            ModelFrame {
                prediction: output.prediction,
                timing: ModelTiming {
                    valid: output.timing.valid && action_valid,
                    ..output.timing
                },
                action,
                raw_predictions: output.raw_predictions,
            },
            &mut self.publish,
        )?;
        let event = model.get_root_as_reader::<event::Reader>()?;
        let event::ModelV2(data) = event.which()? else {
            return Err(Error::Contract("model output event"));
        };
        let mut indicator = sources.indicator;
        let model_valid = event.get_valid();
        indicator.valid &= model_valid;
        indicator.assistant_valid &= model_valid;
        indicator.navigation_valid &= model_valid;
        let mut input = wire::desire_input(
            self.desire.ev4_enabled,
            sources.car,
            data?,
            sources.navigation,
            sources.lane.as_ref(),
            sources.radar,
            sources.lateral_active,
            indicator,
        )?;
        input.navigation.stop_line_m = sources.stop_line;
        input.navigation.noo_line_block = sources.noo_line_block;
        input.navigation.noo_turn_lines = sources.noo_turn_lines;
        self.desire.update(&input, config, command)?;
        let event::ModelV2(data) = model.get_root::<event::Builder>()?.which()? else {
            return Err(Error::Contract("model output event"));
        };
        let mut data = data?;
        if let Some(((base_before, px_before), base, steering)) = readout {
            let mut trace = data.reborrow().init_noo_readout();
            trace.set_present(true);
            trace.set_base_before(base_before as f32);
            trace.set_base_after(base.unwrap_or(base_before) as f32);
            trace.set_base_active(base.is_some());
            trace.set_parallax_before(px_before as f32);
            trace.set_parallax_after(steering.unwrap_or(px_before) as f32);
            trace.set_parallax_active(steering.is_some());
        }
        if action.parallax_mode != 0 {
            data.set_parallax_head(output.prediction.parallax_head);
            if let Some(horn) = &output.prediction.parallax_horn {
                crate::parallax::publish_horn(data.reborrow(), horn)?;
            }
            if let Some(scene) = &output.prediction.parallax_scene {
                crate::parallax::publish_scene(data.reborrow(), scene)?;
            }
        }
        wire::apply_ev4_diagnostic(
            data.reborrow(),
            &self.desire,
            &input,
            sources.car_state_ns,
            sources.radar_state_ns,
        )?;
        wire::apply_desire(data, &self.desire, model_valid && sources.radar_display_fresh)?;
        let driving = derived_wire::driving(
            model.get_root_as_reader::<event::Reader>()?,
            output.timing.log_mono_time,
        )?;
        let pose = derived_wire::pose(
            output.prediction,
            PoseTiming {
                log_mono_time: output.timing.log_mono_time,
                frame_id: output.timing.frame_id,
                dropped_frames: output.dropped,
                timestamp_eof: if output.simulation {
                    crate::clock::timestamp()?
                } else {
                    output.timing.timestamp_eof
                },
                live_calibration_seen: output.timing.valid,
            },
        )?;
        Ok(Messages {
            model,
            driving,
            pose,
        })
    }
}
