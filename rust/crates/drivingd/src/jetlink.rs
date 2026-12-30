use crate::{publication::Messages, Error};
use openpilot_cereal::log_capnp::{event, jetlink_frame_status};
use openpilot_jetlink::{
    runtime::Status,
    transition::{Phase, Source},
};
use openpilot_params::Params;
pub fn raw_predictions(
    requested: bool,
    source: Source,
    native: &[u8],
) -> Result<Option<&[u8]>, Error> {
    if !requested {
        return Ok(None);
    }
    match source {
        Source::Native => Ok(Some(native)),
        Source::Jetlink => Err(Error::JetlinkRawPredictionsUnavailable),
    }
}
pub fn persist(
    params: &Params,
    stored: &mut Option<(bool, bool)>,
    status: &Status,
) -> Result<(), Error> {
    let state = (
        status.decision.source == Source::Jetlink,
        status.decision.loss_latched,
    );
    if *stored != Some(state) {
        params.put_bool("JetlinkActive", state.0)?;
        params.put_bool("JetlinkLossLatched", state.1)?;
        *stored = Some(state);
    }
    Ok(())
}
fn fill(mut builder: jetlink_frame_status::Builder<'_>, status: &Status) {
    builder.set_source(match status.decision.source {
        Source::Native => jetlink_frame_status::Source::Native,
        Source::Jetlink => jetlink_frame_status::Source::Jetlink,
    });
    builder.set_phase(match status.decision.phase {
        Phase::Off => "OFF",
        Phase::Preparing => "PREPARING",
        Phase::Ready => "READY",
        Phase::Active => "ACTIVE",
        Phase::Lost => "LOST",
    });
    builder.set_loss_latched(status.decision.loss_latched);
    builder.set_generation(&status.generation);
    builder.set_frame_id(status.frame);
    builder.set_execution_ms(status.execution_ms as f32);
    builder.set_validated(status.validated);
}

/// None means no map input on that backend. Some(false) is a navigation
/// model without a confirmed, nonblank map on this frame.
#[derive(Default)]
pub struct MapInputs {
    pub jetlink: Option<bool>,
    pub usb: Option<bool>,
}

pub fn publication(
    messages: &mut Messages,
    status: &Status,
    fresh: bool,
    maps: MapInputs,
) -> Result<(), Error> {
    for message in [
        &mut messages.model,
        &mut messages.driving,
        &mut messages.pose,
    ] {
        let mut root = message.get_root::<event::Builder>()?;
        if !fresh {
            root.set_valid(false);
        }
        let valid = root.reborrow_as_reader().get_valid();
        match root.which()? {
            event::ModelV2(value) => {
                let mut model = value?;
                // selfdrived and the current Python UI consume the flat fields.
                // The native UI consumes the nested status on the same frame.
                let running = fresh && status.decision.source == Source::Jetlink;
                model.set_jetlink_big(running);
                // The selected model can fall back in this very frame.
                let map = match status.decision.source {
                    Source::Jetlink => maps.jetlink,
                    Source::Native => maps.usb,
                };
                model.set_noo_model(valid && map.is_some());
                model.set_noo_map_valid(valid && map == Some(true));
                model.set_jetlink_state(match status.decision.phase {
                    Phase::Off => "",
                    Phase::Preparing => "joining",
                    Phase::Ready => "ready",
                    Phase::Active if running => "running",
                    Phase::Active | Phase::Lost => "retrying",
                });
                fill(model.init_jetlink(), status);
            }
            event::DrivingModelData(value) => fill(value?.init_jetlink(), status),
            event::CameraOdometry(_) => {}
            _ => return Err(Error::Contract("Jetlink publication topic")),
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use openpilot_jetlink::transition::Decision;

    #[test]
    fn noo_fields_describe_only_the_published_backend_and_frame() {
        let mut messages = Messages {
            model: capnp::message::Builder::new_default(),
            driving: capnp::message::Builder::new_default(),
            pose: capnp::message::Builder::new_default(),
        };
        messages.model.init_root::<event::Builder>().init_model_v2();
        messages
            .driving
            .init_root::<event::Builder>()
            .init_driving_model_data();
        messages
            .pose
            .init_root::<event::Builder>()
            .init_camera_odometry();
        let mut status = Status {
            decision: Decision {
                source: Source::Jetlink,
                phase: Phase::Active,
                loss_latched: false,
                reset_required: false,
            },
            generation: String::new(),
            frame: 12,
            execution_ms: 2.0,
            validated: true,
        };
        use Source::{Jetlink, Native};
        let map = Some(true);
        let blank = Some(false);
        for (source, fresh, valid, jetlink, usb, expected) in [
            (Jetlink, true, true, map, None, (true, true)),
            (Jetlink, true, true, blank, None, (true, false)),
            (Jetlink, true, true, None, map, (false, false)),
            (Native, true, true, map, None, (false, false)),
            (Native, true, true, None, map, (true, true)),
            (Native, true, true, map, blank, (true, false)),
            (Jetlink, false, true, map, None, (false, false)),
            (Jetlink, true, false, map, None, (false, false)),
            (Native, true, true, None, None, (false, false)),
        ] {
            status.decision.source = source;
            messages
                .model
                .get_root::<event::Builder>()
                .unwrap()
                .set_valid(valid);
            publication(&mut messages, &status, fresh, MapInputs { jetlink, usb }).unwrap();
            let root = messages
                .model
                .get_root_as_reader::<event::Reader>()
                .unwrap();
            let event::ModelV2(data) = root.which().unwrap() else {
                panic!()
            };
            let data = data.unwrap();
            assert_eq!((data.get_noo_model(), data.get_noo_map_valid()), expected);
            assert_eq!(root.get_valid(), valid && fresh);
        }
    }

    #[test]
    fn python_consumers_see_jetlink_only_on_fresh_external_frames() {
        for (phase, fresh, state) in [
            (Phase::Off, true, ""),
            (Phase::Preparing, true, "joining"),
            (Phase::Ready, true, "ready"),
            (Phase::Active, true, "running"),
            (Phase::Active, false, "retrying"),
            (Phase::Lost, true, "retrying"),
        ] {
            let mut messages = Messages {
                model: capnp::message::Builder::new_default(),
                driving: capnp::message::Builder::new_default(),
                pose: capnp::message::Builder::new_default(),
            };
            let mut root = messages.model.init_root::<event::Builder>();
            root.set_valid(true);
            root.init_model_v2();
            messages
                .driving
                .init_root::<event::Builder>()
                .init_driving_model_data();
            messages
                .pose
                .init_root::<event::Builder>()
                .init_camera_odometry();
            let source = if phase == Phase::Active {
                Source::Jetlink
            } else {
                Source::Native
            };
            let status = Status {
                decision: Decision {
                    source,
                    phase,
                    loss_latched: false,
                    reset_required: false,
                },
                generation: String::new(),
                frame: 12,
                execution_ms: 2.0,
                validated: fresh,
            };
            publication(&mut messages, &status, fresh, MapInputs::default()).unwrap();
            let event = messages
                .model
                .get_root_as_reader::<event::Reader>()
                .unwrap();
            assert_eq!(event.get_valid(), fresh);
            let event::ModelV2(model) = event.which().unwrap() else {
                panic!()
            };
            let model = model.unwrap();
            assert_eq!(model.get_jetlink_big(), state == "running");
            assert_eq!(model.get_jetlink_state().unwrap().to_str().unwrap(), state);
            assert_eq!(model.get_jetlink().unwrap().get_frame_id(), 12);
        }
    }
}

/// Keep display freshness independent of Params' change-only restart flags.
pub struct ModelStatusWriter {
    path: std::path::PathBuf,
    next: f64,
    previous: Option<(bool, String)>,
}
impl ModelStatusWriter {
    pub fn new(path: &std::path::Path) -> Self {
        Self {
            path: path.to_owned(),
            next: 0.0,
            previous: None,
        }
    }
    pub fn update(&mut self, status: &Status, detail: &str, now: f64) -> Result<(), Error> {
        self.update_selected(status, detail, now, openpilot_jetlink::contract::SHA256)
    }
    pub fn update_selected(
        &mut self,
        status: &Status,
        detail: &str,
        now: f64,
        sha256: &str,
    ) -> Result<(), Error> {
        let active = status.decision.source == Source::Jetlink;
        let error = if active {
            String::new()
        } else {
            detail.chars().take(240).collect()
        };
        let current = (active, error);
        if self.previous.as_ref() == Some(&current) && now < self.next {
            return Ok(());
        }
        openpilot_jetlink::status::write(
            &self.path,
            &serde_json::json!({
                "active":active,"updated":now,"error":current.1,"generation":status.generation,
            "ready":matches!(status.decision.phase,Phase::Ready|Phase::Active),"sha256":sha256,
            "model":openpilot_jetlink::status::model_name(sha256),
                "frame_id":status.frame,"validated":status.validated,
            }),
        )?;
        self.previous = Some(current);
        self.next = now + 1.0;
        Ok(())
    }
}
