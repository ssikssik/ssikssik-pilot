use crate::{
    config::{Config, Torque, Tuning},
    parameters::Parameters,
    Error,
};
use openpilot_control_policy::{
    flux::Flux,
    identity::{Identity, Interface},
    math::{divide, interp},
    nano::Nano,
    numerics::Numerics,
    similarity,
};
use std::{collections::BTreeMap, fs, path::Path};

pub struct ControlInterface {
    pub identity: Identity,
    pub flux: Option<Flux>,
    pub flux_model_id: Option<String>,
    pub nano: Option<Nano>,
    pub use_nnff: bool,
    pub use_nnff_lite: bool,
    pub numerics: Numerics,
}
fn extract_flux_model_id(bytes: &[u8]) -> Option<String> {
    serde_json::from_slice::<serde_json::Value>(bytes)
        .ok()?
        .get("current_date_and_time")?
        .as_str()
        .map(str::to_owned)
}
impl ControlInterface {
    pub fn new(
        config: &Config,
        params: &mut impl Parameters,
        assets: &Path,
        numerics: Numerics,
    ) -> Result<Self, Error> {
        let identity = Identity::lookup(&config.fingerprint)?;
        constructor_parameters(config, identity.interface, params)?;
        params.put_integer("LongitudinalPersonalityMax", 3)?;
        let neural: BTreeMap<String, serde_json::Value> =
            serde_json::from_slice(&fs::read(assets.join("neural_ff_weights.json"))?)?;
        println!(
            "########get_nn_model_path : {} {}",
            config.fingerprint, config.firmware
        );
        let files = fs::read_dir(assets.join("lat_models"))?
            .map(|entry| {
                entry?
                    .file_name()
                    .into_string()
                    .map_err(|_| Error::Contract("non-UTF8 model name"))
            })
            .collect::<Result<Vec<_>, Error>>()?;
        if !files.iter().any(|file| file.ends_with(".json")) {
            return Err(Error::Contract("empty torque model directory"));
        }
        let (flux, flux_model_id) =
            match similarity::select(&files, &config.fingerprint, &config.firmware) {
                Some(file) => {
                    let bytes = fs::read(assets.join("lat_models").join(file))?;
                    let flux = Flux::decode(&bytes, &numerics)?;
                    let model_id = extract_flux_model_id(&bytes);
                    (Some(flux), model_id)
                }
                None => (None, None),
            };
        let use_nnff = !neural.contains_key(&config.fingerprint)
            && flux.is_some()
            && params.boolean("NNFF")?;
        let use_nnff_lite = !use_nnff && params.boolean("NNFFLite")?;
        let nano = if identity.interface == Interface::Gm
            && !config.angle
            && matches!(&config.tuning, Tuning::Torque(_))
        {
            neural
                .get(&config.fingerprint)
                .cloned()
                .map(serde_json::from_value)
                .transpose()?
        } else {
            None
        };
        Ok(Self {
            identity,
            flux,
            flux_model_id,
            nano,
            use_nnff,
            use_nnff_lite,
            numerics,
        })
    }
    pub fn neural(&self, inputs: &[f64]) -> Result<f64, Error> {
        Ok(self
            .flux
            .as_ref()
            .ok_or(Error::Contract("missing selected Flux model"))?
            .evaluate(inputs, &self.numerics)?)
    }
    pub fn torque(
        &self,
        mut inputs: [f64; 4],
        tuning: &Torque,
        error: f64,
        deadzone: f64,
        compensate: bool,
        gravity: bool,
    ) -> Result<f64, Error> {
        let error = if error > -deadzone && error < deadzone {
            0.
        } else {
            error
        };
        let friction = interp(
            error,
            &[-0.3, 0.3],
            &[-f64::from(tuning.friction), f64::from(tuning.friction)],
        )?;
        let friction = if compensate { friction } else { 0. };
        let output = if let Some(nano) = &self.nano {
            if gravity {
                inputs[0] += inputs[1];
            }
            nano.predict(&inputs, &self.numerics)?
        } else if self.identity.interface == Interface::Gm && self.identity.siglin.is_some() {
            let [a, b, c, _] = self
                .identity
                .siglin
                .ok_or(Error::Contract("GM sigmoid parameters"))?;
            let value = inputs[0] * a;
            let sigmoid = if value >= 0. {
                1. / (1. + (-value).exp()) - 0.5
            } else {
                let z = value.exp();
                z / (1. + z) - 0.5
            };
            sigmoid * b + inputs[0] * c
        } else {
            let offset = if gravity { f64::from(tuning.offset) } else { 0. };
            divide(inputs[0] - offset, f64::from(tuning.factor))?
        };
        Ok(output + friction)
    }
}
fn constructor_parameters(
    config: &Config,
    interface: Interface,
    params: &mut impl Parameters,
) -> Result<(), Error> {
    match interface {
        Interface::Psa => {
            return Err(Error::Contract(
                "PSA startup unsupported: missing source DBC (#156)",
            ));
        }
        Interface::Hyundai => {
            params.integer("HyundaiCameraSCC")?;
            params.put_boolean("HyundaiCameraSccHint", false)?;
            params.integer("AutoEngage")?;
            params.integer("VehicleSpeedCameraDistanceTime")?;
            params.integer("VehicleNaviCanControl")?;
            params.boolean("VehicleNaviSchoolZoneControl")?;
            let fingerprints = params
                .string("FingerPrints")?
                .ok_or(Error::Contract("missing FingerPrints"))?;
            crate::fingerprints::validate(&fingerprints, config, params)?;
            if config.flags & 1 != 0 && config.flags & 8192 != 0 {
                params.integer("HyundaiCameraSCC")?;
            }
            if config.flags & 1 != 0 {
                params.integer("HyundaiCameraSCC")?;
            }
            params.integer("HyundaiCameraSCC")?;
            params.boolean("IsLdwsCar")?;
            params.integer("PaddleMode")?;
        }
        Interface::Tesla => {
            params.boolean("DisableMinSteerSpeed")?;
        }
        Interface::Gm => {
            params.integer("AutoEngage")?;
            params.boolean("DisengageOnAccelerator")?;
            params.boolean("SoftHoldOnCancel")?;
        }
        _ => {}
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::{constructor_parameters, extract_flux_model_id};
    use crate::{config::Config, parameters::Parameters, Error};
    use openpilot_cereal::car_capnp::car_params;
    use openpilot_control_policy::identity::Interface;

    #[test]
    fn extract_flux_model_id_reads_current_date_and_time_or_none() {
        let gv80 = br#"{"input_size":18,"current_date_and_time":"2026-12-08_GV80_PURE_V4_ALL88_ROLL_+1.81DEG_TQ_-0.0180"}"#;
        assert_eq!(
            extract_flux_model_id(gv80).as_deref(),
            Some("2026-12-08_GV80_PURE_V4_ALL88_ROLL_+1.81DEG_TQ_-0.0180")
        );
        assert_eq!(extract_flux_model_id(br#"{"input_size":18}"#), None);
        assert_eq!(
            extract_flux_model_id(br#"{"current_date_and_time":null}"#),
            None
        );
    }

    #[test]
    fn gm_constructor_parameters_omits_retired_use_lane_line_speed_and_duplicate_auto_engage(
    ) -> Result<(), Error> {
        #[derive(Default)]
        struct RecordingParams {
            reads: Vec<&'static str>,
        }
        impl Parameters for RecordingParams {
            fn integer(&mut self, key: &'static str) -> Result<i32, Error> {
                self.reads.push(key);
                Ok(0)
            }
            fn float(&mut self, _: &'static str) -> Result<f64, Error> {
                unreachable!()
            }
            fn boolean(&mut self, key: &'static str) -> Result<bool, Error> {
                self.reads.push(key);
                Ok(false)
            }
            fn string(&mut self, _: &'static str) -> Result<Option<String>, Error> {
                unreachable!()
            }
            fn put_integer(&mut self, _: &'static str, _: i32) -> Result<(), Error> {
                unreachable!()
            }
            fn put_boolean(&mut self, _: &'static str, _: bool) -> Result<(), Error> {
                unreachable!()
            }
        }
        let mut msg = capnp::message::Builder::new_default();
        msg.init_root::<car_params::Builder<'_>>();
        let config = Config::decode(&capnp::serialize::write_message_to_words(&msg))?;
        let mut params = RecordingParams::default();
        constructor_parameters(&config, Interface::Gm, &mut params)?;
        assert_eq!(
            params.reads,
            vec!["AutoEngage", "DisengageOnAccelerator", "SoftHoldOnCancel"]
        );
        Ok(())
    }
}
