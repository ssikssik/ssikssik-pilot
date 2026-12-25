use crate::{contract, Deadline, Error};
use openpilot_modeld::{parse::RawOutputs, prediction::DrivingPrediction};
use std::collections::BTreeMap;

pub struct Adapter {
    previous_desire: [f32; 8],
    reset_next: bool,
    slices: BTreeMap<String, [usize; 2]>,
    output_count: usize,
    plan: [usize; 2],
    hidden: Option<[usize; 2]>,
    previous_features: Vec<f32>,
    /// A navigation graph (N16): `navigation` follows the 12 scalars.
    navigation: bool,
    /// Pinned Parallax graph: 8,475 motion and sensor floats follow the 12 scalars
    /// and the 2,066 driving outputs are followed by action and scene.
    parallax: bool,
}
impl Adapter {
    pub fn new() -> Result<Self, Error> {
        Self::for_spec(&crate::model_spec::ModelSpec::parse(
            contract::CONTRACT_JSON.as_bytes(),
        )?)
    }
    pub fn for_spec(spec: &crate::model_spec::ModelSpec) -> Result<Self, Error> {
        spec.validate()?;
        let mut slices: BTreeMap<String, [usize; 2]> = spec
            .output_slices
            .keys()
            .map(|name| Ok((name.clone(), spec.range(name)?)))
            .collect::<Result<_, Error>>()?;
        // Original get_action consumes action[0,0:2]; retain all raw values on the wire.
        if let Some(section) = slices.get_mut("action") {
            section[1] = section[0] + 2;
        }
        let parallax = spec.is_parallax();
        if parallax {
            slices.remove("hidden_state");
            slices.remove("pad");
        }
        Ok(Self {
            hidden: if spec.stateful() {
                None
            } else {
                Some(spec.range("hidden_state")?)
            },
            previous_features: if spec.stateful() {
                Vec::new()
            } else {
                vec![0.; spec.range("hidden_state")?[1] - spec.range("hidden_state")?[0]]
            },
            previous_desire: [0.0; 8],
            navigation: spec.navigation(),
            parallax,
            reset_next: true,
            plan: slices["plan"],
            slices,
            output_count: spec.local_output_count()?,
        })
    }
    pub fn reset(&mut self) {
        self.previous_desire.fill(0.0);
        self.previous_features.fill(0.0);
        self.reset_next = true;
    }
    pub fn reset_next(&self) -> bool {
        self.reset_next
    }
    pub fn prepare(
        &mut self,
        warped: &[u8],
        mut desire: [f32; 8],
        traffic: [f32; 2],
        action: [f32; 2],
        prepare_only: bool,
    ) -> Result<Option<[f32; 12]>, Error> {
        if prepare_only {
            self.reset();
            return Ok(None);
        }
        if warped.len() != contract::WARPED_BYTES {
            return Err(Error::Contract("warped camera shape"));
        }
        desire[0] = 0.0;
        let mut packed = [0.0; 12];
        for i in 0..8 {
            if !desire[i].is_finite() {
                return Err(Error::Contract("nonfinite desire"));
            }
            packed[i] = if desire[i] - self.previous_desire[i] > 0.99 {
                desire[i]
            } else {
                0.0
            };
        }
        packed[8..10].copy_from_slice(&traffic);
        packed[10..12].copy_from_slice(&action);
        contract::check_input(warped, &packed)?;
        // Only accepted inputs consume a rising desire pulse.
        self.previous_desire = desire;
        Ok(Some(packed))
    }
    #[allow(clippy::too_many_arguments)]
    pub fn prepare_session(
        &mut self,
        warped: &[u8],
        desire: [f32; 8],
        traffic: [f32; 2],
        action: [f32; 2],
        navigation: &[f32; crate::model_spec::NAVIGATION_FLOATS],
        parallax_motion: Option<[f32; crate::parallax::MOTION_FLOATS]>,
        packed_count: usize,
    ) -> Result<Vec<f32>, Error> {
        let extra = if self.navigation {
            crate::model_spec::NAVIGATION_FLOATS
        } else if self.parallax {
            crate::parallax::MOTION_FLOATS
        } else {
            self.previous_features.len()
        };
        // Only a graph without navigation/Parallax can send the scalars alone.
        if packed_count != 12 + extra && (self.navigation || self.parallax || packed_count != 12) {
            return Err(Error::Contract("session recurrent packed size"));
        }
        if self.navigation && !navigation.iter().all(|v| v.is_finite()) {
            return Err(Error::Contract("navigation input finite"));
        }
        let motion = parallax_motion.unwrap_or([0.0; crate::parallax::MOTION_FLOATS]);
        if self.parallax && !motion.iter().all(|v| v.is_finite()) {
            return Err(Error::Contract("parallax input finite"));
        }
        let controls = self
            .prepare(warped, desire, traffic, action, false)?
            .ok_or(Error::Contract("prepared controls missing"))?;
        let mut packed = Vec::with_capacity(packed_count);
        packed.extend_from_slice(&controls);
        if packed_count > 12 {
            if self.navigation {
                packed.extend_from_slice(navigation);
            } else if self.parallax {
                packed.extend_from_slice(&motion);
            } else {
                packed.extend_from_slice(&self.previous_features);
            }
        }
        Ok(packed)
    }
    pub fn parse(
        &mut self,
        output: &[f32],
        deadline: Deadline,
    ) -> Result<DrivingPrediction, Error> {
        deadline.remaining()?;
        if output.len() != self.output_count || !output.iter().all(|v| v.is_finite()) {
            return Err(Error::Contract("selected model output shape/finite"));
        }
        let mut plan = self.plan;
        if plan[1] - plan[0] == 4955 {
            let winner = crate::plan_hypothesis::winner(std::array::from_fn(|i| {
                output[plan[0] + i * 991 + 990]
            }));
            plan[0] += winner * 991;
            plan[1] = plan[0] + 990;
        }
        *self.slices.get_mut("plan").expect("validated plan") = plan;
        let mut parsed = DrivingPrediction::parse(&RawOutputs::new(output, &self.slices)?)?;
        if self.parallax {
            let tail = &output[crate::parallax::PREFIX_FLOATS..crate::parallax::REPLY_FLOATS];
            parsed.parallax = Some([tail[0], tail[1], tail[2], tail[3]]);
            if tail[0] != 0.0 {
                parsed.parallax_scene = Some(
                    output[crate::parallax::ACTION_END..crate::parallax::SCENE_END]
                        .try_into()
                        .map_err(|_| Error::Contract("Parallax scene shape"))?,
                );
            }
        }
        if let Some([start, stop]) = self.hidden {
            self.previous_features.copy_from_slice(&output[start..stop]);
        }
        self.reset_next = false;
        deadline.remaining()?;
        Ok(parsed)
    }
}

#[cfg(test)]
mod n16_tests {
    use super::*;

    #[test]
    fn t6w5_keeps_auxiliary_outputs_in_frame_order_and_resets_after_loss() {
        use crate::jetson_pick::{navigation_pick, T6W5_SHA};
        use openpilot_modeld::prediction::NOO_AUX_LEN;
        let spec = navigation_pick(T6W5_SHA).unwrap().unwrap().spec;
        let mut adapter = Adapter::for_spec(&spec).unwrap();
        let [start, end] = spec.range("noo_aux").unwrap();
        let mut output = vec![0.; spec.output_count().unwrap()];
        let deadline = Deadline(crate::now_ns() + 1_000_000_000);
        for frame in 0..3 {
            let aux = std::array::from_fn::<_, NOO_AUX_LEN, _>(|i| (frame * 100 + i) as f32);
            output[start..end].copy_from_slice(&aux);
            assert_eq!(adapter.reset_next(), frame != 1);
            assert_eq!(adapter.parse(&output, deadline).unwrap().noo_aux, Some(aux));
            if frame == 1 {
                assert!(adapter.parse(&output[..start], deadline).is_err());
                output[end - 1] = f32::NAN;
                assert!(adapter.parse(&output, deadline).is_err());
                adapter.reset();
            }
        }
    }

    #[test]
    fn rejected_frames_leave_the_next_desire_pulse_intact() {
        let mut adapter = Adapter::new().unwrap();
        let warped = vec![0; contract::WARPED_BYTES];
        let mut pack = |desire, action| adapter.prepare(&warped, desire, [1., 0.], action, false);
        let mut left = [0.; 8];
        left[3] = 1.;
        assert!(pack(left, [f32::NAN, 0.]).is_err());
        let mut invalid = left;
        invalid[3] = f32::NAN;
        assert!(pack(invalid, [0.; 2]).is_err());
        let first = pack(left, [0.; 2]).unwrap().unwrap();
        let next = pack(left, [0.; 2]).unwrap().unwrap();
        assert_eq!((first[3], next[3]), (1., 0.));
    }

    #[test]
    fn n16_rejects_a_missing_navigation_vector_before_updating_desire() {
        let spec = crate::model_spec::ModelSpec::parse(include_bytes!("../data/n16.json")).unwrap();
        let mut adapter = Adapter::for_spec(&spec).unwrap();
        let warped = vec![0; contract::WARPED_BYTES];
        let nav = [0.; crate::model_spec::NAVIGATION_FLOATS];
        let mut right = [0.; 8];
        right[4] = 1.;
        let mut pack =
            |n| adapter.prepare_session(&warped, right, [1., 0.], [0.; 2], &nav, None, n);
        assert!(pack(12).is_err());
        let full = pack(12 + nav.len()).unwrap();
        assert_eq!(full[4], 1.);
    }

    #[test]
    fn n16_outputs_parse_and_navigation_rides_after_the_scalars() {
        let spec = crate::model_spec::ModelSpec::parse(include_bytes!("../data/n16.json")).unwrap();
        let mut adapter = Adapter::for_spec(&spec).unwrap();
        let warped = vec![0u8; contract::WARPED_BYTES];
        let mut navigation = [0f32; crate::model_spec::NAVIGATION_FLOATS];
        navigation[15] = 1.;
        navigation[46] = 2.5;
        let packed = adapter
            .prepare_session(
                &warped,
                [0.; 8],
                [1., 0.],
                [0.2, 0.],
                &navigation,
                None,
                12 + crate::model_spec::NAVIGATION_FLOATS,
            )
            .unwrap();
        assert_eq!(packed.len(), 59);
        assert_eq!(&packed[12..], &navigation);
        let output = vec![0.01f32; spec.output_count().unwrap()];
        let deadline = crate::Deadline(crate::now_ns() + 1_000_000_000);
        adapter.parse(&output, deadline).expect("N16 output parses");
    }

    #[test]
    fn parallax_adapter_packs_8487_floats_and_parses_2214_outputs() {
        let spec =
            crate::model_spec::ModelSpec::parse(crate::parallax::PARALLAX_SPEC_JSON).unwrap();
        let mut adapter = Adapter::for_spec(&spec).unwrap();
        let warped = vec![0u8; contract::WARPED_BYTES];
        let nav = [0.0_f32; crate::model_spec::NAVIGATION_FLOATS];
        let motion =
            crate::parallax::encode_motion(2, 13.0, 0.001, true, false, 42, 20_000_000_000);

        // 12 floats without Parallax motion must be rejected.
        assert!(adapter
            .prepare_session(
                &warped,
                [0.; 8],
                [1., 0.],
                [0.2, 0.3],
                &nav,
                Some(motion),
                12
            )
            .is_err());

        let packed = adapter
            .prepare_session(
                &warped,
                [0.; 8],
                [1., 0.],
                [0.2, 0.3],
                &nav,
                Some(motion),
                8487,
            )
            .unwrap();
        assert_eq!(packed.len(), 8487);
        assert_eq!(&packed[12..8487], &motion);

        // Absent motion packs 10 zeros.
        let zero_packed = adapter
            .prepare_session(&warped, [0.; 8], [1., 0.], [0.2, 0.3], &nav, None, 8487)
            .unwrap();
        assert_eq!(
            &zero_packed[12..8487],
            &[0.0; crate::parallax::MOTION_FLOATS]
        );

        let deadline = crate::Deadline(crate::now_ns() + 1_000_000_000);
        for bad_len in [2066_usize, 22040, 2069, 2071, 2220] {
            let bad = vec![0.0_f32; bad_len];
            assert!(adapter.parse(&bad, deadline).is_err(), "len={bad_len}");
        }

        let mut output = vec![0.01_f32; crate::parallax::REPLY_FLOATS];
        output[crate::parallax::PREFIX_FLOATS..crate::parallax::ACTION_END]
            .copy_from_slice(&[2.0, -0.45, 0.002, 0.0]);
        let parsed = adapter.parse(&output, deadline).unwrap();
        assert_eq!(parsed.parallax, Some([2.0, -0.45, 0.002, 0.0]));
        assert_eq!(
            parsed.parallax_scene,
            Some([0.01; crate::parallax::SCENE_SIZE])
        );
        assert!(parsed.parallax_horn.is_none());
        let mut legacy = output.clone();
        legacy.extend_from_slice(&[0.; 6]);
        assert!(adapter.parse(&legacy, deadline).is_err());
        output[crate::parallax::PREFIX_FLOATS..].fill(0.);
        assert_eq!(
            adapter.parse(&output, deadline).unwrap().parallax_horn,
            None
        );
    }
}
