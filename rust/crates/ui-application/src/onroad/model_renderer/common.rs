use super::{input::Input, points::ModelPoint, projection::Projection};
use crate::{context::Context, params::Read, Error};
use openpilot_cereal::log_capnp::{model_data_v2, x_y_z_t_data};
use openpilot_ui_framework::geometry::{Point, Rect};
use serde::Serialize;

#[derive(Default, Serialize)]
pub struct ModelPoints {
    pub raw: Vec<ModelPoint>,
    pub projected: Vec<Point>,
}
#[derive(Serialize)]
pub struct Common {
    #[serde(skip)]
    pub model_frame: i64,
    #[serde(skip)]
    params_frame: i64,
    pub longitudinal: bool,
    pub experimental: bool,
    pub path_height: f64,
    pub path: ModelPoints,
    pub lanes: [ModelPoints; 4],
    pub roads: [ModelPoints; 2],
    pub probabilities: Vec<f32>,
    pub deviations: Vec<f32>,
    pub acceleration: Vec<f32>,
    pub projection: Projection,
    pub transform_dirty: bool,
}
impl Common {
    pub fn new(context: &Context) -> Result<Self, Error> {
        let longitudinal =
            if let Some(bytes) = context.params.bytes("CarParams")?.filter(|b| !b.is_empty()) {
                crate::state::CarConfig::decode(&bytes)?.openpilot_longitudinal_control
            } else {
                false
            };
        Ok(Self::empty(longitudinal))
    }
    fn empty(longitudinal: bool) -> Self {
        Self {
            model_frame: -1,
            params_frame: -1,
            longitudinal,
            experimental: false,
            path_height: 1.22,
            path: ModelPoints::default(),
            lanes: std::array::from_fn(|_| ModelPoints::default()),
            roads: std::array::from_fn(|_| ModelPoints::default()),
            probabilities: vec![0.; 4],
            deviations: vec![0.; 2],
            acceleration: Vec::new(),
            projection: Projection::default(),
            transform_dirty: true,
        }
    }
    pub fn header(&mut self, input: &Input<'_>, rect: Rect) -> Result<(), Error> {
        self.projection.clip = Rect {
            x: rect.x - 500.,
            y: rect.y - 500.,
            width: rect.width + 1000.,
            height: rect.height + 1000.,
        };
        self.experimental = input.selfdrive.get_experimental_mode();
        let height = input.calibration.get_height()?;
        self.path_height = if height.is_empty() {
            1.22
        } else {
            f64::from(height.get(0))
        };
        let params_frame = input.messages.topic("carParams")?.receive_frame;
        if self.params_frame != params_frame {
            self.params_frame = params_frame;
            self.longitudinal = input.params.get_openpilot_longitudinal_control();
        }
        Ok(())
    }
    pub fn raw(&mut self, model: model_data_v2::Reader<'_>) -> Result<(), Error> {
        self.path.raw = read_points(model.get_position()?)?;
        // Missing lines must not inherit a previous frame's optional overlay.
        for line in self.lanes.iter_mut().chain(&mut self.roads) {
            line.raw.clear();
        }
        for (index, line) in model.get_lane_lines()?.iter().enumerate() {
            self.lanes
                .get_mut(index)
                .ok_or(Error::Contract("more than four model lanes"))?
                .raw = read_points(line)?;
        }
        for (index, line) in model.get_road_edges()?.iter().enumerate() {
            self.roads
                .get_mut(index)
                .ok_or(Error::Contract("more than two model road edges"))?
                .raw = read_points(line)?;
        }
        self.probabilities = model.get_lane_line_probs()?.iter().collect();
        self.deviations = model.get_road_edge_stds()?.iter().collect();
        self.acceleration = model.get_acceleration()?.get_x()?.iter().collect();
        if let Some(scene) = v4_scene(model) {
            self.apply_scene(scene);
        }
        Ok(())
    }

    // Keep camera sample distances and heights. Check all six curves before
    // replacing any coordinates so malformed optional data cannot mix frames.
    fn apply_scene(&mut self, scene: model_data_v2::parallax_scene::Reader<'_>) -> Option<()> {
        let x = samples::<5>(scene.get_x().ok()?)?;
        let lanes = samples::<20>(scene.get_lane_lines_y().ok()?)?;
        let edges = samples::<10>(scene.get_road_edges_y().ok()?)?;
        let probs = samples::<4>(scene.get_lane_line_probs().ok()?)?;
        let stds = samples::<10>(scene.get_road_edge_stds().ok()?)?;
        if !x.windows(2).all(|w| w[0] < w[1])
            || self
                .lanes
                .iter()
                .chain(&self.roads)
                .any(|line| line.raw.is_empty())
        {
            return None;
        }
        let x = x.map(f64::from);
        let curves = lanes.chunks_exact(5).chain(edges.chunks_exact(5));
        for (line, y) in self.lanes.iter_mut().chain(&mut self.roads).zip(curves) {
            for point in &mut line.raw {
                let depth = f64::from(point.0[0]);
                if (x[0]..=x[4]).contains(&depth) {
                    let i = x[1..4].partition_point(|d| *d < depth);
                    let fraction = (depth - x[i]) / (x[i + 1] - x[i]);
                    let lateral =
                        f64::from(y[i]) + fraction * (f64::from(y[i + 1]) - f64::from(y[i]));
                    point.0[1] = lateral as f32;
                }
            }
        }
        self.probabilities = probs.to_vec();
        self.deviations = vec![stds[0], stds[5]];
        Some(())
    }
    pub fn probability(&self, index: usize) -> Result<f32, Error> {
        self.probabilities
            .get(index)
            .copied()
            .ok_or(Error::Contract("missing lane probability"))
    }
    pub fn deviation(&self, index: usize) -> Result<f32, Error> {
        self.deviations
            .get(index)
            .copied()
            .ok_or(Error::Contract("missing road deviation"))
    }
}
pub fn read_points(line: x_y_z_t_data::Reader<'_>) -> Result<Vec<ModelPoint>, Error> {
    let (xs, ys, zs) = (line.get_x()?, line.get_y()?, line.get_z()?);
    if xs.len() != ys.len() || xs.len() != zs.len() {
        return Err(Error::Contract("model XYZ dimensions"));
    }
    Ok((0..xs.len())
        .map(|i| ModelPoint([xs.get(i), ys.get(i), zs.get(i)]))
        .collect())
}

pub(super) fn v4_scene(
    model: model_data_v2::Reader<'_>,
) -> Option<model_data_v2::parallax_scene::Reader<'_>> {
    match model.get_parallax_head().ok()?.to_str().ok()? {
        "V4.0.7" | "V4.1.0" | "V4.1.1" | "V4.1.2" | "V4.1.3" | "V4.2.0" | "V4.2.1" | "V4.2.2" | "V4.2.5" | "V4.2.6" | "V4.2.7" | "V4.2.8" | "V4.2.9" | "V4.2.10" | "V4.2.11" | "V4.2.12" | "V4.2.13" | "V4.2.14" | "V4.2.20" | "V4.2.25" | "V4.3.1" | "V4.4.4" | "V4.4.6" => model.get_parallax_scene().ok(),
        _ => None,
    }
}

fn samples<const N: usize>(list: capnp::primitive_list::Reader<'_, f32>) -> Option<[f32; N]> {
    if list.len() as usize != N {
        return None;
    }
    let mut values = [0.; N];
    for (value, sample) in values.iter_mut().zip(list.iter()) {
        if !sample.is_finite() {
            return None;
        }
        *value = sample;
    }
    Some(values)
}

#[test]
fn parallax_scene_preserves_camera_depth_height_and_outside_samples() {
    fn camera_line(mut line: x_y_z_t_data::Builder<'_>) {
        line.set_x(&[0., 1., 2., 9., 10.][..]).unwrap();
        line.set_y(&[-5.; 5][..]).unwrap();
        line.set_z(&[1.; 5][..]).unwrap();
    }

    let mut common = Common::empty(false);
    for case in [
        "valid",
        "other_head",
        "short",
        "nan",
        "unordered",
        "no_edge",
    ] {
        let mut message = capnp::message::Builder::new_default();
        let mut model = message.init_root::<model_data_v2::Builder>();
        model.set_parallax_head(if case == "other_head" {
            "V3.9"
        } else {
            "V4.4.6"
        });
        let mut lanes = model.reborrow().init_lane_lines(4);
        for i in 0..4 {
            camera_line(lanes.reborrow().get(i));
        }
        let mut roads = model
            .reborrow()
            .init_road_edges(if case == "no_edge" { 1 } else { 2 });
        for i in 0..roads.len() {
            camera_line(roads.reborrow().get(i));
        }
        model.set_lane_line_probs(&[0.2; 4][..]).unwrap();
        model.set_road_edge_stds(&[0.3; 2][..]).unwrap();
        let mut scene = model.reborrow().init_parallax_scene();
        scene
            .set_x(&[1., 3., if case == "unordered" { 3. } else { 5. }, 7., 9.][..])
            .unwrap();
        let samples: [f32; 30] = std::array::from_fn(|i| i as f32);
        scene.set_lane_lines_y(&samples[..20]).unwrap();
        scene.set_road_edges_y(&samples[20..]).unwrap();
        scene.set_lane_line_probs(&[0.8; 4][..]).unwrap();
        let mut stds = [0.; 10];
        stds[5] = 0.75;
        if case == "nan" {
            stds[9] = f32::NAN;
        }
        scene
            .set_road_edge_stds(&stds[..if case == "short" { 9 } else { 10 }])
            .unwrap();

        common.raw(model.into_reader()).unwrap();
        if case == "valid" {
            for (index, line) in common.lanes.iter().chain(&common.roads).enumerate() {
                let start = (index * 5) as f32;
                assert_eq!(line.raw[0].0, [0., -5., 1.]);
                assert_eq!(line.raw[1].0, [1., start, 1.]);
                assert_eq!(line.raw[2].0, [2., start + 0.5, 1.]);
                assert_eq!(line.raw[3].0, [9., start + 4., 1.]);
                assert_eq!(line.raw[4].0, [10., -5., 1.]);
            }
            assert_eq!(common.probabilities, [0.8; 4]);
            assert_eq!(common.deviations, [0., 0.75]);
        } else {
            assert_eq!(common.lanes[0].raw[2].0, [2., -5., 1.], "{case}");
            assert_eq!(common.probabilities, [0.2; 4]);
            assert_eq!(common.deviations, [0.3; 2]);
            assert_eq!(common.roads[1].raw.is_empty(), case == "no_edge");
        }
    }
}
