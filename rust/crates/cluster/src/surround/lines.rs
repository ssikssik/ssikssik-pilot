//! Road paint held still while the car is stopped.
use crate::{
    models::ClusterUiState,
    scene::{ClusterScene, MeshStrip},
};

/// `vEgo` can fluctuate a few cm/s at rest. Uses the measured value, never the
/// rounded speedometer, so the first moving frame is not delayed.
pub const STOP_KPH: f64 = 0.18;
const SETTLE_S: f64 = 0.35;
const CHANGE_S: f64 = 0.60;

#[derive(Clone, Debug, PartialEq)]
pub struct RoadLines {
    pub scene_shift_x_m: f64,
    pub road_edges: Vec<MeshStrip>,
    pub lane_markings: Vec<MeshStrip>,
}

#[derive(Clone, PartialEq)]
struct Context {
    fingerprint: String,
    camera_view_mode: i64,
    surround_view: bool,
    dark: bool,
}
#[derive(Clone, PartialEq)]
struct Layout {
    lanes: Vec<(usize, String, [u8; 3])>,
    edges: (bool, bool),
    drawn: (bool, bool),
}

#[derive(Default)]
pub struct StoppedRoadLines {
    last: Option<f64>,
    since: f64,
    changed: f64,
    context: Option<Context>,
    layout: Option<Layout>,
    pending: Option<Layout>,
    lines: Option<RoadLines>,
}

fn layout(state: &ClusterUiState, scene: &ClusterScene) -> Layout {
    Layout {
        lanes: state
            .lanes
            .iter()
            .enumerate()
            .filter(|(_, lane)| lane.visible)
            .map(|(index, lane)| (index, lane.style.clone(), lane.color))
            .collect(),
        edges: (
            state.left_road_edge_offset.is_some(),
            state.right_road_edge_offset.is_some(),
        ),
        drawn: (
            !scene.lane_markings.is_empty(),
            !scene.road_edges.is_empty(),
        ),
    }
}

impl StoppedRoadLines {
    pub fn reset(&mut self) {
        *self = Self::default();
    }

    pub fn update(
        &mut self,
        state: &ClusterUiState,
        scene: &ClusterScene,
        now: f64,
        dark: bool,
    ) -> Option<&RoadLines> {
        if !(0.0..=STOP_KPH).contains(&state.speed_kph) || state.lane_change_phase == "changing" {
            self.reset();
            return None;
        }
        let context = Context {
            fingerprint: state.car_fingerprint.clone(),
            camera_view_mode: state.camera_view_mode,
            surround_view: state.surround_view_active,
            dark,
        };
        let continuous = self
            .last
            .is_some_and(|last| (0.0..=0.4).contains(&(now - last)));
        if !continuous || self.context.as_ref() != Some(&context) {
            self.reset();
            self.since = now;
            self.context = Some(context);
        }
        self.last = Some(now);
        if now - self.since < SETTLE_S {
            return None;
        }
        // Changes in position, width and curvature are noise at rest. New or
        // lost markings must persist before they replace the held lines.
        let layout = layout(state, scene);
        if self.lines.is_some() {
            if self.layout.as_ref() == Some(&layout) {
                self.pending = None;
                return self.lines.as_ref();
            }
            if self.pending.as_ref() != Some(&layout) {
                self.pending = Some(layout.clone());
                self.changed = now;
            }
            if now - self.changed < CHANGE_S {
                return self.lines.as_ref();
            }
        }
        self.layout = Some(layout);
        self.pending = None;
        self.lines = Some(RoadLines {
            scene_shift_x_m: scene.scene_shift_x_m,
            road_edges: scene.road_edges.clone(),
            lane_markings: scene.lane_markings.clone(),
        });
        self.lines.as_ref()
    }
}
