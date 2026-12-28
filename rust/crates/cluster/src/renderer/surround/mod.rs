mod guidance;
mod hud;
mod reduction;
mod signals;
mod vehicles;

use super::{ClusterUiRenderer, FrameClock, Result};
use crate::{
    config::{cluster_screen_is_surround, ClusterTheme, CLUSTER_SCREEN_MODE_SURROUND_MOTION},
    models::ClusterUiState,
    scene::{ClusterScene, MeshStrip},
    surround::{
        asphalt::asphalt,
        blindspot::BlindSpotCue,
        cue::TurnEdgePulse,
        floor::floor_effects,
        fork::{ForkProjection, ForkRoad},
        lamps::LampAnimation,
        lane_hint::LaneHint,
        lead_start::{start_glow, LeadStartCue},
        lines::StoppedRoadLines,
        maneuver::ManeuverRoad,
        mesh::{ground, Mesh, GROUND_Z_M},
        motion::{SurroundHeading, SurroundMotion},
        route_markings::stock_route_markings,
    },
};

#[derive(Default)]
pub(super) struct SurroundRenderer {
    active_mode: Option<i64>,
    driving: bool,
    enhanced: bool,
    pub(super) fork: ForkRoad,
    maneuver: ManeuverRoad,
    motion: SurroundMotion,
    heading: SurroundHeading,
    lines: StoppedRoadLines,
    blindspot: BlindSpotCue,
    lane: LaneHint,
    signal: TurnEdgePulse,
    signal_shader: signals::SignalShader,
    lead: LeadStartCue,
    lead_age: Option<f64>,
    lamps: LampAnimation,
    vehicles: vehicles::VehicleModels,
}

impl ClusterUiRenderer {
    pub(super) fn surround_active(&self, state: &ClusterUiState) -> bool {
        cluster_screen_is_surround(self.effective_screen_mode(state))
    }

    pub(super) fn prepare_surround_frame(
        &mut self,
        state: &ClusterUiState,
        clock: FrameClock,
        gear_screen: bool,
    ) {
        let mode = (!gear_screen && self.surround_active(state)).then_some(self.screen_mode);
        let gear = state.gear_text.as_deref().unwrap_or("").trim();
        let driving = mode.is_some()
            && state.onroad
            && matches!(
                gear.to_ascii_uppercase().as_str(),
                "D" | "B" | "L" | "1" | "2" | "3" | "4" | "5" | "6" | "7" | "8"
            );
        if mode != self.surround.active_mode || driving != self.surround.driving {
            let vehicles = std::mem::take(&mut self.surround.vehicles);
            let mut signal_shader = std::mem::take(&mut self.surround.signal_shader);
            signal_shader.clock.reset();
            self.surround = SurroundRenderer {
                vehicles,
                signal_shader,
                active_mode: mode,
                driving,
                enhanced: driving && mode == Some(CLUSTER_SCREEN_MODE_SURROUND_MOTION),
                ..SurroundRenderer::default()
            };
        }
        self.surround.lead_age = self.surround.lead.update(state, clock.monotonic, driving);
    }

    pub(super) fn surround_theme(&self) -> ClusterTheme {
        let mut theme = self.current_theme();
        (
            theme.bg,
            theme.road,
            theme.road_edge,
            theme.lane_marking_border,
            theme.path_body,
        ) = if theme.is_dark {
            (
                [23, 30, 40],
                [47, 54, 64],
                [70, 79, 89],
                [44, 44, 47, 0],
                [68, 131, 188, 146],
            )
        } else {
            (
                [201, 208, 214],
                [155, 164, 171],
                [164, 173, 181],
                [150, 146, 142, 0],
                [92, 166, 221, 158],
            )
        };
        if self.surround.enhanced {
            (theme.bg, theme.road) = if theme.is_dark {
                ([8, 12, 18], [47, 57, 70])
            } else {
                ([240, 244, 248], [162, 172, 183])
            };
        }
        theme
    }

    pub(super) fn update_surround_scene(
        &mut self,
        scene: &mut ClusterScene,
        state: &ClusterUiState,
        clock: FrameClock,
        theme: &ClusterTheme,
        fork: Option<&ForkProjection>,
    ) {
        if self.surround.enhanced {
            self.surround.motion.update(scene, state, clock.monotonic);
        }
        if let Some(projection) = fork {
            *scene = projection.draw(scene.clone(), theme.is_dark);
        }
        self.surround
            .heading
            .update(&mut scene.vehicles, clock.monotonic);
        if scene.fork_path || state.stock_turn.is_none() {
            self.surround.maneuver = ManeuverRoad::default();
            return;
        }
        scene.maneuver_path =
            self.surround
                .maneuver
                .markings(state, scene, theme.is_dark, clock.monotonic);
        if scene.maneuver_path.is_empty() {
            scene.maneuver_path = stock_route_markings(state, &scene.planned_path, theme.is_dark);
        }
    }

    pub(super) fn draw_surround_scene(
        &mut self,
        scene: &ClusterScene,
        state: &ClusterUiState,
        clock: FrameClock,
        theme: &ClusterTheme,
    ) -> Result<()> {
        self.prepare_surround_models(scene, state)?;
        self.gfx.begin_mode3d(&scene.camera)?;
        let result = self.gfx.push_matrix().and_then(|()| {
            let result = self
                .gfx
                .translate(scene.scene_shift_x_m, 0., 0.)
                .and_then(|()| self.draw_surround_geometry(scene, state, clock, theme));
            result.and(self.gfx.pop_matrix())
        });
        result.and(self.gfx.end_mode3d())?;
        let cut_ins: Vec<_> = scene
            .vehicles
            .iter()
            .filter(|vehicle| vehicle.cut_in)
            .cloned()
            .collect();
        self.draw_vehicle_badges(
            &cut_ins,
            &scene.camera,
            scene.scene_shift_x_m,
            0,
            state.radar_source_color_mode,
        )
    }

    fn draw_surround_geometry(
        &mut self,
        scene: &ClusterScene,
        state: &ClusterUiState,
        clock: FrameClock,
        theme: &ClusterTheme,
    ) -> Result<()> {
        let held = self
            .surround
            .driving
            .then(|| {
                self.surround
                    .lines
                    .update(state, scene, clock.monotonic, theme.is_dark)
                    .cloned()
            })
            .flatten();
        let (edges, markings, offset) =
            held.as_ref()
                .map_or((&scene.road_edges, &scene.lane_markings, 0.), |lines| {
                    (
                        &lines.road_edges,
                        &lines.lane_markings,
                        lines.scene_shift_x_m - scene.scene_shift_x_m,
                    )
                });
        let floor = if self.surround.enhanced {
            asphalt(edges, state.lane_width_m, offset, theme, GROUND_Z_M)
        } else {
            ground(theme)
        };
        self.draw_surround_mesh(&floor)?;
        if self.surround.driving {
            let wash = self.surround.blindspot.update(
                scene,
                state,
                clock.monotonic,
                GROUND_Z_M,
                self.surround.enhanced,
            );
            self.draw_surround_mesh(&wash)?;
        }
        self.draw_surround_strips(&scene.highlight_lanes, 0.)?;
        self.draw_surround_strips(edges, offset)?;
        self.draw_surround_strips(markings, offset)?;
        self.draw_surround_strips(&scene.planned_path, 0.)?;
        self.draw_surround_strips(&scene.maneuver_path, 0.)?;
        if self.surround.enhanced {
            self.draw_ground_overlay(&floor_effects(&scene.vehicles, theme.is_dark))?;
        }
        if let Some((sample, age)) = state.lead_start_sample.zip(self.surround.lead_age) {
            let glow = scene
                .vehicles
                .iter()
                .find(|vehicle| vehicle.primary && vehicle.model_key == Some(sample.track_id))
                .and_then(|vehicle| start_glow(vehicle, GROUND_Z_M, age));
            if let Some(glow) = glow {
                self.draw_ground_overlay(&glow)?;
            }
        }
        self.draw_surround_vehicles(scene, state, clock)
    }

    fn draw_surround_strips(&mut self, strips: &[MeshStrip], offset: f64) -> Result<()> {
        for strip in strips {
            if offset.abs() > 0.0001 {
                let mut strip = strip.clone();
                strip.x_offset_m += offset;
                self.draw_strip(&strip)?;
            } else {
                self.draw_strip(strip)?;
            }
        }
        Ok(())
    }

    fn draw_ground_overlay(&mut self, mesh: &Mesh) -> Result<()> {
        self.gfx.flush_batch()?;
        self.gfx.depth_mask(false)?;
        self.draw_surround_mesh(mesh)
            .and(self.gfx.flush_batch())
            .and(self.gfx.depth_mask(true))
    }

    pub(in crate::renderer) fn draw_surround_mesh(&mut self, mesh: &Mesh) -> Result<()> {
        if mesh.0.is_empty() {
            return Ok(());
        }
        self.gfx.begin_vertices(4)?; // RL_TRIANGLES
        let result = mesh.0.iter().try_for_each(|vertex| {
            self.gfx.color4(vertex.color)?;
            self.gfx.vertex3(vertex.point)
        });
        result.and(self.gfx.end_vertices())
    }
}
