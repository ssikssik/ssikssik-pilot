use super::super::{
    gear::vehicle::{ego_model_name, park_material, MODELS},
    world::{obj::ObjMesh, vehicle_has_lead_one_metrics},
    ClusterUiRenderer, FrameClock, Graphics, ModelResource, Result,
};
use crate::{
    config::{AMBER, GLASS_DOME_BODY, RED, WHITE},
    models::{ClusterUiState, ObjectKind},
    scene::{glass_dome_sedan_geometry, ClusterScene, EgoModel, Vec3, VehicleBox, LEAD_BLUE},
    surround::{
        lamps::{ground_lights, lamp_faces},
        mesh::{soft_shadow, GROUND_Z_M},
    },
};
use num_traits::ToPrimitive;
use openpilot_startup_ui::renderer::ShaderResource;
use std::{collections::BTreeMap, path::Path};

#[derive(Default)]
pub(super) struct VehicleModels {
    models: BTreeMap<&'static str, Option<ModelResource>>,
    shader: Option<ShaderResource>,
    shader_attempted: bool,
}

impl VehicleModels {
    fn prepare_shader(&mut self, gfx: &mut Graphics, eye: Vec3) -> Result<()> {
        let backend = gfx.backend()?;
        if !self.shader_attempted {
            self.shader_attempted = true;
            let (vertex_header, fragment_header) = if backend.desktop_gl() {
                ("#version 330\n#define IN in\n#define OUT out\n",
                 "#version 330\n#define IN in\nout vec4 finalColor;\n#define OUTCOLOR finalColor\n")
            } else {
                ("#define IN attribute\n#define OUT varying\n",
                 "#ifdef GL_ES\nprecision mediump float;\n#endif\n#define IN varying\n#define OUTCOLOR gl_FragColor\n")
            };
            let vertex = format!("{vertex_header}{}", include_str!("vehicle.vert"));
            let fragment = format!("{fragment_header}{}", include_str!("vehicle.frag"));
            match backend.load_shader(&vertex, &fragment) {
                Ok(shader) if backend.shader_has_uniform(&shader, "viewPos")? => {
                    backend.shader_vec3(&shader, "lightDir", [-0.35, -0.45, 0.82])?;
                    self.shader = Some(shader);
                }
                Ok(_) => eprintln!("Surround HUD vehicle lighting shader unavailable"),
                Err(error) => eprintln!("Surround HUD vehicle lighting shader: {error}"),
            }
        }
        if let Some(shader) = &self.shader {
            backend.shader_vec3(
                shader,
                "viewPos",
                [eye.x, eye.y, eye.z].map(|value| value.to_f32().unwrap_or(0.)),
            )?;
        }
        Ok(())
    }

    fn prepare(&mut self, gfx: &mut Graphics, root: &Path, name: &'static str) {
        let shader = self.shader.as_ref();
        self.models.entry(name).or_insert_with(|| {
            let relative = match name {
                "k8" => "k8/k8_cluster.obj".to_owned(),
                "ev4" => "ev4/ev4_cluster.obj".to_owned(),
                "ev6" => "ev6/ev6_cluster.obj".to_owned(),
                "truck" | "person" | "bicycle" | "motorcycle" | "cone" => {
                    format!("road_users/{name}.obj")
                }
                _ => format!("others/{name}_cluster.obj"),
            };
            let path = root.join(MODELS).join(relative);
            let result = (|| -> Result<ModelResource> {
                let mesh = ObjMesh::load_with(&path, park_material)?;
                let mesh = gfx.mesh(&mesh.vertices, &mesh.normals, &mesh.colors)?;
                gfx.upload_mesh(&mesh, false)?;
                let model = gfx.model_from_mesh(mesh)?;
                if let Some(shader) = shader {
                    gfx.backend()?.model_shader(&model, shader)?;
                }
                Ok(model)
            })();
            match result {
                Ok(model) => Some(model),
                Err(error) => {
                    eprintln!("Surround HUD model {name}: {error}");
                    None
                }
            }
        });
    }
}

fn object_asset(kind: Option<ObjectKind>) -> Option<&'static str> {
    match kind? {
        ObjectKind::Truck => Some("truck"),
        ObjectKind::Person => Some("person"),
        ObjectKind::Bicycle => Some("bicycle"),
        ObjectKind::Motorcycle => Some("motorcycle"),
        ObjectKind::Cone => Some("cone"),
        ObjectKind::Car => None,
    }
}

impl ClusterUiRenderer {
    pub(super) fn prepare_surround_models(
        &mut self,
        scene: &ClusterScene,
        state: &ClusterUiState,
    ) -> Result<()> {
        let models = &mut self.surround.vehicles;
        models.prepare_shader(&mut self.gfx, scene.camera.position)?;
        for vehicle in &scene.vehicles {
            let name = if vehicle.source.is_empty() {
                Some(ego_model_name(&state.car_fingerprint))
            } else {
                object_asset(vehicle.object_kind)
            };
            if let Some(name) = name {
                models.prepare(&mut self.gfx, &self.root, name);
            }
        }
        Ok(())
    }

    pub(super) fn draw_surround_vehicles(
        &mut self,
        scene: &ClusterScene,
        state: &ClusterUiState,
        clock: FrameClock,
    ) -> Result<()> {
        let levels = self
            .surround
            .lamps
            .update(state.rear_lamps, clock.monotonic);
        self.gfx.flush_batch()?;
        self.gfx.culling(false)?;
        let result = (|| {
            self.gfx.depth_mask(false)?;
            let shadows = (|| {
                for vehicle in &scene.vehicles {
                    if !self.surround.enhanced && vehicle.object_kind != Some(ObjectKind::Cone) {
                        self.draw_surround_mesh(&soft_shadow(vehicle))?;
                    }
                    if vehicle.ego_model == EgoModel::K8 && levels.any() {
                        self.draw_surround_mesh(&ground_lights(vehicle, levels, GROUND_Z_M))?;
                    }
                }
                Ok(())
            })();
            shadows
                .and(self.gfx.flush_batch())
                .and(self.gfx.depth_mask(true))?;
            for vehicle in &scene.vehicles {
                self.draw_surround_vehicle(vehicle, state)?;
                if vehicle.ego_model == EgoModel::K8 && levels.any() {
                    self.gfx.flush_batch()?;
                    self.gfx.depth_mask(false)?;
                    let drawn = self.draw_surround_mesh(&lamp_faces(vehicle, levels, true));
                    let flushed = self.gfx.flush_batch();
                    let restore = self.gfx.depth_mask(true);
                    drawn.and(flushed).and(restore)?;
                }
            }
            Ok(())
        })();
        result
            .and(self.gfx.flush_batch())
            .and(self.gfx.culling(true))
    }

    fn draw_surround_vehicle(
        &mut self,
        vehicle: &VehicleBox,
        state: &ClusterUiState,
    ) -> Result<()> {
        let ego = vehicle.source.is_empty();
        let body = if !ego
            && self.surround.enhanced
            && !vehicle.cut_in
            && !matches!(
                vehicle.object_kind,
                Some(ObjectKind::Person | ObjectKind::Bicycle | ObjectKind::Cone)
            )
            && vehicle_has_lead_one_metrics(vehicle)
        {
            LEAD_BLUE
        } else {
            [
                vehicle.body_color[0],
                vehicle.body_color[1],
                vehicle.body_color[2],
            ]
        };
        let name = if ego {
            Some(ego_model_name(&state.car_fingerprint))
        } else {
            object_asset(vehicle.object_kind)
        };
        if let Some((name, model)) = name.and_then(|name| {
            self.surround
                .vehicles
                .models
                .get(name)?
                .as_ref()
                .map(|model| (name, model))
        }) {
            let scale = if ego && name == "ev6" {
                Vec3::new(
                    vehicle.width_m / 0.878,
                    vehicle.length_m,
                    vehicle.height_m / 1.065,
                )
            } else if ego {
                Vec3::new(vehicle.width_m, vehicle.length_m, vehicle.height_m)
            } else {
                Vec3::new(1., 1., 1.)
            };
            let [r, g, b] = if ego {
                WHITE
            } else if vehicle.cut_in {
                [255, 150, 30]
            } else if [RED, AMBER, LEAD_BLUE].contains(&body) {
                body
            } else {
                WHITE
            };
            let alpha = (92. + 163. * vehicle.confidence.clamp(0., 1.))
                .to_u8()
                .unwrap_or(255);
            return self.gfx.draw_model_ex(
                model,
                Vec3::new(vehicle.center.x, vehicle.center.y, 0.035),
                Vec3::new(0., 0., 1.),
                (-vehicle.forward_x).atan2(vehicle.forward_y).to_degrees(),
                scale,
                [r, g, b, alpha],
            );
        }

        let mut painted = vehicle.clone();
        if !ego && state.radar_source_color_mode == 0 {
            painted.primary = false;
            painted.cut_in = false;
            let [r, g, b] = if body == LEAD_BLUE {
                LEAD_BLUE
            } else {
                GLASS_DOME_BODY
            };
            painted.body_color = [r, g, b, vehicle.body_color[3]];
            if body == LEAD_BLUE {
                painted.side_color = [36, 102, 173, vehicle.body_color[3]];
                painted.rear_color = [41, 123, 209, vehicle.body_color[3]];
            }
        }
        let sedan = glass_dome_sedan_geometry(&painted);
        let mut mesh = crate::surround::mesh::Mesh::default();
        for quad in sedan.quads {
            mesh.quad(quad.points, quad.color, quad.color);
        }
        self.draw_surround_mesh(&mesh)?;
        for (a, b) in sedan.edges {
            self.gfx.line3d(a, b, painted.outline_color)?;
        }
        Ok(())
    }
}
