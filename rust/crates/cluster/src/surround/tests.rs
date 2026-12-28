use super::{motion::SurroundMotion, signals::SignalClock};
use crate::{
    config::{light_theme, CLUSTER_CAMERA_VIEW_MODE_ROAD_CAMERA},
    models::{ClusterUiState, DetectedVehicle, ObjectKind},
    renderer::hud::effective_screen_mode,
    scene::SceneBuilder,
};

#[test]
fn both_surround_screens_use_the_default_layout_on_the_road_camera() {
    let mut state = ClusterUiState::default();
    for mode in [8, 9] {
        assert_eq!(effective_screen_mode(mode, &state), mode);
    }
    state.camera_view_mode = CLUSTER_CAMERA_VIEW_MODE_ROAD_CAMERA;
    for external_nav_active in [false, true] {
        state.external_nav_active = external_nav_active;
        for mode in [8, 9] {
            assert_eq!(
                effective_screen_mode(mode, &state),
                effective_screen_mode(0, &state)
            );
        }
    }
}

#[test]
fn motion_keeps_the_visible_shape_through_a_brief_camera_class_change() {
    let mut state = ClusterUiState {
        onroad: true,
        gear_text: Some("D".to_owned()),
        detected_vehicles: vec![DetectedVehicle {
            label: "L1".to_owned(),
            source: "radarState".to_owned(),
            longitudinal_m: 18.0,
            primary: true,
            radar_track_id: Some(12),
            object_kind: Some(ObjectKind::Truck),
            ..DetectedVehicle::default()
        }],
        ..ClusterUiState::default()
    };
    let mut builder = SceneBuilder::default();
    let mut motion = SurroundMotion::default();
    let theme = light_theme();
    let vehicle = |scene: &crate::scene::ClusterScene| {
        scene
            .vehicles
            .iter()
            .find(|vehicle| vehicle.model_key == Some(12))
            .and_then(|vehicle| vehicle.object_kind)
    };

    let mut scene = builder.build(&state, false, &theme, true, None);
    motion.update(&mut scene, &state, 10.0);
    assert_eq!(vehicle(&scene), Some(ObjectKind::Truck));

    state.detected_vehicles[0].object_kind = Some(ObjectKind::Car);
    let mut scene = builder.build(&state, false, &theme, true, None);
    motion.update(&mut scene, &state, 10.05);
    assert_eq!(vehicle(&scene), Some(ObjectKind::Truck));

    state.detected_vehicles.clear();
    let mut scene = builder.build(&state, false, &theme, true, None);
    motion.update(&mut scene, &state, 10.10);
    assert!(scene
        .vehicles
        .iter()
        .all(|vehicle| vehicle.source.is_empty()));
}

#[test]
fn hazard_flash_uses_one_clock_and_clears_both_sides_after_fade() {
    let mut flash = SignalClock::default();
    let (_, first) = flash.update(10.0, (true, true));
    let (_, bright) = flash.update(10.2, (true, true));
    assert!(bright > first);
    flash.update(10.3, (false, false));
    assert_eq!(flash.sides, (true, true));
    flash.update(10.66, (false, false));
    assert_eq!(flash.sides, (false, false));
}
