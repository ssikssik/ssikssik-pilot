use super::{
    cluster_camera_view_is_road_camera, CLUSTER_PANEL_LAYOUT_DRIVING_LEFT,
    CLUSTER_PANEL_LAYOUT_DRIVING_RIGHT, CLUSTER_SCREEN_MODE_DEBUG, CLUSTER_SCREEN_MODE_DEBUG_GRAPH,
    CLUSTER_SCREEN_MODE_DEBUG_GRAPH_RIGHT, CLUSTER_SCREEN_MODE_DEBUG_SYSTEM,
    CLUSTER_SCREEN_MODE_DEFAULT, CLUSTER_SCREEN_MODE_FULLSCREEN_3D, CLUSTER_SCREEN_MODE_NAVI,
    CLUSTER_SCREEN_MODE_NAV_MODEL, CLUSTER_SCREEN_MODE_SURROUND,
    CLUSTER_SCREEN_MODE_SURROUND_MOTION, CLUSTER_SCREEN_MODE_TRIP_REPORT,
};
use num_traits::ToPrimitive;
use openpilot_ui_core::typed_text::integer_text;

#[must_use]
pub fn normalize_cluster_panel_layout(value: &str) -> i64 {
    let normalized = value
        .trim_matches(openpilot_startup_ui::text::whitespace)
        .to_lowercase();
    match normalized.as_str() {
        "default" | "driving-left" | "driving_left" | "camera-left" | "camera_left" => {
            CLUSTER_PANEL_LAYOUT_DRIVING_LEFT
        }
        "swapped" | "swap" | "driving-right" | "driving_right" | "camera-right"
        | "camera_right" => CLUSTER_PANEL_LAYOUT_DRIVING_RIGHT,
        _ => {
            if integer_text(&normalized).and_then(|v| v.parse::<i64>().ok())
                == Some(CLUSTER_PANEL_LAYOUT_DRIVING_RIGHT)
            {
                CLUSTER_PANEL_LAYOUT_DRIVING_RIGHT
            } else {
                CLUSTER_PANEL_LAYOUT_DRIVING_LEFT
            }
        }
    }
}

#[must_use]
pub fn normalize_cluster_screen_mode(value: &str) -> i64 {
    let normalized = value
        .trim_matches(openpilot_startup_ui::text::whitespace)
        .to_lowercase();
    match normalized.as_str() {
        "3d-fullscreen" | "3d_fullscreen" | "fullscreen-3d" | "fullscreen_3d" => {
            CLUSTER_SCREEN_MODE_FULLSCREEN_3D
        }
        "default" => CLUSTER_SCREEN_MODE_DEFAULT,
        "debug" => CLUSTER_SCREEN_MODE_DEBUG,
        "system" | "debug-system" | "debug_system" => CLUSTER_SCREEN_MODE_DEBUG_SYSTEM,
        "graph" | "graph-full" | "graph_full" | "debug-graph" | "debug_graph" => {
            CLUSTER_SCREEN_MODE_DEBUG_GRAPH
        }
        "graph-right" | "graph_right" | "debug-graph-right" | "debug_graph_right" => {
            CLUSTER_SCREEN_MODE_DEBUG_GRAPH_RIGHT
        }
        "trip-report" | "trip_report" | "report" | "driving-report" | "driving_report" => {
            CLUSTER_SCREEN_MODE_TRIP_REPORT
        }
        "navi" | "navigation" => CLUSTER_SCREEN_MODE_NAVI,
        "nav-model" => CLUSTER_SCREEN_MODE_NAV_MODEL,
        "surround" => CLUSTER_SCREEN_MODE_SURROUND,
        _ => integer_text(&normalized)
            .and_then(|v| v.parse::<i64>().ok())
            .filter(|value| {
                [
                    CLUSTER_SCREEN_MODE_FULLSCREEN_3D,
                    CLUSTER_SCREEN_MODE_DEFAULT,
                    CLUSTER_SCREEN_MODE_DEBUG,
                    CLUSTER_SCREEN_MODE_DEBUG_SYSTEM,
                    CLUSTER_SCREEN_MODE_DEBUG_GRAPH,
                    CLUSTER_SCREEN_MODE_DEBUG_GRAPH_RIGHT,
                    CLUSTER_SCREEN_MODE_TRIP_REPORT,
                    CLUSTER_SCREEN_MODE_NAVI,
                    CLUSTER_SCREEN_MODE_NAV_MODEL,
                    CLUSTER_SCREEN_MODE_SURROUND,
                    CLUSTER_SCREEN_MODE_SURROUND_MOTION,
                ]
                .contains(value)
            })
            .unwrap_or(CLUSTER_SCREEN_MODE_DEFAULT),
    }
}

#[must_use]
pub const fn cluster_screen_is_surround(mode: i64) -> bool {
    matches!(
        mode,
        CLUSTER_SCREEN_MODE_SURROUND | CLUSTER_SCREEN_MODE_SURROUND_MOTION
    )
}

/// USB refresh for the live HUD. Only the Surround screens have their own setting.
#[must_use]
pub fn cluster_live_usb_fps(
    screen_mode: i64,
    camera_view_mode: i64,
    egpu_active: bool,
    surround_fps: i64,
) -> f64 {
    if cluster_screen_is_surround(screen_mode)
        && !cluster_camera_view_is_road_camera(camera_view_mode)
    {
        return if surround_fps > 0 {
            surround_fps.clamp(5, 60).to_f64().unwrap_or(30.0)
        } else {
            30.0
        };
    }
    if egpu_active {
        5.0
    } else {
        10.0
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn nav_model_mode_is_accepted_as_carrot_takes_it() {
        assert_eq!(
            normalize_cluster_screen_mode("7"),
            CLUSTER_SCREEN_MODE_NAV_MODEL
        );
        assert_eq!(
            normalize_cluster_screen_mode(" nav-model "),
            CLUSTER_SCREEN_MODE_NAV_MODEL
        );
    }

    #[test]
    fn surround_modes_are_accepted_and_later_numbers_are_not() {
        for (text, expected) in [
            ("8", CLUSTER_SCREEN_MODE_SURROUND),
            (" Surround ", CLUSTER_SCREEN_MODE_SURROUND),
            ("9", CLUSTER_SCREEN_MODE_SURROUND_MOTION),
            ("10", CLUSTER_SCREEN_MODE_DEFAULT),
        ] {
            assert_eq!(normalize_cluster_screen_mode(text), expected);
        }
    }

    #[test]
    fn surround_rate_follows_its_setting_only_without_the_road_camera() {
        for (screen, camera, egpu, setting, expected) in [
            (8, 0, true, 30, 30.0),
            (9, 0, false, 45, 45.0),
            (9, 0, false, 0, 30.0),
            (8, 0, false, -3, 30.0),
            (8, 0, false, 2, 5.0),
            (8, 0, false, 90, 60.0),
            (0, 0, false, 30, 10.0),
            (7, 0, true, 30, 5.0),
        ] {
            let rate = cluster_live_usb_fps(screen, camera, egpu, setting);
            assert!((rate - expected).abs() < f64::EPSILON, "{screen} {setting}");
        }
        let camera = (0..=4)
            .find(|mode| cluster_camera_view_is_road_camera(*mode))
            .unwrap();
        assert!((cluster_live_usb_fps(8, camera, false, 30) - 10.0).abs() < f64::EPSILON);
        assert!((cluster_live_usb_fps(9, camera, true, 30) - 5.0).abs() < f64::EPSILON);
    }
}
