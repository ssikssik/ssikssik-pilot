//! Read-only stock guidance for the external display (`cluster_stock_guidance.py`).
//! Never promote a junction to a route.
use serde::{Deserialize, Serialize};

/// Vehicle shape reported by the stock cluster camera.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum ObjectKind {
    Car,
    Truck,
    Person,
    Bicycle,
    Motorcycle,
    Cone,
}
impl ObjectKind {
    #[must_use]
    pub fn parse(text: &str) -> Option<Self> {
        Some(match text {
            "car" => Self::Car,
            "truck" => Self::Truck,
            "person" => Self::Person,
            "bicycle" => Self::Bicycle,
            "motorcycle" => Self::Motorcycle,
            "cone" => Self::Cone,
            _ => return None,
        })
    }
    /// Real width, length and height for kinds drawn with their own mesh.
    #[must_use]
    pub const fn surround_size(self) -> Option<(f64, f64, f64)> {
        match self {
            Self::Car => None,
            Self::Truck => Some((2.32, 6.59, 3.00)),
            Self::Person => Some((0.62, 0.59, 1.73)),
            Self::Bicycle => Some((0.61, 1.77, 1.59)),
            Self::Motorcycle => Some((0.81, 1.99, 1.51)),
            Self::Cone => Some((0.45, 0.45, 0.72)),
        }
    }
    #[must_use]
    pub const fn vulnerable(self) -> bool {
        matches!(self, Self::Person | Self::Bicycle | Self::Motorcycle)
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct ForkCurves {
    pub selected: [i32; 10],
    pub other: [i32; 10],
}
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct StockFork {
    pub selected_deg: f64,
    pub other_deg: f64,
    pub curves: Option<ForkCurves>,
}
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct StockTurn {
    pub info: i64,
    pub distance_m: f64,
    pub display_type: i64,
    pub path_fresh: bool,
    pub fork: Option<StockFork>,
    /// Signed selected city turn, positive right. Zero means unavailable.
    pub angle_deg: f64,
}
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct StockLanes {
    pub total: i64,
    /// One-based from the left; zero means unknown.
    pub current: i64,
    /// Boundary inference in the display, never a control input.
    pub estimated: bool,
}
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct LeadStartSample {
    pub track_id: i64,
    pub time_s: f64,
    pub distance_m: f64,
    pub relative_speed_mps: f64,
}
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct RearLamps {
    pub left: bool,
    pub right: bool,
    pub brake: bool,
}
/// Fresh `carControl` lateral and longitudinal activity.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct AssistActivity {
    pub lateral: bool,
    pub longitudinal: bool,
}

/// Short labels for the head-unit turn codes.
#[must_use]
pub fn turn_label(info: i64, display_type: i64, korean: bool) -> &'static str {
    let labels = match (info, display_type) {
        (10, 0x43) => ("회전교차로 출구", "Roundabout exit"),
        (10, 0x44) => ("회전교차로 우측 연결로", "Roundabout right bypass"),
        (10, 0x45) => ("회전교차로 좌측 방향 출구", "Roundabout exit to the left"),
        (10, 0x66) => ("회전교차로 통과", "Continue through roundabout"),
        (10, 0x60 | 0x61 | 0x68 | 0x69 | 0x6B) => ("회전교차로 진입", "Enter roundabout"),
        (10, _) => ("회전교차로", "Roundabout"),
        (1, 0x47 | 0x0D) => ("좌측 방향", "Slight left"),
        (9, _) => ("직진", "Straight"),
        (_, 0xA4 | 0x11 | 0x51 | 0x93 | 0x95) | (2 | 4, 0x2C) => ("우측 출구", "Right exit"),
        (_, 0xA1) => ("고속도로 진입", "Highway entry"),
        (1, _) => ("좌회전", "Left turn"),
        (2, _) => ("우회전", "Right turn"),
        (3, _) => ("좌측 분기", "Left fork"),
        (4, _) => ("우측 분기", "Right fork"),
        (6, _) => ("톨게이트", "Tollgate"),
        (7, _) => ("유턴", "U-turn"),
        (8, _) => ("목적지", "Destination"),
        _ => ("", ""),
    };
    if korean {
        labels.0
    } else {
        labels.1
    }
}

#[cfg(test)]
mod tests {
    use super::{turn_label, ObjectKind};

    #[test]
    fn labels_keep_roundabout_and_exit_detail() {
        assert_eq!(turn_label(10, 0x43, true), "회전교차로 출구");
        assert_eq!(turn_label(10, 0, false), "Roundabout");
        assert_eq!(turn_label(1, 0x47, false), "Slight left");
        assert_eq!(turn_label(2, 0x2C, true), "우측 출구");
        assert_eq!(turn_label(1, 0x2C, true), "좌회전");
        assert_eq!(turn_label(9, 0xA4, true), "직진");
        assert_eq!(turn_label(5, 0, true), "");
    }

    #[test]
    fn unknown_kinds_do_not_become_a_shape() {
        assert_eq!(ObjectKind::parse("unknown"), None);
        assert_eq!(ObjectKind::parse("cone"), Some(ObjectKind::Cone));
        assert!(ObjectKind::Car.surround_size().is_none());
    }
}
