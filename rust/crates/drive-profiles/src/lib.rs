//! Same exact-fingerprint capabilities as opendbc.car.drive_profiles.
//! Parse the embedded table once, never read files on the control thread.
use std::{collections::BTreeMap, sync::OnceLock};

const TABLE: &str = include_str!("../../../../opendbc_repo/opendbc/car/drive_profiles.json");

#[derive(Default, Debug, Clone, Copy, PartialEq, serde::Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct Profile {
    pub require_drive_gear: bool,
    pub turn_brake_guard: bool,
    pub accel_transitions: bool,
    pub poll_live_tracks: bool,
    pub early_route_turn: bool,
    pub narrow_curve: bool,
    pub lead_margin: bool,
    pub propulsion_guard: bool,
    pub lane_change_rise_mps3: f64,
    pub ignored_lead_cap_mps2: f64,
    pub closing_merge_coast: bool,
    pub lane_clear_s: f64,
    pub prefer_second_lane: bool,
    pub route_notice: bool,
    pub turn_apex: bool,
    pub jetlink_handback: bool,
    pub hyundai_city_signal: bool,
    pub hyundai_angle_damping: bool,
    pub hyundai_pass_recovery: bool,
    pub hyundai_steering_release_only: bool,
    pub hyundai_stop_motion: bool,
    pub hyundai_lead_restart: bool,
    pub hyundai_wrapped_nav: bool,
}

fn decode(value: serde_json::Value) -> Option<Profile> {
    if !value.is_object() {
        return None;
    }
    let p: Profile = serde_json::from_value(value).ok()?;
    let rise = p.lane_change_rise_mps3;
    let cap = p.ignored_lead_cap_mps2;
    ([rise, cap, p.lane_clear_s]
        .iter()
        .all(|v| v.is_finite() && *v >= 0.)
        && (rise > 0.) == (cap > 0.)
        && (!(p.prefer_second_lane || p.hyundai_city_signal) || p.lane_clear_s > 0.))
        .then_some(p)
}

pub fn drive_profile(fingerprint: &str) -> Profile {
    static PROFILES: OnceLock<BTreeMap<String, Profile>> = OnceLock::new();
    let profiles = PROFILES.get_or_init(|| {
        serde_json::from_str::<BTreeMap<String, serde_json::Value>>(TABLE)
            .unwrap_or_default()
            .into_iter()
            .filter_map(|(key, row)| Some((key, decode(row)?)))
            .collect()
    });
    if fingerprint.is_empty() {
        return Profile::default();
    }
    profiles.get(fingerprint).copied().unwrap_or_default()
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    #[test]
    fn every_registered_profile_is_valid_and_exact() {
        let rows: BTreeMap<String, serde_json::Value> = serde_json::from_str(TABLE).unwrap();
        for (key, value) in rows {
            assert!(!key.is_empty());
            assert_eq!(decode(value), Some(drive_profile(&key)));
        }
        let p = drive_profile("KIA_EV4");
        assert!(p.early_route_turn && p.narrow_curve && p.lead_margin && p.propulsion_guard);
        assert!(p.prefer_second_lane && p.hyundai_wrapped_nav && p.hyundai_angle_damping);
        assert!(p.hyundai_steering_release_only);
        assert!(p.require_drive_gear);
        assert!(!drive_profile("KIA_EV6").require_drive_gear);
        assert!(!drive_profile("GENESIS_GV80").require_drive_gear);
        assert!(!drive_profile("KIA_EV6").hyundai_steering_release_only);
        assert!(!drive_profile("GENESIS_GV80").hyundai_steering_release_only);
        assert_eq!(
            (
                p.lane_clear_s,
                p.lane_change_rise_mps3,
                p.ignored_lead_cap_mps2
            ),
            (0.8, 0.9, 0.8)
        );
        for id in ["", "KIA_EV4 ", "kia_ev4", "KIA_EV4_GT_UNKNOWN"] {
            assert_eq!(drive_profile(id), Profile::default());
        }
    }

    #[test]
    fn capabilities_are_independent_and_invalid_entries_fail_closed() {
        assert_eq!(
            decode(json!({"narrow_curve": true})),
            Some(Profile {
                narrow_curve: true,
                ..Profile::default()
            })
        );
        for row in [
            json!({"lane_clear_s": -1}),
            json!({"narrow_curve": 1}),
            json!({"hyundai_steering_release_only": 1}),
            json!({"prefer_second_lane": true}),
            json!({"lane_change_rise_mps3": 0.9}),
            json!({"lane_clear_s": true}),
            json!({"unknown": true}),
            json!([]),
        ] {
            assert_eq!(decode(row), None);
        }
    }
}
