mod vehicle;
use crate::{
    json_fields::{array, field, fields, key, set},
    settings::Catalog,
    settings_menu::count_items,
    Error, Value,
};
use std::collections::HashSet;
pub(crate) use vehicle::Vehicle;

// Preview values only. ssikssik_settings_check.py compares them with
// t_follow.py. No saved preference or control value is modified here.
pub(crate) fn gap_times() -> Value {
    Value::object(
        [("-2", 50), ("-1", 70), ("0", 100), ("1", 120)].map(|(key, percent)| {
            let values = [110_i64, 120, 140, 160]
                .into_iter()
                .map(|base| Value::integer(base * percent / 100))
                .collect();
            (key, Value::Array(values))
        }),
    )
}

fn hidden(item: &Value, vehicle: &Vehicle, device: &str) -> Result<bool, Error> {
    if !item.get("name").truth() {
        return Ok(false);
    }
    let name = item.get("name").string()?;
    let gain = vehicle.brand == "hyundai"
        && vehicle.ray_pedal_control
        && matches!(
            name.as_str(),
            "LongTuningKpV" | "LongTuningKiV" | "LongTuningKf"
        );
    if !gain && !vehicle.brand.is_empty() && item.has("hidden_brands") {
        for candidate in array(item.get("hidden_brands"))? {
            if candidate.string()?.trim().to_lowercase() == vehicle.brand {
                return Ok(true);
            }
        }
    }
    // Only the Python HUD's Surround screens (8 and 9) use this rate.
    if name == "ClusterHudSurroundFps"
        || vehicle.hidden.contains(&name.as_str())
        || (!vehicle.oem_rear_bsm && name.starts_with("AutoOvertake"))
        || (!vehicle.hda1_ccnc && item.get("visible_hda1").truth())
        || (!vehicle.usb2can && item.get("usb2can_only").truth())
        || (vehicle.external_hud_off && item.get("group").text_eq("외부 HUD"))
    {
        return Ok(true);
    }
    if !device.is_empty()
        && item.has("hidden_devices")
        && array(item.get("hidden_devices"))?
            .iter()
            .any(|d| d.text_eq(device))
    {
        return Ok(true);
    }
    if vehicle.fingerprint.is_empty() || vehicle.brand.is_empty() {
        return Ok(false);
    }
    Ok((vehicle.brand != "tesla" && name.starts_with("Tesla"))
        || (name == "EV4ShudderDamping"
            && !(vehicle.brand == "hyundai" && vehicle.fingerprint == "KIA_EV4"))
        || (vehicle.angle && item.get("group").text_eq("조향토크"))
        || (!vehicle.angle && !vehicle.torque && name.starts_with("LateralTorque")))
}

impl Catalog {
    pub fn for_brand(&self, brand: &str, ray_pedal_control: bool) -> Result<Self, Error> {
        self.for_device(
            &Vehicle {
                brand: brand.trim().to_lowercase(),
                ray_pedal_control,
                ..Vehicle::default()
            },
            "",
        )
    }

    pub(crate) fn for_device(&self, vehicle: &Vehicle, device: &str) -> Result<Self, Error> {
        let mut result = self.clone();
        let mut removed = HashSet::new();
        if let Value::Object(groups) = &mut result.groups {
            for (_, items) in groups.iter_mut() {
                if let Value::Array(items) = items {
                    for item in items.iter() {
                        if hidden(item, vehicle, device)? {
                            removed.insert(key(item.get("name"))?);
                        }
                    }
                    items.retain(|item| !matches!(item.get("name"), Value::Text(name) if removed.contains(name)));
                }
            }
            if removed.is_empty() {
                return Ok(result);
            }
            groups.retain(|(name, items)| {
                items.truth()
                    || !["조향토크", "외부 HUD"]
                        .iter()
                        .any(|empty| name.iter().copied().eq(empty.chars().map(u32::from)))
            });
        }
        let mut group_list = array(&result.groups_list)?.clone();
        group_list.retain(|group| {
            result
                .groups
                .has(&group.get("group").string().unwrap_or_default())
        });
        for group in &mut group_list {
            let group_key = key(group.get("group"))?;
            let count = match field(fields(&result.groups)?, &group_key) {
                Some(items) => array(items)?
                    .iter()
                    .filter(|item| {
                        !item.get("detail_parent").truth() && !item.get("search_only").truth()
                    })
                    .count(),
                None => 0,
            };
            set(group, "count", Value::integer(count))?;
        }
        result.groups_list = Value::Array(group_list);
        if !matches!(result.categories, Value::Null) {
            let mut categories = array(&result.categories)?.clone();
            for category in &mut categories {
                let mut groups = array(category.get("groups"))?.clone();
                for group in &mut groups {
                    let mut section_list = array(group.get("sections"))?.clone();
                    for section in &mut section_list {
                        let items = array(section.get("items"))?
                            .iter()
                            .filter(
                                |name| !matches!(name, Value::Text(name) if removed.contains(name)),
                            )
                            .cloned()
                            .collect();
                        set(section, "items", Value::Array(items))?;
                    }
                    section_list.retain(|section| section.get("items").truth());
                    let count = count_items(&section_list, &result.by_name)?;
                    set(group, "sections", Value::Array(section_list))?;
                    set(group, "count", Value::integer(count))?;
                }
                groups.retain(|group| group.get("count").truth());
                set(category, "groups", Value::Array(groups))?;
            }
            result.categories = Value::Array(categories);
        }
        Ok(result)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn catalog() -> Catalog {
        Catalog::from_data(
            Value::parse(
                r#"{"params":[
            {"name":"TFollowPreset"},
            {"name":"TFollowDecelBoost","group":"차간거리","default":0,"descr":"0%","edescr":"0%","cdescr":"0%"},
            {"name":"WideTurnGuide","group":"개발자 설정"},
            {"name":"CcncLaneTypeDetection","visible_hda1":true},
            {"name":"SoundVolumeAdjust","min":5},
            {"name":"SoundVolumeAdjustEngage","min":1},
            {"name":"AutoOvertakeEnabled","group":"Overtake"},
            {"name":"AutoOvertakeReturnEnabled","group":"Overtake"},
            {"name":"AutoOvertakeMaxDropPct","group":"Overtake","min":0,"max":70,"default":30,"descr":"0%","edescr":"0%","cdescr":"0%"},
            {"name":"Simple","hidden_devices":["mici"]},
            {"name":"LateralTorqueKp","group":"조향토크"},
            {"name":"ManualTurnIndicator","group":"방향지시등","usb2can_only":true},
            {"name":"ClusterHud","group":"외부 HUD"}
        ]}"#,
            )
            .unwrap(),
        )
        .unwrap()
    }

    #[test]
    fn turn_guide_is_visible_across_brands() {
        let source = catalog();
        for (brand, fingerprint) in [
            ("", ""),
            ("hyundai", "KIA_EV4"),
            ("hyundai", "KIA_EV6"),
            ("toyota", "TOYOTA_PRIUS"),
            ("tesla", "TESLA_MODEL_Y"),
        ] {
            let car = Vehicle {
                brand: brand.into(),
                fingerprint: fingerprint.into(),
                ..Vehicle::default()
            };
            let catalog = source.for_device(&car, "mici").unwrap();
            let visible = array(catalog.groups.get("개발자 설정")).is_ok_and(|items| {
                items
                    .iter()
                    .any(|item| item.get("name").text_eq("WideTurnGuide"))
            });
            assert!(visible);
        }
    }

    #[test]
    fn gap_table_is_shared_while_visibility_is_per_vehicle() {
        let source = catalog();
        let ev4 = Vehicle {
            brand: "hyundai".into(),
            fingerprint: "KIA_EV4".into(),
            angle: true,
            hda1_ccnc: true,
            ..Vehicle::default()
        };
        let menus = source.for_device(&ev4, "mici").unwrap();
        assert_eq!(
            &array(menus.groups.get("차간거리")).unwrap()[0],
            source.by_name.get("TFollowDecelBoost")
        );
        assert!(!menus.groups.has("조향토크"));
        let items = array(menus.groups.get("기타")).unwrap();
        assert!(items
            .iter()
            .any(|item| item.get("name").text_eq("CcncLaneTypeDetection")));
        assert!(!items.iter().any(|item| item.get("name").text_eq("Simple")));
        assert_eq!(
            items[0].get("gap_times_cs").get("-2"),
            &Value::parse("[55,60,70,80]").unwrap()
        );
        let plain = source.for_brand("", false).unwrap();
        let items = array(plain.groups.get("기타")).unwrap();
        assert!(items.iter().any(|item| item.get("name").text_eq("Simple")));
        assert!(!items
            .iter()
            .any(|item| item.get("name").text_eq("CcncLaneTypeDetection")));
        assert_eq!(
            items[0].get("gap_times_cs").get("-2"),
            &Value::parse("[55,60,70,80]").unwrap()
        );
        assert!(plain.groups.has("조향토크"));
    }

    #[test]
    fn ev4_uses_the_shared_speed_drop_setting() {
        let source = catalog();
        let vehicle = Vehicle {
            brand: "hyundai".into(),
            fingerprint: "KIA_EV4".into(),
            oem_rear_bsm: true,
            ..Vehicle::default()
        };
        let visible = source.for_device(&vehicle, "mici").unwrap();
        let setting = array(visible.groups.get("Overtake"))
            .unwrap()
            .iter()
            .find(|item| item.get("name").text_eq("AutoOvertakeMaxDropPct"))
            .unwrap();
        assert_eq!(setting, source.by_name.get("AutoOvertakeMaxDropPct"));
    }

    #[test]
    fn overtake_group_requires_rear_bsm_and_does_not_mutate_the_catalog() {
        let source = catalog();
        for oem_rear_bsm in [false, true, false] {
            let vehicle = Vehicle {
                oem_rear_bsm,
                ..Vehicle::default()
            };
            let visible = source.for_device(&vehicle, "mici").unwrap();
            assert_eq!(
                array(visible.groups.get("Overtake")).unwrap().len(),
                if oem_rear_bsm { 3 } else { 0 }
            );
        }
    }

    #[test]
    fn manual_signal_is_opt_in_and_visible_without_usb2can() {
        let raw = include_str!("../../../../openpilot/selfdrive/ssikssik_settings.json");
        let catalog = Catalog::from_data(Value::parse(raw).unwrap()).unwrap();
        let manual = catalog.by_name.get("ManualLaneChangeIndicator");
        assert!(manual.get("control").text_eq("toggle"));
        assert!(manual.get("default").number_eq(0));
        assert!(!manual.get("usb2can_only").truth());
        for key in ["descr", "edescr", "cdescr"] {
            assert!(manual.get(key).string().unwrap().contains("SPAS"));
        }
        let related = array(manual.get("related")).unwrap();
        for key in ["AutoBlinkerControl", "CanfdBlinkerKick"] {
            assert_eq!(related.iter().filter(|name| name.text_eq(key)).count(), 1);
        }
        for fingerprint in ["KIA_K8_HEV_PE", "KIA_EV4"] {
            for usb2can in [false, true] {
                let car = Vehicle {
                    brand: "hyundai".into(),
                    fingerprint: fingerprint.into(),
                    usb2can,
                    ..Vehicle::default()
                };
                let menu = catalog.for_device(&car, "mici").unwrap();
                let items = array(menu.groups.get("방향지시등")).unwrap();
                let shown = |name: &str| items.iter().any(|item| item.get("name").text_eq(name));
                assert!(shown("ManualLaneChangeIndicator"));
                assert!(shown("CanfdBlinkerKick"));
                for key in [
                    "ManualTurnIndicator",
                    "ModelDesireIndicator",
                    "ModelPathIndicator",
                ] {
                    assert_eq!(shown(key), usb2can);
                }
            }
        }
    }

    #[test]
    fn usb2can_settings_follow_only_the_developer_switch() {
        let source = catalog();
        let listed = |vehicle: &Vehicle| {
            let menus = source.for_device(vehicle, "mici").unwrap();
            menus.groups.get("방향지시등").truth()
                && array(menus.groups.get("방향지시등"))
                    .unwrap()
                    .iter()
                    .any(|item| item.get("name").text_eq("ManualTurnIndicator"))
        };
        let ev4 = |usb2can| Vehicle {
            brand: "hyundai".into(),
            fingerprint: "KIA_EV4".into(),
            angle: true,
            usb2can,
            ..Vehicle::default()
        };
        assert!(!listed(&Vehicle::default()));
        assert!(!listed(&ev4(false)));
        assert!(listed(&ev4(true)));
        assert!(listed(&Vehicle {
            usb2can: true,
            ..Vehicle::default()
        }));
        // Hiding a row leaves the source catalog, and so the value, intact.
        assert!(source
            .by_name
            .get("ManualTurnIndicator")
            .get("usb2can_only")
            .truth());
    }

    #[test]
    fn external_hud_menu_follows_the_device_switch() {
        let source = catalog();
        for external_hud_off in [false, true] {
            let vehicle = Vehicle {
                external_hud_off,
                ..Vehicle::default()
            };
            let menus = source.for_device(&vehicle, "mici").unwrap();
            assert_eq!(menus.groups.has("외부 HUD"), !external_hud_off);
            assert_eq!(
                array(&menus.groups_list)
                    .unwrap()
                    .iter()
                    .any(|group| group.get("group").text_eq("외부 HUD")),
                !external_hud_off
            );
        }
        // Hiding a row leaves the source catalog, and so the value, intact.
        assert!(source.by_name.get("ClusterHud").get("name").truth());
    }

    #[test]
    fn legacy_five_percent_minimum_is_corrected_for_display_and_validation() {
        let fractional = Catalog::from_data(
            Value::parse(r#"{"params":[{"name":"SoundVolumeAdjustEngage","min":5.0}]}"#).unwrap(),
        )
        .unwrap();
        assert!(fractional
            .by_name
            .get("SoundVolumeAdjustEngage")
            .get("min")
            .number_eq(0));
        let source = catalog();
        assert_eq!(
            source.by_name.get("SoundVolumeAdjust").get("min"),
            &Value::integer(0)
        );
        assert_eq!(
            source.by_name.get("SoundVolumeAdjustEngage").get("min"),
            &Value::integer(1)
        );
        assert_eq!(
            array(source.groups.get("기타")).unwrap()[2].get("min"),
            &Value::integer(0)
        );
    }
}
