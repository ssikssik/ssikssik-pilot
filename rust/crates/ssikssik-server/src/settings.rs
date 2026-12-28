pub use crate::settings_cache::SettingsCache;
use crate::{
    json_fields::{array, fields, insert, key, set},
    settings_menu::build_menu,
};
use crate::{Error, Value};

#[derive(Clone, Debug)]
pub struct Catalog {
    pub data: Value,
    pub groups: Value,
    pub by_name: Value,
    pub groups_list: Value,
    pub categories: Value,
}

// The shared catalog describes the external observer. Rust card also reads
// this same flag for steering-triggered SPAS signals. Keep its stored value.
fn manual_lane_signal(item: &mut Value) -> Result<(), Error> {
    set(item, "usb2can_only", Value::Bool(false))?;
    let mut related = if item.has("related") {
        array(item.get("related"))?.clone()
    } else {
        Vec::new()
    };
    if !related.iter().any(|key| key.text_eq("CanfdBlinkerKick")) {
        related.push(Value::text("CanfdBlinkerKick"));
        set(item, "related", Value::Array(related))?;
    }
    for (key, text) in [
        ("descr", concat!(
            "기본 꺼짐. 직접 핸들을 돌려 차선에 가까워지면 깜빡이만 켬. 이 신호로 자동 차선변경을 시작하지 않음. 교차로에서도 잘못 켜질 수 있음.\n",
            "지원 차량은 Panda/SPAS 방향지시등 출력도 켜야 함. 이 설정을 꺼도 레버와 내비 ATC는 기존 설정대로 작동.\n",
            "외부 장치(USB2CAN·BLE)는 자동제어 1·2에서 시속 5km 이상일 때 작동. 우측은 차선 밖 여유가 2.5m 이상 필요하며 좌측은 중앙선에서도 켜질 수 있음."
        )),
        ("edescr", concat!(
            "Off by default. Steering toward a lane line may signal without starting an automatic lane change. The signal may activate unintentionally at intersections.\n",
            "Also enable Panda/SPAS output on supported cars. This switch leaves stalk and navigation ATC settings unchanged.\n",
            "External USB2CAN or BLE devices require mode 1 or 2 and at least 5 km/h. Right signals require 2.5 m beyond the line. Left signals may activate at the centerline."
        )),
        ("cdescr", concat!(
            "默认关闭。手动转向靠近车道线时仅亮灯，不会因此启动自动变道。路口可能误亮。\n",
            "支持的车辆还需开启 Panda/SPAS 转向灯输出。此选项不影响拨杆和导航 ATC。\n",
            "外部 USB2CAN 或 BLE 设备需开启自动转向灯模式 1 或 2 且车速至少 5 km/h。右侧车道线外需有至少 2.5 米空间，靠近中央线时也可能亮左转向灯。"
        )),
    ] {
        set(item, key, Value::text(text))?;
    }
    Ok(())
}

// Older shared catalogs say Jetson is automatic. Keep the master switch
// independent of the USB endpoint and add the selector once on all brands.
fn hud_output(definitions: &mut Vec<Value>) -> Result<(), Error> {
    let Some(index) = definitions
        .iter()
        .position(|v| v.get("name").text_eq("ClusterHud"))
    else {
        return Ok(());
    };
    let master = &mut definitions[index];
    for (key, text) in [
        (
            "descr",
            "0: 끔\n1: TURZX 9.2인치 켜기\n아래에서 모니터를 꽂은 기기를 선택하세요.",
        ),
        (
            "edescr",
            "0: Off\n1: Enable TURZX 9.2-inch\nChoose where the panel is plugged in below.",
        ),
        (
            "cdescr",
            "0: 关闭\n1: 开启 TURZX 9.2 英寸\n请在下方选择显示屏所连接的设备。",
        ),
    ] {
        set(master, key, Value::text(text))?;
    }
    if !definitions
        .iter()
        .any(|v| v.get("name").text_eq("ClusterHudOutput"))
    {
        definitions.insert(index + 1, Value::parse(r#"{
          "group":"외부 HUD","egroup":"CLUSTER HUD","cgroup":"外部 HUD",
          "name":"ClusterHudOutput","min":0,"max":1,"default":0,"unit":1,"control":"segmented",
          "title":"모니터 USB 연결 위치","etitle":"Monitor USB connection","ctitle":"显示屏 USB 连接位置",
          "options":{"ko":["콤마 USB","젯슨 USB"],"en":["comma USB","Jetson USB"],"zh":["comma USB","Jetson USB"]},
          "descr":"모니터를 꽂은 쪽을 고르세요. 화면 번호는 그대로 유지됩니다. 젯슨은 JetLink와 화면 수신 프로그램이 필요합니다. 처음 선택한 뒤 정차 중에 콤마를 재시작하세요.",
          "edescr":"Choose the device connected to the panel. Screen selection is preserved. Jetson requires JetLink and the HUD receiver. Restart the comma while parked after first selecting Jetson.",
          "cdescr":"请选择显示屏连接的设备。保留当前画面。Jetson 需要 JetLink 和显示接收程序。首次选择后请停车重启 comma。"
        }"#)?);
    }
    Ok(())
}

impl Catalog {
    pub fn from_data(mut data: Value) -> Result<Self, Error> {
        fields(&data)?;
        let mut groups: Vec<(Vec<u32>, Value)> = Vec::new();
        let mut group_labels = Vec::new();
        let mut names = Vec::new();
        if data.has("params") {
            let mut definitions = array(data.get("params"))?.clone();
            hud_output(&mut definitions)?;
            for item in &mut definitions {
                fields(item)?;
                // Match services.settings.read_settings_file on older catalogs too.
                let name = item.get("name");
                if name.text_eq("TFollowPreset") {
                    set(item, "gap_times_cs", crate::settings_brand::gap_times())?;
                } else if (name.text_eq("SoundVolumeAdjust")
                    || name.text_eq("SoundVolumeAdjustEngage"))
                    && item.get("min").number_eq(5)
                {
                    set(item, "min", Value::integer(0))?;
                } else if name.text_eq("ManualLaneChangeIndicator") {
                    manual_lane_signal(item)?;
                }
                let group = if item.has("group") {
                    item.get("group").clone()
                } else {
                    Value::text("기타")
                };
                if group.text_eq("기타") {
                    if !item.has("egroup") {
                        set(item, "egroup", Value::text("Other"))?;
                    }
                    if !item.has("cgroup") {
                        set(item, "cgroup", Value::text("其他"))?;
                    }
                }
                let group_key = key(&group)?;
                if let Some((_, Value::Array(items))) =
                    groups.iter_mut().find(|(name, _)| *name == group_key)
                {
                    items.push(item.clone());
                } else {
                    group_labels.push(group);
                    groups.push((group_key, Value::Array(vec![item.clone()])));
                }
                if item.get("name").truth() {
                    insert(&mut names, key(item.get("name"))?, item.clone());
                }
            }
            set(&mut data, "params", Value::Array(definitions))?;
        }
        let mut groups_list = Vec::new();
        for ((_, values), group) in groups.iter().zip(group_labels) {
            let items = array(values)?;
            let first = |name: &str| {
                items
                    .iter()
                    .map(|item| item.get(name))
                    .find(|value| value.truth())
                    .cloned()
                    .unwrap_or(Value::Null)
            };
            groups_list.push(Value::object([
                ("group", group),
                ("egroup", first("egroup")),
                ("cgroup", first("cgroup")),
                (
                    "count",
                    Value::integer(
                        items
                            .iter()
                            .filter(|item| {
                                !item.get("detail_parent").truth()
                                    && !item.get("search_only").truth()
                            })
                            .count(),
                    ),
                ),
            ]));
        }
        let by_name = Value::Object(names);
        let categories = build_menu(&data, &by_name)?;
        Ok(Self {
            data,
            groups: Value::Object(groups),
            by_name,
            groups_list: Value::Array(groups_list),
            categories,
        })
    }

    pub fn with_gap_limits(&self, maximum: i64) -> Result<Self, Error> {
        if !self.by_name.has("CruiseGapLevels") {
            return Ok(self.clone());
        }
        let maximum = if matches!(maximum, 3 | 4) { maximum } else { 3 };
        let mut setting = self.by_name.get("CruiseGapLevels").clone();
        set(&mut setting, "max", Value::integer(maximum))?;
        set(&mut setting, "default", Value::integer(maximum))?;
        if !setting.has("options") {
            return Err(Error::Source("'options'".into()));
        }
        let mut options = fields(setting.get("options"))?.clone();
        for (_, option) in &mut options {
            let choices = array(option)?;
            *option = Value::Array(
                choices
                    .iter()
                    .take(usize::try_from(maximum - 1).unwrap_or(2))
                    .cloned()
                    .collect(),
            );
        }
        set(&mut setting, "options", Value::Object(options))?;
        let adapt = |items: &Value| -> Result<Value, Error> {
            Ok(Value::Array(
                array(items)?
                    .iter()
                    .map(|item| {
                        if item.get("name").text_eq("CruiseGapLevels") {
                            setting.clone()
                        } else {
                            item.clone()
                        }
                    })
                    .collect(),
            ))
        };
        let mut result = self.clone();
        if result.data.has("params") {
            let params = adapt(result.data.get("params"))?;
            set(&mut result.data, "params", params)?;
        }
        if let Value::Object(groups) = &mut result.groups {
            for (_, items) in groups {
                *items = adapt(items)?;
            }
        }
        set(&mut result.by_name, "CruiseGapLevels", setting)?;
        Ok(result)
    }

    pub fn payload(&self, path: &std::path::Path, has_params: bool) -> Value {
        Value::object([
            ("path", Value::text(&path.to_string_lossy())),
            ("apilot", self.data.get("apilot").clone()),
            ("groups", self.groups_list.clone()),
            ("items_by_group", self.groups.clone()),
            ("categories", self.categories.clone()),
            (
                "unit_cycle",
                Value::Array(
                    crate::config::UNIT_CYCLE
                        .into_iter()
                        .map(Value::integer)
                        .collect(),
                ),
            ),
            ("has_params", Value::Bool(has_params)),
            ("has_param_type", Value::Bool(has_params)),
        ])
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn hud_surround_screens_and_refresh_rate_are_offered() {
        let path = concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/../../../openpilot/selfdrive/ssikssik_settings.json"
        );
        let source = Value::parse(&std::fs::read_to_string(path).unwrap()).unwrap();
        let catalog = Catalog::from_data(source)
            .unwrap()
            .for_brand("hyundai", false)
            .unwrap();
        let screen = catalog.by_name.get("ClusterHudScreenMode");
        assert!(screen.get("max").number_eq(9));
        for language in ["ko", "en", "zh"] {
            let choices = array(screen.get("options").get(language)).unwrap();
            assert_eq!(choices.len(), 11, "{language}");
            assert!(choices[8].string().unwrap().contains("Nav"));
        }
        for name in ["descr", "edescr", "cdescr"] {
            let text = screen.get(name).string().unwrap();
            assert!(text.contains("8: ") && text.contains("9: "));
        }
        let listed = array(catalog.groups.get("외부 HUD")).unwrap();
        let output = catalog.by_name.get("ClusterHudOutput");
        assert!(output.get("control").text_eq("segmented"));
        assert!(output.get("default").number_eq(0));
        assert!(output.get("max").number_eq(1));
        assert_eq!(
            listed
                .iter()
                .filter(|v| v.get("name").text_eq("ClusterHudOutput"))
                .count(),
            1
        );
        for language in ["ko", "en", "zh"] {
            assert_eq!(array(output.get("options").get(language)).unwrap().len(), 2);
        }
        assert!(listed
            .iter()
            .any(|item| item.get("name").text_eq("ClusterHudScreenMode")));
        assert!(listed
            .iter()
            .any(|item| item.get("name").text_eq("ClusterHudSurroundFps")));
    }
}
