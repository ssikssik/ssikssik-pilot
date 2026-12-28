//! Mici wording and typography, independent of event selection and alert policy.
//!
//! Presentation data comes from `openpilot/selfdrive/ui/mici/mici_event_alert_overrides.json`.
//! Only existing ssikssik alerts are decorated; the data cannot create events.

use crate::{
    alerts::Alert,
    controller::{config::Config, views::Views},
    state::EventType,
};
use openpilot_messaging::state::State;
use serde_json::Value;
use std::{
    collections::{BTreeMap, BTreeSet},
    sync::OnceLock,
};

const EMBEDDED_OVERRIDES: &str =
    include_str!("../../../../openpilot/selfdrive/ui/mici/mici_event_alert_overrides.json");

const MIN_SPEED_FILTER_MPS: f64 = 15.0 * (1.609344 / 3.6);
const FEEDBACK_MAX_DURATION_S: f64 = 10.0;
const SAMPLE_BUFFER: f64 = 800.0;
const SAMPLE_RATE: f64 = 16000.0;

#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct EventOverride {
    pub title: Option<String>,
    pub subtitle: Option<String>,
    pub title_font_px: Option<u32>,
    pub subtitle_font_px: Option<u32>,
}

#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Overrides {
    events: BTreeMap<String, EventOverride>,
}

fn parse_font_px(value: Option<&Value>) -> Option<u32> {
    // Reject booleans, floats, strings, nulls, and out-of-range integers.
    let px = value?.as_u64()?;
    (1..=200).contains(&px).then_some(px as u32)
}

impl Overrides {
    /// Parse a presentation override JSON document without ever panicking.
    /// Broken or unrecognized schemas produce an empty table.
    pub fn parse(raw: &str) -> Self {
        let Ok(document) = serde_json::from_str::<Value>(raw) else {
            return Self::default();
        };
        let Some(root) = document.as_object() else {
            return Self::default();
        };
        if root.get("schema").and_then(Value::as_u64) != Some(1) {
            return Self::default();
        }
        let Some(configs) = root.get("events").and_then(Value::as_object) else {
            return Self::default();
        };
        let mut events = BTreeMap::new();
        for (key, value) in configs {
            let Some(obj) = value.as_object() else {
                continue;
            };
            if obj.get("source").and_then(Value::as_str) != Some("EVENTS") {
                continue;
            }
            events.insert(
                key.clone(),
                EventOverride {
                    title: obj.get("title").and_then(Value::as_str).map(str::to_owned),
                    subtitle: obj
                        .get("subtitle")
                        .and_then(Value::as_str)
                        .map(str::to_owned),
                    title_font_px: parse_font_px(obj.get("titleFontPx")),
                    subtitle_font_px: parse_font_px(obj.get("subtitleFontPx")),
                },
            );
        }
        Self { events }
    }

    pub fn len(&self) -> usize {
        self.events.len()
    }

    pub fn is_empty(&self) -> bool {
        self.events.is_empty()
    }

    pub fn get(&self, event_name: &str, event_type: EventType) -> Option<&EventOverride> {
        let kind = event_type_json_name(event_type);
        let key = format!("EVENTS.{event_name}.{kind}");
        if let Some(entry) = self.events.get(&key) {
            return Some(entry);
        }
        if let Some((legacy_name, legacy_kind)) = legacy_dm_key(event_name, event_type) {
            let legacy_key = format!("EVENTS.{legacy_name}.{legacy_kind}");
            return self.events.get(&legacy_key);
        }
        None
    }
}

static OVERRIDES: OnceLock<Overrides> = OnceLock::new();

pub fn overrides() -> &'static Overrides {
    OVERRIDES.get_or_init(|| Overrides::parse(EMBEDDED_OVERRIDES))
}

pub fn get_override(event_name: &str, event_type: EventType) -> Option<&'static EventOverride> {
    overrides().get(event_name, event_type)
}

fn event_type_json_name(event_type: EventType) -> &'static str {
    match event_type {
        EventType::Enable => "ENABLE",
        EventType::PreEnable => "PRE_ENABLE",
        EventType::OverrideLateral => "OVERRIDE_LATERAL",
        EventType::OverrideLongitudinal => "OVERRIDE_LONGITUDINAL",
        EventType::NoEntry => "NO_ENTRY",
        EventType::Warning => "WARNING",
        EventType::UserDisable => "USER_DISABLE",
        EventType::SoftDisable => "SOFT_DISABLE",
        EventType::ImmediateDisable => "IMMEDIATE_DISABLE",
        EventType::Permanent => "PERMANENT",
    }
}

// The verified reference and current ssikssik schema both use numbered DM events.
// Accept legacy warning/preDriver*/promptDriver* editor keys as data, never as
// enums or event types in EVENTS. Exact current-schema entries take precedence.
fn legacy_dm_key(event_name: &str, event_type: EventType) -> Option<(&'static str, &'static str)> {
    if event_type != EventType::Permanent {
        return None;
    }
    match event_name {
        "driverDistracted1" => Some(("preDriverDistracted", "WARNING")),
        "driverDistracted2" => Some(("promptDriverDistracted", "WARNING")),
        "driverDistracted3" => Some(("driverDistracted", "WARNING")),
        "driverUnresponsive1" => Some(("preDriverUnresponsive", "WARNING")),
        "driverUnresponsive2" => Some(("promptDriverUnresponsive", "WARNING")),
        "driverUnresponsive3" => Some(("driverUnresponsive", "WARNING")),
        _ => None,
    }
}

/// Text-only counterparts of the reference's Mici `EVENTS.update` block.
fn translate_static(text: &str) -> Option<&'static str> {
    Some(match text {
        "JetLink Disconnected" => "JetLink 연결 끊김",
        "Using Onboard Model" => "내장 모델로 전환했습니다",
        "Switching to JetLink Model" => "JetLink 모델로 전환 중입니다",
        "Check Exit Lane" => "진출 차로를 미리 확인하세요",
        "Check Route Guidance" => "경로 안내를 확인하세요",
        "Pay Attention" => "운전에 집중하세요",
        "Press Resume" => "Resume 버튼을 누르세요",
        "Steer Left" => "왼쪽 조향",
        "Steer Right" => "오른쪽 조향",
        "Confirm Lane Change" => "차선 변경 확인",
        "Car in Blindspot" => "사각지대 차량",
        "take control" => "직접 운전하세요",
        "turn exceeds limit" => "조향 한계 초과",
        "Calibration Incomplete" => "캘리브레이션이 완료되지 않았습니다",
        "Calibrating" => "캘리브레이션 중",
        "Reverse" => "후진",
        "System Initializing" => "시스템 시작 중",
        "openpilot Unavailable" => "오픈파일럿 사용 불가",
        "Be ready to take over at any time" => "언제든지 운전대를 잡을 준비를 하세요",
        "WARNING: This branch is not tested" => "경고: 테스트되지 않은 브랜치입니다",
        "Dashcam mode" => "블랙박스 모드",
        "Dashcam Mode" => "블랙박스 모드",
        "Dashcam mode for unsupported car" => "지원되지 않는 차량: 블랙박스 모드",
        "Security Key Not Available" => "보안 키를 사용할 수 없습니다",
        "BRAKE!" => "브레이크!",
        "Emergency Braking: Risk of Collision" => "긴급 제동: 충돌 위험",
        "Stock LKAS: Lane Departure Detected" => "순정 LKAS: 차선 이탈 감지됨",
        "DISENGAGE IMMEDIATELY" => "즉시 제어하세요",
        "Driver Distracted" => "운전자 부주의 감지됨",
        "Touch Steering Wheel: No Face Detected" => "스티어링 휠을 잡아주세요: 운전자 감지 안됨",
        "Touch Steering Wheel" => "스티어링 휠을 잡아주세요",
        "Driver Unresponsive" => "운전자 응답 없음",
        "Cancel Pressed" => "취소 버튼 눌림",
        "Press Resume to Exit Brake Hold" => "브레이크 홀드를 해제하려면 Resume 버튼을 누르세요",
        "Parking Brake Engaged" => "주차 브레이크 체결됨",
        "Pedal Pressed" => "페달 눌림",
        "Steering Pressed" => "스티어링 조작됨",
        "Enable Adaptive Cruise to Engage" => "활성화하려면 어댑티브 크루즈를 켜세요",
        "Press Set to Engage" => "활성화하려면 SET 버튼을 누르세요",
        "Adaptive Cruise Disabled" => "어댑티브 크루즈 꺼짐",
        "TAKE CONTROL IMMEDIATELY" => "즉시 제어하세요",
        "Vehicle Steering Time Limit" => "차량 조향 시간 제한",
        "Sensor Data Invalid" => "센서 데이터 이상",
        "Possible Hardware Issue" => "하드웨어 문제가 있을 수 있습니다",
        "openpilot will disengage" => "오픈파일럿이 곧 비활성화됩니다",
        "Gear not D" => "기어가 D가 아닙니다",
        "Seatbelt Unlatched" => "안전벨트가 체결되지 않았습니다",
        "System Lagging" => "시스템 지연",
        "Selfdrive Process Lagging: Reboot Your Device" => "selfdrive 지연: 기기를 재부팅하세요",
        "Process Not Running" => "외부 프로그램 비정상",
        "Radar Error: Restart the Car" => "레이더 오류: 차량을 재시동하세요",
        "Radar Temporarily Unavailable" => "레이더 일시 사용 불가",
        "Posenet Speed Invalid" => "포즈넷 속도 이상",
        "USB Error: Reboot Your Device" => "USB 오류: 기기를 재부팅하세요",
        "Camera Malfunction" => "카메라 이상",
        "Calibration Invalid" => "캘리브레이션 오류",
        "Steering misalignment detected" => "조향 정렬 이상 감지됨",
        "Steer ratio mismatch" => "조향비 불일치",
        "Abnormal tire stiffness" => "타이어 강성 이상",
        "paramsd Temporary Error" => "차량 파라미터 일시 오류",
        "System Overheated" => "기기 온도 높음",
        "Low Memory" => "메모리 부족",
        "High CPU Usage" => "CPU 사용량 높음",
        "Driving Model Lagging" => "주행 모델 지연",
        "Joystick Mode" => "조이스틱 모드",
        "Longitudinal Maneuver Mode" => "종방향 테스트 모드",
        "Lateral Maneuver Mode" => "횡방향 테스트 모드",
        "Ensure road ahead is clear" => "전방 도로가 안전한지 확인하세요",
        "Speed Too High" => "속도가 너무 높습니다",
        "Model uncertain at this speed" => "현재 속도에서 모델 예측이 불안정합니다",
        "Slow down to engage" => "속도를 낮추면 활성화할 수 있습니다",
        "Vehicle Sensors Invalid" => "차량 센서 이상",
        "Vehicle Sensors Calibrating" => "차량 센서 캘리브레이션 중",
        "Drive to Calibrate" => "캘리브레이션을 위해 주행하세요",
        "Bookmark Saved" => "북마크 저장됨",
        "Recording Audio Feedback" => "음성 피드백 녹음 중",
        "Harness Relay Malfunction" => "하네스 릴레이 이상",
        "Check Hardware" => "하드웨어 점검 필요",
        "openpilot Canceled" => "오픈파일럿 취소됨",
        "Speed too low" => "속도가 너무 낮습니다",
        _ => return None,
    })
}

pub fn translate_text(text: &str) -> String {
    if let Some(rest) = text.strip_prefix("Driving Personality: ") {
        return format!("주행 성향: {rest}");
    }
    translate_static(text).unwrap_or(text).to_owned()
}

enum TemplatePart<'a> {
    Literal(&'a str),
    Field(&'a str),
}

fn parse_template(template: &str) -> Option<Vec<TemplatePart<'_>>> {
    let mut parts = Vec::new();
    let bytes = template.as_bytes();
    let mut i = 0;
    let mut literal_start = 0;
    while i < bytes.len() {
        match bytes[i] {
            b'{' => {
                if i > literal_start {
                    parts.push(TemplatePart::Literal(&template[literal_start..i]));
                }
                if i + 1 < bytes.len() && bytes[i + 1] == b'{' {
                    parts.push(TemplatePart::Literal("{"));
                    i += 2;
                    literal_start = i;
                } else {
                    let start = i + 1;
                    let mut end = start;
                    while end < bytes.len() && bytes[end] != b'}' {
                        if bytes[end] == b'{' {
                            return None;
                        }
                        end += 1;
                    }
                    if end >= bytes.len() {
                        return None;
                    }
                    let field = &template[start..end];
                    if field.is_empty()
                        || field.contains(':')
                        || field.contains('!')
                        || field.contains('.')
                        || field.contains('[')
                    {
                        return None;
                    }
                    parts.push(TemplatePart::Field(field));
                    i = end + 1;
                    literal_start = i;
                }
            }
            b'}' => {
                if i > literal_start {
                    parts.push(TemplatePart::Literal(&template[literal_start..i]));
                }
                if i + 1 < bytes.len() && bytes[i + 1] == b'}' {
                    parts.push(TemplatePart::Literal("}"));
                    i += 2;
                    literal_start = i;
                } else {
                    return None;
                }
            }
            _ => i += 1,
        }
    }
    if literal_start < bytes.len() {
        parts.push(TemplatePart::Literal(&template[literal_start..]));
    }
    Some(parts)
}

pub fn format_text(
    template: Option<&str>,
    fallback: &str,
    values: &BTreeMap<String, String>,
) -> String {
    let Some(template) = template else {
        return fallback.to_owned();
    };
    let Some(parts) = parse_template(template) else {
        return fallback.to_owned();
    };
    let mut out = String::with_capacity(template.len());
    for part in parts {
        match part {
            TemplatePart::Literal(s) => out.push_str(s),
            TemplatePart::Field(name) => {
                let Some(value) = values.get(name) else {
                    return fallback.to_owned();
                };
                out.push_str(value);
            }
        }
    }
    out
}

pub fn format_fields_with(
    overrides: &Overrides,
    event_name: &str,
    event_type: EventType,
) -> BTreeSet<String> {
    let Some(config) = overrides.get(event_name, event_type) else {
        return BTreeSet::new();
    };
    let mut fields = BTreeSet::new();
    for text in [config.title.as_deref(), config.subtitle.as_deref()]
        .into_iter()
        .flatten()
    {
        let Some(parts) = parse_template(text) else {
            return BTreeSet::new();
        };
        for part in parts {
            if let TemplatePart::Field(name) = part {
                fields.insert(name.to_owned());
            }
        }
    }
    fields
}

pub fn format_fields(event_name: &str, event_type: EventType) -> BTreeSet<String> {
    format_fields_with(overrides(), event_name, event_type)
}

fn round_integer(value: f64) -> Option<String> {
    if !value.is_finite() {
        return None;
    }
    let rounded = value.round_ties_even();
    if rounded == 0.0 {
        Some("0".to_owned())
    } else {
        Some(format!("{rounded:.0}"))
    }
}

fn format_fixed(value: f64, digits: usize) -> Option<String> {
    if !value.is_finite() {
        return None;
    }
    Some(format!("{value:.digits$}"))
}

fn display_speed(speed_ms: f64, metric: bool) -> Option<String> {
    let scale = if metric { 3.6 } else { 3.6 / 1.609344 };
    let speed = round_integer(speed_ms * scale)?;
    Some(format!("{speed} {}", if metric { "km/h" } else { "mph" }))
}

fn max_or_default(values: impl Iterator<Item = f64>, default: f64) -> f64 {
    let mut best: Option<f64> = None;
    for value in values {
        if !value.is_finite() {
            return f64::NAN;
        }
        best = Some(match best {
            Some(current) if current >= value => current,
            _ => value,
        });
    }
    best.unwrap_or(default)
}

fn max_finite(a: f64, b: f64) -> f64 {
    if !a.is_finite() || !b.is_finite() {
        f64::NAN
    } else if b > a {
        b
    } else {
        a
    }
}

fn resolve_field(key: &str, config: &Config, state: &State, metric: bool) -> Option<String> {
    let views = Views { state };
    match key {
        "minSteerSpeed" => display_speed(config.car.min_steer_speed, metric),
        "minEnableSpeed" => display_speed(config.car.min_enable_speed, metric),
        "MIN_SPEED_FILTER" => display_speed(MIN_SPEED_FILTER_MPS, metric),
        "seconds" => {
            let block_num = views.feedback().ok()?.get_block_num();
            let remaining = FEEDBACK_MAX_DURATION_S
                - (f64::from(block_num) + 1.0) * SAMPLE_BUFFER / SAMPLE_RATE;
            round_integer(remaining)
        }
        "calPerc" => Some(views.calibration().ok()?.get_cal_perc().to_string()),
        "yaw" => {
            let rpy = views.calibration().ok()?.get_rpy_calib().ok()?;
            if rpy.len() <= 2 {
                return None;
            }
            format_fixed(f64::from(rpy.get(2)).to_degrees(), 1)
        }
        "pitch" => {
            let rpy = views.calibration().ok()?.get_rpy_calib().ok()?;
            if rpy.len() <= 1 {
                return None;
            }
            format_fixed(f64::from(rpy.get(1)).to_degrees(), 1)
        }
        "bad camera list" => {
            let bad = [
                "roadCameraState",
                "driverCameraState",
                "wideRoadCameraState",
            ]
            .into_iter()
            .filter(|&name| {
                state.topic(name).is_ok() && matches!(state.all_checks(&[name]), Ok(false))
            })
            .map(|name| name.replace("State", ""))
            .collect::<Vec<_>>()
            .join(", ");
            Some(bad)
        }
        "service names" => {
            let mut names = Vec::new();
            for topic in state.topics() {
                let name = topic.service.name;
                if matches!(state.all_checks(&[name]), Ok(false)) {
                    names.push(name);
                    if names.len() == 3 {
                        break;
                    }
                }
            }
            Some(names.join(", "))
        }
        "accel" => {
            let accel = f64::from(views.control().ok()?.get_actuators().ok()?.get_accel());
            round_integer(accel / 4.0 * 100.0)
        }
        "steer" => {
            let torque = f64::from(views.control().ok()?.get_actuators().ok()?.get_torque());
            round_integer(torque * 100.0)
        }
        "memoryUsagePercent" => Some(
            views
                .device()
                .ok()?
                .get_memory_usage_percent()
                .to_string(),
        ),
        "temperature" => {
            let device = views.device().ok()?;
            let cpu = max_or_default(device.get_cpu_temp_c().ok()?.iter().map(f64::from), 0.0);
            let gpu = max_or_default(device.get_gpu_temp_c().ok()?.iter().map(f64::from), 0.0);
            let mem = f64::from(device.get_memory_temp_c());
            format_fixed(max_finite(max_finite(cpu, gpu), mem), 0)
        }
        "laneChangeWait" => {
            use openpilot_cereal::log_capnp::LaneChangeWaitReason as Wait;
            let reason = state
                .all_checks(&["modelV2"])
                .unwrap_or(false)
                .then(|| views.model().ok())
                .flatten()
                .and_then(|model| model.get_meta().ok())
                .and_then(|meta| meta.get_lane_change_wait_reason().ok())
                .unwrap_or(Wait::None);
            Some(
                match reason {
                    Wait::None => "변경 조건 확인 중",
                    Wait::Steering => "운전자 조향 입력 대기",
                    Wait::Blindspot => "사각지대 확인 중",
                    Wait::Rear => "후방 간격 확인 중",
                    Wait::Front => "앞차와 거리 확보 대기",
                    Wait::Side => "옆 차량 통과 대기",
                    Wait::Lane => "옆 차로 확인 중",
                    Wait::Line => "차선 표시 확인 중",
                    Wait::Dashed => "점선 확인 중",
                    Wait::Delay => "설정된 지연 시간 대기",
                    Wait::Crossing => "이전 차선 변경 확인 중",
                    Wait::Route => "진입 위치 확인 중",
                    Wait::Lever => "레버 입력 확인 중",
                    Wait::Signal => "방향지시등 점등 대기",
                    Wait::DriverSignal => "운전자 방향지시등 대기",
                    Wait::Inputs => "센서 정보 확인 중",
                    Wait::Restricted => "자동 변경 제한 구간",
                    Wait::Clearance => "주변 차량 확인 중",
                }
                .to_owned(),
            )
        }
        "frameDropPerc" => format_fixed(f64::from(views.model().ok()?.get_frame_drop_perc()), 1),
        "offset" => format_fixed(
            f64::from(views.parameters().ok()?.get_angle_offset_deg()),
            1,
        ),
        _ => None,
    }
}

/// Resolve each requested placeholder independently so a missing diagnostic
/// never suppresses other fields, invents a value, or leaves a raw template.
pub fn format_values(
    config: &Config,
    state: &State,
    metric: bool,
    fields: &BTreeSet<String>,
) -> BTreeMap<String, String> {
    let mut values = BTreeMap::new();
    if fields.is_empty() {
        return values;
    }
    for key in fields {
        if let Some(value) = resolve_field(key, config, state, metric) {
            values.insert(key.clone(), value);
        }
    }
    values
}

/// Mutate only the two text fields of an already-copied, selected alert.
pub fn apply_text_with(
    overrides: &Overrides,
    alert: &mut Alert,
    event_name: &str,
    event_type: EventType,
    values: &BTreeMap<String, String>,
    critical: bool,
    angle_offset_invalid: bool,
) {
    let title = translate_text(&alert.alert_text_1);
    let had_text_2 = alert.alert_text_2.is_some();
    let subtitle = alert
        .alert_text_2
        .as_deref()
        .map(translate_text)
        .unwrap_or_default();
    let mut config = overrides.get(event_name, event_type);
    // This callback also diagnoses steer ratio and tire stiffness. The reference's
    // unconditional angle-offset wording must not misidentify those other faults.
    if event_name == "paramsdTemporaryError"
        && event_type == EventType::NoEntry
        && !angle_offset_invalid
    {
        config = None;
    }
    let mut title_override = config.and_then(|c| c.title.as_deref());
    let mut subtitle_override = config.and_then(|c| c.subtitle.as_deref());
    if event_name == "canError" && event_type == EventType::Permanent {
        if title.contains("CameraSCC") {
            title_override = None;
            subtitle_override = None;
        } else if !subtitle.is_empty() {
            subtitle_override = None;
        }
    }
    if critical && event_type == EventType::SoftDisable {
        title_override = None;
    }
    alert.alert_text_1 = format_text(title_override, &title, values);
    alert.alert_text_2 = if subtitle_override.is_some() || had_text_2 {
        Some(format_text(subtitle_override, &subtitle, values))
    } else {
        None
    };
}

pub fn apply_text(
    alert: &mut Alert,
    event_name: &str,
    event_type: EventType,
    values: &BTreeMap<String, String>,
    critical: bool,
    angle_offset_invalid: bool,
) {
    apply_text_with(
        overrides(),
        alert,
        event_name,
        event_type,
        values,
        critical,
        angle_offset_invalid,
    );
}

pub fn font_sizes_with(
    overrides: &Overrides,
    event_name: &str,
    event_type: EventType,
    title: &str,
    subtitle: &str,
    has_icon: bool,
) -> (u32, u32) {
    let config = overrides.get(event_name, event_type);
    let title_size = config.and_then(|c| c.title_font_px).unwrap_or_else(|| {
        let len = title.chars().count();
        let base = if len <= 12 {
            82
        } else if len <= 16 {
            70
        } else {
            54
        };
        base - if has_icon { 10 } else { 0 }
    });
    // The reference's >24 branch is unreachable after >18; retain its actual
    // 36px behavior for long subtitles, then fit to the real viewport in the UI.
    let subtitle_size = config
        .and_then(|c| c.subtitle_font_px)
        .unwrap_or_else(|| if subtitle.chars().count() > 18 { 36 } else { 40 });
    (title_size, subtitle_size)
}

pub fn font_sizes(
    event_name: &str,
    event_type: EventType,
    title: &str,
    subtitle: &str,
    has_icon: bool,
) -> (u32, u32) {
    font_sizes_with(
        overrides(),
        event_name,
        event_type,
        title,
        subtitle,
        has_icon,
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use openpilot_cereal::{car_capnp::car_params, log_capnp};
    use openpilot_messaging::state::Options;

    fn test_config(min_steer_speed: f32, min_enable_speed: f32) -> Config {
        let mut cp = capnp::message::Builder::new_default();
        {
            let mut b = cp.init_root::<car_params::Builder<'_>>();
            b.set_min_steer_speed(min_steer_speed);
            b.set_min_enable_speed(min_enable_speed);
        }
        Config::read(cp.get_root_as_reader().unwrap()).unwrap()
    }

    fn full_diagnostic_state(bad_services: &[&str]) -> State {
        let names = [
            "liveCalibration",
            "liveParameters",
            "deviceState",
            "carControl",
            "modelV2",
            "audioFeedback",
            "roadCameraState",
            "driverCameraState",
            "wideRoadCameraState",
            "radarState",
        ];
        let mut state = State::new(
            &names,
            Options {
                ignore_frequency: names.iter().map(|s| (*s).to_owned()).collect(),
                ..Options::default()
            },
        )
        .unwrap();

        let make_valid = |name: &str| !bad_services.contains(&name);
        let mut batch = Vec::new();
        {
            let mut m = capnp::message::Builder::new_default();
            let mut root = m.init_root::<log_capnp::event::Builder<'_>>();
            root.set_valid(make_valid("liveCalibration"));
            let mut cal = root.init_live_calibration();
            cal.set_cal_perc(87);
            let mut rpy = cal.init_rpy_calib(3);
            rpy.set(0, 0.0);
            rpy.set(1, 0.02);
            rpy.set(2, -0.03);
            batch.push(capnp::serialize::write_message_to_words(&m));
        }
        {
            let mut m = capnp::message::Builder::new_default();
            let mut root = m.init_root::<log_capnp::event::Builder<'_>>();
            root.set_valid(make_valid("liveParameters"));
            let mut lp = root.init_live_parameters();
            lp.set_angle_offset_valid(false);
            lp.set_angle_offset_deg(2.5);
            batch.push(capnp::serialize::write_message_to_words(&m));
        }
        {
            let mut m = capnp::message::Builder::new_default();
            let mut root = m.init_root::<log_capnp::event::Builder<'_>>();
            root.set_valid(make_valid("deviceState"));
            let mut dev = root.init_device_state();
            dev.set_memory_usage_percent(93);
            dev.reborrow().init_cpu_temp_c(2).set(0, 76.0);
            dev.reborrow().init_gpu_temp_c(1).set(0, 72.0);
            dev.set_memory_temp_c(65.0);
            batch.push(capnp::serialize::write_message_to_words(&m));
        }
        {
            let mut m = capnp::message::Builder::new_default();
            let mut root = m.init_root::<log_capnp::event::Builder<'_>>();
            root.set_valid(make_valid("carControl"));
            let mut act = root.init_car_control().init_actuators();
            act.set_accel(-2.0);
            act.set_torque(0.25);
            batch.push(capnp::serialize::write_message_to_words(&m));
        }
        {
            let mut m = capnp::message::Builder::new_default();
            let mut root = m.init_root::<log_capnp::event::Builder<'_>>();
            root.set_valid(make_valid("modelV2"));
            let mut model = root.init_model_v2();
            model.set_frame_drop_perc(12.3);
            model
                .init_meta()
                .set_lane_change_wait_reason(log_capnp::LaneChangeWaitReason::Rear);
            batch.push(capnp::serialize::write_message_to_words(&m));
        }
        {
            let mut m = capnp::message::Builder::new_default();
            let mut root = m.init_root::<log_capnp::event::Builder<'_>>();
            root.set_valid(make_valid("audioFeedback"));
            root.init_audio_feedback().set_block_num(99);
            batch.push(capnp::serialize::write_message_to_words(&m));
        }
        {
            let mut m = capnp::message::Builder::new_default();
            let mut root = m.init_root::<log_capnp::event::Builder<'_>>();
            root.set_valid(make_valid("roadCameraState"));
            root.init_road_camera_state();
            batch.push(capnp::serialize::write_message_to_words(&m));
        }
        {
            let mut m = capnp::message::Builder::new_default();
            let mut root = m.init_root::<log_capnp::event::Builder<'_>>();
            root.set_valid(make_valid("driverCameraState"));
            root.init_driver_camera_state();
            batch.push(capnp::serialize::write_message_to_words(&m));
        }
        {
            let mut m = capnp::message::Builder::new_default();
            let mut root = m.init_root::<log_capnp::event::Builder<'_>>();
            root.set_valid(make_valid("wideRoadCameraState"));
            root.init_wide_road_camera_state();
            batch.push(capnp::serialize::write_message_to_words(&m));
        }
        {
            let mut m = capnp::message::Builder::new_default();
            let mut root = m.init_root::<log_capnp::event::Builder<'_>>();
            root.set_valid(make_valid("radarState"));
            root.init_radar_state();
            batch.push(capnp::serialize::write_message_to_words(&m));
        }
        state.update(1.0, &batch).unwrap();
        state
    }

    #[test]
    fn embedded_json_loads_events_only_and_malformed_inputs_are_resilient() {
        let loaded = overrides();
        assert!(loaded.len() > 100);
        // Verified EVENTS entry exists.
        let camera = loaded
            .get("cameraFrameRate", EventType::NoEntry)
            .expect("cameraFrameRate/NO_ENTRY present");
        assert_eq!(camera.title.as_deref(), Some("카메라 프레임 낮음"));
        assert_eq!(camera.subtitle.as_deref(), Some("기기 재부팅 요구됨"));
        assert_eq!(camera.title_font_px, Some(57));
        // STARPILOT_EVENTS entries must be excluded.
        assert!(loaded.get("greenLight", EventType::Permanent).is_none());
        assert!(loaded.get("nnffLoaded", EventType::Permanent).is_none());
        assert!(loaded.get("noLaneAvailable", EventType::Warning).is_none());

        // Broken JSON, wrong schema, bool/float schema, non-object root never panic.
        for broken in [
            "",
            "{not json",
            "[]",
            "null",
            r#"{"schema":2,"events":{}}"#,
            r#"{"schema":true,"events":{}}"#,
            r#"{"schema":1.0,"events":{}}"#,
            r#"{"schema":1,"events":[]}"#,
        ] {
            assert!(Overrides::parse(broken).is_empty(), "broken={broken}");
        }

        // Reject bool, float, zero, negative, and >200 font_px values, and non-EVENTS source.
        let custom = Overrides::parse(
            r#"{
              "schema": 1,
              "events": {
                "EVENTS.good.WARNING": {
                  "source": "EVENTS",
                  "title": "제목",
                  "subtitle": "부제",
                  "titleFontPx": 200,
                  "subtitleFontPx": 1
                },
                "EVENTS.badTypes.WARNING": {
                  "source": "EVENTS",
                  "title": 123,
                  "subtitle": false,
                  "titleFontPx": true,
                  "subtitleFontPx": 36.0
                },
                "EVENTS.badRange.WARNING": {
                  "source": "EVENTS",
                  "titleFontPx": 0,
                  "subtitleFontPx": 201
                },
                "EVENTS.badNeg.WARNING": {
                  "source": "EVENTS",
                  "titleFontPx": -10,
                  "subtitleFontPx": 36.5
                },
                "EVENTS.otherSource.WARNING": {
                  "source": "STARPILOT_EVENTS",
                  "title": "ignored"
                }
              }
            }"#,
        );
        let good = custom.get("good", EventType::Warning).unwrap();
        assert_eq!(good.title.as_deref(), Some("제목"));
        assert_eq!(good.subtitle.as_deref(), Some("부제"));
        assert_eq!(good.title_font_px, Some(200));
        assert_eq!(good.subtitle_font_px, Some(1));

        let bad_types = custom.get("badTypes", EventType::Warning).unwrap();
        assert_eq!(bad_types.title, None);
        assert_eq!(bad_types.subtitle, None);
        assert_eq!(bad_types.title_font_px, None);
        assert_eq!(bad_types.subtitle_font_px, None);

        let bad_range = custom.get("badRange", EventType::Warning).unwrap();
        assert_eq!(bad_range.title_font_px, None);
        assert_eq!(bad_range.subtitle_font_px, None);

        let bad_neg = custom.get("badNeg", EventType::Warning).unwrap();
        assert_eq!(bad_neg.title_font_px, None);
        assert_eq!(bad_neg.subtitle_font_px, None);

        assert!(custom.get("otherSource", EventType::Warning).is_none());
    }

    #[test]
    fn exact_and_legacy_dm_lookup_respects_precedence() {
        let custom = Overrides::parse(
            r#"{
              "schema": 1,
              "events": {
                "EVENTS.driverDistracted1.PERMANENT": {
                  "source": "EVENTS",
                  "title": "현재 스키마"
                },
                "EVENTS.preDriverDistracted.WARNING": {
                  "source": "EVENTS",
                  "title": "레거시 1"
                },
                "EVENTS.promptDriverDistracted.WARNING": {
                  "source": "EVENTS",
                  "title": "레거시 2"
                },
                "EVENTS.driverDistracted.WARNING": {
                  "source": "EVENTS",
                  "title": "레거시 3"
                },
                "EVENTS.preDriverUnresponsive.WARNING": {
                  "source": "EVENTS",
                  "title": "응답없음 레거시 1"
                },
                "EVENTS.promptDriverUnresponsive.WARNING": {
                  "source": "EVENTS",
                  "title": "응답없음 레거시 2"
                },
                "EVENTS.driverUnresponsive.WARNING": {
                  "source": "EVENTS",
                  "title": "응답없음 레거시 3"
                }
              }
            }"#,
        );
        // Exact current-schema key wins over legacy key.
        assert_eq!(
            custom
                .get("driverDistracted1", EventType::Permanent)
                .unwrap()
                .title
                .as_deref(),
            Some("현재 스키마")
        );
        // All remaining legacy DM keys resolve on EventType::Permanent only.
        for (name, expected) in [
            ("driverDistracted2", "레거시 2"),
            ("driverDistracted3", "레거시 3"),
            ("driverUnresponsive1", "응답없음 레거시 1"),
            ("driverUnresponsive2", "응답없음 레거시 2"),
            ("driverUnresponsive3", "응답없음 레거시 3"),
        ] {
            assert_eq!(
                custom
                    .get(name, EventType::Permanent)
                    .unwrap()
                    .title
                    .as_deref(),
                Some(expected)
            );
            assert!(custom.get(name, EventType::Warning).is_none());
        }
    }

    #[test]
    fn lane_wait_uses_current_reason_and_never_defaults_to_steering() {
        let config = test_config(0., 0.);
        let state = full_diagnostic_state(&[]);
        let missing = State::new(&["modelV2"], Options::default()).unwrap();
        let invalid = full_diagnostic_state(&["modelV2"]);
        for (name, title) in [
            ("preLaneChangeLeft", "좌측 차선 변경 대기"),
            ("preLaneChangeRight", "우측 차선 변경 대기"),
        ] {
            let kind = EventType::Warning;
            let fields = format_fields(name, kind);
            for (input, subtitle) in [
                (&state, "후방 간격 확인 중"),
                (&missing, "변경 조건 확인 중"),
                (&invalid, "변경 조건 확인 중"),
            ] {
                let values = format_values(&config, input, true, &fields);
                let mut alert = Alert::default();
                apply_text(&mut alert, name, kind, &values, false, true);
                assert_eq!(alert.alert_text_1, title);
                assert_eq!(alert.alert_text_2.as_deref(), Some(subtitle));
            }
        }
    }

    #[test]
    fn diagnostic_placeholders_resolve_with_service_cap_and_missing_or_nan_fallback() {
        let all_fields: BTreeSet<String> = [
            "minSteerSpeed",
            "minEnableSpeed",
            "MIN_SPEED_FILTER",
            "seconds",
            "calPerc",
            "yaw",
            "pitch",
            "bad camera list",
            "service names",
            "accel",
            "steer",
            "memoryUsagePercent",
            "temperature",
            "frameDropPerc",
            "offset",
        ]
        .into_iter()
        .map(str::to_owned)
        .collect();

        // Fail 4 services so we prove "service names" is capped at 3 (not 4).
        let state = full_diagnostic_state(&[
            "modelV2",
            "roadCameraState",
            "wideRoadCameraState",
            "radarState",
        ]);
        let config = test_config(10.0, 5.0);
        let metric_values = format_values(&config, &state, true, &all_fields);
        assert_eq!(metric_values.len(), 15);
        assert_eq!(metric_values["minSteerSpeed"], "36 km/h");
        assert_eq!(metric_values["minEnableSpeed"], "18 km/h");
        assert_eq!(metric_values["MIN_SPEED_FILTER"], "24 km/h");
        assert_eq!(metric_values["seconds"], "5");
        assert_eq!(metric_values["calPerc"], "87");
        assert_eq!(
            metric_values["yaw"],
            format!("{:.1}", (-0.03_f64).to_degrees())
        );
        assert_eq!(
            metric_values["pitch"],
            format!("{:.1}", (0.02_f64).to_degrees())
        );
        assert_eq!(
            metric_values["bad camera list"],
            "roadCamera, wideRoadCamera"
        );
        assert_eq!(
            metric_values["service names"],
            "modelV2, roadCameraState, wideRoadCameraState"
        );
        assert_eq!(metric_values["accel"], "-50");
        assert_eq!(metric_values["steer"], "25");
        assert_eq!(metric_values["memoryUsagePercent"], "93");
        assert_eq!(metric_values["temperature"], "76");
        assert_eq!(metric_values["frameDropPerc"], "12.3");
        assert_eq!(metric_values["offset"], "2.5");

        // Imperial speed conversion.
        let imperial_values = format_values(
            &config,
            &state,
            false,
            &["minSteerSpeed", "minEnableSpeed", "MIN_SPEED_FILTER"]
                .into_iter()
                .map(str::to_owned)
                .collect(),
        );
        assert_eq!(imperial_values["minSteerSpeed"], "22 mph");
        assert_eq!(imperial_values["minEnableSpeed"], "11 mph");
        assert_eq!(imperial_values["MIN_SPEED_FILTER"], "15 mph");

        // Missing topics and NaN values omit only the affected fields, falling back safely.
        let minimal_state = State::new(&["modelV2"], Options::default()).unwrap();
        let mut nan_config = test_config(f32::NAN, 5.0);
        nan_config.car.min_steer_speed = f64::NAN;
        let partial = format_values(&nan_config, &minimal_state, true, &all_fields);
        assert!(!partial.contains_key("minSteerSpeed"));
        assert_eq!(partial.get("minEnableSpeed").map(String::as_str), Some("18 km/h"));
        assert!(!partial.contains_key("seconds"));
        assert!(!partial.contains_key("pitch"));
        assert!(!partial.contains_key("yaw"));
        assert!(!partial.contains_key("accel"));

        // NaN inside diagnostic floats omits those keys and preserves fallback text.
        let mut nan_state = State::new(
            &["modelV2", "liveParameters", "carControl", "deviceState"],
            Options {
                ignore_frequency: vec![
                    "modelV2".into(),
                    "liveParameters".into(),
                    "carControl".into(),
                    "deviceState".into(),
                ],
                ..Options::default()
            },
        )
        .unwrap();
        let mut batch = Vec::new();
        {
            let mut m = capnp::message::Builder::new_default();
            let mut root = m.init_root::<log_capnp::event::Builder<'_>>();
            root.set_valid(true);
            root.init_model_v2().set_frame_drop_perc(f32::NAN);
            batch.push(capnp::serialize::write_message_to_words(&m));
        }
        {
            let mut m = capnp::message::Builder::new_default();
            let mut root = m.init_root::<log_capnp::event::Builder<'_>>();
            root.set_valid(true);
            root.init_live_parameters().set_angle_offset_deg(f32::NAN);
            batch.push(capnp::serialize::write_message_to_words(&m));
        }
        {
            let mut m = capnp::message::Builder::new_default();
            let mut root = m.init_root::<log_capnp::event::Builder<'_>>();
            root.set_valid(true);
            let mut act = root.init_car_control().init_actuators();
            act.set_accel(f32::NAN);
            act.set_torque(f32::INFINITY);
            batch.push(capnp::serialize::write_message_to_words(&m));
        }
        {
            let mut m = capnp::message::Builder::new_default();
            let mut root = m.init_root::<log_capnp::event::Builder<'_>>();
            root.set_valid(true);
            root.init_device_state().set_memory_temp_c(f32::NAN);
            batch.push(capnp::serialize::write_message_to_words(&m));
        }
        nan_state.update(1.0, &batch).unwrap();
        let nan_values = format_values(
            &test_config(10.0, 5.0),
            &nan_state,
            true,
            &["frameDropPerc", "offset", "accel", "steer", "temperature"]
                .into_iter()
                .map(str::to_owned)
                .collect(),
        );
        assert!(nan_values.is_empty());

        // Safe format_text falls back on missing field or malformed syntax.
        assert_eq!(
            format_text(Some("최소 속도 {minSteerSpeed}"), "fallback", &nan_values),
            "fallback"
        );
        assert_eq!(
            format_text(Some("broken {unclosed"), "fallback", &metric_values),
            "fallback"
        );
        assert_eq!(
            format_text(Some("broken }"), "fallback", &metric_values),
            "fallback"
        );
        assert_eq!(
            format_text(Some("{{literal}} {calPerc}%"), "fallback", &metric_values),
            "{literal} 87%"
        );
    }

    #[test]
    fn special_rules_and_new_mici_translations_match_python() {
        // 1. paramsdTemporaryError/noEntry: angle_offset_invalid == false suppresses override.
        let mut steer_ratio_alert = Alert {
            alert_text_1: "Steering rack geometry may be off (Ratio: 15.0)".into(),
            alert_text_2: Some("Steer ratio mismatch".into()),
            ..Alert::default()
        };
        let mut values = BTreeMap::new();
        values.insert("offset".into(), "2.5".into());
        apply_text(
            &mut steer_ratio_alert,
            "paramsdTemporaryError",
            EventType::NoEntry,
            &values,
            false,
            false,
        );
        assert_eq!(
            steer_ratio_alert.alert_text_1,
            "Steering rack geometry may be off (Ratio: 15.0)"
        );
        assert_eq!(
            steer_ratio_alert.alert_text_2.as_deref(),
            Some("조향비 불일치")
        );

        let mut offset_alert = Alert {
            alert_text_1: "Angle offset too high (Offset: 2.5°)".into(),
            alert_text_2: Some("Steering misalignment detected".into()),
            ..Alert::default()
        };
        apply_text(
            &mut offset_alert,
            "paramsdTemporaryError",
            EventType::NoEntry,
            &values,
            false,
            true,
        );
        assert_eq!(offset_alert.alert_text_1, "조향 정렬 비정상");
        assert_eq!(
            offset_alert.alert_text_2.as_deref(),
            Some("조향 정렬 (Offset: 2.5°)")
        );

        // 2. canError/permanent: CameraSCC preserves both texts; non-empty subtitle keeps subtitle.
        let mut camera_scc = Alert {
            alert_text_1: "CAN Error: Enable CameraSCC".into(),
            alert_text_2: Some("SCC detected on camera bus".into()),
            ..Alert::default()
        };
        apply_text(
            &mut camera_scc,
            "canError",
            EventType::Permanent,
            &BTreeMap::new(),
            false,
            false,
        );
        assert_eq!(camera_scc.alert_text_1, "CAN Error: Enable CameraSCC");
        assert_eq!(
            camera_scc.alert_text_2.as_deref(),
            Some("SCC detected on camera bus")
        );

        let mut with_bus_diag = Alert {
            alert_text_1: "CAN Error: Check Connections!!".into(),
            alert_text_2: Some("bus0 timeout".into()),
            ..Alert::default()
        };
        apply_text(
            &mut with_bus_diag,
            "canError",
            EventType::Permanent,
            &BTreeMap::new(),
            false,
            false,
        );
        assert_eq!(with_bus_diag.alert_text_1, "차량 식별 불가");
        assert_eq!(with_bus_diag.alert_text_2.as_deref(), Some("bus0 timeout"));

        let mut empty_sub = Alert {
            alert_text_1: "CAN Error: Check Connections!!".into(),
            alert_text_2: Some(String::new()),
            ..Alert::default()
        };
        apply_text(
            &mut empty_sub,
            "canError",
            EventType::Permanent,
            &BTreeMap::new(),
            false,
            false,
        );
        assert_eq!(empty_sub.alert_text_1, "차량 식별 불가");
        assert_eq!(empty_sub.alert_text_2.as_deref(), Some(""));

        // 3. critical && SoftDisable retains immediate-takeover wording while keeping subtitle override.
        let mut escalated = Alert {
            alert_text_1: "TAKE CONTROL IMMEDIATELY".into(),
            alert_text_2: Some("Calibration Incomplete".into()),
            ..Alert::default()
        };
        apply_text(
            &mut escalated,
            "calibrationIncomplete",
            EventType::SoftDisable,
            &BTreeMap::new(),
            true,
            false,
        );
        assert_eq!(escalated.alert_text_1, "즉시 제어하세요");
        assert_eq!(
            escalated.alert_text_2.as_deref(),
            Some("캘리브레이션 미완료")
        );

        let mut non_critical = Alert {
            alert_text_1: "TAKE CONTROL IMMEDIATELY".into(),
            alert_text_2: Some("Calibration Incomplete".into()),
            ..Alert::default()
        };
        apply_text(
            &mut non_critical,
            "calibrationIncomplete",
            EventType::SoftDisable,
            &BTreeMap::new(),
            false,
            false,
        );
        assert_eq!(non_critical.alert_text_1, "운전자 개입 요구됨");
        assert_eq!(
            non_critical.alert_text_2.as_deref(),
            Some("캘리브레이션 미완료")
        );

        // 4. Driving Personality prefix and the 4 new JetLink/EV4 alerts.
        assert_eq!(
            translate_text("Driving Personality: Standard"),
            "주행 성향: Standard"
        );
        assert_eq!(translate_text("JetLink Disconnected"), "JetLink 연결 끊김");
        assert_eq!(
            translate_text("Using Onboard Model"),
            "내장 모델로 전환했습니다"
        );
        assert_eq!(
            translate_text("Switching to JetLink Model"),
            "JetLink 모델로 전환 중입니다"
        );
        assert_eq!(
            translate_text("Check Exit Lane"),
            "진출 차로를 미리 확인하세요"
        );
        assert_eq!(
            translate_text("Check Route Guidance"),
            "경로 안내를 확인하세요"
        );
    }

    #[test]
    fn font_sizes_uses_override_px_and_unicode_char_length_fallback() {
        // Override titleFontPx is not reduced by has_icon; subtitle falls back cleanly.
        assert_eq!(
            font_sizes("belowSteerSpeed", EventType::Warning, "조향 보조 꺼짐", "최소 속도 36 km/h", true),
            (69, 40)
        );
        // Override both titleFontPx and subtitleFontPx.
        assert_eq!(
            font_sizes("calibrationInvalid", EventType::NoEntry, "캘리브레이션 오류", "기기를 다시 장착하고 재보정하세요", false),
            (59, 29)
        );
        // Unicode chars().count() fallback thresholds: <=12 -> 82, 13..=16 -> 70, >16 -> 54;
        // has_icon subtracts 10; subtitle >18 -> 36 else 40.
        // 12 Korean chars (36 bytes in UTF-8) must hit <=12 (82, not 54!).
        let t12 = "가나다라마바사아자차카타";
        assert_eq!(t12.chars().count(), 12);
        assert_eq!(t12.len(), 36);
        assert_eq!(
            font_sizes("unknownEvent", EventType::Warning, t12, "짧은 부제", false),
            (82, 40)
        );
        assert_eq!(
            font_sizes("unknownEvent", EventType::Warning, t12, "짧은 부제", true),
            (72, 40)
        );
        let t16 = "가나다라마바사아자차카타파하가나";
        assert_eq!(t16.chars().count(), 16);
        assert_eq!(
            font_sizes("unknownEvent", EventType::Warning, t16, "가나다라마바사아자차카타파하가나다라", false),
            (70, 40)
        );
        let s19 = "가나다라마바사아자차카타파하가나다라마";
        assert_eq!(s19.chars().count(), 19);
        assert_eq!(
            font_sizes("unknownEvent", EventType::Warning, "가나다라마바사아자차카타파하가나다", s19, true),
            (44, 36)
        );
    }
}
