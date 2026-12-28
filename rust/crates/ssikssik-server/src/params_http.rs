use crate::{
    http::{read_json, Application, Body},
    http_response::{json_response, text},
    json_fields::{fields, set},
    param_changes::{text::equal, Change},
    param_coercion::{lift_to_nonzero_min, python_float, rounded},
    param_restore::read_setting_value,
    Error, Value,
};
use hyper::{header, Method, Request, Response, StatusCode};
use openpilot_hardware_info::HardwareInfo;
use std::sync::Arc;

fn reply(status: StatusCode, value: Value, head: bool) -> Response<Body> {
    json_response(status, value, head, "").unwrap_or_else(|_| failure(head))
}
fn reject(status: StatusCode, message: &str, head: bool) -> Response<Body> {
    reply(
        status,
        Value::object([("ok", Value::Bool(false)), ("error", Value::text(message))]),
        head,
    )
}
fn failure(head: bool) -> Response<Body> {
    text(
        StatusCode::INTERNAL_SERVER_ERROR,
        "500 Internal Server Error\n\nServer got itself in trouble",
        head,
    )
}
pub(crate) fn device_type() -> String {
    let value = if std::path::Path::new("/TICI").is_file() {
        openpilot_hardware_info::Tici::default().get_device_type()
    } else {
        openpilot_hardware_info::Pc.get_device_type()
    };
    value.unwrap_or_else(|_| "unknown".into())
}
fn bulk(app: &Application, names: &str) -> Result<Value, Error> {
    let params = app
        .params
        .lock()
        .map_err(|_| Error::Source("Params lock poisoned".into()))?;
    let catalog = app.catalog(&params).ok();
    let definitions = catalog
        .as_ref()
        .map_or(&Value::Null, |catalog| &catalog.by_name);
    let mut values = Value::Object(Vec::new());
    let names: Vec<_> = names.split(',').filter(|name| !name.is_empty()).collect();
    for &name in names
        .iter()
        .filter(|name| **name != "DeviceType" && !crate::params::secret_param(name))
    {
        let definition = definitions.get(name);
        let default = if definition.has("default") {
            definition.get("default").clone()
        } else {
            Value::integer(0)
        };
        set(
            &mut values,
            name,
            read_setting_value(&params, name, &default),
        )?;
    }
    if names.contains(&"DeviceType") {
        set(&mut values, "DeviceType", Value::text(&device_type()))?;
    }
    app.history.observe(&values, Some(definitions))?;
    Ok(Value::object([
        ("ok", Value::Bool(true)),
        ("values", values),
    ]))
}

fn reject_edit(name: &str, value: &Value) -> Option<(StatusCode, &'static str)> {
    if crate::params::unsupported_setting(name) {
        return Some((StatusCode::FORBIDDEN, "unsupported on this runtime"));
    }
    if name == "ShowNavMap" && !matches!(value.string().as_deref(), Ok("0" | "1" | "2")) {
        return Some((StatusCode::BAD_REQUEST, "invalid onroad map mode"));
    }
    // Like Python's str(value) check, reject fractional and boolean choices
    // before generic numeric clamping can silently select a different preset.
    if name == "TFollowPreset" && !matches!(value.string().as_deref(), Ok("-2" | "-1" | "0" | "1"))
    {
        return Some((StatusCode::BAD_REQUEST, "invalid following time preset"));
    }
    if name == "TFollowStep" {
        let raw = value.string().unwrap_or_default();
        if !raw.parse::<u8>().is_ok_and(|n| n <= 50 && n.to_string() == raw) {
            return Some((StatusCode::BAD_REQUEST, "invalid gap step"));
        }
    }
    if crate::params::internal_session(name) {
        let message = if name == "DriverMonitoringSessionDisabled" {
            "driver monitoring is controlled by the vehicle CANCEL gesture"
        } else {
            "internal parameter"
        };
        return Some((StatusCode::FORBIDDEN, message));
    }
    None
}

fn set_value(app: &Application, body: &Value) -> Result<(StatusCode, Value), Error> {
    fields(body)?;
    let name_value = body.get("name");
    if !name_value.truth() {
        return Ok((
            StatusCode::BAD_REQUEST,
            Value::object([
                ("ok", Value::Bool(false)),
                ("error", Value::text("missing name")),
            ]),
        ));
    }
    let name = name_value.string()?;
    if let Some((status, reason)) = reject_edit(&name, body.get("value")) {
        return Ok((
            status,
            Value::object([("ok", Value::Bool(false)), ("error", Value::text(reason))]),
        ));
    }
    let mut params = app
        .params
        .lock()
        .map_err(|_| Error::Source("Params lock poisoned".into()))?;
    if name.starts_with("AutoOvertake") {
        let vehicle = crate::settings_brand::Vehicle::read(&params);
        let disabling = name == "AutoOvertakeEnabled"
            && !crate::param_coercion::bool_value(body.get("value")).unwrap_or(true);
        if !vehicle.fingerprint.is_empty() && !vehicle.oem_rear_bsm && !disabling {
            return Ok((
                StatusCode::FORBIDDEN,
                Value::object([
                    ("ok", Value::Bool(false)),
                    ("error", Value::text("auto overtake requires OEM rear BSM")),
                ]),
            ));
        }
    }
    let catalog = app.catalog(&params).ok();
    let definition = catalog
        .as_ref()
        .map(|catalog| catalog.by_name.get(&name))
        .filter(|definition| !matches!(definition, Value::Null));
    let default = definition.map_or(&Value::Null, |definition| definition.get("default"));
    let previous = read_setting_value(&params, &name, default);
    let mut value = body.get("value").clone();
    if let Some(definition) = definition {
        let bounds = [definition.get("min"), definition.get("max")];
        if bounds
            .iter()
            .all(|bound| matches!(bound, Value::Integer(_) | Value::Float(_) | Value::Bool(_)))
        {
            if let Ok(mut number) = python_float(&value) {
                if let (Ok(minimum), Ok(maximum)) = (bounds[0].float(), bounds[1].float()) {
                    if number < minimum {
                        number = minimum;
                    }
                    if number > maximum {
                        number = maximum;
                    }
                    number = lift_to_nonzero_min(number, definition);
                    let clamped = Value::Float(number);
                    if [bounds[0], bounds[1], definition.get("default")]
                        .iter()
                        .all(|number| matches!(number, Value::Integer(_) | Value::Bool(_)))
                    {
                        if let Ok(integer) = rounded(&clamped) {
                            value = Value::Integer(integer);
                        }
                    } else {
                        value = clamped;
                    }
                }
            }
        }
    }
    if let Err(error) = params.put(&name, &value, definition) {
        return Ok((
            StatusCode::INTERNAL_SERVER_ERROR,
            Value::object([
                ("ok", Value::Bool(false)),
                ("error", Value::text(&error.to_string())),
            ]),
        ));
    }
    if !equal(&previous, &value) {
        app.history.append(Change {
            name: name_value,
            previous: &previous,
            next: &value,
            source: body.get("source"),
            engaged: app.drive_engaged(),
        });
    }
    Ok((
        StatusCode::OK,
        Value::object([
            ("ok", Value::Bool(true)),
            ("name", name_value.clone()),
            ("value", value),
            ("has_params", Value::Bool(params.has_params())),
        ]),
    ))
}

pub(crate) async fn handle(
    request: Request<crate::http::RequestBody>,
    app: Arc<Application>,
    path: &str,
) -> Response<Body> {
    let head = request.method() == Method::HEAD;
    let bulk_route = path == "/api/params_bulk";
    if (bulk_route && !matches!(request.method(), &Method::GET | &Method::HEAD))
        || (!bulk_route && request.method() != Method::POST)
    {
        let mut response = text(
            StatusCode::METHOD_NOT_ALLOWED,
            "405: Method Not Allowed",
            head,
        );
        response.headers_mut().insert(
            header::ALLOW,
            header::HeaderValue::from_static(if bulk_route {
                "GET,HEAD"
            } else {
                "GET,HEAD,POST"
            }),
        );
        return response;
    }
    let result = if bulk_route {
        let names = url::form_urlencoded::parse(request.uri().query().unwrap_or("").as_bytes())
            .find(|(key, _)| key == "names")
            .map(|(_, value)| value.into_owned())
            .unwrap_or_default();
        if names.is_empty() {
            return reject(StatusCode::BAD_REQUEST, "missing names", head);
        }
        tokio::task::spawn_blocking(move || bulk(&app, &names).map(|value| (StatusCode::OK, value)))
            .await
    } else {
        let body = match read_json(request).await {
            Ok(body) => body,
            Err(error) => {
                if let Some(response) = crate::http_response::parser_response(&error, head) {
                    return response;
                }
                return reject(StatusCode::BAD_REQUEST, "invalid json", head);
            }
        };
        tokio::task::spawn_blocking(move || set_value(&app, &body)).await
    };
    match result {
        Ok(Ok((status, value))) => reply(status, value, head),
        Ok(Err(error)) => {
            eprintln!("Params request: {error}");
            failure(head)
        }
        Err(error) => {
            eprintln!("Params task: {error}");
            failure(head)
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn onroad_map_is_independent_of_legacy_and_python_only_settings() {
        for name in [
            "MapboxStyle",
            "CanfdAprkDiag",
            "TeslaSpeedSync",
            "TeslaWheelHoldAction",
            "TeslaWheelLeftTap",
            "TeslaWheelRightTap",
            "TeslaWheelLeftHold",
            "TeslaWheelRightHold",
            "TeslaStalkHoldAction",
            "TeslaStalkHalfTap",
            "TeslaStalkFullTap",
        ] {
            assert!(crate::params::backup_excluded(name));
            assert_eq!(
                reject_edit(name, &Value::integer(1)),
                Some((StatusCode::FORBIDDEN, "unsupported on this runtime"))
            );
        }
        for name in [
            "ShowNavMap",
            "VehicleNaviForkShadow",
            "TeslaDashSpeed",
            "TeslaBlindspotAlert",
            "TeslaBlindspotMuteStopped",
        ] {
            assert!(!crate::params::backup_excluded(name));
            assert_eq!(reject_edit(name, &Value::integer(1)), None);
        }
        for mode in ["0", "1", "2"] {
            assert_eq!(reject_edit("ShowNavMap", &Value::text(mode)), None);
        }
        for raw in ["-1", "3", "0.5", "true", "null"] {
            assert!(reject_edit("ShowNavMap", &Value::parse(raw).unwrap()).is_some());
        }
    }

    #[test]
    fn checks_exact_preset_before_clamping_or_rounding() {
        for choice in [-2, -1, 0, 1] {
            for value in [Value::integer(choice), Value::text(&choice.to_string())] {
                assert_eq!(reject_edit("TFollowPreset", &value), None);
            }
        }
        for raw in [
            "-3", "-1.5", "1.0", "99", "true", "null", r#"" 0""#, r#""01""#,
        ] {
            let value = Value::parse(raw).unwrap();
            assert_eq!(
                reject_edit("TFollowPreset", &value),
                Some((StatusCode::BAD_REQUEST, "invalid following time preset")),
                "{raw}"
            );
        }
    }

    #[test]
    fn gap_step_requires_exact_whole_percentages() {
        for raw in ["0", "50", r#""25""#] {
            assert_eq!(reject_edit("TFollowStep", &Value::parse(raw).unwrap()), None);
        }
        for raw in ["-1", "51", "1.5", "true", "null", r#""01""#] {
            assert!(reject_edit("TFollowStep", &Value::parse(raw).unwrap()).is_some());
        }
    }

    #[test]
    fn internal_edits_report_the_correct_reason() {
        for name in [
            "JetsonLegacyUpdatePending",
            "SsikssikJetlinkWifi",
            "SsikssikJetlinkWifiStatus",
        ] {
            assert_eq!(
                reject_edit(name, &Value::object([])),
                Some((StatusCode::FORBIDDEN, "internal parameter"))
            );
        }
        assert_eq!(
            reject_edit("DriverMonitoringSessionDisabled", &Value::Bool(true)),
            Some((
                StatusCode::FORBIDDEN,
                "driver monitoring is controlled by the vehicle CANCEL gesture"
            ))
        );
    }

    #[test]
    fn old_backups_cannot_restore_removed_ej_corrections() {
        for name in [
            "LaneCenterEnable",
            "LaneCenterMinSpeed",
            "LaneCenterThreshold",
            "LaneCenterGain",
            "LaneAvoidanceMode",
            "LatEntryLead",
        ] {
            assert!(crate::params::backup_excluded(name), "{name}");
        }
        for name in ["ClampEnable", "CameraOffset"] {
            assert!(!crate::params::backup_excluded(name), "{name}");
        }
    }

    #[test]
    fn old_backups_cannot_restore_removed_clock_limits() {
        for name in ["CpuClockMode", "GpuClockMode"] {
            assert!(crate::params::backup_excluded(name), "{name}");
        }
    }

    #[test]
    fn secret_params_are_excluded_from_bulk_and_backups() {
        for name in [
            "AccessToken",
            "AssistNowToken",
            "SsikssikExceptionDiscordWebhookUrl",
            "CarrotParamValueCfId",
            "CarrotParamValueCfSecret",
            "GithubSshKeys",
            "MapboxSecretKey",
        ] {
            assert!(crate::params::secret_param(name), "{name}");
            assert!(crate::params::backup_excluded(name), "{name}");
        }
        assert!(!crate::params::secret_param("MapboxPublicKey"));
    }
}
