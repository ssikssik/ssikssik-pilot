mod forward;
mod modem;
pub(crate) mod usage;

use crate::{
    http::{Application, Body, RequestBody},
    http_response,
};
use http_body_util::BodyExt;
use hyper::{header, Method, Request, Response, StatusCode};
use serde::Deserialize;
use std::{fs, path::Path};

fn reply(status: StatusCode, pdus: &[String]) -> Response<Body> {
    response(status, serde_json::json!({"pdus":pdus}))
}

fn response(status: StatusCode, body: serde_json::Value) -> Response<Body> {
    let mut res = http_response::response(
        status,
        body.to_string().into_bytes(),
        "application/json; charset=utf-8",
        false,
    );
    res.headers_mut().insert(
        header::CACHE_CONTROL,
        header::HeaderValue::from_static("no-store"),
    );
    res.headers_mut().insert(
        header::X_CONTENT_TYPE_OPTIONS,
        header::HeaderValue::from_static("nosniff"),
    );
    res
}

fn allowed(headers: &hyper::HeaderMap) -> bool {
    let mut origins = headers.get_all(header::ORIGIN).iter();
    let mut hosts = headers.get_all(header::HOST).iter();
    let (Some(origin), None, Some(host), None) =
        (origins.next(), origins.next(), hosts.next(), hosts.next())
    else {
        return false;
    };
    headers
        .get("X-Ssikssik-SMS")
        .is_some_and(|value| value == "1")
        && host.to_str().is_ok_and(|host| {
            ["http", "https"]
                .iter()
                .any(|scheme| origin.as_bytes() == format!("{scheme}://{host}").as_bytes())
        })
        && crate::http_origin::check(headers).is_ok()
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
enum Access {
    Denied,
    InboxOnly,
    Full,
}

impl Access {
    fn allows(self, path: &str) -> bool {
        match self {
            Self::Denied => false,
            Self::InboxOnly => matches!(path, "/api/sms/status" | "/api/sms/inbox"),
            Self::Full => true,
        }
    }
}

fn access(params: &Path) -> Access {
    match (
        fs::read(params.join("IsOffroad")).as_deref(),
        fs::read(params.join("IsOnroad")).as_deref(),
    ) {
        (Ok(b"1"), Ok(b"0")) => Access::Full,
        (Ok(b"0"), Ok(b"1")) => Access::InboxOnly,
        _ => Access::Denied,
    }
}

fn parked(params: &Path) -> bool {
    access(params) == Access::Full
}

// Only inbox reads and the previously saved automatic rule may run onroad.
fn state_known(params: &Path) -> bool {
    access(params) != Access::Denied
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Message {
    number: String,
    text: String,
}

async fn payload<T: serde::de::DeserializeOwned>(request: Request<RequestBody>) -> Option<T> {
    let headers = request.headers();
    if headers.contains_key(header::CONTENT_ENCODING)
        || !headers
            .get(header::CONTENT_TYPE)?
            .to_str()
            .ok()?
            .split(';')
            .next()?
            .trim()
            .eq_ignore_ascii_case("application/json")
        || !(1..=1024).contains(
            &headers
                .get(header::CONTENT_LENGTH)?
                .to_str()
                .ok()?
                .parse::<usize>()
                .ok()?,
        )
    {
        return None;
    }
    let mut input = Vec::new();
    let mut body = request.into_body();
    while let Some(frame) = body.frame().await {
        if let Ok(data) = frame.ok()?.into_data() {
            if input.len() + data.len() > 1024 {
                return None;
            }
            input.extend_from_slice(&data);
        }
    }
    serde_json::from_slice(&input).ok()
}

fn params_dir(app: &Application) -> Option<std::path::PathBuf> {
    app.params
        .lock()
        .ok()
        .and_then(|backend| backend.native_params().map(|p| p.directory().to_owned()))
}

pub(crate) async fn worker(app: std::sync::Arc<Application>) {
    use std::time::Duration;
    let Some(params) = params_dir(&app) else {
        return;
    };
    let file = app.config.state.join("sms_forward.json");
    drop(app);
    let mut watcher = forward::Watcher::default();
    loop {
        let (params, path) = (params.clone(), file.clone());
        let tick = tokio::task::spawn_blocking(move || {
            let result = watcher.tick(&path, &|| state_known(&params));
            (watcher, result)
        })
        .await;
        let delay = match tick {
            Ok((next, result)) => {
                watcher = next;
                match result {
                    Ok(ms) => ms,
                    Err(modem::Error::Busy) => 250,
                    Err(_) => 2000,
                }
            }
            Err(_) => {
                watcher = forward::Watcher::default();
                2000
            }
        };
        tokio::time::sleep(Duration::from_millis(delay)).await;
    }
}

pub(super) async fn handle(
    request: Request<RequestBody>,
    app: &Application,
    path: &str,
) -> Response<Body> {
    use modem::Error::*;
    let reject = |status| reply(status, &[]);
    if request.method() != Method::POST {
        return reject(StatusCode::METHOD_NOT_ALLOWED);
    }
    if !allowed(request.headers()) {
        return reject(StatusCode::FORBIDDEN);
    }
    let Some(params) = params_dir(app) else {
        return reject(StatusCode::CONFLICT);
    };
    let mode = access(&params);
    if !mode.allows(path) {
        return reject(StatusCode::CONFLICT);
    }
    let file = app.config.state.join("sms_forward.json");
    if path == "/api/sms/status" {
        let usage = app.lte_usage.lock().ok().and_then(|v| v.clone());
        let mut body =
            serde_json::json!({"readOnly": mode == Access::InboxOnly, "lteUsage": usage});
        if mode == Access::Full {
            body["forward"] = forward::info(&file);
        }
        return response(StatusCode::OK, body);
    }
    let configuring = path == "/api/sms/forward";
    let number = path == "/api/sms/number";
    let task = if path == "/api/sms/inbox" {
        tokio::task::spawn_blocking(move || modem::operate(None, &|| state_known(&params)))
    } else if number {
        tokio::task::spawn_blocking(move || {
            modem::sim_number(&|| parked(&params)).map(|n| n.into_iter().collect::<Vec<_>>())
        })
    } else if configuring {
        let Some(setting) = payload::<forward::Setting>(request).await else {
            return reject(StatusCode::BAD_REQUEST);
        };
        let state = file.clone();
        tokio::task::spawn_blocking(move || {
            let check = || parked(&params);
            forward::configure(&state, setting, &check, || modem::operate(None, &check))?;
            Ok(Vec::new())
        })
    } else if path == "/api/sms/send" {
        let Some(pdu) = payload::<Message>(request)
            .await
            .and_then(|msg| modem::encode(&msg.number, &msg.text).ok())
        else {
            return reject(StatusCode::BAD_REQUEST);
        };
        tokio::task::spawn_blocking(move || modem::operate(Some(&pdu), &|| parked(&params)))
    } else {
        return reject(StatusCode::NOT_FOUND);
    };
    match task.await {
        Ok(Ok(values)) if number => response(
            StatusCode::OK,
            serde_json::json!({"number":values.first().map(String::as_str).unwrap_or("")}),
        ),
        Ok(Ok(_)) if configuring => response(
            StatusCode::OK,
            serde_json::json!({"forward":forward::info(&file)}),
        ),
        Ok(Ok(pdus)) => reply(StatusCode::OK, &pdus),
        Ok(Err(OffroadRequired)) => reject(StatusCode::CONFLICT),
        Ok(Err(Invalid)) => reject(StatusCode::BAD_REQUEST),
        Ok(Err(Busy)) => reject(StatusCode::LOCKED),
        Ok(Err(Duplicate)) => reject(StatusCode::TOO_MANY_REQUESTS),
        Ok(Err(Rejected)) => reject(StatusCode::BAD_GATEWAY),
        Ok(Err(Unconfirmed)) | Err(_) => reject(StatusCode::GATEWAY_TIMEOUT),
        Ok(Err(Unavailable)) => reject(StatusCode::SERVICE_UNAVAILABLE),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn requires_same_origin_and_disables_caching() {
        let request = Request::post("/api/sms/send")
            .header("Host", "device:7000")
            .header("Origin", "http://device:7000")
            .header("X-Ssikssik-SMS", "1")
            .body(())
            .unwrap();
        let mut headers = request.headers().clone();
        assert!(allowed(&headers));
        headers.insert("Origin", "http://other".parse().unwrap());
        assert!(!allowed(&headers));
        headers.remove("Origin");
        assert!(!allowed(&headers));
        assert_eq!(
            reply(StatusCode::OK, &[]).headers()[header::CACHE_CONTROL],
            "no-store"
        );
    }

    #[test]
    fn onroad_only_allows_status_and_inbox() {
        let dir = tempfile::tempdir().unwrap();
        let p = dir.path();
        assert_eq!(access(p), Access::Denied);
        for (off, on, expected) in [
            ("1", "0", Access::Full),
            ("0", "1", Access::InboxOnly),
            ("0", "0", Access::Denied),
            ("1", "1", Access::Denied),
            ("0", "", Access::Denied),
        ] {
            fs::write(p.join("IsOffroad"), off).unwrap();
            fs::write(p.join("IsOnroad"), on).unwrap();
            let mode = access(p);
            assert_eq!(mode, expected);
            assert_eq!(parked(p), expected == Access::Full);
            assert_eq!(state_known(p), expected != Access::Denied);
            for path in ["/api/sms/status", "/api/sms/inbox"] {
                assert_eq!(mode.allows(path), expected != Access::Denied);
            }
            for path in ["/api/sms/send", "/api/sms/forward", "/api/sms/number"] {
                assert_eq!(mode.allows(path), expected == Access::Full);
            }
        }
    }
}
