mod modem;

use crate::{
    http::{Application, Body, RequestBody},
    http_response,
};
use http_body_util::BodyExt;
use hyper::{header, Method, Request, Response, StatusCode};
use serde::Deserialize;
use std::{fs, path::Path};

fn reply(status: StatusCode, pdus: &[String]) -> Response<Body> {
    let mut res = http_response::response(
        status,
        serde_json::json!({"pdus":pdus}).to_string().into_bytes(),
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

fn parked(params: &Path) -> bool {
    fs::read(params.join("IsOffroad")).is_ok_and(|v| v == b"1")
        && fs::read(params.join("IsOnroad")).is_ok_and(|v| v == b"0")
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Message {
    number: String,
    text: String,
}

async fn message(request: Request<RequestBody>) -> Option<String> {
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
    let msg: Message = serde_json::from_slice(&input).ok()?;
    modem::encode(&msg.number, &msg.text).ok()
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
    let params = app
        .params
        .lock()
        .ok()
        .and_then(|backend| backend.native_params().map(|p| p.directory().to_owned()));
    let Some(params) = params.filter(|p| parked(p)) else {
        return reject(StatusCode::CONFLICT);
    };
    if path == "/api/sms/status" {
        return reply(StatusCode::OK, &[]);
    }
    let pdu = match path {
        "/api/sms/send" => match message(request).await {
            Some(pdu) => Some(pdu),
            None => return reject(StatusCode::BAD_REQUEST),
        },
        "/api/sms/inbox" => None,
        _ => return reject(StatusCode::NOT_FOUND),
    };
    match tokio::task::spawn_blocking(move || modem::operate(pdu.as_deref(), &|| parked(&params)))
        .await
    {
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
    fn requires_same_origin_and_explicit_offroad() {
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
        let dir = tempfile::tempdir().unwrap();
        let p = dir.path();
        assert!(!parked(p));
        fs::write(p.join("IsOffroad"), "1").unwrap();
        fs::write(p.join("IsOnroad"), "0").unwrap();
        assert!(parked(p));
        fs::write(p.join("IsOnroad"), "1").unwrap();
        assert!(!parked(p));
        assert_eq!(
            reply(StatusCode::OK, &[]).headers()[header::CACHE_CONTROL],
            "no-store"
        );
    }
}
