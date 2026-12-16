//! Original Tools Git status GET route from features/tools/routes.py (#225).
use crate::{
    git_state::Store,
    git_status::{Commit, Service, State, Status},
    http::Body,
    http_response::{json_response, text},
    Value,
};
use hyper::{header, Method, Request, Response, StatusCode};
use num_bigint::BigInt;
use std::sync::Arc;

#[derive(Debug, PartialEq)]
enum Preview {
    Off,
    Invalid,
    Page(BigInt),
}

// aiohttp request.query.get returns the first value for a name.
fn first<T>(request: &Request<T>, name: &str) -> Option<String> {
    url::form_urlencoded::parse(request.uri().query().unwrap_or("").as_bytes())
        .find(|(key, _)| key == name)
        .map(|(_, value)| value.into_owned())
}

fn preview<T>(request: &Request<T>) -> Preview {
    if first(request, "preview").as_deref() != Some("1") {
        return Preview::Off;
    }
    let offset = first(request, "offset").unwrap_or_else(|| "0".into());
    match Value::text(&offset).int() {
        Ok(offset) => Preview::Page(offset),
        Err(_) => Preview::Invalid,
    }
}

fn commit(commit: Commit) -> Value {
    Value::object([
        ("hash", Value::text(&commit.hash)),
        ("date", Value::text(&commit.date)),
        ("subject", Value::text(&commit.subject)),
        ("body", Value::text(&commit.body)),
    ])
}

fn force<T>(request: &Request<T>) -> bool {
    ["force", "refresh"].into_iter().any(|name| {
        url::form_urlencoded::parse(request.uri().query().unwrap_or("").as_bytes())
            .find(|(key, _)| key == name)
            .is_some_and(|(_, value)| {
                let points: Vec<_> = value.chars().map(u32::from).collect();
                let value: String = crate::state::trim(&points)
                    .iter()
                    .filter_map(|point| char::from_u32(*point))
                    .collect();
                matches!(value.to_lowercase().as_str(), "1" | "true" | "yes")
            })
    })
}

fn payload(status: Status, commits: Option<Vec<Commit>>, store: &Store) -> Value {
    let state = match status.state {
        State::Error => "error",
        State::Busy => "busy",
        State::NoUpstream => "no_upstream",
        State::Ok => "ok",
        State::FetchError => "fetch_error",
    };
    let mut fields = vec![
        ("ok", Value::Bool(true)),
        ("available", Value::Bool(status.available)),
        ("state", Value::text(state)),
        ("behind", Value::integer(status.behind)),
        ("ahead", Value::integer(status.ahead)),
        ("branch", Value::text(&status.branch)),
    ];
    if let Some(head) = status.head {
        fields.push(("head", Value::text(&head)));
    }
    if let Some(target) = status.target_head {
        fields.push(("target_head", Value::text(&target)));
    }
    fields.push(("upstream", Value::text(&status.upstream)));
    if let Some(remote) = status.remote {
        fields.push(("remote", Value::text(&remote)));
    }
    if let Some(branch) = status.remote_branch {
        fields.push(("remote_branch", Value::text(&branch)));
    }
    fields.push(("checked_at", Value::integer(status.checked_at)));
    fields.push(("error", Value::text(&status.error)));
    if let Some(error) = status.fetch_error {
        fields.push(("fetch_error", Value::text(&error)));
    }
    if let Some(commits) = commits {
        fields.push((
            "commits",
            Value::Array(commits.into_iter().map(commit).collect()),
        ));
    }
    fields.push(("auto_update", store.auto_update()));
    Value::Object(
        fields
            .into_iter()
            .map(|(name, value)| (name.chars().map(u32::from).collect(), value))
            .collect(),
    )
}

pub async fn handle<T>(
    request: &Request<T>,
    service: &Arc<Service>,
    store: &Store,
) -> Response<Body> {
    let head = request.method() == Method::HEAD;
    if request.method() != Method::GET && !head {
        let mut response = text(
            StatusCode::METHOD_NOT_ALLOWED,
            "405: Method Not Allowed",
            head,
        );
        response
            .headers_mut()
            .insert(header::ALLOW, header::HeaderValue::from_static("GET,HEAD"));
        return response;
    }
    let status = match service.get(force(request)).await {
        Ok(status) => status,
        Err(error) => {
            eprintln!("Git status request: {error}");
            return unavailable(head);
        }
    };
    // The original reads status first, then validates the preview offset.
    let commits = match preview(request) {
        Preview::Off => None,
        Preview::Invalid => {
            return json_response(StatusCode::BAD_REQUEST, invalid_offset(), head, "")
                .unwrap_or_else(|error| {
                    eprintln!("Git status response: {error}");
                    unavailable(head)
                });
        }
        Preview::Page(offset) => match service.pending_commits(&status, &offset).await {
            Ok(commits) => Some(commits),
            Err(error) => {
                eprintln!("Git status preview: {error}");
                return unavailable(head);
            }
        },
    };
    json_response(StatusCode::OK, payload(status, commits, store), head, "").unwrap_or_else(
        |error| {
            eprintln!("Git status response: {error}");
            unavailable(head)
        },
    )
}

fn invalid_offset() -> Value {
    Value::object([
        ("ok", Value::Bool(false)),
        ("error", Value::text("Invalid offset")),
    ])
}

pub(crate) fn unavailable(head: bool) -> Response<Body> {
    let mut response = text(
        StatusCode::INTERNAL_SERVER_ERROR,
        "500 Internal Server Error\n\nServer got itself in trouble",
        head,
    );
    response.headers_mut().insert(
        header::CONNECTION,
        header::HeaderValue::from_static("close"),
    );
    response
        .extensions_mut()
        .insert(hyper::ext::CloseAfterResponse);
    response
}

#[cfg(test)]
mod tests {
    use super::*;

    fn request(query: &str) -> Request<()> {
        Request::get(format!("/api/tools/git_status{query}"))
            .body(())
            .unwrap()
    }

    #[test]
    fn preview_query_follows_original() {
        assert_eq!(preview(&request("")), Preview::Off);
        assert_eq!(preview(&request("?offset=5")), Preview::Off);
        assert_eq!(preview(&request("?preview=true")), Preview::Off);
        assert_eq!(preview(&request("?preview=%201")), Preview::Off);
        assert_eq!(preview(&request("?preview=1")), Preview::Page(0.into()));
        assert_eq!(
            preview(&request("?preview=0&preview=1")),
            Preview::Off,
            "first value wins"
        );
        assert_eq!(
            preview(&request("?pre%76iew=1&offset=%2B3_0")),
            Preview::Page(30.into())
        );
        assert_eq!(
            preview(&request("?preview=1&offset=+7+")),
            Preview::Page(7.into())
        );
        assert_eq!(
            preview(&request("?preview=1&offset=-2")),
            Preview::Page((-2).into())
        );
        assert_eq!(
            preview(&request("?preview=1&offset=%EF%BC%91")),
            Preview::Page(1.into())
        );
        assert_eq!(
            preview(&request("?preview=1&offset=4&offset=x")),
            Preview::Page(4.into())
        );
        for bad in ["", "x", "1.0", "1e3", "_1", "1__0", "0x10", "%FF"] {
            assert_eq!(
                preview(&request(&format!("?preview=1&offset={bad}"))),
                Preview::Invalid,
                "{bad}"
            );
        }
    }

    #[test]
    fn invalid_offset_body_matches_aiohttp() {
        assert_eq!(
            invalid_offset().encode().unwrap(),
            r#"{"ok": false, "error": "Invalid offset"}"#
        );
    }
}
