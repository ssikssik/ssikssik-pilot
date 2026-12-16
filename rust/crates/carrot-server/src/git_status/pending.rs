//! Original pending_commits/_commit_messages from services/git_status.py.
use super::{read, Cancellation, Failure, Service, State, Status, GIT_TIMEOUT};
use num_bigint::BigInt;
use std::sync::Arc;
use tokio::sync::watch;

const PAGE: u32 = 30;

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Commit {
    pub hash: String,
    pub date: String,
    pub subject: String,
    pub body: String,
}

/// Same two revisions and bounds that produced the pending count; None means an empty page.
fn page(status: &Status, offset: &BigInt) -> Option<(String, u64)> {
    if !matches!(status.state, State::Ok)
        || *offset < BigInt::ZERO
        || *offset >= BigInt::from(status.behind)
    {
        return None;
    }
    let skip = u64::try_from(offset).ok()?;
    let head = status.head.as_deref().unwrap_or_default();
    let target = status.target_head.as_deref().unwrap_or_default();
    Some((format!("{head}..{target}"), skip))
}

fn strip(text: &str) -> &str {
    text.trim_matches(|c: char| c.is_whitespace() || ('\u{1c}'..='\u{1f}').contains(&c))
}

// NUL separators keep multiline messages and tabs intact; only complete records count.
fn parse(log: &str) -> Vec<Commit> {
    let fields: Vec<_> = log.split('\0').collect();
    fields
        .chunks_exact(4)
        .map(|record| Commit {
            hash: record[0].to_owned(),
            date: record[1].to_owned(),
            subject: record[2].to_owned(),
            body: strip(record[3]).to_owned(),
        })
        .collect()
}

impl Service {
    pub async fn pending_commits(
        self: &Arc<Self>,
        status: &Status,
        offset: &BigInt,
    ) -> Result<Vec<Commit>, Failure> {
        let Some((revisions, skip)) = page(status, offset) else {
            return Ok(Vec::new());
        };
        let (sender, stopped) = watch::channel(false);
        let cancellation = Cancellation(sender);
        let service = Arc::clone(self);
        let task = tokio::spawn(async move {
            let context = read::Context {
                service: &service,
                lock: None,
                stopped,
            };
            let max = format!("--max-count={PAGE}");
            let skip = format!("--skip={skip}");
            let args = [
                "log",
                "--no-color",
                "--no-show-signature",
                "-z",
                "--format=%h%x00%cs%x00%s%x00%b",
                &max,
                &skip,
                &revisions,
                "--",
            ];
            match super::commands::run(&context, &args, GIT_TIMEOUT).await {
                Ok((0, log)) => Ok(parse(&log)),
                Ok(_) => Ok(Vec::new()),
                Err(Failure::Cancelled) => Err(Failure::Cancelled),
                Err(_) => Ok(Vec::new()),
            }
        });
        let result = task.await?;
        drop(cancellation);
        result
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn status(state: State, behind: u64) -> Status {
        let mut status = Status::error("", 0.).unwrap();
        status.state = state;
        status.behind = behind;
        status.head = Some("a1".into());
        status.target_head = Some("b2".into());
        status
    }

    #[test]
    fn page_follows_original_bounds() {
        let ok = status(State::Ok, 3);
        assert_eq!(page(&ok, &0.into()), Some(("a1..b2".into(), 0)));
        assert_eq!(page(&ok, &2.into()), Some(("a1..b2".into(), 2)));
        assert_eq!(page(&ok, &3.into()), None);
        assert_eq!(page(&ok, &(-1).into()), None);
        assert_eq!(page(&ok, &BigInt::from(10).pow(40)), None);
        assert_eq!(page(&status(State::Ok, 0), &0.into()), None);
        for state in [
            State::Error,
            State::Busy,
            State::NoUpstream,
            State::FetchError,
        ] {
            assert_eq!(page(&status(state, 5), &0.into()), None);
        }
        let mut empty = status(State::Ok, 1);
        empty.head = Some(String::new());
        assert_eq!(page(&empty, &0.into()), Some(("..b2".into(), 0)));
    }

    #[test]
    fn parse_matches_original_split() {
        let log = "abc1234\x002026-12-16\x00Subject one\x00Body line\n\n second\t tab\n\x00\
                   def5678\x002026-12-15\x00Two\x00\n\x00";
        assert_eq!(
            parse(log),
            vec![
                Commit {
                    hash: "abc1234".into(),
                    date: "2026-12-16".into(),
                    subject: "Subject one".into(),
                    body: "Body line\n\n second\t tab".into(),
                },
                Commit {
                    hash: "def5678".into(),
                    date: "2026-12-15".into(),
                    subject: "Two".into(),
                    body: String::new(),
                },
            ]
        );
        // range(0, len(fields) - 3, 4) drops an incomplete trailing record.
        assert_eq!(parse("a\0b\0c").len(), 0);
        assert_eq!(parse("a\0b\0c\0d").len(), 1);
        assert_eq!(parse("a\0b\0c\0d\0e\0f\0g").len(), 1);
        assert!(parse("").is_empty());
        assert_eq!(parse("a\0b\0c\0\x1c body \u{3000}")[0].body, "body");
    }
}
