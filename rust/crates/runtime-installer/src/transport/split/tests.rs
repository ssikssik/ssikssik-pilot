use super::*;
use std::{
    io::{BufRead, BufReader},
    net::{TcpListener, TcpStream},
    sync::Arc,
};

const LOOPBACK: &str = if cfg!(target_os = "macos") {
    "lo0"
} else {
    "lo"
};

#[test]
fn requires_opt_in_and_respects_cellular_controls() {
    let dir = tempfile::tempdir().unwrap();
    let params = dir.path();
    assert!(!allowed(params));
    for (key, value, expected) in [
        ("SsikssikSplitDownload", "0", false),
        ("SsikssikSplitDownload", "1", true),
        ("GsmEnabled", "0", false),
        ("GsmEnabled", "1", true),
        ("GsmDataBlocked", "1", false),
        ("GsmDataBlocked", "0", true),
        ("GsmDataBlocked", "invalid", false),
    ] {
        fs::write(params.join(key), value).unwrap();
        assert_eq!(allowed(params), expected);
    }
}

#[test]
fn both_default_routes_must_be_up() {
    let routes = "wlan0 00000000 0100000A 0003 0 0 600 00000000 0 0 0\nppp0 00000000 00000000 0001 0 0 1000 00000000 0 0 0";
    assert_eq!(links(routes), Some(["wlan0", "ppp0"]));
    assert_eq!(
        links(&routes.replace("ppp0", "wwan0")),
        Some(["wlan0", "wwan0"])
    );
    for bad in [
        routes.replace("ppp0", "usb0"),
        routes.replace("0001 ", "0201 "),
        routes.replace("0003 ", "0000 "),
        routes.replace("wlan0 00000000", "wlan0 0000A8C0"),
        routes.replace("600 00000000", "600 00FFFFFF"),
    ] {
        assert_eq!(links(&bad), None);
    }
}

#[test]
fn faster_link_gets_more_of_the_next_window() {
    let make = |ms| Chunk {
        body: vec![0; 1024],
        elapsed: Duration::from_millis(ms),
    };
    assert_eq!(wifi_share(&make(50), &make(150)), 0.75);
    assert_eq!(wifi_share(&make(150), &make(50)), 0.25);
}

fn reply(mut stream: TcpStream, total: u64, fail: Option<u64>) -> Range<u64> {
    stream.set_nonblocking(false).unwrap();
    stream
        .set_read_timeout(Some(Duration::from_secs(3)))
        .unwrap();
    let mut range = None;
    for line in BufReader::new(&stream).lines() {
        let line = line.unwrap().to_ascii_lowercase();
        if line.is_empty() {
            break;
        }
        if let Some(value) = line.strip_prefix("range: bytes=") {
            let (a, b) = value.split_once('-').unwrap();
            range = Some(a.parse().unwrap()..b.parse::<u64>().unwrap() + 1);
        }
    }
    let r = range.unwrap();
    if fail == Some(r.start) {
        stream
            .write_all(b"HTTP/1.1 503 Service Unavailable\r\nContent-Length: 0\r\n\r\n")
            .unwrap();
    } else {
        let data: Vec<_> = r.clone().map(|i| (i % 251) as u8).collect();
        write!(stream, "HTTP/1.1 206 Partial Content\r\nContent-Range: bytes {}-{}/{}\r\nContent-Length: {}\r\nConnection: close\r\n\r\n", r.start, r.end-1, total, data.len()).unwrap();
        stream.write_all(&data).unwrap();
    }
    r
}

fn exercise(failed_lane: Option<usize>, size: u64) {
    let dir = tempfile::tempdir().unwrap();
    let params = dir.path();
    fs::write(params.join("SsikssikSplitDownload"), "1").unwrap();
    let path = params.join("asset.part");
    let prefix = 17;
    fs::write(&path, (0..prefix as u8).collect::<Vec<_>>()).unwrap();
    let total = prefix + size;
    let first_end = total.min(prefix + WINDOW);
    let mid = prefix + (first_end - prefix) / 2;
    let listener = TcpListener::bind("127.0.0.1:0").unwrap();
    listener.set_nonblocking(true).unwrap();
    let url = format!("http://{}/asset", listener.local_addr().unwrap());
    let worker = thread::spawn(move || {
        let accept = || {
            let start = Instant::now();
            loop {
                if let Ok((s, _)) = listener.accept() {
                    return s;
                }
                assert!(
                    start.elapsed() < Duration::from_secs(4),
                    "missing parallel range"
                );
                thread::sleep(Duration::from_millis(5));
            }
        };
        // Don't answer either request until both connections exist.
        let a = accept();
        let b = accept();
        let fail = failed_lane.map(|i| [prefix, mid][i]);
        let mut ranges = [reply(a, total, fail), reply(b, total, fail)];
        ranges.sort_by_key(|r| r.start);
        assert_eq!(ranges, [prefix..mid, mid..first_end]);
        if let Some(i) = failed_lane {
            assert_eq!(reply(accept(), total, None), ranges[i]);
        }
        if first_end < total {
            let a = accept();
            let b = accept();
            let mut ranges = [reply(a, total, None), reply(b, total, None)];
            ranges.sort_by_key(|r| r.start);
            assert_eq!(ranges[0].start, first_end);
            assert_eq!(ranges[0].end, ranges[1].start);
            assert_eq!(ranges[1].end, total);
        }
    });
    let session = Session {
        url: &url,
        params,
        interfaces: [LOOPBACK; 2],
        total,
        cancel: &AtomicBool::new(false),
    };
    assert!(session.run(&path).unwrap());
    worker.join().unwrap();
    assert_eq!(
        fs::read(path).unwrap(),
        (0..total).map(|i| (i % 251) as u8).collect::<Vec<_>>()
    );
}

#[test]
fn parallel_ranges_preserve_existing_prefix() {
    exercise(None, WINDOW + MIN_BYTES);
}
#[test]
fn wifi_failure_recovers_missing_left_range() {
    exercise(Some(0), MIN_BYTES);
}
#[test]
fn lte_failure_recovers_missing_right_range() {
    exercise(Some(1), MIN_BYTES);
}

#[test]
fn invalid_responses_do_not_extend_the_prefix() {
    let dir = tempfile::tempdir().unwrap();
    let params = dir.path();
    fs::write(params.join("SsikssikSplitDownload"), "1").unwrap();
    let path = params.join("asset.part");
    fs::write(&path, b"prefix").unwrap();
    let listener = TcpListener::bind("127.0.0.1:0").unwrap();
    let url = format!("http://{}/asset", listener.local_addr().unwrap());
    let worker = thread::spawn(move || {
        for status in ["200 OK", "206 Partial Content"] {
            let (mut s, _) = listener.accept().unwrap();
            for line in BufReader::new(&s).lines() {
                if line.unwrap().is_empty() {
                    break;
                }
            }
            let _ = write!(
                s,
                "HTTP/1.1 {status}\r\nContent-Length: 3\r\nContent-Range: bytes 0-2/3\r\n\r\nbad"
            );
        }
    });
    let session = Session {
        url: &url,
        params,
        interfaces: [LOOPBACK; 2],
        total: 6 + MIN_BYTES,
        cancel: &AtomicBool::new(false),
    };
    assert!(!session.run(&path).unwrap());
    worker.join().unwrap();
    assert_eq!(fs::read(path).unwrap(), b"prefix");
}

#[test]
fn cancelling_transfer_stops_a_stalled_curl() {
    stop_stalled(None);
}

#[test]
fn disabling_split_or_reaching_the_data_cap_stops_lte_in_flight() {
    stop_stalled(Some(("SsikssikSplitDownload", "0")));
    stop_stalled(Some(("GsmDataBlocked", "1")));
}

fn stop_stalled(change: Option<(&'static str, &'static str)>) {
    let dir = tempfile::tempdir().unwrap();
    let listener = TcpListener::bind("127.0.0.1:0").unwrap();
    let url = format!("http://{}/asset", listener.local_addr().unwrap());
    let cancel = Arc::new(AtomicBool::new(false));
    let flag = cancel.clone();
    let params = dir.path().to_owned();
    fs::write(params.join("SsikssikSplitDownload"), "1").unwrap();
    let worker = thread::spawn(move || {
        let (mut s, _) = listener.accept().unwrap();
        if let Some((key, value)) = change {
            fs::write(params.join(key), value).unwrap();
        } else {
            flag.store(true, Ordering::Relaxed);
        }
        s.set_read_timeout(Some(Duration::from_secs(3))).unwrap();
        let _ = s.read_to_end(&mut vec![]);
    });
    let session = Session {
        url: &url,
        params: dir.path(),
        interfaces: [LOOPBACK; 2],
        total: MIN_BYTES,
        cancel: &cancel,
    };
    let start = Instant::now();
    assert!(session.fetch(1, 0..100).is_err());
    assert!(start.elapsed() < Duration::from_secs(2));
    worker.join().unwrap();
}

#[test]
fn exact_range_and_length_are_required() {
    let dir = tempfile::tempdir().unwrap();
    let listener = TcpListener::bind("127.0.0.1:0").unwrap();
    let url = format!("http://{}/asset", listener.local_addr().unwrap());
    let worker = thread::spawn(move || {
        for (range, data) in [
            ("0-2/6", "abc"),
            ("2-4/5", "xyz"),
            ("2-4/6", "xy"),
            ("2-4/6", "xyz!"),
            ("2-4/6", "xyz"),
        ] {
            let (mut s, _) = listener.accept().unwrap();
            for line in BufReader::new(&s).lines() {
                if line.unwrap().is_empty() {
                    break;
                }
            }
            let _ = write!(s, "HTTP/1.1 206 Partial Content\r\nContent-Range: bytes {range}\r\nConnection: close\r\n\r\n{data}");
        }
    });
    let session = Session {
        url: &url,
        params: dir.path(),
        interfaces: [LOOPBACK; 2],
        total: 6,
        cancel: &AtomicBool::new(false),
    };
    for _ in 0..4 {
        assert!(session.fetch(0, 2..5).is_err());
    }
    assert_eq!(session.fetch(0, 2..5).unwrap().body, b"xyz");
    worker.join().unwrap();
}
