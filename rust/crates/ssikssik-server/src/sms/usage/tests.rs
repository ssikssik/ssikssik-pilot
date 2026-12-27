use super::*;

fn sample(rx: u64, tx: u64, id: &str) -> Links {
    Links::from([(
        "ppp0".into(),
        Reading {
            id: id.into(),
            rx,
            tx,
        },
    )])
}

#[test]
fn resumes_across_restarts_and_rolls_month_without_carrying_previous_traffic() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("lte_usage.json");
    let mut meter = Meter::default();
    let tick =
        |m: &mut Meter, day, links, t| m.update(&path, day, links, Duration::from_secs(t), false);
    assert_eq!(tick(&mut meter, "2026-12-27", Links::new(), 0), None);
    assert!(!path.exists());
    assert_eq!(
        tick(&mut meter, "2026-12-27", sample(800, 120, "boot:7"), 1).unwrap(),
        json!({"since":"2026-12-27","rxBytes":0,"txBytes":0,"active":true,"saveFailed":false})
    );
    let first = fs::read(&path).unwrap();
    let now = tick(&mut meter, "2026-12-28", sample(1000, 150, "boot:7"), 10).unwrap();
    assert_eq!(now["rxBytes"], 200);
    assert_eq!(fs::read(&path).unwrap(), first);
    meter = Meter::default();
    tick(&mut meter, "2026-12-28", sample(1100, 160, "boot:7"), 20);
    assert_eq!(
        tick(&mut meter, "2026-12-28", Links::new(), 25).unwrap()["active"],
        false
    );
    assert_eq!(State::load(&path).unwrap().unwrap().rx, 300);
    tick(&mut meter, "2026-12-28", sample(1200, 180, "boot:7"), 30);
    tick(&mut meter, "2026-12-28", sample(1500, 5, "boot:13"), 35);
    meter = Meter::default();
    tick(&mut meter, "2026-12-29", sample(30, 9, "next:13"), 40);
    let total = tick(&mut meter, "2026-12-30", sample(7, 10, "next:13"), 45).unwrap();
    assert_eq!(total["rxBytes"], 1937);
    assert_eq!(total["txBytes"], 75);
    let rollover = tick(&mut meter, "2027-01-01", sample(70, 77, "next:13"), 50).unwrap();
    assert_eq!(rollover["rxBytes"], 0);
    assert_eq!(rollover["since"], "2027-01-01");
    let back = tick(&mut meter, "2026-12-31", sample(88, 88, "next:13"), 55).unwrap();
    assert_eq!(back["since"], "2026-12-27");
    assert_eq!(back["rxBytes"], 1955);
    assert_eq!(
        tick(&mut meter, "2026-10-31", sample(88, 88, "next:13"), 56),
        None
    );
    let current = tick(&mut meter, "2027-01-01", sample(120, 100, "next:13"), 61).unwrap();
    assert_eq!(current["rxBytes"], 32);
    assert_eq!(current["txBytes"], 12);
    assert_eq!(tick(&mut meter, "2027-02-01", Links::new(), 65), None);
}

#[test]
fn reads_modem_only_and_skips_partial_samples() {
    let dir = tempfile::tempdir().unwrap();
    let root = dir.path();
    let boot = root.join("boot");
    fs::write(&boot, "run\n").unwrap();
    for (i, name) in ["ppp0", "wwan0", "wlan0", "usb0", "eth0"]
        .iter()
        .enumerate()
    {
        let path = root.join(name);
        fs::create_dir_all(path.join("statistics")).unwrap();
        fs::write(path.join("ifindex"), (i + 1).to_string()).unwrap();
        fs::write(path.join("statistics/rx_bytes"), "100").unwrap();
        fs::write(path.join("statistics/tx_bytes"), "20").unwrap();
    }
    let links = counters(root, &boot);
    assert_eq!(links.len(), 2);
    assert_eq!(links["ppp0"].id, "run:1");
    assert_eq!(links["wwan0"].id, "run:2");
    fs::write(root.join("ppp0/statistics/tx_bytes"), "-1").unwrap();
    fs::remove_file(root.join("wwan0/statistics/rx_bytes")).unwrap();
    assert!(counters(root, &boot).is_empty());
}

#[test]
fn accepts_python_checkpoint_and_flushes_dirty_values_on_shutdown() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("lte_usage.json");
    fs::write(&path, r#"{"since":"2026-12-01","rx":123,"tx":20,"links":{"wwan0":{"id":"boot:7","rx":800,"tx":120}}}"#).unwrap();
    let mut meter = Meter::default();
    let links = Links::from([(
        "wwan0".into(),
        Reading {
            id: "boot:7".into(),
            rx: 1000,
            tx: 140,
        },
    )]);
    let data = meter
        .update(&path, "2026-12-25", links.clone(), Duration::ZERO, false)
        .unwrap();
    assert_eq!(data["rxBytes"], 323);
    assert_eq!(data["txBytes"], 40);
    assert_eq!(State::load(&path).unwrap().unwrap().rx, 123);
    meter.update(&path, "2026-12-25", links, Duration::from_secs(1), true);
    assert_eq!(State::load(&path).unwrap().unwrap().rx, 323);
    fs::write(&path, "{").unwrap();
    assert!(State::load(&path).unwrap().is_none());
}

#[test]
fn wrong_future_date_keeps_the_real_month() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("lte_usage.json");
    let mut meter = Meter::default();
    let tick =
        |m: &mut Meter, day, links, t| m.update(&path, day, links, Duration::from_secs(t), false);
    tick(&mut meter, "2026-12-01", sample(0, 0, "boot:7"), 0);
    tick(&mut meter, "2026-12-27", sample(4000, 400, "boot:7"), 100);
    for wrong in ["2027-01-02", "2031-05-05"] {
        let now = tick(&mut meter, wrong, sample(4100, 410, "boot:7"), 200).unwrap();
        assert_eq!(now["rxBytes"], 0);
        meter = Meter::default(); // also across a restart
        let now = tick(&mut meter, "2026-12-27", sample(4100, 410, "boot:7"), 210).unwrap();
        assert_eq!(now["since"], "2026-12-01");
        assert_eq!(now["rxBytes"], 4000);
        let now = tick(&mut meter, "2026-12-27", Links::new(), 220).unwrap();
        assert_eq!(now["rxBytes"], 4000);
    }
    let now = tick(&mut meter, "2027-01-01", sample(4300, 430, "boot:7"), 300).unwrap();
    assert_eq!(now["since"], "2027-01-01");
    assert_eq!(now["rxBytes"], 0);
    let now = tick(&mut meter, "2027-01-01", sample(4350, 430, "boot:7"), 400).unwrap();
    assert_eq!(now["rxBytes"], 50);
    // Python reads the same checkpoint.
    let saved: Value = serde_json::from_slice(&fs::read(&path).unwrap()).unwrap();
    assert_eq!(
        saved["before"],
        json!({"since": "2026-12-01", "rx": 4000, "tx": 400})
    );
}

#[test]
fn link_missing_at_month_change_keeps_its_baseline() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("lte_usage.json");
    let mut meter = Meter::default();
    let both = |rx| {
        let mut links = sample(100, 10, "boot:7");
        links.insert(
            "wwan0".into(),
            Reading {
                id: "boot:9".into(),
                rx,
                tx: 300,
            },
        );
        links
    };
    let mut tick = |day, links, t| meter.update(&path, day, links, Duration::from_secs(t), false);
    tick("2026-12-31", both(3000), 0);
    tick("2027-01-01", sample(100, 10, "boot:7"), 100);
    let now = tick("2027-01-01", both(3000), 105).unwrap();
    assert_eq!((&now["rxBytes"], &now["txBytes"]), (&json!(0), &json!(0)));
    let now = tick("2027-01-01", both(3007), 110).unwrap();
    assert_eq!(now["rxBytes"], 7);
}

#[test]
fn damaged_previous_month_does_not_lose_the_current_one() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("lte_usage.json");
    for before in [
        "null",
        "[]",
        r#"{"since":"bad","rx":1,"tx":1}"#,
        r#"{"since":"2026-11-01","rx":-1,"tx":1}"#,
    ] {
        fs::write(&path, format!(r#"{{"since":"2026-12-01","rx":5,"tx":6,"links":{{"ppp0":{{"id":"boot:7","rx":1,"tx":1}}}},"before":{before}}}"#)).unwrap();
        let now = Meter::default()
            .update(
                &path,
                "2026-12-25",
                sample(1, 1, "boot:7"),
                Duration::ZERO,
                false,
            )
            .unwrap();
        assert_eq!(now["rxBytes"], 5);
    }
}

#[test]
fn bytes_on_a_wrong_future_date_do_not_open_the_real_month() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("lte_usage.json");
    let mut meter = Meter::default();
    let mut tick = |day, rx, t| {
        meter
            .update(
                &path,
                day,
                sample(rx, rx, "boot:7"),
                Duration::from_secs(t),
                false,
            )
            .unwrap()
    };
    tick("2026-12-01", 0, 0);
    tick("2027-01-15", 0, 100);
    tick("2027-01-15", 200, 200);
    assert_eq!(tick("2026-12-27", 200, 300)["since"], "2026-12-01");
    let now = tick("2027-01-01", 200, 400);
    assert_eq!(now["since"], "2027-01-01");
    assert_eq!(now["rxBytes"], 0);
}

#[test]
fn the_limit_stops_data_until_it_is_raised_or_the_month_changes() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("lte_usage.json");
    let params = Params::open(dir.path(), "d").unwrap();
    let mut meter = Meter::default();
    let mut poll = |day: &str, links: Links, limit: &str| {
        params.put("GsmDataLimit", limit.as_bytes()).unwrap();
        meter.update(&path, day, links.clone(), Duration::ZERO, false);
        meter
            .apply_limit(&path, day, links, Duration::ZERO, &params)
            .unwrap();
        params.get_bool("GsmDataBlocked").unwrap()
    };
    let day = "2026-12-27";
    assert!(!poll(day, sample(0, 0, "boot:7"), "1000"));
    assert!(!poll(
        day,
        sample(900_000_000, 99_999_999, "boot:7"),
        "1000"
    ));
    assert!(poll(
        day,
        sample(900_000_000, 100_000_000, "boot:7"),
        "1000"
    ));
    let saved = State::load(&path).unwrap().unwrap();
    assert_eq!(saved.rx + saved.tx, 1_000_000_000);
    assert!(poll(day, Links::new(), "1000"));
    assert!(!poll(day, Links::new(), "2000"));
    assert!(poll(day, Links::new(), "500"));
    assert!(!poll(day, Links::new(), "0"));
    assert!(poll(day, Links::new(), "1000"));
    // A clock rollback keeps the decision. No link can open the new month
    // while data is off, yet it must come back.
    assert!(poll("2026-10-01", Links::new(), "1000"));
    assert!(!poll("2027-01-01", Links::new(), "1000"));
    assert!(!poll("2027-01-01", sample(5, 5, "boot:8"), "1000"));
}

#[test]
fn unreadable_storage_keeps_the_decision_and_a_lost_checkpoint_does_not() {
    let mut meter = Meter::default();
    let dir = tempfile::tempdir().unwrap();
    // A directory cannot be read as a checkpoint.
    meter.update(
        dir.path(),
        "2026-12-27",
        Links::new(),
        Duration::ZERO,
        false,
    );
    assert_eq!(meter.reached("2026-12-27", 1), None);
    assert_eq!(meter.reached("2026-12-27", 0), Some(false));
    let missing = dir.path().join("missing");
    meter.update(&missing, "2026-12-27", Links::new(), Duration::ZERO, false);
    assert_eq!(meter.reached("2026-12-27", 1), Some(false));
}
