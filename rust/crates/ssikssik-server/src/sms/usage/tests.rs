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
    assert_eq!(
        tick(&mut meter, "2026-12-31", sample(88, 88, "next:13"), 55),
        None
    );
    let current = tick(&mut meter, "2027-01-01", sample(120, 100, "next:13"), 61).unwrap();
    assert_eq!(current["rxBytes"], 50);
    assert_eq!(current["txBytes"], 23);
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
