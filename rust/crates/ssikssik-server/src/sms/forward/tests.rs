use super::*;

fn notice(body: &str, index: u8) -> String {
    let mut bytes = if index == 0 {
        vec![]
    } else {
        vec![5, 0, 3, 7, 2, index]
    };
    bytes.extend(body.encode_utf16().flat_map(u16::to_be_bytes));
    format!(
        "00{}038111F4000862216230201063{:02X}{}",
        if index > 0 { "40" } else { "00" },
        bytes.len(),
        hex::encode_upper(bytes)
    )
}

#[test]
fn matching_requires_complete_safe_carrier_text() {
    let text = "데이터 1.5GB 사용, 잔여 80%";
    assert!(alert(text));
    assert!(alert("기본제공 데이터를 모두 사용하셨습니다."));
    let mut pair = vec![notice("데이터 90%", 1), notice(" 사용", 2)];
    pair.extend(pair.clone().iter().map(|p| p.replace("622162", "622172")));
    assert_eq!(messages(&pair, "114").len(), 2);
    assert!(alert("기본 제공 데이터를 모두 소진하였습니다."));
    for word in [
        "인 증 번 호",
        "본인확인",
        "OTP",
        "결-제",
        "납부",
        "승인",
        "청구",
        "비밀번호",
        "광고",
    ] {
        assert!(!alert(&format!("{text}{word}")));
    }
    assert!(!alert("데이터 요금제 1GB"));
    assert!(!alert("이번 달 사용량 2GB"));
    assert!(messages(&[notice(text, 0)], "112").is_empty());
    assert!(messages(&[notice(text, 1)], "114").is_empty());
    assert!(messages(
        &[notice("데이터 1GB 사용 인", 1), notice("증번호", 2)],
        "114"
    )
    .is_empty());
    assert!(messages(
        &[
            "00".into(),
            "FF".into(),
            "XX".into(),
            notice(text, 0).replace("0008", "0004")
        ],
        "114"
    )
    .is_empty());
}

#[test]
fn skips_baseline_and_ambiguous_submission_even_after_restart() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("sms_forward.json");
    let old = notice("데이터 50% 사용", 0);
    let mut inbox = vec![old];
    let setting = Setting {
        sender: "114".into(),
        number: "01012345678".into(),
    };
    configure(&path, setting, &|| true, || Ok(inbox.clone())).unwrap();
    assert_eq!(info(&path)["ending"], "5678");
    assert!(!step(&path, || Ok(inbox.clone()), |_, _| panic!()).unwrap());
    let one = notice("데이터 90%", 1);
    let two = notice(" 사용", 2);
    inbox.extend([two.clone(), two.clone()]);
    assert!(!step(&path, || Ok(inbox.clone()), |_, _| panic!()).unwrap());
    inbox.push(one.clone());
    for part in [one, two] {
        assert!(step(
            &path,
            || Ok(inbox.clone()),
            |pdu, reserve| {
                assert_eq!(pdu, format!("0041000B811010325476F80008{}", &part[30..]));
                reserve()?;
                assert_eq!(info(&path)["result"], "unknown");
                Ok(())
            }
        )
        .unwrap());
    }
    assert_eq!(info(&path)["result"], "sent");
    assert!(!step(&path, || Ok(inbox.clone()), |_, _| panic!()).unwrap());
    inbox.push(notice("데이터 전부 소진", 0));
    assert_eq!(
        step(
            &path,
            || Ok(inbox.clone()),
            |pdu, reserve| {
                assert_eq!(pdu, modem::encode("01012345678", "데이터 전부 소진")?);
                reserve()?;
                Err(Unconfirmed)
            }
        ),
        Err(Unconfirmed)
    );
    assert!(!step(&path, || Ok(inbox.clone()), |_, _| panic!()).unwrap());
    configure(
        &path,
        Setting {
            sender: String::new(),
            number: String::new(),
        },
        &|| true,
        || panic!(),
    )
    .unwrap();
    assert!(!path.exists());
}

#[test]
fn no_personal_source_or_unparked_registration() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("sms_forward.json");
    for (sender, number, parked, error) in [
        ("01012345678", "01012345678", true, Invalid),
        ("114", "112", true, Invalid),
        ("114", "01012345678", false, OffroadRequired),
    ] {
        assert_eq!(
            configure(
                &path,
                Setting {
                    sender: sender.into(),
                    number: number.into()
                },
                &|| parked,
                || panic!()
            ),
            Err(error)
        );
    }
    assert!(!path.exists());
}

#[test]
fn watch_receive_store_without_repeated_full_scans() {
    let mut watcher = Watcher::default();
    let before = r#"+CPMS: "SM",0,20,"ME",0,255,"ME",0,255"#;
    let after = r#"+CPMS: "SM",0,20,"ME",0,255,"ME",1,255"#;
    assert_eq!(watcher.scan(before.into(), false, || Ok(false)), Ok(1000));
    assert_eq!(watcher.scan(before.into(), false, || panic!()), Ok(1000));
    assert_eq!(watcher.scan(after.into(), false, || Err(Busy)), Err(Busy));
    assert_eq!(watcher.scan(after.into(), false, || Ok(true)), Ok(5000));
    assert_eq!(watcher.scan(after.into(), false, || Ok(false)), Ok(1000));
    assert_eq!(watcher.scan(after.into(), true, || Ok(true)), Ok(5000));
    watcher.previous = Some((
        after.into(),
        std::time::Instant::now() - std::time::Duration::from_secs(16),
    ));
    assert_eq!(watcher.scan(after.into(), false, || Ok(true)), Ok(5000));
}
