use super::*;
use std::collections::VecDeque;

#[derive(Default)]
struct Fake {
    calls: Vec<Vec<u8>>,
    replies: VecDeque<Result<Vec<String>>>,
}
impl At for Fake {
    fn exchange(&mut self, bytes: &[u8], _: u64, _: bool) -> Result<Vec<String>> {
        self.calls.push(bytes.to_vec());
        self.replies.pop_front().expect("unexpected command")
    }
    fn cancel(&mut self) {
        self.calls.push(vec![27]);
    }
}

#[test]
fn encoding_matches_python_vectors() {
    assert_eq!(
        encode("01012345678", "가").unwrap(),
        "0001000B811010325476F8000802AC00"
    );
    assert_eq!(encode("+8210", "A").unwrap(), "000100049128010008020041");
    assert!(encode("123", "\n").is_err());
    assert!(encode("123\rAT", "x").is_err());
    assert!(encode("123", &"😀".repeat(36)).is_err());
    assert!(encode("123", &"가".repeat(70)).is_ok());
}
#[test]
fn read_both_and_restore_on_error() {
    for success in [true, false] {
        let sm = || Ok(vec![r#"+CPMS: "SM",0,20,"ME",1,255,"ME",1,255"#.to_owned()]);
        let mut fake = Fake::default();
        fake.replies.extend([
            sm(),
            Ok(vec![]),
            Ok(vec![r#"+CPMS: "ME",1,255,"ME",1,255,"ME",1,255"#.to_owned()]),
            if success {
                Ok(vec![
                    "+CMGL: 1,0,,4".into(),
                    "0000ABCD".into(),
                    "+CMGL: 2,3,,4".into(),
                    "0000FFFF".into(),
                ])
            } else {
                Err(Unavailable)
            },
            Ok(vec![]),
            sm(),
        ]);
        let result = snapshot(&mut fake, &|| true);
        assert_eq!(
            result,
            if success {
                Ok(vec!["0000ABCD".into()])
            } else {
                Err(Unavailable)
            }
        );
        assert_eq!(fake.calls[4], b"AT+CPMS=\"SM\"\r");
    }
}
#[test]
fn send_guard_and_no_retry() {
    let mut fake = Fake::default();
    let pdu = encode("01012345678", "가").unwrap();
    fake.replies
        .extend([Ok(vec![]), Ok(vec![]), Ok(vec!["+CMGS: 42".into()])]);
    assert_eq!(
        submit(&mut fake, &pdu, &|| false, &mut || Ok(())),
        Err(OffroadRequired)
    );
    assert_eq!(fake.calls.last().unwrap(), &vec![27]);
    assert_eq!(submit(&mut fake, &pdu, &|| true, &mut || Ok(())), Ok(()));
    assert_eq!(
        submit(&mut fake, &pdu, &|| true, &mut || Ok(())),
        Err(Duplicate)
    );
    assert_eq!(fake.calls[2], b"AT+CMGS=15\r");
    assert_eq!(fake.calls[3], format!("{pdu}\x1a").as_bytes());
    assert_eq!(fake.calls.len(), 4);
}

#[test]
fn only_use_phone_numbers_from_cnum() {
    assert_eq!(
        subscriber(&[r#"+CNUM: "Line,1","+821012345678",145,,4"#.into()]).as_deref(),
        Some("+821012345678")
    );
    assert_eq!(
        subscriber(&[r#"+CNUM: ,"821012345678",145"#.into()]).as_deref(),
        Some("+821012345678")
    );
    assert_eq!(
        subscriber(&[r#"+CNUM: "","01012345678",129"#.into()]).as_deref(),
        Some("01012345678")
    );
    assert_eq!(
        subscriber(&[
            "OK".into(),
            r#"+CNUM: "","",129"#.into(),
            r#"+CNUM: "","0000000",129"#.into(),
            r#"+CNUM: "","123X",145"#.into(),
            r#"+CMTI: "SM",1"#.into()
        ]),
        None
    );
}
