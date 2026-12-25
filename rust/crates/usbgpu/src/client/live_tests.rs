use super::*;

// Real pipe and shared file, no GPU. Ignore SIGTERM to exercise the fast
// failure path rather than accidentally relying on a cooperative child.
fn mock(mode: &str) -> Client {
    let camera = [1344, 760];
    let info=Info::new(serde_json::from_value(serde_json::json!({
        "model_sha256":"", "checkpoint":"test", "output_count":1,
        "output_slices":{"outputs":[0,1,null]},
        "inputs":[{"name":"desire","shape":[8]},{"name":"traffic_convention","shape":[1,2]},{"name":"action_t","shape":[1,2]}]
    })).unwrap(),camera).unwrap();
    let mut command = Command::new("python3");
    command
        .arg("-c")
        .arg(
            r#"
import os, signal, struct, sys, time
signal.signal(signal.SIGTERM, signal.SIG_IGN)
with open(sys.argv[2],'r+b') as f:
    f.truncate(int(os.environ['SIZE']))
print(os.environ['INFO'], flush=True)
if os.environ['MODE']=='finish':
    for _ in range(5):
        assert sys.stdin.buffer.read(1)==b'r'
        print('1',flush=True)
    assert sys.stdin.buffer.read(1)==b''
    with open(sys.argv[2],'r+b') as f:
        f.write(b'finished')
elif os.environ['MODE']=='stall':
    assert sys.stdin.buffer.read(1)==b'r'
    with open(os.environ['USBGPU_PROGRESS_PATH'],'wb') as f:
        f.write(struct.pack('<QQQddQ',2,7,1,time.clock_gettime(time.CLOCK_MONOTONIC),0.,0))
    time.sleep(25)
else:
    for response in os.environ['MODE']:
        assert sys.stdin.buffer.read(1)==b'r'
        print(response,flush=True)
    sys.stdin.buffer.read(1)
"#,
        )
        .env("MODE", mode)
        .env("SIZE", info.size.to_string())
        .env("INFO", serde_json::to_string(&info).unwrap());
    Client::load_command(command, Path::new("mock.pkl"), camera).unwrap()
}
fn frame(image: &[u8]) -> Frame<'_> {
    Frame {
        main: image,
        extra: image,
        transforms: [[0.; 9]; 2],
        inputs: &[0.; 12],
    }
}
#[test]
fn a_held_frame_cannot_repeat_or_pass_after_expiry() {
    let mut client = mock("1h1hh");
    let image = vec![0; client.info.frame_size];
    for held in [false, true, false, true] {
        assert_eq!(
            client
                .run_with_prepare(frame(&image), false)
                .unwrap()
                .is_none(),
            held
        );
        assert_eq!(client.held_output(), held);
    }
    assert!(client.run_with_prepare(frame(&image), false).is_err());
    assert!(!client.alive());
    let mut late = mock("1h");
    late.run(frame(&image)).unwrap();
    late.last_good = Some(Instant::now() - Duration::from_millis(101));
    assert!(late.run_with_prepare(frame(&image), false).is_err());
}
#[test]
fn confirmed_first_warp_stops_early_even_if_worker_ignores_term() {
    let mut client = mock("stall");
    let image = vec![0; client.info.frame_size];
    let start = Instant::now();
    let error = client.run(frame(&image)).unwrap_err();
    let elapsed = start.elapsed();
    assert!(error.to_string().contains("timed out"), "{error}");
    assert!(
        (Duration::from_secs(5)..Duration::from_millis(6800)).contains(&elapsed),
        "{elapsed:?}"
    );
    assert!(!client.alive());
}

#[test]
fn successful_validation_closes_input_and_waits_for_worker_cleanup() {
    use std::os::unix::fs::FileExt;

    let mut client = mock("finish");
    let shared = client.shared.as_file().try_clone().unwrap();
    let image = vec![0; client.info.frame_size];
    for _ in 0..5 {
        client.run(frame(&image)).unwrap();
    }
    drop(client);
    let mut marker = [0; 8];
    shared.read_exact_at(&mut marker, 0).unwrap();
    assert_eq!(&marker, b"finished");
}

#[test]
fn a_late_live_output_is_dropped_once_without_replaying_its_desire() {
    let now = super::frame::boottime;
    let mut client = mock("1111");
    let image = vec![0; client.info.frame_size];
    let run = |client: &mut Client, age: Option<f64>| {
        if let Some(age) = age {
            client.set_live_frame(now() - age);
        }
        client
            .run_with_prepare(frame(&image), false)
            .map(|output| output.is_some())
    };
    // Other models and probes never set a frame time and keep the old rule.
    assert!(run(&mut client, None).unwrap());
    assert!(!run(&mut client, Some(0.2)).unwrap());
    assert!(!client.held_output());
    assert!(run(&mut client, Some(0.)).unwrap());
    let error = run(&mut client, Some(0.2)).unwrap_err().to_string();
    assert_eq!(error, "precompiled eGPU worker timed out");
    assert!(!client.alive());
}
