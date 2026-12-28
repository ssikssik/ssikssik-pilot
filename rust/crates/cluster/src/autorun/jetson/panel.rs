//! Jetson-side process. No local messaging daemon or model client is
//! needed on the Jetson. All mirrored Params are private.
use super::{cable_socket, wire, RETRY};
use crate::{
    autorun::usb::Usb,
    jpeg_async::codec::{Codec, Config},
    remote::RemoteHud,
    runtime_args::JpegEncoder,
    usb::{Display, Options, ParamsRuntime},
};
use std::{
    fs, io,
    net::{SocketAddr, TcpStream},
    path::Path,
    sync::{
        atomic::{AtomicBool, Ordering},
        Arc,
    },
    thread,
    time::{Duration, Instant},
};

const PRODUCT: u16 = 0x0092;
const LOCK: &str = "/tmp/carrot_usbgpu_bus.lock";
type Result<T> = std::result::Result<T, Box<dyn std::error::Error>>;

fn connect() -> io::Result<TcpStream> {
    // Do not probe any LAN address. Only a USB CDC-NCM interface can be
    // the peer, even when the user's Wi-Fi has the same subnet.
    for device in fs::read_dir("/sys/class/net")? {
        let device = device?;
        let Ok(driver) = fs::read_link(device.path().join("device/driver")) else {
            continue;
        };
        if driver.file_name().is_none_or(|v| v != "cdc_ncm") {
            continue;
        }
        let socket = cable_socket(device.file_name().as_encoded_bytes())?;
        if socket
            .connect_timeout(&wire::ADDRESS.into(), wire::STALE)
            .is_err()
        {
            continue;
        }
        let stream = TcpStream::from(socket);
        if matches!(stream.local_addr()?, SocketAddr::V4(a) if wire::peer_ok(*a.ip())) {
            wire::setup(&stream)?;
            return Ok(stream);
        }
    }
    Err(io::Error::new(
        io::ErrorKind::NotConnected,
        "waiting for USB JetLink NCM / HUD",
    ))
}

fn show(
    stream: &TcpStream,
    hud: &mut RemoteHud,
    panel: &mut Display<ParamsRuntime>,
    stopped: &AtomicBool,
) -> Result<()> {
    let mut codec = Codec::new(Config::from_environment(85, JpegEncoder::Auto, false)?);
    let mut data = Vec::new();
    let mut next_sample = Instant::now();
    let mut next_frame = next_sample;
    let mut last_sample = None;
    while !stopped.load(Ordering::Relaxed) {
        let now = Instant::now();
        if now >= next_sample {
            wire::pull(stream, last_sample, &mut data)?;
            hud.feed(&data)?;
            last_sample = Some(now);
            next_sample = (next_sample + wire::PERIOD).max(now);
        }
        let (jpeg, brightness, orientation, fps) = hud.panel_frame(&mut codec)?;
        if last_sample.is_none_or(|stamp| stamp.elapsed() >= wire::STALE) {
            return Err(io::Error::from(io::ErrorKind::TimedOut).into());
        }
        panel.set_orientation(orientation, false);
        panel.send_checked_jpeg(&jpeg)?;
        // Do not illuminate a previous session's frame during USB startup.
        panel.set_brightness(brightness, false);
        let interval = Duration::from_secs_f64(1.0 / fps.clamp(5.0, 60.0));
        next_frame = (next_frame + interval).max(Instant::now());
        thread::sleep(next_frame.saturating_duration_since(Instant::now()));
    }
    Ok(())
}

fn receive(root: &Path, stopped: &AtomicBool) -> Result<()> {
    // A disabled or offroad sender needs no window or GPU allocation.
    let stream = match connect() {
        Ok(stream) => stream,
        Err(err) if err.kind() == io::ErrorKind::NotConnected => return Ok(()),
        Err(err) => return Err(err.into()),
    };
    let dir = tempfile::tempdir()?;
    let private = dir.path().join("params");
    let mut hud = RemoteHud::new(root, &private, 1920, 480)?;
    let mut panel = Display::new(
        Options {
            expected_product_id: Some(PRODUCT),
            brightness: 0,
            ..Options::default()
        },
        ParamsRuntime::at(&private, "d"),
        Path::new(LOCK),
    )?;
    hud.open()?;
    let result = (|| -> Result<()> {
        panel.open()?;
        show(&stream, &mut hud, &mut panel, stopped)
    })();
    panel.close();
    drop(stream);
    hud.close()?;
    result
}

/// Run the receiver from the Jetson's local graphical session.
///
/// # Errors
/// Returns invalid asset directory and signal handler setup failures.
pub fn jetson_usb(root: &Path) -> Result<()> {
    if !root.join("openpilot/selfdrive").is_dir() {
        return Err(io::Error::new(
            io::ErrorKind::NotFound,
            "missing openpilot/selfdrive assets",
        )
        .into());
    }
    let stop = Arc::new(AtomicBool::new(false));
    for signal in [signal_hook::consts::SIGINT, signal_hook::consts::SIGTERM] {
        signal_hook::flag::register(signal, Arc::clone(&stop))?;
    }
    let mut usb = Usb::new(root, Path::new(LOCK));
    while !stop.load(Ordering::Relaxed) {
        if usb.find(PRODUCT).is_some() {
            if let Err(error) = receive(root, &stop) {
                eprintln!("[jetson-hud] {error}");
            }
        }
        if !stop.load(Ordering::Relaxed) {
            thread::sleep(RETRY);
        }
    }
    Ok(())
}
