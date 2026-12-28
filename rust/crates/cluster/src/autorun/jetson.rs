//! Dedicated TURZX channel on the JetLink USB cable. The vehicle only
//! produces snapshots. No command, parameter or model input is accepted.
mod panel;
mod wire;

use super::{
    controller::{Error, Platform},
    params::Reader,
};
use openpilot_jetlink::hud::snapshot::PanelSource;
use socket2::{Domain, Socket, Type};
use std::{
    fs, io,
    net::{SocketAddr, TcpListener, TcpStream},
    path::Path,
    time::{Duration, Instant},
};

const RETRY: Duration = Duration::from_secs(1);
const _: () = assert!(wire::LIMIT == openpilot_jetlink::hud::snapshot::MAX_SNAPSHOT);
const _: () = assert!(wire::LIMIT == crate::remote::MAX_SNAPSHOT);

#[cfg(target_os = "linux")]
fn cable_socket(ifname: &[u8]) -> io::Result<Socket> {
    if ifname.is_empty() || ifname.len() >= 16 || ifname.contains(&0) {
        return Err(io::ErrorKind::InvalidInput.into());
    }
    let socket = Socket::new(Domain::IPV4, Type::STREAM, None)?;
    socket.bind_device(Some(ifname))?;
    Ok(socket)
}

#[cfg(not(target_os = "linux"))]
fn cable_socket(_: &[u8]) -> io::Result<Socket> {
    Err(io::ErrorKind::Unsupported.into())
}

fn listener() -> io::Result<TcpListener> {
    let path = Path::new(openpilot_jetlink::gadget::GADGET).join("functions/ncm.jetlink/ifname");
    let device = fs::read_to_string(path)?;
    let socket = cable_socket(device.trim().as_bytes())?;
    socket.set_reuse_address(true)?;
    socket.bind(&wire::ADDRESS.into())?;
    socket.listen(1)?;
    socket.set_nonblocking(true)?;
    Ok(socket.into())
}

fn active(params: &Reader, platform: &impl Platform) -> bool {
    !platform.interrupted() && params.jetson() && params.hud_mode() == 1 && params.output_allowed()
}

fn publish(stream: &TcpStream, params: &Reader, platform: &impl Platform) -> Result<(), Error> {
    stream.set_nonblocking(false)?;
    wire::setup(stream)?;
    wire::receive_request(stream, true)?;
    let mut source = PanelSource::open().map_err(io::Error::other)?;
    let mut displayed = false;
    while active(params, platform) {
        let start = Instant::now();
        let snapshot = source.snapshot().map_err(io::Error::other)?;
        wire::send(stream, &snapshot)?;
        wire::receive_request(stream, false)?;
        if !displayed {
            params.connected(true)?;
            displayed = true;
        }
        platform.sleep(wire::PERIOD.saturating_sub(start.elapsed()))?;
    }
    Ok(())
}

pub(super) fn serve(params: &Reader, platform: &impl Platform) -> Result<(), Error> {
    params.connected(false)?;
    println!("[cluster_autorun] waiting for Jetson USB display on JetLink NCM");
    let mut last_warning = None;
    while active(params, platform) {
        let result = accept_panel(params, platform);
        params.connected(false)?;
        if let Err(error) = result {
            if last_warning.is_none_or(|time: Instant| time.elapsed() >= Duration::from_secs(30)) {
                eprintln!("[cluster_autorun] Jetson USB display: {error}");
                last_warning = Some(Instant::now());
            }
            platform.sleep(RETRY)?;
        }
    }
    Ok(())
}

fn accept_panel(params: &Reader, platform: &impl Platform) -> Result<(), Error> {
    let socket = listener()?;
    // Reopen periodically in case the gadget was recreated with a new ifindex.
    let start = Instant::now();
    while active(params, platform) && start.elapsed() < Duration::from_secs(5) {
        match socket.accept() {
            Ok((stream, SocketAddr::V4(peer))) if wire::peer_ok(*peer.ip()) => {
                drop(socket);
                return publish(&stream, params, platform);
            }
            Ok(_) => (),
            Err(err) if err.kind() == io::ErrorKind::WouldBlock => (),
            Err(err) => return Err(err.into()),
        }
        platform.sleep(Duration::from_millis(100))?;
    }
    Ok(())
}

pub use panel::jetson_usb;

#[cfg(test)]
mod tests {
    use super::*;
    use openpilot_jetlink::{hud::snapshot, mobile::cable};

    #[test]
    fn same_vehicle_topics_and_network_as_the_main_runtime() {
        assert_eq!(crate::live::SERVICES, snapshot::SERVICES);
        for host in 0..=255 {
            let ip = std::net::Ipv4Addr::new(192, 168, 60, host);
            assert_eq!(
                wire::peer_ok(ip),
                cable::cable_peer((ip, 10000).into(), wire::ADDRESS.into())
            );
        }
    }
}
