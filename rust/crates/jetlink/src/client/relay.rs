//! The comma's end of a parked Jetson's downloads. The Jetson has no network
//! interface here: it names a server from this fixed list, and the comma opens
//! the connection. TLS and package signatures end on the Jetson.
use super::update::connect_relay;
use crate::Error;
use std::{
    collections::HashMap,
    io::{Read, Write},
    net::{Shutdown, TcpStream, ToSocketAddrs},
    sync::mpsc::{sync_channel, Receiver, SyncSender},
    time::Duration,
};

const HOSTS: [(&str, u16); 7] = [
    ("raw.githubusercontent.com", 443),
    ("github.com", 443),
    ("release-assets.githubusercontent.com", 443),
    ("objects.githubusercontent.com", 443),
    ("repo.download.nvidia.com", 443),
    ("ports.ubuntu.com", 443),
    ("ports.ubuntu.com", 80),
];
const OPEN: u8 = 1;
const DATA: u8 = 2;
const CLOSE: u8 = 3;
const OPENED: u8 = 4;
const HEAD: usize = 5;
/// As much as one block of a server update, the largest packet so far.
const EXCHANGE: usize = 65_536;
const BLOCK: usize = EXCHANGE / 4 - HEAD;
const STREAMS: usize = 16;
const IDLE: Duration = Duration::from_millis(20);

enum Event {
    Opened(TcpStream),
    Data(Vec<u8>),
    Closed,
}

/// `serial` tells a reused stream number from its previous connection.
struct Stream {
    serial: u64,
    socket: Option<TcpStream>,
}

pub(super) struct Relay {
    tx: SyncSender<(u16, u64, Event)>,
    rx: Receiver<(u16, u64, Event)>,
    streams: HashMap<u16, Stream>,
    out: Vec<u8>,
    serial: u64,
    allowed: bool,
    hosts: &'static [(&'static str, u16)],
}

impl Default for Relay {
    fn default() -> Self {
        // Bounded, so a slow Jetson also slows the download.
        let (tx, rx) = sync_channel(8);
        Self {
            tx,
            rx,
            streams: HashMap::new(),
            out: Vec::new(),
            serial: 0,
            allowed: false,
            hosts: &HOSTS,
        }
    }
}

impl Drop for Relay {
    fn drop(&mut self) {
        self.close_all();
    }
}

fn frame(out: &mut Vec<u8>, id: u16, kind: u8, data: &[u8]) {
    out.extend(id.to_be_bytes());
    out.push(kind);
    // Callers pass at most BLOCK bytes.
    out.extend((data.len() as u16).to_be_bytes());
    out.extend(data);
}

fn run(host: &str, port: u16, id: u16, serial: u64, tx: &SyncSender<(u16, u64, Event)>) {
    let opened = (host, port)
        .to_socket_addrs()
        .map_err(Error::from)
        .and_then(|addrs| connect_relay(addrs, TcpStream::connect_timeout))
        .and_then(|stream| {
            stream.set_write_timeout(Some(Duration::from_secs(3)))?;
            Ok((stream.try_clone()?, stream))
        });
    match opened {
        Ok((mut reader, stream)) => {
            if tx.send((id, serial, Event::Opened(stream))).is_err() {
                return;
            }
            let mut buf = vec![0; BLOCK];
            // The owner shuts the socket down to end this.
            while let Ok(n @ 1..) = reader.read(&mut buf) {
                if tx
                    .send((id, serial, Event::Data(buf[..n].to_vec())))
                    .is_err()
                {
                    return;
                }
            }
        }
        Err(_) => eprintln!("jetlink: cannot reach {host} for the Jetson"),
    }
    let _ = tx.send((id, serial, Event::Closed));
}

impl Relay {
    /// Without permission nothing new is opened and everything open ends.
    pub(super) fn allow(&mut self, allowed: bool) {
        self.allowed = allowed;
        if !allowed {
            let ids: Vec<u16> = self.streams.keys().copied().collect();
            self.close_all();
            for id in ids {
                frame(&mut self.out, id, CLOSE, &[]);
            }
        }
    }

    fn close_all(&mut self) {
        for (_, stream) in self.streams.drain() {
            if let Some(socket) = stream.socket {
                let _ = socket.shutdown(Shutdown::Both);
            }
        }
    }

    fn close(&mut self, id: u16) {
        if let Some(socket) = self.streams.remove(&id).and_then(|s| s.socket) {
            let _ = socket.shutdown(Shutdown::Both);
        }
    }

    /// Frames from the Jetson.
    pub(super) fn handle(&mut self, mut blob: &[u8]) -> Result<(), Error> {
        while !blob.is_empty() {
            let (head, rest) = blob
                .split_at_checked(HEAD)
                .ok_or(Error::Contract("invalid Jetson relay frame"))?;
            let id = u16::from_be_bytes([head[0], head[1]]);
            let size = usize::from(u16::from_be_bytes([head[3], head[4]]));
            let (data, rest) = rest
                .split_at_checked(size)
                .ok_or(Error::Contract("invalid Jetson relay frame"))?;
            blob = rest;
            match head[2] {
                OPEN => self.open(id, data)?,
                DATA => {
                    let socket = self.streams.get_mut(&id).and_then(|s| s.socket.as_mut());
                    if socket.is_some_and(|socket| socket.write_all(data).is_err()) {
                        self.close(id);
                        frame(&mut self.out, id, CLOSE, &[]);
                    }
                }
                CLOSE => self.close(id),
                _ => return Err(Error::Contract("invalid Jetson relay frame")),
            }
        }
        Ok(())
    }

    fn open(&mut self, id: u16, address: &[u8]) -> Result<(), Error> {
        self.close(id);
        let host = std::str::from_utf8(address)
            .ok()
            .and_then(|address| address.rsplit_once(':'))
            .and_then(|(host, port)| Some((host, port.parse::<u16>().ok()?)))
            .and_then(|wanted| self.hosts.iter().find(|host| **host == wanted));
        let Some(&(host, port)) = host.filter(|_| self.allowed && self.streams.len() < STREAMS)
        else {
            frame(&mut self.out, id, CLOSE, &[]);
            return Ok(());
        };
        self.serial += 1;
        let (serial, tx) = (self.serial, self.tx.clone());
        std::thread::Builder::new()
            .name("jetlink-relay".into())
            .spawn(move || run(host, port, id, serial, &tx))?;
        self.streams.insert(
            id,
            Stream {
                serial,
                socket: None,
            },
        );
        Ok(())
    }

    /// Frames for the Jetson. Waits briefly when there is nothing to send.
    pub(super) fn collect(&mut self) -> Vec<u8> {
        let mut wait = self.out.is_empty();
        while self.out.len() + HEAD + BLOCK <= EXCHANGE {
            let next = if wait {
                self.rx.recv_timeout(IDLE).ok()
            } else {
                self.rx.try_recv().ok()
            };
            wait = false;
            let Some((id, serial, event)) = next else {
                break;
            };
            let current = self.streams.get_mut(&id).filter(|s| s.serial == serial);
            match (current, event) {
                (Some(stream), Event::Opened(socket)) => {
                    stream.socket = Some(socket);
                    frame(&mut self.out, id, OPENED, &[]);
                }
                (Some(_), Event::Data(data)) => frame(&mut self.out, id, DATA, &data),
                (Some(_), Event::Closed) => {
                    self.streams.remove(&id);
                    frame(&mut self.out, id, CLOSE, &[]);
                }
                // Closed by the Jetson while it was connecting.
                (None, Event::Opened(socket)) => {
                    let _ = socket.shutdown(Shutdown::Both);
                }
                (None, _) => {}
            }
        }
        std::mem::take(&mut self.out)
    }
}

/// The interface of the preferred default route, from /proc/net/route.
fn default_interface(routes: &str) -> Option<&str> {
    routes
        .lines()
        .skip(1)
        .filter_map(|line| {
            let field: Vec<&str> = line.split_whitespace().collect();
            let metric = field.get(6)?.parse::<u32>().ok()?;
            (field[1] == "00000000" && field.get(7) == Some(&"00000000"))
                .then_some((metric, field[0]))
        })
        .min()
        .map(|(_, name)| name)
}

/// Anything that is not Wi-Fi or a cable may cost the user money.
pub(super) fn cellular() -> bool {
    let routes = std::fs::read_to_string("/proc/net/route").unwrap_or_default();
    !default_interface(&routes).is_some_and(|name| {
        ["wl", "eth", "en"]
            .iter()
            .any(|kind| name.starts_with(kind))
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::net::TcpListener;

    fn frames(blob: &[u8]) -> Vec<(u16, u8, Vec<u8>)> {
        let mut found = Vec::new();
        let mut at = 0;
        while at < blob.len() {
            let size = usize::from(u16::from_be_bytes([blob[at + 3], blob[at + 4]]));
            let data = blob[at + HEAD..at + HEAD + size].to_vec();
            found.push((
                u16::from_be_bytes([blob[at], blob[at + 1]]),
                blob[at + 2],
                data,
            ));
            at += HEAD + size;
        }
        found
    }

    fn message(id: u16, kind: u8, data: &[u8]) -> Vec<u8> {
        let mut out = Vec::new();
        frame(&mut out, id, kind, data);
        out
    }

    fn local(listener: &TcpListener) -> (Relay, Vec<u8>) {
        let port = listener.local_addr().unwrap().port();
        let mut relay = Relay::default();
        relay.hosts = Vec::leak(vec![("127.0.0.1", port)]);
        relay.allow(true);
        (
            relay,
            message(7, OPEN, format!("127.0.0.1:{port}").as_bytes()),
        )
    }

    fn collect_until(relay: &mut Relay, kind: u8) -> Vec<(u16, u8, Vec<u8>)> {
        let mut found = Vec::new();
        for _ in 0..500 {
            let blob = relay.collect();
            assert!(blob.len() <= EXCHANGE);
            found.extend(frames(&blob));
            if found.iter().any(|f| f.1 == kind) {
                return found;
            }
        }
        panic!("no frame of kind {kind}");
    }

    #[test]
    fn only_the_listed_servers_are_reachable_and_only_with_permission() {
        let mut relay = Relay::default();
        let github = message(1, OPEN, b"github.com:443");
        relay.handle(&github).unwrap();
        assert_eq!(frames(&relay.collect()), [(1, CLOSE, vec![])]);
        relay.allow(true);
        for address in [
            "github.com:80",
            "github.com:22",
            "example.com:443",
            "xgithub.com:443",
            "github.com.example.com:443",
            "127.0.0.1:443",
            "github.com",
            ":443",
            "",
        ] {
            relay.handle(&message(2, OPEN, address.as_bytes())).unwrap();
            assert_eq!(frames(&relay.collect()), [(2, CLOSE, vec![])], "{address}");
        }
        assert!(relay.streams.is_empty());
        for bad in [&b"\0\x01"[..], b"\0\x01\x02\0\x05abc", b"\0\x01\x09\0\0"] {
            assert!(relay.handle(bad).is_err());
        }
    }

    #[test]
    fn bytes_arrive_complete_and_in_order_and_the_end_follows_them() {
        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let (mut relay, open) = local(&listener);
        let sent: Vec<u8> = (0..1_000_000u32).map(|v| (v * 7 % 251) as u8).collect();
        let body = sent.clone();
        let server = std::thread::spawn(move || {
            let mut stream = listener.accept().unwrap().0;
            let mut request = [0; 5];
            stream.read_exact(&mut request).unwrap();
            stream.write_all(&body).unwrap();
            request
        });
        relay.handle(&open).unwrap();
        assert_eq!(collect_until(&mut relay, OPENED), [(7, OPENED, vec![])]);
        relay.handle(&message(7, DATA, b"hello")).unwrap();
        let found = collect_until(&mut relay, CLOSE);
        assert_eq!(&server.join().unwrap(), b"hello");
        assert_eq!(found.last().unwrap(), &(7, CLOSE, vec![]));
        let got: Vec<u8> = found.into_iter().flat_map(|f| f.2).collect();
        assert!(got == sent);
        assert!(relay.streams.is_empty());
    }

    #[test]
    fn losing_permission_or_the_relay_ends_open_connections() {
        for dropped in [false, true] {
            let listener = TcpListener::bind("127.0.0.1:0").unwrap();
            let (mut relay, open) = local(&listener);
            relay.handle(&open).unwrap();
            let mut stream = listener.accept().unwrap().0;
            collect_until(&mut relay, OPENED);
            if dropped {
                drop(relay);
            } else {
                relay.allow(false);
                assert_eq!(frames(&relay.collect()), [(7, CLOSE, vec![])]);
                relay.handle(&open).unwrap();
                assert_eq!(frames(&relay.collect()), [(7, CLOSE, vec![])]);
            }
            assert_eq!(stream.read(&mut [0; 8]).unwrap(), 0);
        }
    }

    #[test]
    fn cellular_is_everything_but_a_preferred_wifi_or_cable_route() {
        let head = "Iface\tDestination\tGateway\tFlags\tRefCnt\tUse\tMetric\tMask\tMTU\n";
        let wifi = "wlan0\t00000000\t010A14AC\t0003\t0\t0\t600\t00000000\t0\n";
        let lte = "ppp0\t00000000\t4040400A\t0003\t0\t0\t1000\t00000000\t0\n";
        let lan = "wlan0\t000A14AC\t00000000\t0001\t0\t0\t600\tF0FFFFFF\t0\n";
        let name = |text: &str| default_interface(text).map(str::to_owned);
        assert_eq!(name(&format!("{head}{lte}{wifi}")), Some("wlan0".into()));
        assert_eq!(name(&format!("{head}{lte}{lan}")), Some("ppp0".into()));
        assert_eq!(name(&format!("{head}{lan}")), None);
        assert_eq!(name(""), None);
    }
}
