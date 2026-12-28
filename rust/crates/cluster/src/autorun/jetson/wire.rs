//! One request in flight. The next request acknowledges the preceding USB
//! write, so a slow renderer cannot accumulate a queue of old snapshots.
use std::{
    io::{self, Read, Write},
    net::{Ipv4Addr, SocketAddrV4, TcpStream},
    time::{Duration, Instant},
};

pub(super) const ADDRESS: SocketAddrV4 = SocketAddrV4::new(Ipv4Addr::new(192, 168, 60, 1), 5619);
pub(super) const PERIOD: Duration = Duration::from_millis(50);
pub(super) const STALE: Duration = Duration::from_millis(500);
const HELLO: &[u8] = b"SSIK-HUD1";
const NEXT: &[u8] = b"+";
pub(super) const LIMIT: usize = 96 * 1024;

pub(super) fn peer_ok(ip: Ipv4Addr) -> bool {
    matches!(ip.octets(), [192, 168, 60, 2..=254])
}

pub(super) fn setup(stream: &TcpStream) -> io::Result<()> {
    stream.set_nodelay(true)?;
    stream.set_write_timeout(Some(STALE))
}

fn exact(mut stream: &TcpStream, bytes: &mut [u8], deadline: Instant) -> io::Result<()> {
    let mut remaining = bytes;
    while !remaining.is_empty() {
        let time = deadline.saturating_duration_since(Instant::now());
        if time.is_zero() {
            return Err(io::ErrorKind::TimedOut.into());
        }
        stream.set_read_timeout(Some(time))?;
        let n = stream.read(remaining)?;
        if n == 0 {
            return Err(io::ErrorKind::UnexpectedEof.into());
        }
        remaining = &mut remaining[n..];
    }
    Ok(())
}

pub(super) fn receive_request(stream: &TcpStream, first: bool) -> io::Result<()> {
    let expected = if first { HELLO } else { NEXT };
    let mut header = [0; HELLO.len()];
    let bytes = &mut header[..expected.len()];
    // A panel power-up can take longer than one data deadline. There is no
    // previous frame on the first request.
    exact(
        stream,
        bytes,
        Instant::now() + if first { Duration::from_secs(3) } else { STALE },
    )?;
    if bytes != expected {
        return Err(io::Error::new(
            io::ErrorKind::InvalidData,
            "wrong HUD request",
        ));
    }
    Ok(())
}

pub(super) fn send(mut stream: &TcpStream, payload: &[u8]) -> io::Result<()> {
    if !(1..=LIMIT).contains(&payload.len()) {
        return Err(io::ErrorKind::InvalidData.into());
    }
    let len = u32::try_from(payload.len()).map_err(io::Error::other)?;
    stream.write_all(&len.to_be_bytes())?;
    stream.write_all(payload)
}

pub(super) fn pull(
    mut stream: &TcpStream,
    last: Option<Instant>,
    data: &mut Vec<u8>,
) -> io::Result<()> {
    let deadline = last.unwrap_or_else(Instant::now) + STALE;
    if Instant::now() >= deadline {
        return Err(io::ErrorKind::TimedOut.into());
    }
    stream.write_all(if last.is_none() { HELLO } else { NEXT })?;
    let mut header = [0; 4];
    exact(stream, &mut header, deadline)?;
    let len = usize::try_from(u32::from_be_bytes(header)).map_err(io::Error::other)?;
    if !(1..=LIMIT).contains(&len) {
        return Err(io::ErrorKind::InvalidData.into());
    }
    data.resize(len, 0);
    exact(stream, data, deadline)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::net::TcpListener;

    fn pair() -> (TcpStream, TcpStream) {
        let socket = TcpListener::bind((Ipv4Addr::LOCALHOST, 0)).unwrap();
        let client = TcpStream::connect(socket.local_addr().unwrap()).unwrap();
        let server = socket.accept().unwrap().0;
        setup(&client).unwrap();
        setup(&server).unwrap();
        (server, client)
    }

    #[test]
    fn peer_must_be_on_the_usb_subnet() {
        assert!(peer_ok(Ipv4Addr::new(192, 168, 60, 20)));
        assert!(!peer_ok(*ADDRESS.ip()));
        assert!(!peer_ok(Ipv4Addr::new(192, 168, 60, 255)));
        assert!(!peer_ok(Ipv4Addr::new(192, 168, 61, 2)));
    }

    #[test]
    fn no_new_snapshot_until_usb_write_ack() {
        let (server, client) = pair();
        let tx = std::thread::spawn(move || {
            receive_request(&server, true).unwrap();
            send(&server, b"screen 9").unwrap();
            receive_request(&server, false).unwrap();
            send(&server, &vec![7; LIMIT]).unwrap();
        });
        let mut buf = Vec::new();
        pull(&client, None, &mut buf).unwrap();
        assert_eq!(buf, b"screen 9");
        std::thread::sleep(PERIOD);
        assert!(!tx.is_finished());
        pull(&client, Some(Instant::now()), &mut buf).unwrap();
        assert_eq!(buf, vec![7; LIMIT]);
        tx.join().unwrap();
        assert!(pull(&client, Some(Instant::now()), &mut buf).is_err());
    }

    #[test]
    fn malformed_or_partial_packets_do_not_render() {
        for bytes in [&[255, 255, 255, 255][..], &[0, 0, 0, 0], &[0, 0, 0, 4, 1]] {
            let (mut server, client) = pair();
            server.write_all(bytes).unwrap();
            server.shutdown(std::net::Shutdown::Write).unwrap();
            assert!(pull(&client, None, &mut Vec::new()).is_err());
        }
        let (server, mut client) = pair();
        client.write_all(b"INVALID!!").unwrap();
        assert!(receive_request(&server, true).is_err());
        assert!(send(&server, &vec![0; LIMIT + 1]).is_err());
    }

    #[test]
    fn stalled_sender_times_out() {
        let (_server, client) = pair();
        let now = Instant::now();
        assert!(pull(&client, None, &mut Vec::new()).is_err());
        assert!(now.elapsed() < STALE * 3);
    }

    #[test]
    fn expired_frame_cannot_be_acknowledged_as_current() {
        let (server, client) = pair();
        let err = pull(&client, Some(Instant::now() - STALE), &mut Vec::new()).unwrap_err();
        assert_eq!(err.kind(), io::ErrorKind::TimedOut);
        server.set_nonblocking(true).unwrap();
        assert_eq!(
            server.peek(&mut [0]).unwrap_err().kind(),
            io::ErrorKind::WouldBlock
        );
    }
}
