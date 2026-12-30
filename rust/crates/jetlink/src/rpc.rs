use crate::{contract::Identity, Deadline, Error};
use serde::{Deserialize, Serialize};
use std::{
    io::{Read, Write},
    net::Shutdown,
    os::unix::net::UnixStream,
    path::Path,
    time::Duration,
};
pub const MAX_PACKET: usize = 1 << 20;
pub const REQUEST_BYTES: usize = 29;
/// Local owner socket only. Both ends must opt in before a reply can use
/// the nonblank-map tag. USB, TCP and the model output layout are unchanged.
pub(crate) const MAP_STATUS_V1: &[u8] = b"noo_map_status_v1";
pub(crate) const MAP_REPLY: u8 = b'M';
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Hello {
    pub ready: bool,
    pub generation: String,
    pub spec: serde_json::Value,
    pub identity: Identity,
    #[serde(default = "legacy_protocol")]
    pub protocol: u16,
    /// The daemon offers a RAM input slot (`ram_input_v1`).
    #[serde(default)]
    pub shared_input: bool,
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub map_status_v1: bool,
    /// Negotiated Parallax V4.2.14 spec SHA (`carrot_parallax_v4214_bsd`).
    #[serde(
        default,
        rename = "carrot_parallax_v4214_bsd",
        skip_serializing_if = "Option::is_none"
    )]
    pub parallax: Option<String>,
    #[serde(
        default,
        rename = "carrot_springbock_noo_v8_px4214_bsd",
        skip_serializing_if = "Option::is_none"
    )]
    pub noo_v8: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub ssikssik_noo_v8: Option<String>,
}
/// Cleared after a slot could not be set up, so later connections in this
/// process copy frames over the socket instead of failing again.
static SHARED_INPUT: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(true);
fn legacy_protocol() -> u16 {
    2
}

pub fn recv_exact(
    stream: &mut UnixStream,
    bytes: &mut [u8],
    deadline: Deadline,
) -> Result<(), Error> {
    let mut read = 0;
    while read < bytes.len() {
        stream.set_read_timeout(Some(deadline.remaining()?))?;
        match stream.read(&mut bytes[read..]) {
            Ok(0) => return Err(Error::Closed),
            Ok(n) => read += n,
            Err(e) if e.kind() == std::io::ErrorKind::Interrupted => continue,
            Err(e) => return Err(e.into()),
        }
    }
    deadline.remaining()?;
    Ok(())
}
pub fn recv_packet(stream: &mut UnixStream, deadline: Deadline) -> Result<Vec<u8>, Error> {
    let mut size = [0; 4];
    recv_exact(stream, &mut size, deadline)?;
    let size =
        usize::try_from(u32::from_le_bytes(size)).map_err(|_| Error::Contract("packet length"))?;
    if !(1..=MAX_PACKET).contains(&size) {
        return Err(Error::Contract("packet length"));
    }
    let mut bytes = vec![0; size];
    recv_exact(stream, &mut bytes, deadline)?;
    Ok(bytes)
}
pub fn send_packet(
    stream: &mut UnixStream,
    payload: &[u8],
    deadline: Deadline,
) -> Result<(), Error> {
    if !(1..=MAX_PACKET).contains(&payload.len()) {
        return Err(Error::Contract("packet length"));
    }
    let size = u32::try_from(payload.len()).map_err(|_| Error::Contract("packet length"))?;
    for mut bytes in [&size.to_le_bytes()[..], payload] {
        while !bytes.is_empty() {
            stream.set_write_timeout(Some(deadline.remaining()?))?;
            match stream.write(bytes) {
                Ok(0) => return Err(Error::Closed),
                Ok(n) => bytes = &bytes[n..],
                Err(e) if e.kind() == std::io::ErrorKind::Interrupted => continue,
                Err(e) => return Err(e.into()),
            }
        }
    }
    deadline.remaining()?;
    Ok(())
}
pub fn generation(text: &str) -> Result<[u8; 16], Error> {
    if text.len() != 32 || !text.is_ascii() {
        return Err(Error::Contract("generation"));
    }
    let mut out = [0; 16];
    for (i, byte) in out.iter_mut().enumerate() {
        *byte = u8::from_str_radix(&text[i * 2..i * 2 + 2], 16)
            .map_err(|_| Error::Contract("generation"))?;
    }
    Ok(out)
}
pub fn encode_generation(bytes: [u8; 16]) -> String {
    bytes.iter().map(|v| format!("{v:02x}")).collect()
}

pub struct ProxyClient {
    report_map: bool,
    map_valid: bool,
    source_sof: u64,
    stream: Option<UnixStream>,
    shared: Option<crate::shared_input::Writer>,
    pub generation: [u8; 16],
    pub identity: Identity,
    pub session: crate::session_contract::SessionContract,
}
impl ProxyClient {
    pub fn connect(path: &Path) -> Result<Self, Error> {
        let deadline = Deadline::after(Duration::from_millis(500))?;
        let socket = rustix::net::socket_with(
            rustix::net::AddressFamily::UNIX,
            rustix::net::SocketType::STREAM,
            rustix::net::SocketFlags::CLOEXEC | rustix::net::SocketFlags::NONBLOCK,
            None,
        )
        .map_err(std::io::Error::from)?;
        let address = rustix::net::SocketAddrUnix::new(path).map_err(std::io::Error::from)?;
        loop {
            deadline.remaining()?;
            match rustix::net::connect(&socket, &address) {
                Ok(()) => break,
                Err(rustix::io::Errno::AGAIN) => {
                    std::thread::park_timeout(Duration::from_millis(2))
                }
                Err(error) => return Err(std::io::Error::from(error).into()),
            }
        }
        let stream = UnixStream::from(socket);
        stream.set_nonblocking(false)?;
        Self::handshake(stream, deadline)
    }
    pub fn from_stream(stream: UnixStream) -> Result<Self, Error> {
        Self::handshake(stream, Deadline::after(Duration::from_millis(500))?)
    }
    fn handshake(mut stream: UnixStream, deadline: Deadline) -> Result<Self, Error> {
        send_packet(&mut stream, b"H", deadline)?;
        let reply = recv_packet(&mut stream, deadline)?;
        if reply.first() != Some(&b'J') {
            return Err(Error::Contract("owner handshake"));
        }
        let hello: Hello = serde_json::from_slice(&reply[1..])?;
        if !hello.ready {
            return Err(Error::Contract("owner readiness/model"));
        }
        let session = crate::session_contract::SessionContract::parse(
            hello.spec,
            crate::wire::Version::from_u16(hello.protocol)?,
        )?;
        let session = if let Some(graph) = hello.ssikssik_noo_v8 {
            if hello.noo_v8.is_some() || hello.parallax.is_some() {
                return Err(Error::Contract("invalid V3 NOO v8 owner capability"));
            }
            session.with_orin_noo_v8(&graph)?
        } else if let Some(pin) = hello.noo_v8 {
            if pin != crate::parallax::PARALLAX_SPEC_SHA
                || hello.parallax.is_some()
                || (std::path::Path::new("/TICI").is_file()
                    && !crate::host_release::noo_requested()?)
            {
                return Err(Error::Contract("invalid NOO v8 owner capability"));
            }
            session.with_noo_v8()?
        } else {
            session
        };
        if session.version == crate::wire::Version::V3
            && session.spec.is_parallax()
            && std::path::Path::new("/TICI").is_file()
            && session.orin_noo_v8() != crate::noo_v8::orin_requested()?
        {
            return Err(Error::Contract(
                "Jetlink daemon V3 NOO v8 selection mismatch",
            ));
        }
        if session.spec.is_parallax()
            && !session.noo_v8
            && hello.parallax.as_deref() != Some(crate::parallax::PARALLAX_SPEC_SHA)
        {
            return Err(Error::Contract("Jetlink daemon lacks Parallax support"));
        }
        let report_map = hello.map_status_v1 && session.navigation_model();
        if report_map {
            send_packet(&mut stream, MAP_STATUS_V1, deadline)?;
        }
        let shared =
            if hello.shared_input && SHARED_INPUT.load(std::sync::atomic::Ordering::Relaxed) {
                match crate::shared_input::Writer::request(
                    &mut stream,
                    session.packed_count(),
                    deadline,
                ) {
                    Ok(writer) => Some(writer),
                    Err(error) => {
                        // The stream position is unknown now: retire this
                        // connection; the next one copies frames.
                        SHARED_INPUT.store(false, std::sync::atomic::Ordering::Relaxed);
                        eprintln!("jetlink shared input unavailable, copying frames: {error}");
                        return Err(error);
                    }
                }
            } else {
                None
            };
        Ok(Self {
            stream: Some(stream),
            report_map,
            map_valid: false,
            shared,
            source_sof: 0,
            generation: generation(&hello.generation)?,
            session,
            identity: hello.identity,
        })
    }
    pub fn set_source_sof(&mut self, source_sof: u64) {
        self.source_sof = source_sof;
    }
    /// None means the selected graph has no map input. An older owner
    /// cannot confirm any pixels, even if the model supports navigation.
    pub(crate) fn navigation_map(&self) -> Option<bool> {
        self.session.navigation_model().then_some(self.map_valid)
    }
    pub fn dead(&self) -> bool {
        self.stream.is_none()
    }
    pub fn cancel_handle(&self) -> Result<UnixStream, Error> {
        Ok(self.stream.as_ref().ok_or(Error::Closed)?.try_clone()?)
    }
    pub fn infer(
        &mut self,
        frame: u32,
        warped: &[u8],
        packed: &[f32],
        deadline: Deadline,
        reset: bool,
    ) -> Result<Vec<f32>, Error> {
        self.map_valid = false;
        let result = self.infer_inner(frame, warped, packed, deadline, reset);
        if result.is_err() {
            self.close();
        }
        result
    }
    fn infer_inner(
        &mut self,
        frame: u32,
        warped: &[u8],
        packed: &[f32],
        deadline: Deadline,
        reset: bool,
    ) -> Result<Vec<f32>, Error> {
        self.session.check_input(warped, packed)?;
        let stream = self.stream.as_mut().ok_or(Error::Closed)?;
        let request = if let Some(shared) = &mut self.shared {
            let header = encode_header(self.generation, frame, deadline, reset);
            shared.token(&header, warped, packed, self.source_sof)?
        } else {
            let mut request =
                encode_request(self.generation, frame, deadline, reset, warped, packed);
            if self.source_sof > 0 {
                request.extend(self.source_sof.to_le_bytes());
            }
            request
        };
        send_packet(stream, &request, deadline)?;
        let reply = recv_packet(stream, deadline)?;
        if reply.len() != 21 + self.session.local_output_count()? * 4
            || !(reply[0] == b'R' || (self.report_map && reply[0] == MAP_REPLY))
            || reply[1..17] != self.generation
            || reply[17..21] != frame.to_le_bytes()
        {
            return Err(Error::Contract("output identity"));
        }
        let output = decode_floats(&reply[21..])?;
        self.session.check_output(&output)?;
        deadline.remaining()?;
        self.map_valid = reply[0] == MAP_REPLY;
        Ok(output)
    }
    pub fn close(&mut self) {
        if let Some(stream) = self.stream.take() {
            if let Err(error) = stream.shutdown(Shutdown::Both) {
                if error.kind() != std::io::ErrorKind::NotConnected {
                    eprintln!("jetlink socket close: {error}");
                }
            }
        }
    }
}
impl Drop for ProxyClient {
    fn drop(&mut self) {
        self.close();
    }
}
/// The 29 bytes after the request kind: generation, frame, deadline, reset.
pub fn encode_header(generation: [u8; 16], frame: u32, deadline: Deadline, reset: bool) -> Vec<u8> {
    let mut header = Vec::with_capacity(REQUEST_BYTES);
    header.extend(generation);
    header.extend(frame.to_le_bytes());
    header.extend(deadline.0.to_le_bytes());
    header.push(u8::from(reset));
    header
}
pub fn encode_request(
    generation: [u8; 16],
    frame: u32,
    deadline: Deadline,
    reset: bool,
    warped: &[u8],
    packed: &[f32],
) -> Vec<u8> {
    // infer_inner may append the 8-byte camera timestamp on the socket path.
    let size = 1 + REQUEST_BYTES + warped.len() + std::mem::size_of_val(packed);
    let mut request = Vec::with_capacity(size + 8);
    request.push(b'I');
    request.extend(generation);
    request.extend(frame.to_le_bytes());
    request.extend(deadline.0.to_le_bytes());
    request.push(u8::from(reset));
    request.extend_from_slice(warped);
    for value in packed {
        request.extend(value.to_le_bytes());
    }
    request
}
pub fn decode_floats(bytes: &[u8]) -> Result<Vec<f32>, Error> {
    Ok(float_values(bytes)?.collect())
}

pub(crate) fn float_values(bytes: &[u8]) -> Result<impl Iterator<Item = f32> + '_, Error> {
    if !bytes.len().is_multiple_of(4) {
        return Err(Error::Contract("float32 bytes"));
    }
    Ok(bytes
        .chunks_exact(4)
        .map(|v| f32::from_le_bytes([v[0], v[1], v[2], v[3]])))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn map_reply_needs_owner_support_and_the_matching_frame() {
        let cache = tempfile::tempdir().unwrap();
        crate::jetson_pick::save(cache.path(), "n16-kr-t6w5").unwrap();
        let spec = crate::jetson_pick::resolve(cache.path())
            .unwrap()
            .unwrap()
            .spec;
        for negotiated in [false, true] {
            let (mut owner, stream) = UnixStream::pair().unwrap();
            let mut hello = serde_json::json!({
                "ready": true, "generation": encode_generation([1; 16]),
                "spec": spec, "identity": Identity::new(), "protocol": 3,
            });
            if negotiated {
                hello["map_status_v1"] = true.into();
            }
            let server = std::thread::spawn(move || {
                let deadline = Deadline::after(Duration::from_secs(2)).unwrap();
                assert_eq!(recv_packet(&mut owner, deadline).unwrap(), b"H");
                let mut reply = vec![b'J'];
                reply.extend(serde_json::to_vec(&hello).unwrap());
                send_packet(&mut owner, &reply, deadline).unwrap();
                if negotiated {
                    assert_eq!(recv_packet(&mut owner, deadline).unwrap(), MAP_STATUS_V1);
                }
                for frame in [7u32, 8] {
                    let request = recv_packet(&mut owner, deadline).unwrap();
                    assert_eq!(request[0], b'I');
                    let mut reply = vec![if negotiated || frame == 8 {
                        MAP_REPLY
                    } else {
                        b'R'
                    }];
                    reply.extend([1; 16]);
                    // The new owner answers the wrong frame on the second
                    // request. The old one sends an unnegotiated tag.
                    let id = if negotiated { 7 } else { frame };
                    reply.extend(id.to_le_bytes());
                    reply.resize(21 + 18597 * 4, 0);
                    send_packet(&mut owner, &reply, deadline).unwrap();
                }
            });
            let mut proxy = ProxyClient::from_stream(stream).unwrap();
            let warped = vec![0; crate::contract::WARPED_BYTES];
            let deadline = Deadline::after(Duration::from_secs(2)).unwrap();
            proxy.infer(7, &warped, &[0.; 59], deadline, false).unwrap();
            assert_eq!(proxy.navigation_map(), Some(negotiated));
            assert!(proxy.infer(8, &warped, &[0.; 59], deadline, false).is_err());
            assert!(proxy.dead());
            assert_eq!(proxy.navigation_map(), Some(false));
            server.join().unwrap();
        }
    }

    #[test]
    fn optional_camera_timestamp_fits_without_growing_the_request() {
        let packed = [-1.25, 0.5];
        let image = [1, 2, 3, 4];
        let mut bytes = encode_request([7; 16], 42, Deadline(100), true, &image, &packed);
        let start = 1 + REQUEST_BYTES;
        let end = start + image.len();
        assert_eq!(&bytes[start..end], &image);
        assert_eq!(decode_floats(&bytes[end..]).unwrap(), packed);
        assert!(decode_floats(&bytes[end + 1..]).is_err());
        let capacity = bytes.capacity();
        let len = bytes.len();
        bytes.extend(123_u64.to_le_bytes());
        assert_eq!(bytes.capacity(), capacity);
        assert_eq!(&bytes[len..], &123_u64.to_le_bytes());
    }
}
