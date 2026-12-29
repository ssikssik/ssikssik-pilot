use serde::Serialize;

pub const DLC_LENGTHS: [usize; 16] = [0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64];
pub const HEADER_SIZE: usize = 6;
pub const RECEIVE_SIZE: usize = 0x4000;
pub const TX_SOFT_LIMIT: usize = 0x100;
pub const BUS_OFFSET: u32 = 4;

#[derive(Debug, thiserror::Error)]
pub enum EncodeError<E> {
    #[error("unsupported CAN payload length {0}")]
    Length(usize),
    #[error("CAN transport write failed: {0}")]
    Write(E),
}

pub struct Encoder {
    bus_offset: u32,
    buffer: [u8; TX_SOFT_LIMIT * 2],
    used: usize,
}

impl Encoder {
    pub fn new(bus_offset: u32) -> Self {
        Self {
            bus_offset,
            buffer: [0; TX_SOFT_LIMIT * 2],
            used: 0,
        }
    }

    pub fn push<E>(
        &mut self,
        address: u32,
        source: u8,
        data: &[u8],
        write: &mut impl FnMut(&[u8]) -> Result<(), E>,
    ) -> Result<(), EncodeError<E>> {
        let source = u32::from(source);
        if source < self.bus_offset || source >= self.bus_offset.wrapping_add(BUS_OFFSET) {
            return Ok(());
        }
        let code = DLC_LENGTHS
            .iter()
            .position(|length| *length == data.len())
            .ok_or(EncodeError::Length(data.len()))?;
        let position = self.used;
        self.buffer[position] = ((code as u8) << 4) | (((source - self.bus_offset) as u8) << 1);
        let address_flags = (address << 3) | (u32::from(address >= 0x800) << 2);
        self.buffer[position + 1..position + 5].copy_from_slice(&address_flags.to_le_bytes());
        self.buffer[position + 5] = 0;
        self.used += HEADER_SIZE + data.len();
        self.buffer[position + HEADER_SIZE..self.used].copy_from_slice(data);
        self.buffer[position + 5] = checksum(&self.buffer[position..self.used]);
        if self.used >= TX_SOFT_LIMIT {
            self.finish(write)?;
        }
        Ok(())
    }

    pub fn finish<E>(
        &mut self,
        write: &mut impl FnMut(&[u8]) -> Result<(), E>,
    ) -> Result<(), EncodeError<E>> {
        if self.used != 0 {
            write(&self.buffer[..self.used]).map_err(EncodeError::Write)?;
            self.used = 0;
        }
        Ok(())
    }
}

#[derive(Debug, Clone, Serialize, PartialEq, Eq)]
pub struct Frame {
    pub address: u32,
    pub src: u64,
    pub data: Vec<u8>,
}

#[derive(Debug, thiserror::Error)]
#[error("CAN receive buffer capacity exceeded")]
pub struct ReceiveCapacity;

pub struct Decoder {
    bus_offset: u32,
    buffer: [u8; RECEIVE_SIZE + HEADER_SIZE + 64],
    used: usize,
}

impl Decoder {
    pub fn new(bus_offset: u32) -> Self {
        Self {
            bus_offset,
            buffer: [0; RECEIVE_SIZE + HEADER_SIZE + 64],
            used: 0,
        }
    }

    pub fn remaining(&self) -> &[u8] {
        &self.buffer[..self.used]
    }

    pub fn push(&mut self, bytes: &[u8], frames: &mut Vec<Frame>) -> Result<bool, ReceiveCapacity> {
        if bytes.len() > RECEIVE_SIZE || bytes.len() > self.buffer.len() - self.used {
            return Err(ReceiveCapacity);
        }
        self.buffer[self.used..self.used + bytes.len()].copy_from_slice(bytes);
        self.used += bytes.len();
        let mut position = 0;
        while self.used - position >= HEADER_SIZE {
            let length = DLC_LENGTHS[usize::from(self.buffer[position] >> 4)];
            let end = position + HEADER_SIZE + length;
            if end > self.used {
                break;
            }
            if checksum(&self.buffer[position..end]) != 0 {
                self.used = 0;
                return Ok(false);
            }
            let flags = u32::from_le_bytes([
                self.buffer[position + 1],
                self.buffer[position + 2],
                self.buffer[position + 3],
                self.buffer[position + 4],
            ]);
            let bus = u32::from((self.buffer[position] >> 1) & 7);
            let mut source = u64::from(bus.wrapping_add(self.bus_offset));
            if flags & 1 != 0 {
                source += 0xc0;
            }
            if flags & 2 != 0 {
                source += 0x80;
            }
            frames.push(Frame {
                address: flags >> 3,
                src: source,
                data: self.buffer[position + HEADER_SIZE..end].to_vec(),
            });
            position = end;
        }
        self.buffer.copy_within(position..self.used, 0);
        self.used -= position;
        Ok(true)
    }
}

pub fn checksum(bytes: &[u8]) -> u8 {
    bytes.iter().fold(0, |sum, byte| sum ^ byte)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn encode_one(bus_offset: u32, address: u32, source: u8, data: &[u8]) -> Vec<u8> {
        let mut encoder = Encoder::new(bus_offset);
        let mut wire = Vec::new();
        encoder
            .push(address, source, data, &mut |chunk| -> Result<(), ()> {
                wire.extend_from_slice(chunk);
                Ok(())
            })
            .unwrap();
        encoder
            .finish(&mut |chunk| -> Result<(), ()> {
                wire.extend_from_slice(chunk);
                Ok(())
            })
            .unwrap();
        wire
    }

    #[test]
    fn round_trip_all_valid_dlc_lengths_and_extended_address_boundary() {
        for (index, &len) in DLC_LENGTHS.iter().enumerate() {
            let address = if index % 2 == 0 {
                0x100 + index as u32
            } else {
                0x18DA_0000 + index as u32
            };
            let source = 4 + (index as u8 % 4);
            let data: Vec<u8> = (0..len)
                .map(|byte| (byte as u8).wrapping_mul(7).wrapping_add(index as u8))
                .collect();

            let wire = encode_one(4, address, source, &data);
            assert_eq!(wire.len(), HEADER_SIZE + len);
            assert_eq!(checksum(&wire), 0);

            let mut decoder = Decoder::new(4);
            let mut frames = Vec::new();
            assert!(decoder.push(&wire, &mut frames).unwrap());
            assert!(decoder.remaining().is_empty());
            assert_eq!(
                frames,
                vec![Frame {
                    address,
                    src: u64::from(source),
                    data,
                }]
            );
        }

        let standard = encode_one(0, 0x7FF, 0, &[1, 2, 3, 4]);
        let extended = encode_one(0, 0x800, 0, &[1, 2, 3, 4]);
        assert_eq!(standard[1] & 4, 0);
        assert_eq!(extended[1] & 4, 4);
    }

    #[test]
    fn encoder_filters_bus_range_rejects_invalid_dlc_and_flushes_at_soft_limit() {
        let mut encoder = Encoder::new(4);
        let mut chunks: Vec<Vec<u8>> = Vec::new();

        // Out-of-range buses for bus_offset=4 (< 4 or >= 8) are silently skipped.
        encoder
            .push(0x100, 3, &[1, 2, 3, 4], &mut |chunk| -> Result<(), ()> {
                chunks.push(chunk.to_vec());
                Ok(())
            })
            .unwrap();
        encoder
            .push(0x100, 8, &[1, 2, 3, 4], &mut |chunk| -> Result<(), ()> {
                chunks.push(chunk.to_vec());
                Ok(())
            })
            .unwrap();
        encoder
            .finish(&mut |chunk| -> Result<(), ()> {
                chunks.push(chunk.to_vec());
                Ok(())
            })
            .unwrap();
        assert!(chunks.is_empty());

        // Unsupported payload lengths fail with EncodeError::Length.
        for bad_len in [9, 15, 65] {
            let payload = vec![0xAA; bad_len];
            let err = encoder.push(0x200, 4, &payload, &mut |_| -> Result<(), ()> { Ok(()) });
            assert!(matches!(err, Err(EncodeError::Length(len)) if len == bad_len));
        }

        // Five 64-byte frames (70 wire bytes each): auto-flushes on 4th (280 >= 256).
        let full = [0x5A; 64];
        for i in 0..5 {
            encoder
                .push(0x300 + i, 5, &full, &mut |chunk| -> Result<(), ()> {
                    chunks.push(chunk.to_vec());
                    Ok(())
                })
                .unwrap();
            let expected_flushes = usize::from(i >= 3);
            assert_eq!(chunks.len(), expected_flushes);
        }
        assert_eq!(chunks[0].len(), 4 * (HEADER_SIZE + 64));

        encoder
            .finish(&mut |chunk| -> Result<(), ()> {
                chunks.push(chunk.to_vec());
                Ok(())
            })
            .unwrap();
        assert_eq!(chunks.len(), 2);
        assert_eq!(chunks[1].len(), HEADER_SIZE + 64);

        // Empty finish is a no-op; transport error on non-empty finish propagates.
        encoder
            .finish(&mut |_| -> Result<(), &str> { Err("should not be called") })
            .unwrap();
        encoder
            .push(0x305, 5, &[1], &mut |_| -> Result<(), &str> { Ok(()) })
            .unwrap();
        assert!(matches!(
            encoder.finish(&mut |_| Err("write failed")),
            Err(EncodeError::Write("write failed"))
        ));
    }

    #[test]
    fn decoder_handles_fragmentation_flag_offsets_bad_checksum_and_capacity() {
        let payload = (0_u8..12).collect::<Vec<_>>();
        let wire = encode_one(4, 0x1A0, 6, &payload);

        // Byte-by-byte fragmented delivery retains partial bytes until complete.
        let mut decoder = Decoder::new(4);
        let mut frames = Vec::new();
        for (i, byte) in wire.iter().enumerate() {
            assert!(decoder.push(&[*byte], &mut frames).unwrap());
            if i + 1 < wire.len() {
                assert!(frames.is_empty());
                assert_eq!(decoder.remaining().len(), i + 1);
            }
        }
        assert!(decoder.remaining().is_empty());
        assert_eq!(
            frames,
            vec![Frame {
                address: 0x1A0,
                src: 6,
                data: payload.clone(),
            }]
        );

        // Rejected (bit 0 -> +0xc0) and returned (bit 1 -> +0x80) source offsets.
        for (flag_bits, expected_offset) in [(1_u8, 0xc0_u64), (2, 0x80), (3, 0x140)] {
            let mut pkt = encode_one(4, 0x1A0, 5, &payload);
            pkt[1] |= flag_bits;
            pkt[5] = 0;
            pkt[5] = checksum(&pkt);
            frames.clear();
            assert!(decoder.push(&pkt, &mut frames).unwrap());
            assert_eq!(frames.len(), 1);
            assert_eq!(frames[0].src, 5 + expected_offset);
        }

        // Corrupt checksum clears buffered bytes and returns Ok(false), allowing recovery.
        let mut corrupt = wire.clone();
        corrupt[HEADER_SIZE] ^= 0x01;
        frames.clear();
        assert!(!decoder.push(&corrupt, &mut frames).unwrap());
        assert!(frames.is_empty());
        assert!(decoder.remaining().is_empty());
        assert!(decoder.push(&wire, &mut frames).unwrap());
        assert_eq!(frames.len(), 1);

        // Oversized chunk exceeds RECEIVE_SIZE and fails with ReceiveCapacity.
        let oversized = vec![0_u8; RECEIVE_SIZE + 1];
        assert!(decoder.push(&oversized, &mut frames).is_err());
    }
}
