//! Runs finished command streams from one file: `view.bin`, written by
//! `tools/reality_view/export_commands.py` from the official programs.
//!
//! The file holds, for each part of a stage, the commands and the kernels'
//! arguments with empty places for addresses, and a list of what goes where.
#[cfg(all(target_os = "linux", target_pointer_width = "64"))]
use super::device::Linux;
use super::device::{Device, Driver};
use crate::Error;
use serde::Deserialize;
use sha2::{Digest, Sha256};
use std::{collections::BTreeMap, io::Read, path::Path};

const MAGIC: &[u8; 8] = b"RVIEW001";
const MAX_HEAD: usize = 1024 * 1024;
const MAX_DATA: usize = 256 * 1024 * 1024;
/// Every part's arguments begin on a page, as each of tinygrad's buffers does.
const PAGE: usize = 4096;
/// After the machine code: the chip fetches instructions ahead.
const CODE_MARGIN: usize = 4096;

/// `[place in the data, bytes]`.
type Section = [usize; 2];

#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct Head {
    key: String,
    conf: serde_json::Value,
    stages: BTreeMap<String, StageHead>,
    buffers: Vec<BufferHead>,
    code: Section,
    scratch: usize,
    stack: usize,
    bytes: usize,
    sha256: String,
}
#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct StageHead {
    inputs: Vec<usize>,
    outputs: Vec<usize>,
    parts: Vec<PartHead>,
}
#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct PartHead {
    commands: Section,
    arguments: Section,
    command_patches: Section,
    argument_patches: Section,
    kernels: usize,
    ms: f64,
}
#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct BufferHead {
    bytes: usize,
    data: Option<Section>,
}

/// The file, checked and unpacked. Opening it needs no graphics chip.
pub struct Recording {
    head: Head,
    data: Vec<u8>,
}

fn invalid(kind: &'static str, index: usize) -> Error {
    Error::Invalid { kind, index }
}

impl Recording {
    pub fn load(path: &Path) -> Result<Self, Error> {
        Self::parse(&std::fs::read(path)?)
    }

    pub fn parse(file: &[u8]) -> Result<Self, Error> {
        let rest = file
            .strip_prefix(MAGIC)
            .ok_or(Error::Contract("not a recorded program"))?;
        let (length, rest) = rest
            .split_first_chunk::<8>()
            .ok_or(Error::Contract("recorded program ends early"))?;
        let length = usize::try_from(u64::from_le_bytes(*length))
            .ok()
            .filter(|&length| length <= MAX_HEAD)
            .ok_or(Error::Limit("recorded program head"))?;
        let (head, packed) = rest
            .split_at_checked(length)
            .ok_or(Error::Contract("recorded program ends early"))?;
        let head: Head = serde_json::from_slice(head)?;
        if head.bytes > MAX_DATA {
            return Err(Error::Limit("recorded program data"));
        }
        let mut data = Vec::with_capacity(head.bytes);
        zstd::stream::read::Decoder::new(packed)?
            .take(head.bytes as u64 + 1)
            .read_to_end(&mut data)?;
        if data.len() != head.bytes || format!("{:x}", Sha256::digest(&data)) != head.sha256 {
            return Err(Error::Checksum("recorded program"));
        }
        Ok(Self { head, data })
    }

    pub fn key(&self) -> &str {
        &self.head.key
    }
    pub fn conf(&self) -> &serde_json::Value {
        &self.head.conf
    }

    fn section(&self, [at, length]: Section) -> Result<&[u8], Error> {
        at.checked_add(length)
            .and_then(|end| self.data.get(at..end))
            .ok_or(Error::Contract("recorded program section"))
    }
    fn words(&self, section: Section) -> Result<Vec<u32>, Error> {
        let bytes = self.section(section)?;
        if bytes.len() % 4 != 0 {
            return Err(Error::Contract("recorded program words"));
        }
        Ok(bytes
            .as_chunks::<4>()
            .0
            .iter()
            .map(|word| u32::from_le_bytes(*word))
            .collect())
    }
}

/// Memory of the chip that the processor sees too.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Buffer(usize);

/// One address of an input: written before each run, as inputs may change.
#[derive(Clone, Copy)]
struct InputAddress {
    /// In words of the commands, or in bytes of the arguments.
    at: usize,
    input: usize,
    offset: usize,
}
struct Part {
    commands: Vec<u32>,
    /// Where its arguments begin in the common buffer.
    arguments: usize,
    in_commands: Vec<InputAddress>,
    in_arguments: Vec<InputAddress>,
    ms: f64,
}
struct Stage {
    inputs: Vec<usize>,
    outputs: Vec<Buffer>,
    parts: Vec<Part>,
}

struct Places {
    stack: usize,
    dummy: usize,
    border: usize,
    arguments: usize,
    code: usize,
    scratch: usize,
    buffers: Vec<Buffer>,
}

struct Program<D: Driver> {
    device: Device<D>,
    arguments: usize,
    stages: BTreeMap<String, Stage>,
}

/// Two words of one address.
fn split(address: u64) -> [u32; 2] {
    [address as u32, (address >> 32) as u32]
}

impl<D: Driver> Program<D> {
    fn new(recording: &Recording, driver: D) -> Result<Self, Error> {
        let head = &recording.head;
        let mut device = Device::new(driver);
        let code = recording.section(head.code)?;
        let parts = || head.stages.values().flat_map(|stage| &stage.parts);
        let arguments_bytes = parts().try_fold(0_usize, |sum, part| {
            part.arguments[1]
                .checked_next_multiple_of(PAGE)
                .and_then(|bytes| sum.checked_add(bytes))
                .ok_or(Error::Limit("recorded program arguments"))
        })?;
        let mut buffers = Vec::with_capacity(head.buffers.len());
        for (index, buffer) in head.buffers.iter().enumerate() {
            let memory = device.allocate(buffer.bytes)?;
            if let Some(section) = buffer.data {
                let data = recording.section(section)?;
                if data.len() != buffer.bytes {
                    return Err(invalid("recorded buffer", index));
                }
                device.write(memory, 0, data)?;
            }
            buffers.push(Buffer(memory));
        }
        let places = Places {
            stack: device.allocate(head.stack)?,
            dummy: device.allocate(PAGE)?,
            border: device.allocate(PAGE)?,
            arguments: device.allocate(arguments_bytes)?,
            code: device.allocate(
                code.len()
                    .checked_add(CODE_MARGIN)
                    .ok_or(Error::Limit("recorded program code"))?,
            )?,
            scratch: device.allocate(head.scratch.max(PAGE))?,
            buffers,
        };
        device.write(places.code, 0, code)?;
        let (mut stages, mut at) = (BTreeMap::new(), 0);
        for (name, stage) in &head.stages {
            let mut parts = Vec::with_capacity(stage.parts.len());
            for part in &stage.parts {
                parts.push(Self::part(
                    recording,
                    &mut device,
                    &places,
                    part,
                    at,
                    &stage.inputs,
                )?);
                at += part.arguments[1].next_multiple_of(PAGE);
            }
            let outputs = stage
                .outputs
                .iter()
                .map(|&index| places.buffers.get(index).copied())
                .collect::<Option<_>>()
                .ok_or(Error::Contract("recorded stage output"))?;
            stages.insert(
                name.clone(),
                Stage {
                    inputs: stage.inputs.clone(),
                    outputs,
                    parts,
                },
            );
        }
        // Now and not in the first run: later nothing more is allocated.
        if let Some(words) = parts().map(|part| part.commands[1] / 4).max() {
            device.reserve_commands(words)?;
        }
        Ok(Self {
            device,
            arguments: places.arguments,
            stages,
        })
    }

    fn part(
        recording: &Recording,
        device: &mut Device<D>,
        places: &Places,
        head: &PartHead,
        arguments: usize,
        inputs: &[usize],
    ) -> Result<Part, Error> {
        let mut commands = recording.words(head.commands)?;
        if head.kernels == 0 || commands.is_empty() || !head.ms.is_finite() || head.ms < 0. {
            return Err(Error::Contract("recorded part"));
        }
        device.write(
            places.arguments,
            arguments,
            recording.section(head.arguments)?,
        )?;
        // An address of 8 bytes lies at byte `at`: fixed ones are written here.
        let mut fixed =
            |section: Section,
             size: usize,
             write: &mut dyn FnMut(&mut Device<D>, usize, u64) -> Result<(), Error>| {
                let words = recording.words(section)?;
                let (patches, rest) = words.as_chunks::<4>();
                if !rest.is_empty() {
                    return Err(Error::Contract("recorded addresses"));
                }
                let mut changing = Vec::new();
                for (index, &[place, number, add, zero]) in patches.iter().enumerate() {
                    let bad = || invalid("recorded address", index);
                    let (at, target) = ((place & 0x0fff_ffff) as usize, place >> 28);
                    let (number, add) = (number as usize, add as usize);
                    if zero != 0 || at % 4 != 0 || at + 8 > size {
                        return Err(bad());
                    }
                    let memory = match target {
                        0 => places.stack,
                        1 => places.dummy,
                        2 => places.border,
                        3 => places.arguments,
                        4 => places.code,
                        5 => places.scratch,
                        6 => places.buffers.get(number).ok_or_else(bad)?.0,
                        7 => {
                            if inputs.get(number).is_none_or(|&bytes| add >= bytes) {
                                return Err(bad());
                            }
                            changing.push(InputAddress {
                                at,
                                input: number,
                                offset: add,
                            });
                            continue;
                        }
                        _ => return Err(bad()),
                    };
                    // Those into the arguments count from this part's own.
                    let add = match target {
                        3 if add >= head.arguments[1] => return Err(bad()),
                        3 => add + arguments,
                        _ => add,
                    };
                    let address = device.address(memory, add, 1).map_err(|_| bad())?;
                    write(device, at, address)?;
                }
                Ok(changing)
            };
        let size = head.commands[1];
        let mut in_commands = fixed(head.command_patches, size, &mut |_, at, address| {
            commands[at / 4..at / 4 + 2].copy_from_slice(&split(address));
            Ok(())
        })?;
        for place in &mut in_commands {
            place.at /= 4;
        }
        let mut in_arguments = fixed(
            head.argument_patches,
            head.arguments[1],
            &mut |device, at, address| {
                device.write(places.arguments, arguments + at, &address.to_le_bytes())
            },
        )?;
        for place in &mut in_arguments {
            place.at += arguments;
        }
        Ok(Part {
            commands,
            arguments,
            in_commands,
            in_arguments,
            ms: head.ms,
        })
    }

    fn stage(&self, name: &str) -> Result<&Stage, Error> {
        self.stages
            .get(name)
            .ok_or_else(|| Error::Entrypoint(name.to_owned()))
    }

    fn run(&mut self, name: &str, part: usize, inputs: &[Buffer]) -> Result<(), Error> {
        let stage = self
            .stages
            .get_mut(name)
            .ok_or_else(|| Error::Entrypoint(name.to_owned()))?;
        if inputs.len() != stage.inputs.len() {
            return Err(Error::Size {
                expected: stage.inputs.len(),
                actual: inputs.len(),
            });
        }
        for (buffer, &bytes) in inputs.iter().zip(&stage.inputs) {
            self.device.address(buffer.0, 0, bytes)?;
        }
        let part = stage
            .parts
            .get_mut(part)
            .ok_or(Error::Contract("recorded stage part"))?;
        debug_assert_eq!(part.arguments % PAGE, 0);
        for place in &part.in_commands {
            let address = self
                .device
                .address(inputs[place.input].0, place.offset, 1)?;
            part.commands[place.at..place.at + 2].copy_from_slice(&split(address));
        }
        for place in &part.in_arguments {
            let address = self
                .device
                .address(inputs[place.input].0, place.offset, 1)?;
            self.device
                .write(self.arguments, place.at, &address.to_le_bytes())?;
        }
        self.device.execute(&part.commands)
    }
}

/// The recorded programs on the comma's graphics chip.
#[cfg(all(target_os = "linux", target_pointer_width = "64"))]
pub struct QcomProgram(Program<Linux>);

#[cfg(all(target_os = "linux", target_pointer_width = "64"))]
impl QcomProgram {
    /// `priority`: 0 to 15, 15 lets all others go first.
    ///
    /// # Safety
    /// The recording must hold trusted a630 command streams whose kernels stay
    /// inside the buffers that they name: the chip does not check them, and the
    /// checksum only finds damage.
    pub unsafe fn new(recording: &Recording, priority: u8) -> Result<Self, Error> {
        Ok(Self(Program::new(recording, Linux::open(priority)?)?))
    }
    /// How long each part of a stage has the chip for itself, in ms.
    pub fn parts(&self, stage: &str) -> Result<Vec<f64>, Error> {
        Ok(self.0.stage(stage)?.parts.iter().map(|p| p.ms).collect())
    }
    pub fn outputs(&self, stage: &str) -> Result<Vec<Buffer>, Error> {
        Ok(self.0.stage(stage)?.outputs.clone())
    }
    pub fn allocate(&mut self, bytes: usize) -> Result<Buffer, Error> {
        self.0.device.allocate(bytes).map(Buffer)
    }
    pub fn write(&mut self, buffer: Buffer, bytes: &[u8]) -> Result<(), Error> {
        self.0.device.write(buffer.0, 0, bytes)
    }
    pub fn read(&self, buffer: Buffer, bytes: usize) -> Result<&[u8], Error> {
        self.0.device.read(buffer.0, 0, bytes)
    }
    pub fn clear(&mut self, buffer: Buffer, bytes: usize) -> Result<(), Error> {
        self.0.device.clear(buffer.0, bytes)
    }
    pub fn copy(&mut self, from: Buffer, to: Buffer, bytes: usize) -> Result<(), Error> {
        self.0.device.copy(from.0, 0, to.0, 0, bytes)
    }
    /// Runs one part and waits for its end.
    pub fn run(&mut self, stage: &str, part: usize, inputs: &[Buffer]) -> Result<(), Error> {
        self.0.run(stage, part, inputs)
    }
}

#[cfg(test)]
mod tests;
