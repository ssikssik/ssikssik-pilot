use super::{super::device::Memory, *};
use std::{cell::RefCell, io, rc::Rc};

type Log = Rc<RefCell<Vec<Vec<u32>>>>;
struct HostMemory {
    address: u64,
    bytes: Vec<u8>,
}
impl Memory for HostMemory {
    fn address(&self) -> u64 {
        self.address
    }
    fn bytes(&self) -> &[u8] {
        &self.bytes
    }
    fn bytes_mut(&mut self) -> &mut [u8] {
        &mut self.bytes
    }
}
/// Each allocation has its own addresses, over 32 bits: a mixed-up one shows.
#[derive(Default)]
struct HostDriver {
    next: u64,
    submitted: Log,
}
impl Driver for HostDriver {
    type Memory = HostMemory;
    fn allocate(&mut self, size: usize) -> io::Result<HostMemory> {
        self.next += 1;
        Ok(HostMemory {
            address: self.next << 32,
            bytes: vec![0xa5; size],
        })
    }
    fn submit(&mut self, address: u64, size: usize) -> io::Result<u32> {
        self.submitted
            .borrow_mut()
            .push(vec![(address >> 32) as u32, size as u32]);
        Ok(1)
    }
    fn wait(&mut self, _: u32) -> io::Result<()> {
        Ok(())
    }
    fn close(&mut self) -> io::Result<()> {
        Ok(())
    }
}

fn patches(list: &[(u32, u32, u32, u32)]) -> Vec<u8> {
    list.iter()
        .flat_map(|&(at, target, index, add)| [at | target << 28, index, add, 0])
        .flat_map(u32::to_le_bytes)
        .collect()
}

/// One stage of two inputs and one part.
fn file(command: &[(u32, u32, u32, u32)], argument: &[(u32, u32, u32, u32)]) -> Vec<u8> {
    let mut data = Vec::new();
    let mut add = |bytes: &[u8]| {
        let at = data.len();
        data.extend_from_slice(bytes);
        [at, bytes.len()]
    };
    let commands: Vec<u8> = (0..8_u32)
        .flat_map(|word| (word * 0x11).to_le_bytes())
        .collect();
    let part = serde_json::json!({
        "commands": add(&commands), "arguments": add(&[7; 64]), "kernels": 1, "ms": 2.5,
        "command_patches": add(&patches(command)), "argument_patches": add(&patches(argument)),
    });
    let weights = add(&[3; 16]);
    let code = add(&[9; 32]);
    let sha256 = format!("{:x}", Sha256::digest(&data));
    let head = serde_json::json!({
        "key": "k", "conf": {"rows": 1}, "code": code, "scratch": 128, "stack": 4096, "bytes": data.len(), "sha256": sha256,
        "buffers": [{"bytes": 16, "data": weights}, {"bytes": 32}],
        "stages": {"one": {"inputs": [8, 16], "outputs": [1], "parts": [part]}},
    })
    .to_string();
    let mut file = MAGIC.to_vec();
    file.extend((head.len() as u64).to_le_bytes());
    file.extend(head.as_bytes());
    file.extend(zstd::encode_all(&data[..], 1).unwrap());
    file
}
fn program(file: &[u8]) -> Result<Program<HostDriver>, Error> {
    Program::new(&Recording::parse(file)?, HostDriver::default())
}

#[test]
fn addresses_go_where_the_list_says() {
    let mut program = program(&file(
        &[(4, 4, 0, 16), (16, 7, 1, 8), (24, 3, 0, 32)],
        &[(0, 6, 0, 4), (8, 7, 0, 0), (16, 5, 0, 64), (32, 6, 1, 0)],
    ))
    .unwrap();
    let base = |program: &Program<HostDriver>, i| program.device.address(i, 0, 1).unwrap();
    // In the order of allocation: two buffers, stack, dummy, border, arguments, code, scratch.
    assert_eq!(program.device.read(0, 0, 16).unwrap(), [3; 16]);
    assert_eq!(program.device.read(1, 0, 32).unwrap(), [0; 32]);
    assert_eq!(program.device.read(6, 0, 32).unwrap(), [9; 32]);
    let inputs = [
        Buffer(program.device.allocate(8).unwrap()),
        Buffer(program.device.allocate(16).unwrap()),
    ];
    // Another input in the next run: the old address must be gone.
    for inputs in [inputs, [inputs[1], inputs[1]]] {
        program.run("one", 0, &inputs).unwrap();
        let words = &program.stages["one"].parts[0].commands;
        let mut expected = [0, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77];
        expected[1..3].copy_from_slice(&split(base(&program, 6) + 16));
        expected[4..6].copy_from_slice(&split(base(&program, inputs[1].0) + 8));
        expected[6..8].copy_from_slice(&split(base(&program, 5) + 32));
        assert_eq!(words[..], expected);
        let mut arguments = [7; 64];
        for (at, address) in [
            (0, base(&program, 0) + 4),
            (8, base(&program, inputs[0].0)),
            (16, base(&program, 7) + 64),
            (32, base(&program, 1)),
        ] {
            arguments[at..at + 8].copy_from_slice(&address.to_le_bytes());
        }
        assert_eq!(program.device.read(5, 0, 64).unwrap(), arguments);
    }
    assert_eq!(program.stage("one").unwrap().outputs, [Buffer(1)]);
}

#[test]
fn a_run_needs_all_inputs_in_full_size() {
    let mut program = program(&file(&[], &[])).unwrap();
    let small = Buffer(program.device.allocate(8).unwrap());
    assert!(program.run("one", 0, &[small]).is_err());
    assert!(program.run("one", 0, &[small, small]).is_err());
    let large = Buffer(program.device.allocate(16).unwrap());
    assert!(program.run("two", 0, &[small, large]).is_err());
    assert!(program.run("one", 1, &[small, large]).is_err());
    program.run("one", 0, &[small, large]).unwrap();
}

#[test]
fn damaged_files_are_refused() {
    let good = file(&[], &[]);
    assert!(Recording::parse(&good).is_ok());
    for bad in [
        &good[1..],
        &good[..12],
        &good[..40],
        &good[..good.len() - 3],
    ] {
        assert!(Recording::parse(bad).is_err());
    }
    let text = String::from_utf8_lossy(&good);
    let at = text.find("sha256\":\"").unwrap() + 9;
    let mut other = good.clone();
    other[at] = if other[at] == b'0' { b'1' } else { b'0' };
    assert!(matches!(Recording::parse(&other), Err(Error::Checksum(_))));
}

#[test]
fn addresses_outside_are_refused() {
    for command in [
        (28, 4, 0, 0),   // half of it behind the commands
        (2, 4, 0, 0),    // not a word
        (0, 6, 2, 0),    // no such buffer
        (0, 6, 0, 16),   // behind the buffer
        (0, 7, 2, 0),    // no such input
        (0, 7, 0, 8),    // behind the input
        (0, 3, 0, 64),   // behind the arguments
        (0, 5, 0, 4096), // behind the scratch
        (0, 9, 0, 0),    // no such target
    ] {
        assert!(program(&file(&[command], &[])).is_err(), "{command:?}");
    }
}

/// The file that comes with the code: all its parts load and run.
#[test]
fn the_official_programs_load() {
    let path = Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../../../openpilot/selfdrive/modeld/parallax/reality/view.bin");
    let recording = Recording::load(&path).unwrap();
    let driver = HostDriver::default();
    let submitted = driver.submitted.clone();
    let mut program = Program::new(&recording, driver).unwrap();
    let shape: Vec<_> = program
        .stages
        .iter()
        .map(|(name, stage)| (name.clone(), stage.inputs.clone(), stage.parts.len()))
        .collect();
    assert_eq!(
        (shape.len(), shape.iter().map(|s| s.2).sum::<usize>()),
        (25, 57)
    );
    for (name, inputs, parts) in shape {
        let inputs: Vec<_> = inputs
            .iter()
            .map(|&bytes| Buffer(program.device.allocate(bytes).unwrap()))
            .collect();
        for part in 0..parts {
            program.run(&name, part, &inputs).unwrap();
        }
    }
    assert_eq!(submitted.borrow().len(), 57);
}
