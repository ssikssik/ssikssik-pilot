//! The same made-up drive through the official View and through this one: each
//! stage must get the same. `tools/reality_view/record_reference.py` wrote it.
use openpilot_reality_view::{
    pose::swung,
    view::{Chip, Fault, View},
};
use serde_json::Value;
use std::collections::HashMap;

/// (name of a stage's result, or none; what was written into it)
#[derive(Default)]
struct Memory {
    result: Option<String>,
    bytes: usize,
    written: Option<Vec<u8>>,
}
enum Event {
    Run(String, Vec<(usize, Option<Vec<u8>>)>),
    Copy(usize, usize),
}
#[derive(Default)]
struct Paper {
    memory: Vec<Memory>,
    results: HashMap<String, Vec<usize>>,
    sizes: HashMap<String, Vec<usize>>,
    events: Vec<Event>,
    picture: Vec<u8>,
}
impl Chip for Paper {
    type Buffer = usize;
    type Error = Fault;
    fn parts(&self, _: &str) -> Result<usize, Fault> {
        Ok(1)
    }
    fn outputs(&self, stage: &str) -> Result<Vec<usize>, Fault> {
        Ok(self.results[stage].clone())
    }
    fn allocate(&mut self, bytes: usize) -> Result<usize, Fault> {
        self.memory.push(Memory {
            bytes,
            ..Memory::default()
        });
        Ok(self.memory.len() - 1)
    }
    fn write(&mut self, buffer: usize, bytes: &[u8]) -> Result<(), Fault> {
        assert_eq!(self.memory[buffer].bytes, bytes.len());
        self.memory[buffer].written = Some(bytes.to_vec());
        Ok(())
    }
    fn read(&self, _: usize, bytes: usize) -> Result<&[u8], Fault> {
        Ok(&self.picture[..bytes])
    }
    fn clear(&mut self, buffer: usize, bytes: usize) -> Result<(), Fault> {
        assert_eq!(self.memory[buffer].bytes, bytes);
        Ok(())
    }
    fn copy(&mut self, from: usize, to: usize, bytes: usize) -> Result<(), Fault> {
        assert_eq!(
            (self.memory[from].bytes, self.memory[to].bytes),
            (bytes, bytes)
        );
        self.events.push(Event::Copy(from, to));
        Ok(())
    }
    fn run(&mut self, stage: &str, _: usize, inputs: &[usize]) -> Result<(), Fault> {
        let sizes: Vec<_> = inputs.iter().map(|&i| self.memory[i].bytes).collect();
        assert_eq!(self.sizes[stage], sizes, "{stage}");
        let inputs = inputs
            .iter()
            .map(|&i| (i, self.memory[i].written.clone()))
            .collect();
        self.events.push(Event::Run(stage.into(), inputs));
        Ok(())
    }
}

/// Of the file that comes with the code: what it says about itself.
fn head() -> Value {
    let path = concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../../openpilot/selfdrive/modeld/parallax/reality/view.bin"
    );
    let file = std::fs::read(path).unwrap();
    let length = u64::from_le_bytes(file[8..16].try_into().unwrap()) as usize;
    serde_json::from_slice(&file[16..16 + length]).unwrap()
}

fn close(ours: f64, theirs: f64, tolerance: f64) -> bool {
    (ours - theirs).abs() <= tolerance * theirs.abs().max(1.)
}
fn same(bytes: &[u8], told: &Value, place: &str) {
    let words = bytes.as_chunks::<4>().0;
    let ours: Vec<f64> = if told["whole"].as_bool().unwrap() {
        words
            .iter()
            .map(|w| i32::from_le_bytes(*w).into())
            .collect()
    } else {
        words
            .iter()
            .map(|w| f32::from_le_bytes(*w).into())
            .collect()
    };
    assert_eq!(ours.len() as u64, told["n"].as_u64().unwrap(), "{place}");
    let some = told["some"].as_array().unwrap();
    for (i, theirs) in some.iter().enumerate() {
        let at = i as f64 * (ours.len() - 1) as f64 / (some.len() - 1).max(1) as f64;
        // The place as numpy rounds it, which may be one off.
        let at = [at.floor() as usize, (at - 1e-9).max(0.) as usize];
        let theirs = theirs.as_f64().unwrap();
        assert!(
            at.iter().any(|&at| close(ours[at], theirs, 2e-6)),
            "{place} [{i}]: {} {theirs}",
            ours[at[0]]
        );
    }
    let sum: f64 = ours.iter().sum();
    let squares: f64 = ours.iter().map(|x| x * x).sum();
    let scale = squares.max(1.);
    let off = [
        sum - told["sum"].as_f64().unwrap(),
        squares - told["squares"].as_f64().unwrap(),
    ];
    assert!(
        off.iter().all(|x| x.abs() < 2e-6 * scale),
        "{place}: {off:?} of {scale}"
    );
}

#[test]
fn every_stage_gets_what_the_official_view_gives_it() {
    let head = head();
    let mut paper = Paper {
        picture: vec![0; 172 * 384 * 4],
        ..Paper::default()
    };
    for (name, stage) in head["stages"].as_object().unwrap() {
        let numbers =
            |key: &str| -> Vec<usize> { serde_json::from_value(stage[key].clone()).unwrap() };
        paper.sizes.insert(name.clone(), numbers("inputs"));
        let results = numbers("outputs")
            .into_iter()
            .enumerate()
            .map(|(i, buffer)| {
                paper.memory.push(Memory {
                    result: Some(format!("{name}.{i}")),
                    bytes: head["buffers"][buffer]["bytes"].as_u64().unwrap() as usize,
                    written: None,
                });
                paper.memory.len() - 1
            })
            .collect();
        paper.results.insert(name.clone(), results);
    }
    let mut view = View::new(paper, &head["conf"]).unwrap();
    assert_eq!(view.size(), (172, 384));
    let actions: Vec<Value> = serde_json::from_str(include_str!("reference.json")).unwrap();
    // The official names of what stays on the chip, and ours.
    let mut names: HashMap<String, usize> = HashMap::new();
    let mut known = |name: &str, buffer: usize, memory: &[Memory], place: &str| {
        if let Some(result) = &memory[buffer].result {
            assert_eq!(result, name, "{place}");
        } else {
            assert_eq!(
                *names.entry(name.into()).or_insert(buffer),
                buffer,
                "{place} {name}"
            );
        }
    };
    let mut runs = 0;
    for (number, action) in actions.iter().enumerate() {
        let with: Vec<f64> = serde_json::from_value(action["with"].clone()).unwrap();
        match action["do"].as_str().unwrap() {
            "calibrate" => view.calibrate(with.try_into().unwrap()).unwrap(),
            "go" => view.go(with.try_into().unwrap()),
            "look" => {
                let fill = |x: f64, n: usize| (x as f32).to_le_bytes().repeat(n);
                view.look(&fill(with[0], 128 * 24), &fill(-with[0], 32 * 512))
                    .unwrap();
            }
            "look_on" => assert_eq!(view.look_on().unwrap(), with[0] != 0.),
            "draw" => {
                let (eye, at) = swung(with[0], with[1]);
                let three = |i: usize| [with[i], with[i + 1], with[i + 2]];
                view.draw(eye, at, three(2), three(5)).unwrap();
            }
            other => panic!("{other}"),
        }
        let ours = std::mem::take(&mut view.chip.events);
        let theirs = action["events"].as_array().unwrap();
        assert_eq!(
            ours.len(),
            theirs.len(),
            "action {number}: {}",
            action["do"]
        );
        for (ours, theirs) in ours.iter().zip(theirs) {
            let place = format!("action {number} {} {}", theirs[0], theirs[1]);
            match ours {
                Event::Copy(from, to) => {
                    assert_eq!(theirs[0], "copy", "{place}");
                    known(
                        theirs[1].as_str().unwrap(),
                        *from,
                        &view.chip.memory,
                        &place,
                    );
                    known(theirs[2].as_str().unwrap(), *to, &view.chip.memory, &place);
                }
                Event::Run(stage, inputs) => {
                    assert_eq!(
                        (&theirs[0], &theirs[1]),
                        (&"run".into(), &stage.as_str().into())
                    );
                    let theirs = theirs[2].as_array().unwrap();
                    assert_eq!(inputs.len(), theirs.len(), "{place}");
                    for (i, ((buffer, written), theirs)) in inputs.iter().zip(theirs).enumerate() {
                        let place = format!("{place} input {i}");
                        match (theirs.as_str(), written) {
                            (Some(name), None) => known(name, *buffer, &view.chip.memory, &place),
                            (None, Some(bytes)) => same(bytes, theirs, &place),
                            _ => panic!("{place}: another kind of input"),
                        }
                    }
                    runs += 1;
                }
            }
        }
    }
    assert!(runs > 250, "{runs}");
}
