//! Screen 9 road users. Two caller-owned buffers live for exactly two frames.
//! No object is emitted unless the current sensor scene contains it.
use core::f64::consts::{PI, TAU};
use core::slice;

extern "C" {
    fn exp(value: f64) -> f64;
    fn atan2(y: f64, x: f64) -> f64;
    fn sin(value: f64) -> f64;
    fn cos(value: f64) -> f64;
}

const MAX: usize = 128;
const GAP: f64 = 0.30;
const HOLD: f64 = 0.60;
const CORNER: i32 = 1;
const CAR: i32 = 1;
const TRUCK: i32 = 2;
const KEYED: i32 = 1;
const LEAD: i32 = 2;
const MOVED: i32 = 4;

// Matches _ROW in cluster_surround_motion. NaN denotes unavailable speed.
// prev is an exact (source, track id or label) lookup in the previous buffer.
#[derive(Clone, Copy)]
#[repr(C)]
pub struct Row {
    x: f64,
    y: f64,
    fx: f64,
    fy: f64,
    kind: i32,
    flags: i32,
    distance: f64,
    speed: f64,
    length: f64,
    nominal: f64,
    since: f64,
    prev: i32,
    radar: i32,
    candidate: i32,
    borrowed: i32,
}

const _: () = assert!(core::mem::size_of::<Row>() == 96);

impl Row {
    fn valid(&self) -> bool {
        self.x.is_finite()
            && self.y.is_finite()
            && self.fx.is_finite()
            && self.fy.is_finite()
            && self.distance.is_finite()
            && !self.speed.is_infinite()
            && self.length.is_finite()
            && self.nominal.is_finite()
            && self.since.is_finite()
    }

    fn speed(&self) -> f64 {
        if self.speed.is_nan() {
            0.0
        } else {
            self.speed
        }
    }

    // Use measured range rather than a projected centre, which changes with vehicle length.
    fn close(&self, old: &Self, dt: f64, handover: bool) -> bool {
        let dx = (self.x - old.x).abs();
        let dr = (self.distance - (old.distance + old.speed() * dt)).abs();
        if !handover {
            return dx < 1.4 && dr < 3.0_f64.max(0.10 * self.distance.abs());
        }
        self.radar == old.radar
            && (self.kind == 0 || old.kind == 0 || self.kind == old.kind)
            && (self.speed - old.speed).abs() <= 3.0
            && dx < 0.65
            && dr < 1.5
            && self.distance * old.distance > 0.0
    }

    fn shape(&mut self, old: &Self, now: f64) {
        if self.kind == 0 {
            // Never borrow twice without a positive classification in between.
            self.borrowed = i32::from(self.prev < 0 || old.borrowed != 0);
            if self.radar != 0 || self.flags & KEYED != 0 {
                self.kind = old.kind;
                self.nominal = old.nominal;
            }
        } else if matches!((self.kind, old.kind), (CAR, TRUCK) | (TRUCK, CAR)) {
            self.since = if self.kind == old.candidate {
                old.since
            } else {
                now
            };
            if now - self.since < HOLD - 1e-6 {
                self.candidate = self.kind;
                self.kind = old.kind;
                self.nominal = old.nominal;
            }
        }
    }

    fn length(&self) -> f64 {
        if self.nominal > 0.0 {
            self.nominal
        } else {
            self.length
        }
    }

    fn smooth(&mut self, old: &Self, frame: &Frame) {
        let raw = self.length();
        self.shape(old, frame.now);
        let delta = (self.length() - raw) * 0.5;
        if self.radar == CORNER && frame.surround {
            self.x += delta * self.fx;
            self.y += delta * self.fy;
        } else if self.distance > 0.0 && self.flags & LEAD != 0 {
            self.y += delta;
        }

        // Advance by actual speed before filtering only the residual. Use the same
        // projection in both camera modes as cluster_scene.render_scene_forward_m.
        let project = |d: f64| frame.origin + d * frame.scale;
        let travel = project(old.distance + self.speed() * frame.dt) - project(old.distance);
        self.y += (old.y + travel - self.y).clamp(-0.35, 0.35) * frame.y_keep;
        self.x += (old.x - self.x).clamp(-0.18, 0.18) * frame.x_keep;
        let (mut heading, prior) = unsafe { (atan2(self.fx, self.fy), atan2(old.fx, old.fy)) };
        let mut turn = prior - heading;
        if turn > PI {
            turn -= TAU;
        } else if turn < -PI {
            turn += TAU;
        }
        if turn.abs() < PI / 3.0 {
            heading += turn * frame.heading_keep;
        }
        (self.fx, self.fy) = unsafe { (sin(heading), cos(heading)) };
        self.flags |= MOVED;
    }
}

struct Frame {
    dt: f64,
    now: f64,
    origin: f64,
    scale: f64,
    surround: bool,
    x_keep: f64,
    y_keep: f64,
    heading_keep: f64,
}

fn update(previous: &[Row], current: &mut [Row], frame: &Frame) {
    // Reserve all visible identities before testing one-to-one sensor ID changes.
    let mut reserved = [false; MAX];
    for row in current.iter() {
        if row.prev >= 0 {
            reserved[row.prev as usize] = true;
        }
    }
    let mut claims = [0usize; MAX];
    let mut transfers = [None; MAX];
    for (i, row) in current.iter().enumerate() {
        if row.prev >= 0 || row.radar == 0 {
            continue;
        }
        let mut matches = 0;
        for (j, old) in previous.iter().enumerate() {
            if !reserved[j] && old.borrowed == 0 && row.close(old, frame.dt, true) {
                claims[j] += 1;
                matches += 1;
                transfers[i] = Some(j);
            }
        }
        if matches != 1 {
            transfers[i] = None;
        }
    }
    for (i, row) in current.iter_mut().enumerate() {
        let old = if row.prev >= 0 {
            &previous[row.prev as usize]
        } else if let Some(j) = transfers[i].filter(|&j| claims[j] == 1) {
            &previous[j]
        } else {
            continue;
        };
        if row.close(old, frame.dt, false) {
            row.smooth(old, frame);
        }
    }
}

/// # Safety
/// Both aligned, non-overlapping row arrays must span their stated counts.
/// Pointers are used only during this call. The output is written in place.
#[no_mangle]
pub unsafe extern "C" fn cluster9_motion_v1(
    old: *const Row,
    old_count: usize,
    rows: *mut Row,
    count: usize,
    now: f64,
    dt: f64,
    origin: f64,
    scale: f64,
    surround: i32,
) -> i32 {
    if old.is_null()
        || rows.is_null()
        || old_count > MAX
        || count > MAX
        || !now.is_finite()
        || !dt.is_finite()
        || !scale.is_finite()
        || scale <= 0.0
        || !origin.is_finite()
    {
        return 0;
    }
    let previous = unsafe { slice::from_raw_parts(old, old_count) };
    let current = unsafe { slice::from_raw_parts_mut(rows, count) };
    if current
        .iter()
        .any(|r| r.prev < -1 || r.prev >= old_count as i32 || !r.valid())
        || previous.iter().any(|r| !r.valid())
    {
        return 0;
    }
    if dt > 0.0 && dt <= GAP && old_count != 0 && count != 0 {
        let frame = Frame {
            now,
            dt,
            origin,
            scale,
            surround: surround != 0,
            x_keep: unsafe { exp(-dt / 0.28) },
            y_keep: unsafe { exp(-dt / 0.16) },
            heading_keep: unsafe { exp(-dt / 0.35) },
        };
        update(previous, current, &frame);
    }
    1
}
