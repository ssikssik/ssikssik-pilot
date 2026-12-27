//! Screen 8 display filters, advanced once per frame even on a scene cache hit.
//! Only simple scalar values cross the ABI. Neither a camera frame nor a pointer is retained.
use super::{cluster_path_v1, Pair, Point};
extern "C" {
    fn exp(v: f64) -> f64;
}
const STOP: f64 = 0.18;
const GAP: f64 = 0.4;
const HOLD: f64 = 2.0;
const CONFIRM: f64 = 0.65;

// Order matches the packed doubles in cluster_road.SurroundFrame.
// Negative total = no CAN sample. NaN = missing measurement.
#[repr(C)]
#[derive(Clone, Copy)]
pub struct Input {
    now: f64,
    speed: f64,
    width: f64,
    left: f64,
    right: f64,
    extra_left: f64,
    extra_right: f64,
    centerline: f64,
    direction: f64,
    offset: f64,
    changing: f64,
    change_direction: f64,
    angle: f64,
    total: f64,
    current: f64,
    estimated: f64,
    lamps: f64,
    context_changed: f64,
    layout: f64,
    camera: f64,
    cross_speed: f64,
    path_width: f64,
    taper: f64,
    height: f64,
}

const NEVER: f64 = f64::NEG_INFINITY;

#[derive(Clone, Copy)]
struct Hint {
    shown: i32,
    total: i32,
    pending: i32,
    approach: i32,
    crossed: i32,
    extra: i32,
    checking: i32,
    last: f64,
    seen: f64,
    since: f64,
    near: f64,
    crossed_at: f64,
    checking_since: f64,
    supported: f64,
    changing_at: f64,
    wide: f64,
}
impl Hint {
    fn blank() -> Self {
        Self {
            shown: 0,
            total: 0,
            pending: 0,
            approach: 0,
            crossed: 0,
            extra: 0,
            checking: 0,
            last: NEVER,
            seen: NEVER,
            since: NEVER,
            near: NEVER,
            crossed_at: NEVER,
            checking_since: NEVER,
            supported: NEVER,
            changing_at: NEVER,
            wide: NEVER,
        }
    }
    fn update(&mut self, a: &Input, radar: &[[f64; 4]]) -> i32 {
        let Input {
            now: t,
            speed,
            width: w,
            left: l,
            right: r,
            extra_left: extra_l,
            extra_right: extra_r,
            centerline: center,
            direction: dir,
            offset,
            changing,
            change_direction: change_dir,
            angle,
            total,
            current: cur,
            estimated: est,
            ..
        } = *a;
        let (n, c, d) = (total as i32, cur as i32, dir as i32);
        if n == -1 {
            self.pending = 0;
            self.checking = 0;
            self.approach = 0;
            self.crossed = 0;
            return 0;
        }
        if !(1..15).contains(&n) {
            *self = Self::blank();
            return 0;
        }
        let valid = (1..=n).contains(&c);
        if valid && est == 0. {
            *self = Self::blank();
            self.shown = c;
            self.seen = t;
            self.last = t;
            self.total = n;
            return 0;
        }
        if self.total != n || !(0.0..=GAP).contains(&(t - self.last)) {
            *self = Self::blank()
        }
        self.last = t;
        self.total = n;
        let ok_width = (2.4..=4.6).contains(&w);
        if d == 0 || speed < 5. || !offset.is_finite() || !ok_width {
            self.approach = 0;
            self.crossed = 0;
        } else {
            if self.crossed != d || t - self.crossed_at > 1. {
                self.crossed = 0
            }
            if self.approach != d || t - self.near > 0.6 {
                self.approach = 0
            }
            let shift = dir * offset;
            if changing != 0. && change_dir == dir && shift <= -0.25 * w {
                self.approach = d;
                self.near = t
            } else if self.approach != 0 && shift >= 0.12 * w {
                self.crossed = d;
                self.crossed_at = t;
                self.approach = 0
            }
        }
        // A newly crossed lane needs both a confirmed crossing and a matching candidate.
        let hint = if valid {
            self.shown = c;
            self.pending = 0;
            self.seen = t;
            0
        } else if self.shown != 0 && (0.0..=STOP).contains(&speed) {
            self.pending = 0;
            self.seen = t;
            self.shown
        } else {
            let width = if ok_width { w } else { 3.5 };
            let (mut lo, mut hi) = (1 + extra_l as i32, n - extra_r as i32);
            if lo > hi {
                lo = 1;
                hi = n
            }
            let left = (0.0..=20.0).contains(&l);
            let right = (0.0..=20.0).contains(&r);
            let slots = match (left, right) {
                (true, true) if l + r >= 0.5 * width => (n - 1) as f64 * l / (l + r),
                (true, false) => l / width,
                (false, true) => (n - 1) as f64 - r / width,
                _ => f64::NAN,
            };
            let cand = if n == 1 || center != 0. {
                1
            } else if lo == hi {
                lo
            } else if !slots.is_finite() {
                0
            } else if (lo..=hi).contains(&self.shown) && (slots - (self.shown - 1) as f64).abs() < 0.7 {
                self.shown
            } else {
                (1 + ((slots + 0.5).max(0.) as i32)).clamp(lo, hi)
            };
            if cand == 0 {
                self.pending = 0;
                if t - self.seen > HOLD {
                    self.shown = 0
                }
            } else {
                self.seen = t;
                if cand != self.pending {
                    self.pending = cand;
                    self.since = t
                }
                let fast = self.crossed != 0 && cand == self.shown + self.crossed;
                if self.shown == 0
                    || t - self.since >= CONFIRM
                    || (fast && t - self.since.max(self.crossed_at) >= 0.15)
                {
                    if self.shown != cand {
                        self.crossed = 0
                    }
                    self.shown = cand
                }
            }
            self.shown
        };
        // Hold an extra turn pocket only when separate rows of moving traffic support it.
        let lane = self.shown;
        if self.extra != lane + 1 {
            self.extra = 0
        }
        if speed <= STOP {
            self.checking = 0;
        } else if !(2..=4).contains(&lane) || !ok_width || (self.extra == 0 && extra_l == 0.) || center != 0.
        {
            self.extra = 0;
            self.checking = 0;
        } else {
            if changing != 0. {
                self.changing_at = t
            }
            if !(l >= (lane as f64 - 1.25) * w && l <= 20.)
                || angle.abs() > 10.
                || t - self.changing_at < 0.35
            {
                self.checking = 0;
                if self.crossed != 0 || t - self.supported > HOLD + 0.35 {
                    self.extra = 0
                }
            } else {
                let (mut rows, mut far, mut near, mut end) = (0_i32, false, f64::INFINITY, 0_f64);
                for &[x, y, v, vy] in radar {
                    if !(0.0..=30.).contains(&x) || !v.is_finite() || v < 0. || vy.abs() >= a.cross_speed {
                        continue;
                    }
                    let side = -y / w;
                    if !(0.55..=lane as f64 + 0.45).contains(&side) {
                        continue;
                    }
                    let row = (side + 0.5) as i32;
                    if (side - row as f64).abs() > 0.45 {
                        continue;
                    }
                    if row == lane {
                        far = true
                    }
                    if v >= 3. {
                        rows |= 1 << (row - 1);
                        near = near.min(side);
                        end = end.max(side)
                    }
                }
                if self.extra > 0 && far {
                    self.supported = t
                }
                if l >= (lane as f64 - 0.5) * w {
                    self.wide = t
                }
                let queued = speed < 15. && t - self.wide <= CONFIRM;
                if t - self.supported > if queued { 2. * HOLD } else { HOLD } {
                    self.extra = 0
                }
                if extra_l != 0.
                    && rows == (1 << lane) - 1
                    && end - near >= lane as f64 - 1.25
                    && (lane < n || l >= (lane as f64 - 0.4) * w)
                {
                    if self.checking != lane {
                        self.checking = lane;
                        self.checking_since = t
                    } else if t - self.checking_since >= CONFIRM {
                        self.extra = lane + 1;
                        self.supported = t
                    }
                } else {
                    self.checking = 0
                }
            }
        }
        if self.extra != 0 {
            self.extra
        } else {
            hint
        }
    }
}
struct Lamp {
    last: f64,
    start: f64,
    end: f64,
    sides: f64,
}
impl Lamp {
    fn blank() -> Self {
        Self {
            last: NEVER,
            start: NEVER,
            end: NEVER,
            sides: 0.,
        }
    }
    fn tick(&mut self, t: f64, sides: f64) -> (f64, f64) {
        if !(0.0..=GAP).contains(&(t - self.last)) {
            *self = Self::blank()
        }
        self.last = t;
        if sides != 0. {
            if self.sides != sides || self.end != NEVER {
                self.sides = sides;
                self.start = t;
                self.end = NEVER
            }
        } else if self.start != NEVER && self.end == NEVER {
            self.end = t
        }
        if self.start == NEVER {
            return (0., 0.);
        }
        let age = t - self.start;
        let f = if self.end == NEVER {
            1.
        } else {
            (1. - (t - self.end) / 0.345).max(0.)
        };
        if f == 0. {
            *self = Self::blank();
            return (0., 0.);
        }
        let a = (age + 0.03) / 0.097;
        (
            age.min(0.46),
            f * f * (3. - 2. * f) * (1. - unsafe { exp(-a * a) }),
        )
    }
}
struct Hold {
    last: f64,
    since: f64,
    changed: f64,
    layout: f64,
    pending: f64,
}
impl Hold {
    fn blank() -> Self {
        Self {
            last: NEVER,
            since: NEVER,
            changed: NEVER,
            layout: NEVER,
            pending: NEVER,
        }
    }
    fn tick(&mut self, a: &Input) -> f64 {
        let (t, layout) = (a.now, a.layout);
        if !(0.0..=STOP).contains(&a.speed) || a.changing != 0. {
            *self = Self::blank();
            return 0.;
        }
        if a.context_changed != 0. || !(0.0..=GAP).contains(&(t - self.last)) {
            *self = Self::blank();
            self.since = t;
        }
        self.last = t;
        if t - self.since < 0.35 {
            return 0.;
        }
        // 0 = live, 1 = retain, 2 = snapshot. A new layout must persist.
        if self.layout != NEVER {
            if layout == self.layout {
                self.pending = NEVER;
                return 1.;
            }
            if layout != self.pending {
                self.pending = layout;
                self.changed = t
            }
            if t - self.changed < 0.60 {
                return 1.;
            }
        }
        self.layout = layout;
        self.pending = NEVER;
        2.
    }
}

#[repr(C)]
pub struct State {
    lane: Hint,
    signal: Lamp,
    lines: Hold,
}

#[no_mangle]
pub extern "C" fn cluster_frame_size_v1() -> usize {
    core::mem::size_of::<State>()
}

/// Update the HUD and optionally run the regular road path packer in one call.
/// The path can independently ask for the reference implementation (-1).
/// # Safety
/// State is caller-owned, 8-byte aligned storage of cluster_frame_size_v1() bytes.
/// Set reset on its first use. Input, radar, result (five doubles), state and
/// optional path buffers must be disjoint. Path buffers follow cluster_path_v1.
#[no_mangle]
pub unsafe extern "C" fn cluster_frame_v1(
    state: *mut State,
    reset: u32,
    input: *const Input,
    radar: *const [f64; 4],
    count: usize,
    result: *mut [f64; 5],
    path: *const Point,
    n: usize,
    output: *mut Pair,
    capacity: usize,
) -> i32 {
    if state.is_null() || input.is_null() || result.is_null() || radar.is_null() || count > 512 {
        return -2;
    }
    let a = unsafe { &*input };
    if !a.now.is_finite() {
        return -2;
    }
    if reset != 0 {
        unsafe {
            state.write(State {
                lane: Hint::blank(),
                signal: Lamp::blank(),
                lines: Hold::blank(),
            })
        }
    }
    let p = unsafe { &mut *state };
    if a.camera != 0. {
        p.lane = Hint::blank();
        p.lines = Hold::blank();
    }
    let hint = p
        .lane
        .update(a, unsafe { core::slice::from_raw_parts(radar, count) });
    let hold = if a.camera != 0. { 0. } else { p.lines.tick(a) };
    let (age, level) = p.signal.tick(a.now, a.lamps);
    unsafe {
        result.write([hint as f64, hold, p.signal.sides, age, level]);
    }
    if n == 0 {
        return 0;
    }
    unsafe { cluster_path_v1(path, n, output, capacity, a.path_width, a.taper, a.height) }
}
