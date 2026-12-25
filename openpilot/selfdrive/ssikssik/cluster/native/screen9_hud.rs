//! Lane card and fixed assist icons for screen 9. The shared font engine draws labels.
#[derive(Clone, Copy)]
#[repr(C)]
struct Point(f32, f32);

#[derive(Clone, Copy)]
#[repr(C)]
struct Rect(f32, f32, f32, f32);

#[derive(Clone, Copy)]
#[repr(C)]
struct Ink(u8, u8, u8, u8);

impl Ink {
    fn alpha(self, a: u8) -> Self {
        Self(self.0, self.1, self.2, a)
    }
}

// Layout matches _Canvas in cluster_screen9.py. No raylib symbols are linked at startup.
#[repr(C)]
pub struct Canvas {
    triangle: extern "C" fn(Point, Point, Point, Ink),
    line: extern "C" fn(Point, Point, f32, Ink),
    rounded: extern "C" fn(Rect, f32, i32, Ink),
    ring: extern "C" fn(Point, f32, f32, f32, f32, i32, Ink),
    circle: extern "C" fn(Point, f32, Ink),
    gradient: extern "C" fn(Rect, Ink, Ink, Ink, Ink),
    solid: extern "C" fn(i32, i32, i32, i32, Ink),
}

fn point(x: f64, y: f64) -> Point {
    Point(x as f32, y as f32)
}

impl Canvas {
    fn assist(&self, x: f64, steering: bool, active: i32, dark: bool, muted: Ink) {
        let ink = match (active, dark) {
            (1, true) => Ink(111, 220, 232, 255),
            (1, false) => Ink(0, 87, 102, 255),
            (0, true) => Ink(108, 125, 143, 255),
            (0, false) => Ink(119, 133, 147, 255),
            _ => {
                (self.rounded)(Rect((x - 10.) as f32, 56., 20., 4.), 1., 12, muted);
                return;
            }
        };
        let center = point(x, 58.);
        if steering {
            (self.ring)(center, 14., 17., 0., 360., 36, ink);
            (self.line)(point(x - 15., 55.), point(x + 15., 55.), 3., ink);
            (self.line)(center, point(x, 73.), 4., ink);
            (self.circle)(center, 5., ink);
        } else {
            (self.ring)(center, 14., 17., 145., 395., 32, ink);
            (self.line)(point(x - 13., 67.), point(x + 13., 67.), 3., ink);
            (self.line)(center, point(x + 8., 49.), 3., ink);
            (self.circle)(center, 4., ink);
        }
    }

    fn lanes(&self, count: i32, current: i32, dark: bool, muted: Ink) {
        let (panel, accent, base, glass) = if dark {
            (
                Ink(8, 12, 18, 218),
                Ink(89, 229, 204, 255),
                Ink(192, 217, 237, 35),
                Ink(18, 56, 62, 255),
            )
        } else {
            (
                Ink(240, 244, 248, 218),
                Ink(0, 106, 94, 255),
                Ink(45, 71, 91, 35),
                Ink(217, 250, 246, 255),
            )
        };
        (self.rounded)(Rect(382., 295., 246., 115.), 0.27, 8, panel);
        let pitch = (216. / count as f64).min(59.);
        let half = count as f64 * 0.5;
        let at = |j: i32, depth: f64| {
            let offset = (j as f64 - half) * pitch;
            point(505. + offset * (0.78 + 0.22 * depth), 345. + 49. * depth)
        };
        for j in 1..=count {
            let (a, b, c, d) = (at(j - 1, 0.), at(j - 1, 1.), at(j, 1.), at(j, 0.));
            let ink = if j == current {
                accent.alpha(if dark { 85 } else { 60 })
            } else {
                base
            };
            (self.triangle)(a, b, c, ink);
            (self.triangle)(a, c, d, ink);
            if j == current {
                (self.line)(b, c, 3., accent);
                let x = 505. + (j as f64 - 0.5 - half) * pitch * (0.78 + 0.22 * 0.52);
                let y = 345. + 49. * 0.52;
                let w = (pitch * 0.55).min(17.);
                (self.rounded)(
                    Rect((x - w * 0.5) as f32, (y - 16.) as f32, w as f32, 32.),
                    0.55,
                    12,
                    accent,
                );
                for (dy, h) in [(-10., 6.), (6., 4.)] {
                    (self.rounded)(
                        Rect((x - w * 0.37) as f32, (y + dy) as f32, (w * 0.74) as f32, h),
                        2. / h,
                        12,
                        glass,
                    );
                }
            }
        }
        let line = muted.alpha(190);
        for j in 0..=count {
            if j == 0 || j == count {
                (self.line)(at(j, 0.), at(j, 1.), 2., line);
            } else {
                for t in [0.04, 0.40, 0.76] {
                    (self.line)(at(j, t), at(j, t + 0.20), 1.7, line);
                }
            }
        }
    }
}

fn lane_hint(total: i32, current: i32, estimated: bool, hint: i32) -> i32 {
    let candidate = if estimated && hint == 0 {
        current
    } else {
        hint
    };
    if !(1..=14).contains(&total)
        || (current != 0 && !estimated)
        || !(1..=14.min(total + 1)).contains(&candidate)
    {
        0
    } else {
        candidate
    }
}

/// Draw the non-text parts of the card and both icons. Returns the displayed
/// estimate or zero for the reported lane. A negative result requests fallback.
/// # Safety
/// The caller supplies the complete callback table for the active render thread.
#[no_mangle]
pub unsafe extern "C" fn cluster9_hud_v1(
    canvas: *const Canvas,
    dark: bool,
    total: i32,
    current: i32,
    estimated: bool,
    hint: i32,
    speed: i32,
    steering: i32,
    speed_x: f64,
    steering_x: f64,
) -> i32 {
    if canvas.is_null() || !speed_x.is_finite() || !steering_x.is_finite() {
        return -1;
    }
    let canvas = unsafe { &*canvas };
    let muted = if dark {
        Ink(187, 202, 216, 255)
    } else {
        Ink(55, 60, 64, 255)
    };
    let hint = lane_hint(total, current, estimated, hint);
    if (1..=14).contains(&total) {
        canvas.lanes(
            total.max(hint),
            if hint == 0 { current } else { hint },
            dark,
            muted,
        );
    }
    canvas.assist(speed_x, false, speed, dark, muted);
    canvas.assist(steering_x, true, steering, dark, muted);
    hint
}

/// Emit the mirrored blind-spot glow in raylib's TL, BL, BR, TR order.
/// # Safety
/// Same active render thread and callback table as cluster9_hud_v1.
#[no_mangle]
pub unsafe extern "C" fn cluster9_glow_v1(canvas: *const Canvas, right: bool, level: f64) -> i32 {
    if canvas.is_null() || !(0.0..=1.0).contains(&level) {
        return 0;
    }
    let canvas = unsafe { &*canvas };
    let alpha = |value: f64| {
        let x = value * level;
        let low = x as u8;
        low + u8::from(x - low as f64 > 0.5 || (x - low as f64 == 0.5 && low % 2 == 1))
    };
    let ink = |v| Ink(255, 49, 43, alpha(v));
    let quad = |x: f32, end: f32, y: f32, bottom: f32, [a, b, c, d]: [f64; 4]| {
        let rect = Rect(if right { 1920. - end } else { x }, y, end - x, bottom - y);
        if right {
            (canvas.gradient)(rect, ink(d), ink(c), ink(b), ink(a));
        } else {
            (canvas.gradient)(rect, ink(a), ink(b), ink(c), ink(d));
        }
    };
    let vertical = [
        (0., 180.),
        (16., 160.),
        (34., 111.),
        (54., 59.),
        (82., 29.),
        (120., 10.),
        (192., 0.),
    ];
    for &[(x, a), (end, b)] in vertical.array_windows() {
        quad(x, end, 0., 480., [a, a, b, b]);
    }
    let reach = [(0., 1.), (90., 0.91), (250., 0.30), (370., 0.)];
    let depth = [
        (0., 166.),
        (10., 142.),
        (23., 79.),
        (38., 34.),
        (62., 11.),
        (102., 0.),
    ];
    for &[(x, a), (end, b)] in reach.array_windows() {
        for &[(y, u), (bottom, v)] in depth.array_windows() {
            quad(x, end, y, bottom, [a * u, a * v, b * v, b * u]);
            quad(
                x,
                end,
                480. - bottom,
                480. - y,
                [a * v, a * u, b * u, b * v],
            );
        }
    }
    (canvas.solid)(
        if right { 1914 } else { 0 },
        0,
        6,
        480,
        Ink(255, 81, 71, alpha(245.)),
    );
    1
}
