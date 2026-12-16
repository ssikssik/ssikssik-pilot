//! Outgoing synthetic signal-stop object drawn as a cone, never as a real car
//! (source `selfdrive/ui/stop_object.py`, called after the ssikssik overlays).
use super::{
    input::Input,
    math::{float, index, integer},
    points::{ModelPoint, SamplePoint},
    projection::Projection,
    ModelRenderer,
};
use crate::{paint::color, Error};
use openpilot_messaging::state::Topic;
use openpilot_ui_framework::{
    draw::Draw,
    geometry::{Point, Rect},
};

/// `opendbc.car.hyundai.stop_object.STOP_OBJECT_DISTANCE` (metres).
pub const STOP_OBJECT_DISTANCE: f64 = 3.0;
const MAX_AGE: f64 = 0.2;
const TOPICS: [&str; 4] = ["carOutput", "carControl", "carState", "radarState"];

#[derive(Clone, Copy, Debug, Default)]
pub struct Freshness {
    pub seen: bool,
    pub alive: bool,
    pub valid: bool,
    pub receive_frame: i64,
    pub receive_time: f64,
    pub log_mono_time: u64,
}
impl From<&Topic> for Freshness {
    fn from(topic: &Topic) -> Self {
        Self {
            seen: topic.seen,
            alive: topic.alive,
            valid: topic.valid,
            receive_frame: topic.receive_frame,
            receive_time: topic.receive_time,
            log_mono_time: topic.log_mono_time,
        }
    }
}
impl Freshness {
    fn current(&self, now: f64, started_frame: i64) -> bool {
        #[allow(clippy::cast_precision_loss)]
        let published = self.log_mono_time as f64 * 1e-9;
        let fresh = |stamp: f64| stamp.is_finite() && (0.0..=MAX_AGE).contains(&(now - stamp));
        self.seen
            && self.alive
            && self.valid
            && self.receive_frame >= started_frame
            && fresh(self.receive_time)
            && fresh(published)
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub struct Signals {
    pub stop_object_active: bool,
    pub signal_stop_object: bool,
    pub enabled: bool,
    pub long_active: bool,
    pub can_valid: bool,
    pub can_timeout: bool,
    pub gas_pressed: bool,
    pub brake_pressed: bool,
    pub lead_one: bool,
    pub lead_two: bool,
}
impl Signals {
    fn read(input: &Input<'_>) -> Result<Self, Error> {
        Ok(Self {
            stop_object_active: input
                .output
                .get_actuators_output()?
                .get_stop_object_active(),
            signal_stop_object: input.control.get_hud_control()?.get_signal_stop_object(),
            enabled: input.control.get_enabled(),
            long_active: input.control.get_long_active(),
            can_valid: input.car.get_can_valid(),
            can_timeout: input.car.get_can_timeout(),
            gas_pressed: input.car.get_gas_pressed(),
            brake_pressed: input.car.get_brake_pressed(),
            lead_one: input.radar.get_lead_one()?.get_status(),
            lead_two: input.radar.get_lead_two()?.get_status(),
        })
    }
}

/// `stop_object_visible`: every source topic is current for this session and
/// at most 200 ms old (receipt and publication), and the final SCC interlocks
/// that applied the object still hold with no real lead.
pub fn visible(topics: &[Freshness; 4], signals: Signals, now: f64, started_frame: i64) -> bool {
    topics.iter().all(|topic| topic.current(now, started_frame))
        && signals.stop_object_active
        && signals.signal_stop_object
        && signals.enabled
        && signals.long_active
        && signals.can_valid
        && !signals.can_timeout
        && !(signals.gas_pressed || signals.brake_pressed)
        && !signals.lead_one
        && !signals.lead_two
}

/// Screen anchor of the fixed 3 m ground point on the model path. A point
/// outside the ordinary clip region keeps its projection for the bounded edge
/// marker, but nothing behind the camera is drawn.
pub fn anchor(projection: &Projection, path: &[ModelPoint], path_height: f64) -> Option<[f64; 2]> {
    let last = path.len().checked_sub(1)?;
    let point = path[index(path, STOP_OBJECT_DISTANCE).min(last)];
    let z = f64::from(point.0[2]) + path_height;
    let sample = SamplePoint([STOP_OBJECT_DISTANCE, 0.0, z]);
    let screen = match projection.point(sample) {
        Some(screen) => screen.0,
        None => {
            let projected = projection.raw_point(sample);
            if projected.iter().any(|value| !value.is_finite()) || projected[2] <= 1e-6 {
                return None;
            }
            [projected[0] / projected[2], projected[1] / projected[2]]
        }
    };
    screen
        .iter()
        .all(|value| value.is_finite())
        .then_some(screen)
}

#[derive(Clone, Debug, PartialEq)]
pub struct Cone {
    /// `draw_rectangle` integer base: x, y, width, height.
    pub base: [i32; 4],
    /// Orange body followed by the four white stripe triangles, each in the
    /// source's counter-clockwise screen order.
    pub body: [[f64; 2]; 3],
    pub stripes: [[[f64; 2]; 3]; 4],
}

/// Cone geometry at `point`, clamped inside `rect` so a close ground point
/// below the camera crop stays legible at the lower boundary.
pub fn cone(rect: Rect, point: [f64; 2]) -> Result<Cone, Error> {
    let [rx, ry, rw, rh] = [rect.x, rect.y, rect.width, rect.height].map(f64::from);
    let height = (rh * 0.20).min(110.0);
    let width = height * 0.7;
    let x = (rx + rw - width).min((rx + width).max(point[0]));
    let y = (ry + rh - 12.0).min((ry + height + 12.0).max(point[1]));
    let truncate = |value: f64| integer(value.trunc());
    let base = [
        truncate(x - width * 0.65)?,
        truncate(y - height * 0.08)?,
        truncate(width * 1.3)?,
        truncate(height * 0.12)?,
    ];
    let body = [[x, y - height], [x - width * 0.5, y], [x + width * 0.5, y]];
    let mut stripes = [[[0.0; 2]; 3]; 4];
    for (band, (top, bottom)) in [(0.38, 0.52), (0.69, 0.81)].into_iter().enumerate() {
        let (a, b) = (width * 0.5 * top, width * 0.5 * bottom);
        let (low, high) = (y - height + height * top, y - height + height * bottom);
        let (tl, bl) = ([x - a, low], [x - b, high]);
        let (tr, br) = ([x + a, low], [x + b, high]);
        stripes[band * 2] = [tl, bl, br];
        stripes[band * 2 + 1] = [tl, br, tr];
    }
    Ok(Cone {
        base,
        body,
        stripes,
    })
}

fn triangle(draw: &mut dyn Draw, vertices: [[f64; 2]; 3], ink: u32) -> Result<(), Error> {
    let points = vertices.map(|[x, y]| Point {
        x: float(x),
        y: float(y),
    });
    Ok(draw.triangle_strip(&points, ink)?)
}

pub fn paint(draw: &mut dyn Draw, cone: &Cone) -> Result<(), Error> {
    let [x, y, width, height] = cone.base.map(|value| value as f32);
    draw.rounded(
        Rect {
            x,
            y,
            width,
            height,
        },
        0.0,
        color(35, 35, 35, 240),
    )?;
    triangle(draw, cone.body, color(255, 135, 20, 240))?;
    for stripe in cone.stripes {
        triangle(draw, stripe, color(250, 250, 250, 240))?;
    }
    Ok(())
}

impl ModelRenderer {
    pub(super) fn draw_stop_object(
        &self,
        input: &Input<'_>,
        draw: &mut dyn Draw,
    ) -> Result<(), Error> {
        let mut topics = [Freshness::default(); 4];
        for (slot, name) in topics.iter_mut().zip(TOPICS) {
            *slot = input.messages.topic(name)?.into();
        }
        let now = (self.context.now_monotonic)();
        let started_frame = self.context.ui.borrow().started_frame;
        // Read message fields only after every source passed its freshness
        // and validity checks; an invalid message is skipped, not an error.
        if !topics.iter().all(|topic| topic.current(now, started_frame))
            || !visible(&topics, Signals::read(input)?, now, started_frame)
        {
            return Ok(());
        }
        let Some(point) = anchor(
            &self.common.projection,
            &self.common.path.raw,
            self.common.path_height,
        ) else {
            return Ok(());
        };
        paint(draw, &cone(self.widget.rect, point)?)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn fresh() -> [Freshness; 4] {
        [Freshness {
            seen: true,
            alive: true,
            valid: true,
            receive_frame: 10,
            receive_time: 99.9,
            log_mono_time: 99_900_000_000,
        }; 4]
    }
    fn active() -> Signals {
        Signals {
            stop_object_active: true,
            signal_stop_object: true,
            enabled: true,
            long_active: true,
            can_valid: true,
            ..Signals::default()
        }
    }

    #[test]
    fn visibility_requires_current_topics_and_final_interlocks() {
        assert!(visible(&fresh(), active(), 100.0, 10));
        // Within the 200 ms bound; a future stamp is rejected.
        let mut topics = fresh();
        topics[1].receive_time = 99.85;
        assert!(visible(&topics, active(), 100.0, 10));
        topics[1].receive_time = 100.1;
        assert!(!visible(&topics, active(), 100.0, 10));
        for index in 0..4 {
            let mut topics = fresh();
            topics[index].receive_time = 99.79;
            assert!(!visible(&topics, active(), 100.0, 10));
            let mut topics = fresh();
            topics[index].log_mono_time = 0;
            assert!(!visible(&topics, active(), 100.0, 10));
            let mut topics = fresh();
            topics[index].alive = false;
            assert!(!visible(&topics, active(), 100.0, 10));
            let mut topics = fresh();
            topics[index].receive_frame = 9;
            assert!(!visible(&topics, active(), 100.0, 10));
        }
        let blocked: [fn(&mut Signals); 9] = [
            |s| s.stop_object_active = false,
            |s| s.signal_stop_object = false,
            |s| s.enabled = false,
            |s| s.long_active = false,
            |s| s.can_valid = false,
            |s| s.can_timeout = true,
            |s| s.gas_pressed = true,
            |s| s.brake_pressed = true,
            |s| s.lead_two = true,
        ];
        for block in blocked {
            let mut signals = active();
            block(&mut signals);
            assert!(!visible(&fresh(), signals, 100.0, 10));
        }
        let mut signals = active();
        signals.lead_one = true;
        assert!(!visible(&fresh(), signals, 100.0, 10));
    }

    fn close(actual: [f64; 2], expected: [f64; 2]) {
        for (a, e) in actual.iter().zip(expected) {
            assert!((a - e).abs() < 1e-9, "{actual:?} != {expected:?}");
        }
    }

    #[test]
    fn cone_matches_source_geometry_and_clamps() {
        // Expected values from the Python draw_stop_object arithmetic.
        let cone_big = cone(
            Rect {
                x: 0.,
                y: 0.,
                width: 2160.,
                height: 1080.,
            },
            [1000., 2000.],
        )
        .unwrap();
        assert_eq!(cone_big.base, [949, 1059, 100, 13]);
        for (actual, expected) in
            cone_big
                .body
                .into_iter()
                .zip([[1000., 958.], [961.5, 1068.], [1038.5, 1068.]])
        {
            close(actual, expected);
        }
        let stripes = [
            [[985.37, 999.8], [979.98, 1015.2], [1020.02, 1015.2]],
            [[985.37, 999.8], [1020.02, 1015.2], [1014.63, 999.8]],
            [[973.435, 1033.9], [968.815, 1047.1], [1031.185, 1047.1]],
            [[973.435, 1033.9], [1031.185, 1047.1], [1026.565, 1033.9]],
        ];
        for (actual, expected) in cone_big.stripes.into_iter().zip(stripes) {
            for (a, e) in actual.into_iter().zip(expected) {
                close(a, e);
            }
        }
        let small = cone(
            Rect {
                x: 10.,
                y: 20.,
                width: 300.,
                height: 400.,
            },
            [-50., 100.],
        )
        .unwrap();
        assert_eq!(small.base, [29, 105, 72, 9]);
        close(small.body[0], [66., 32.]);
        close(small.stripes[2][1], [43.32, 96.80000000000001]);
    }

    fn projection(depth: f32, clip: f32) -> Projection {
        Projection {
            transform: [[1., 0., 0.], [0., 1., 0.], [0., 0., depth]],
            clip: Rect {
                x: -clip,
                y: -clip,
                width: 2. * clip,
                height: 2. * clip,
            },
        }
    }

    #[test]
    fn anchor_uses_path_height_at_three_metres_and_bounded_fallback() {
        let path: Vec<ModelPoint> = [[0., 0., 0.1], [2., 0., 0.2], [4., 0., 0.3], [6., 0., 0.4]]
            .into_iter()
            .map(ModelPoint)
            .collect();
        let z = f64::from(0.2f32) + 1.22;
        // Inside the clip region and outside it (edge marker fallback) agree.
        close(
            anchor(&projection(1., 100.), &path, 1.22).unwrap(),
            [3. / z, 0.],
        );
        close(
            anchor(&projection(1., 0.5), &path, 1.22).unwrap(),
            [3. / z, 0.],
        );
        // Behind the camera only the fallback rejects it, like the source.
        assert!(anchor(&projection(-1., 0.5), &path, 1.22).is_none());
        assert!(anchor(&projection(1., 100.), &[], 1.22).is_none());
        // A path shorter than 3 m uses its last point.
        let short = [ModelPoint([0., 0., 0.5]), ModelPoint([1., 0., 0.7])];
        close(
            anchor(&projection(1., 100.), &short, 0.0).unwrap(),
            [3. / f64::from(0.7f32), 0.],
        );
    }
}
