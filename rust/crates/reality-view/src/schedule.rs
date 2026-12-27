//! When the view works: only where it costs the driving nets least.
use crate::memory::BEHIND;
use std::collections::VecDeque;

/// s: the work of a look is spread over so long, and pictures are drawn in
/// between. From look to look when no screen shows the view.
const LOOK_SPAN: f64 = 1.2;
const LOOK_PERIOD_UNSEEN: f64 = 2.;
/// s from picture to picture, when the chip has the time.
const PICTURE_PERIOD: f64 = 0.2;
/// ms: a frame of modeld.
pub const FRAME: f64 = 50.;
/// ms from the end of a picture to modeld's start on it.
pub const PICTURE_TO_START: f64 = 24.3;
/// ms: the first ones of each of modeld's frames are not for us. There its
/// forecast runs on the processor, and our work takes memory bandwidth from it.
const BUSY: f64 = 4.;
/// Times: a program begins only when so many times what it takes alone fit into
/// the frame.
const SLOWER: f64 = 1.;
/// ms after `BUSY` in which every program may begin, also a long one.
const LATE: f64 = 3.;
/// s without an answer of modeld: nobody to wait for.
const MODELD_STANDS: f64 = 0.2;
/// s.
const REPORT_PERIOD: f64 = 60.;

/// How the car moved in one frame: m ahead, m to the left, radians to the left.
pub type Way = [f64; 3];

struct Step {
    frame: i64,
    way: Way,
}
fn add(sum: &mut Way, [ahead, left, turn]: Way) {
    let (s, k) = sum[2].sin_cos();
    sum[0] += k * ahead - s * left;
    sum[1] += s * ahead + k * left;
    sum[2] += turn;
}

/// How the car moved between two frames, from modeld's cameraOdometry.
#[derive(Default)]
pub struct Motion {
    steps: VecDeque<Step>,
    /// Those that the calls of `until` had.
    done: VecDeque<Step>,
}
impl Motion {
    /// `trans`, `rot`: of the message, a second's worth.
    pub fn push(&mut self, frame: i64, trans: [f64; 3], rot: [f64; 3]) {
        if !trans.iter().chain(&rot).all(|x| x.is_finite()) {
            return;
        }
        // Nobody asks for a while: old ones are of no use.
        if self.steps.len() >= 2400 {
            self.steps.pop_front();
        }
        self.steps.push_back(Step {
            frame,
            way: [trans[0] / 20., -trans[1] / 20., -rot[2] / 20.],
        });
    }

    /// The newest frame whose movement is known.
    pub fn newest(&self) -> Option<i64> {
        let last = self.steps.back().or(self.done.back());
        last.map(|step| step.frame)
    }

    /// Since the last call, up to this frame.
    pub fn until(&mut self, frame: i64) -> Way {
        let mut sum = [0.; 3];
        let most = (5. * BEHIND / (FRAME / 1e3)).round() as usize;
        let mut later = VecDeque::new();
        for step in self.steps.drain(..) {
            if step.frame > frame {
                later.push_back(step);
                continue;
            }
            add(&mut sum, step.way);
            if self.done.len() == most {
                self.done.pop_front();
            }
            self.done.push_back(step);
        }
        self.steps = later;
        sum
    }

    /// From where `until` has brought the car back to where it was at a frame.
    pub fn back(&self, frame: i64) -> Way {
        let mut sum = [0.; 3];
        for step in self.done.iter().filter(|step| step.frame > frame) {
            add(&mut sum, step.way);
        }
        let ([x, y, a], (s, k)) = (sum, sum[2].sin_cos());
        [-(k * x + s * y), s * x - k * y, -a]
    }
}

/// When the next program may begin: after the first `BUSY` ms of modeld's frame,
/// and over before the next frame begins.
pub struct Turns {
    /// s: when one of modeld's frames began, when its last answer came.
    start: f64,
    answered: f64,
}
impl Default for Turns {
    fn default() -> Self {
        Self {
            start: 0.,
            answered: f64::NEG_INFINITY,
        }
    }
}
impl Turns {
    /// All in s of the camera's clock.
    pub fn answer(&mut self, answered: f64, picture_end: f64) {
        self.answered = answered;
        self.start = picture_end + PICTURE_TO_START / 1e3;
    }

    /// s to wait before a program of so many ms.
    pub fn left(&self, need: f64, now: f64) -> f64 {
        if now - self.answered > MODELD_STANDS {
            return 0.;
        }
        let phase = ((now - self.start) * 1e3).rem_euclid(FRAME);
        if phase < BUSY {
            (BUSY - phase) / 1e3
        } else if phase > BUSY + LATE && phase + SLOWER * need > FRAME {
            (FRAME - phase + BUSY) / 1e3
        } else {
            0.
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Next {
    Moment,
    Part,
    Picture,
    Wait,
}

/// What comes next: a new moment, the next part of the moment in work, or a
/// picture. Times in s, work in ms.
pub struct Order {
    /// When the last moment and the last picture were begun.
    looked: f64,
    begun: f64,
    /// When the last whole moment was begun.
    pub seen: f64,
    /// Work of it.
    moment: f64,
    /// Work of the moment in work.
    done: f64,
    /// Work that the moment must get before the next picture.
    owed: f64,
    at_work: bool,
}
impl Default for Order {
    fn default() -> Self {
        Self {
            looked: f64::NEG_INFINITY,
            begun: f64::NEG_INFINITY,
            seen: 0.,
            moment: 0.,
            done: 0.,
            owed: 0.,
            at_work: false,
        }
    }
}
impl Order {
    /// `fresh`: there is a frame that we did not look at. `wanted`: a screen
    /// shows the view. `first`: the memory still has no whole moment.
    pub fn next(&self, now: f64, fresh: bool, wanted: bool, first: bool) -> Next {
        let period = if wanted {
            LOOK_SPAN
        } else {
            LOOK_PERIOD_UNSEEN
        };
        if !self.at_work && fresh && now - self.looked >= period {
            Next::Moment
        } else if wanted
            && !first
            && now - self.begun >= PICTURE_PERIOD
            && !(self.at_work && self.owed > 0.)
        {
            Next::Picture
        } else if self.at_work {
            Next::Part
        } else {
            Next::Wait
        }
    }

    pub fn moment_begins(&mut self, now: f64) {
        (self.looked, self.at_work, self.done, self.owed) = (now, true, 0., 0.);
    }

    pub fn part_done(&mut self, work: f64, last: bool) {
        self.done += work;
        self.owed -= work; // a part that was longer counts for the next pictures
        if last {
            (self.moment, self.at_work, self.seen) = (self.done, false, self.looked);
        }
    }

    /// As much of the moment as the time since the last picture is of
    /// `LOOK_SPAN`. So it is ready in time however fast the chip is, and the
    /// pictures come evenly.
    pub fn picture_begins(&mut self, now: f64) {
        self.owed += self.moment * ((now - self.begun) / LOOK_SPAN).min(1.);
        self.begun = now;
    }
}

/// Into the log every minute: how many new pictures a second, how old the street
/// in them is, and how much of the graphics chip that took.
pub struct Report {
    start: f64,
    work: f64,
    ages: Vec<f64>,
    pub moments: usize,
}
impl Report {
    pub fn new(now: f64) -> Self {
        Self {
            start: now,
            work: 0.,
            ages: Vec::new(),
            moments: 0,
        }
    }
    pub fn picture(&mut self, now: f64, seen: f64) {
        self.ages.push(now - seen);
    }
    pub fn take(&mut self, now: f64, all_work: f64) -> Option<serde_json::Value> {
        let seconds = now - self.start;
        if seconds < REPORT_PERIOD {
            return None;
        }
        let round = |x: f64| (x * 100.).round() / 100.;
        self.ages.sort_by(f64::total_cmp);
        let report = self.ages.last().map(|most| {
            serde_json::json!({
                "pictures_per_second": round(self.ages.len() as f64 / seconds),
                "looks_per_second": round(self.moments as f64 / seconds),
                "street_seen_seconds_ago": round(self.ages[self.ages.len() / 2]),
                "street_seen_seconds_ago_most": round(*most),
                "chip_ms_per_second": ((all_work - self.work) / seconds).round(),
            })
        });
        *self = Self {
            work: all_work,
            ..Self::new(now)
        };
        report
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn near(a: Way, b: Way) {
        assert!(
            a.iter().zip(b).all(|(a, b)| (a - b).abs() < 1e-9),
            "{a:?} {b:?}"
        );
    }

    #[test]
    fn newest_is_the_last_known_movement() {
        let mut motion = Motion::default();
        assert_eq!(motion.newest(), None);
        motion.push(7, [1., 0., 0.], [0.; 3]);
        assert_eq!(motion.newest(), Some(7));
        motion.until(7);
        assert_eq!(motion.newest(), Some(7));
        // Without a usable movement the frame is not known.
        motion.push(8, [f64::NAN, 0., 0.], [0.; 3]);
        assert_eq!(motion.newest(), Some(7));
    }

    #[test]
    fn the_way_back_undoes_the_way() {
        let mut motion = Motion::default();
        for frame in 1..=10 {
            // 20 m/s ahead, turning to the left: rot is down.
            motion.push(frame, [20., 0., 0.], [0., 0., -1.]);
        }
        motion.push(11, [f64::NAN, 0., 0.], [0.; 3]);
        let first = motion.until(4);
        assert!(first[0] > 3.9 && first[1] > 0. && (first[2] - 0.2).abs() < 1e-9);
        let mut way = motion.until(10);
        assert!((way[2] - 0.3).abs() < 1e-9);
        add(&mut way, motion.back(4));
        near(way, [0.; 3]);
        near(motion.back(10), [0.; 3]);
        near(motion.until(10), [0.; 3]);
    }

    #[test]
    fn programs_stay_out_of_the_driving_nets_way() {
        let mut turns = Turns::default();
        assert_eq!(turns.left(9., 5.), 0.);
        turns.answer(10., 10. - PICTURE_TO_START / 1e3);
        let left = |ms: f64, need| turns.left(need, 10. + ms / 1e3) * 1e3;
        assert!((left(1., 2.) - 3.).abs() < 1e-6);
        assert_eq!(left(4.5, 80.), 0.); // right after BUSY also a long one
        assert_eq!(left(30., 9.), 0.);
        assert!((left(45., 9.) - 9.).abs() < 1e-6);
        assert!((left(51., 2.) - 3.).abs() < 1e-6);
        assert_eq!(left(201., 80.), 0.); // modeld stands
    }

    #[test]
    fn looks_and_pictures_take_turns() {
        let mut order = Order::default();
        assert_eq!(order.next(1., false, true, true), Next::Wait);
        assert_eq!(order.next(1., true, true, true), Next::Moment);
        order.moment_begins(1.);
        assert_eq!(order.next(1., true, true, true), Next::Part);
        order.part_done(60., false);
        order.part_done(60., true);
        assert_eq!(order.seen, 1.);
        assert_eq!(order.next(1.2, true, true, false), Next::Picture);
        order.picture_begins(1.2);
        assert_eq!(order.next(1.3, true, true, false), Next::Wait);
        assert_eq!(order.next(2.3, true, true, false), Next::Moment);
        order.moment_begins(2.3);
        assert_eq!(order.next(2.3, true, true, false), Next::Picture);
        order.picture_begins(2.3); // owes 1.1 / 1.2 of 120 ms
        assert_eq!(order.next(2.6, true, true, false), Next::Part);
        order.part_done(115., false);
        assert_eq!(order.next(2.6, true, true, false), Next::Picture);
        assert_eq!(order.next(2.6, true, false, false), Next::Part);
        order.part_done(5., true);
        assert_eq!(order.next(3.6, true, true, false), Next::Moment);
        assert_eq!(order.next(3.6, true, false, false), Next::Wait);
        assert_eq!(order.next(4.3, true, false, false), Next::Moment);
    }

    #[test]
    fn a_report_comes_every_minute() {
        let mut report = Report::new(0.);
        for i in 0..120 {
            report.picture(f64::from(i) * 0.5, f64::from(i) * 0.5 - 1.);
        }
        report.moments = 60;
        assert!(report.take(59., 100.).is_none());
        let sent = report.take(60., 18000.).unwrap();
        assert_eq!(sent["pictures_per_second"], 2.);
        assert_eq!(sent["looks_per_second"], 1.);
        assert_eq!(sent["chip_ms_per_second"], 300.);
        assert!(report.take(121., 18000.).is_none()); // no pictures
    }
}
