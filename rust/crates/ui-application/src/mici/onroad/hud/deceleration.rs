//! Speed-target progress (`mici/onroad/deceleration_badge.py` and
//! `ssikssik/deceleration_display.py`): display only, never physical braking
//! or actual speed compliance.
use crate::{paint::color, state::messages};
use openpilot_messaging::state::{State, Topic};
use openpilot_ui_framework::{
    draw::Draw,
    geometry::{Point, Rect},
    text::Font,
    text_layout::{self, float},
    Error,
};

pub(crate) const WIDTH: f64 = 76.;
pub(crate) const HEIGHT: f64 = 26.;
const PERIOD: f64 = 1.;
pub(crate) const GREEN: u32 = color(32, 216, 106, 255);
pub(crate) const ORANGE: u32 = color(255, 149, 0, 255);
pub(crate) const WHITE: u32 = color(255, 255, 255, 255);
const INK: u32 = color(8, 24, 14, 255);
/// `ssikssik_man_input.SSIKSSIK_MAN_TIMEOUT`.
const MAN_TIMEOUT: f64 = 1.;

/// `DECELERATION_SOURCE_LABELS`.
fn label(source: &str) -> Option<&'static str> {
    Some(match source {
        "cam" | "hda" => "cam",
        "section" | "hda_section" => "section",
        "bump" | "hda_bump" => "bump",
        "police" => "police",
        "waze" => "waze",
        "road" => "road",
        "atc" | "atc2" | "turn" => "turn",
        "route" => "route",
        "hda_curve" => "curve",
        "hda_ramp" => "ramp",
        "hda_atc" => "atc",
        "school" => "school",
        "gas" => "gas",
        "vturn" => "vturn",
        "model" => "model",
        _ => return None,
    })
}

/// `_source`: Python `strip()` (which also drops \x1c-\x1f), lower case and
/// the navigation-origin suffixes in order.
fn source(value: &str) -> String {
    let mut source = value
        .trim_matches(|ch: char| ch.is_whitespace() || ('\u{1c}'..='\u{1f}').contains(&ch))
        .to_lowercase();
    for suffix in [":n", ":v", ":c"] {
        if let Some(stripped) = source.strip_suffix(suffix) {
            source = stripped.to_owned();
        }
    }
    source
}

#[derive(Clone, Debug, Default, PartialEq)]
pub(crate) struct Candidate {
    pub source: String,
    pub speed_kph: f64,
    pub target_kph: f64,
    pub distance_m: f64,
}

/// The message fields `deceleration_state` reads; `desired_*` and
/// `candidates` come from a received navigation cap (`get_ssikssik_man`).
#[derive(Clone, Debug, Default, PartialEq)]
pub(crate) struct Inputs {
    pub enabled: bool,
    pub long_active: bool,
    pub v_cruise: f64,
    pub cruise_target: f64,
    pub gas_pressed: bool,
    pub brake_pressed: bool,
    pub desired_speed: f64,
    pub desired_source: String,
    pub candidates: Vec<Candidate>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Phase {
    Waiting,
    Decelerating,
    Complete,
}

#[derive(Clone, Debug, PartialEq)]
pub(crate) struct Verdict {
    pub label: String,
    pub phase: Phase,
    pub source: String,
}

/// `deceleration_state`.
pub(crate) fn state(input: &Inputs) -> Option<Verdict> {
    if !input.enabled || !input.long_active {
        return None;
    }
    let selected = input.v_cruise;
    let applied_target = input.cruise_target;
    let desired = input.desired_speed;
    if !(selected.is_finite()
        && 0. < selected
        && selected < 255.
        && applied_target.is_finite()
        && 0. < desired
        && desired <= 250.)
    {
        return None;
    }
    // (source, cap, final, distance); missing metadata means unknown.
    let mut candidates: Vec<(String, f64, f64, f64)> = Vec::new();
    for candidate in &input.candidates {
        let name = source(&candidate.source);
        let (cap, last) = (candidate.speed_kph, candidate.target_kph);
        if label(&name).is_none() || name == "gas" {
            continue;
        }
        if !(cap.is_finite()
            && 0. < cap
            && cap <= 250.
            && last.is_finite()
            && 0. <= last
            && last < 200.)
        {
            continue;
        }
        if last == 0. && cap >= 200. {
            continue;
        }
        let distance = if candidate.distance_m.is_finite() && candidate.distance_m >= 0. {
            candidate.distance_m
        } else {
            f64::INFINITY
        };
        candidates.push((name, cap, last, distance));
    }
    let selected_source = source(&input.desired_source);
    let overridden = input.gas_pressed || input.brake_pressed || selected_source == "gas";
    let applied = |(name, cap, _, _): &(String, f64, f64, f64)| {
        !overridden
            && *name == selected_source
            && desired < selected
            && (cap - desired).abs() < 1.01
            && (applied_target - desired).abs() <= 1.0
    };
    // Curves show only while their cap is applied; filtered before selection
    // so an unapplied curve cannot mask a pending camera.
    candidates.retain(|candidate| {
        !matches!(candidate.0.as_str(), "vturn" | "route") || applied(candidate)
    });
    let priority = |candidate: &(String, f64, f64, f64)| {
        let (_, cap, last, distance) = *candidate;
        let needs_reduction = (last > 0. && last < selected) || cap < selected;
        let rank = if applied(candidate) {
            0.
        } else if needs_reduction {
            1.
        } else {
            2.
        };
        [rank, cap, distance, last]
    };
    // `min()`: the first of equal keys wins.
    let mut best: Option<(&(String, f64, f64, f64), [f64; 4])> = None;
    for candidate in &candidates {
        let key = priority(candidate);
        if best.is_none_or(|(_, held)| key.partial_cmp(&held) == Some(std::cmp::Ordering::Less)) {
            best = Some((candidate, key));
        }
    }
    let (candidate, _) = best?;
    let is_applied = applied(candidate);
    let (name, _, last, _) = candidate;
    let phase = if !overridden
        && *last > 0.
        && (selected <= *last || (is_applied && desired <= last + 0.1))
    {
        Phase::Complete
    } else if is_applied {
        Phase::Decelerating
    } else {
        Phase::Waiting
    };
    Some(Verdict {
        label: label(name)?.to_uppercase(),
        phase,
        source: name.clone(),
    })
}

fn fresh(topic: &Topic, started_frame: i64) -> bool {
    topic.valid && topic.alive && topic.receive_frame > 0 && topic.receive_frame >= started_frame
}

/// `selected_deceleration`: every input fresh for this drive and a received,
/// positive navigation cap at most `MAN_TIMEOUT` old.
pub(crate) fn selected(
    sm: &State,
    started_frame: i64,
    now: f64,
) -> Result<Option<Verdict>, crate::Error> {
    for service in [
        "carState",
        "selfdriveState",
        "carrotMan",
        "carControl",
        "longitudinalPlan",
    ] {
        if !fresh(sm.topic(service)?, started_frame) {
            return Ok(None);
        }
    }
    let topic = sm.topic("carrotMan")?;
    if !(topic.seen
        && topic.alive
        && topic.valid
        && (0. ..=MAN_TIMEOUT).contains(&(now - topic.receive_time)))
    {
        return Ok(None);
    }
    let man = messages::carrot_man(sm)?;
    let desired_speed = f64::from(man.get_desired_speed());
    if !(0. < desired_speed && desired_speed <= 250.) {
        return Ok(None);
    }
    let car = messages::car_state(sm)?;
    let mut candidates = Vec::new();
    for candidate in man.get_deceleration_candidates()? {
        candidates.push(Candidate {
            source: String::from_utf8_lossy(candidate.get_source()?.as_bytes()).into_owned(),
            speed_kph: f64::from(candidate.get_speed_kph()),
            target_kph: f64::from(candidate.get_target_kph()),
            distance_m: f64::from(candidate.get_distance_m()),
        });
    }
    Ok(state(&Inputs {
        enabled: messages::selfdrive_state(sm)?.get_enabled(),
        long_active: messages::car_control(sm)?.get_long_active(),
        v_cruise: f64::from(car.get_v_cruise()),
        cruise_target: f64::from(messages::longitudinal_plan(sm)?.get_cruise_target()),
        gas_pressed: car.get_gas_pressed(),
        brake_pressed: car.get_brake_pressed(),
        desired_speed,
        desired_source: String::from_utf8_lossy(man.get_desired_source()?.as_bytes()).into_owned(),
        candidates,
    }))
}

/// `DecelerationBadge`: confirms green briefly and blinks orange while the
/// cap is being applied.
#[derive(Default)]
pub(crate) struct Badge {
    active: Option<(String, Phase)>,
    since: f64,
}

impl Badge {
    pub fn reset(&mut self) {
        self.active = None;
        self.since = 0.;
    }

    /// The label and box colour to draw, or none.
    pub fn step(&mut self, verdict: Option<&Verdict>, now: f64) -> Option<(String, u32)> {
        let Some(verdict) = verdict else {
            self.reset();
            return None;
        };
        let active = (verdict.source.clone(), verdict.phase);
        if self.active.as_ref() != Some(&active) || now < self.since {
            self.active = Some(active);
            self.since = now;
        }
        let elapsed = now - self.since;
        // Live curve geometry can alternate at entry/exit.
        let mut phase = verdict.phase;
        if phase == Phase::Complete
            && matches!(verdict.source.as_str(), "route" | "vturn")
            && elapsed < 0.3
        {
            phase = Phase::Decelerating;
        }
        let mut tint = if phase == Phase::Complete {
            GREEN
        } else {
            WHITE
        };
        if phase == Phase::Decelerating && elapsed.rem_euclid(PERIOD) < 0.6 {
            tint = ORANGE;
        }
        Some((verdict.label.clone(), tint))
    }

    pub fn draw(
        &mut self,
        draw: &mut dyn Draw,
        rect: Rect,
        verdict: Option<&Verdict>,
        now: f64,
    ) -> Result<(), Error> {
        let Some((label, tint)) = self.step(verdict, now) else {
            return Ok(());
        };
        let bounds = box_rect(rect);
        draw.rounded_segments(bounds, 0.3, 6, tint, false)?;
        let measured = text_layout::measure(draw, Font::SemiBold, &label, 18., 0.);
        let size = 18. * ((WIDTH - 16.) / f64::from(measured.x).max(1.)).min(1.);
        let measured = text_layout::measure(draw, Font::SemiBold, &label, size, 0.);
        crate::paint::text(
            draw,
            Point {
                x: float(f64::from(bounds.x) + (WIDTH - f64::from(measured.x)) / 2.),
                y: float(f64::from(bounds.y) + (HEIGHT - f64::from(measured.y)) / 2.),
            },
            crate::paint::Text {
                value: &label,
                font: Font::SemiBold,
                size,
                color: INK,
                spacing: 0.,
            },
        )
    }
}

pub(crate) fn box_rect(rect: Rect) -> Rect {
    Rect {
        x: float(f64::from(rect.x) + 136.),
        y: float(f64::from(rect.y) + f64::from(rect.height) - 78.),
        width: float(WIDTH),
        height: float(HEIGHT),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn candidate(source: &str, speed: f64, target: f64, distance: f64) -> Candidate {
        Candidate {
            source: source.into(),
            speed_kph: speed,
            target_kph: target,
            distance_m: distance,
        }
    }

    fn inputs(desired: f64, source: &str, candidates: Vec<Candidate>) -> Inputs {
        Inputs {
            enabled: true,
            long_active: true,
            v_cruise: 100.,
            cruise_target: desired,
            desired_speed: desired,
            desired_source: source.into(),
            candidates,
            ..Default::default()
        }
    }

    fn phase(input: &Inputs) -> Option<(String, Phase)> {
        state(input).map(|verdict| (verdict.label, verdict.phase))
    }

    #[test]
    fn camera_approach_waits_applies_and_completes() {
        let camera = vec![candidate("cam", 80., 60., 300.)];
        // Not applied yet: the cruise speed is still the selected one.
        let mut input = inputs(100., "", camera.clone());
        input.desired_speed = 100.;
        assert_eq!(phase(&input), Some(("CAM".into(), Phase::Waiting)));
        let input = inputs(80., "cam:n", camera);
        assert_eq!(phase(&input), Some(("CAM".into(), Phase::Decelerating)));
        let input = inputs(60., "cam", vec![candidate(" CAM:V ", 60., 60., 10.)]);
        assert_eq!(phase(&input), Some(("CAM".into(), Phase::Complete)));
    }

    #[test]
    fn rejects_disengaged_overridden_and_invalid_inputs() {
        let base = inputs(80., "cam", vec![candidate("cam", 80., 60., 300.)]);
        for change in 0..6 {
            let mut input = base.clone();
            match change {
                0 => input.enabled = false,
                1 => input.long_active = false,
                2 => input.v_cruise = 255.,
                3 => input.cruise_target = f64::NAN,
                4 => input.desired_speed = 0.,
                _ => input.candidates = vec![candidate("gas", 80., 60., 1.)],
            }
            assert_eq!(state(&input), None, "{change}");
        }
        // A driver override never counts as applied or complete.
        let mut input = base.clone();
        input.gas_pressed = true;
        assert_eq!(phase(&input), Some(("CAM".into(), Phase::Waiting)));
        for bad in [
            candidate("cam", 0., 60., 1.),
            candidate("cam", 251., 60., 1.),
            candidate("cam", 80., 200., 1.),
            candidate("cam", 220., 0., 1.),
            candidate("unknown", 80., 60., 1.),
        ] {
            assert_eq!(
                state(&inputs(80., "cam", vec![bad.clone()])),
                None,
                "{bad:?}"
            );
        }
    }

    #[test]
    fn unapplied_curves_cannot_mask_a_camera() {
        let input = inputs(
            100.,
            "",
            vec![
                candidate("vturn", 50., 50., 10.),
                candidate("hda", 90., 70., 500.),
            ],
        );
        assert_eq!(phase(&input).unwrap().0, "CAM");
        let input = inputs(
            50.,
            "vturn",
            vec![
                candidate("vturn", 50., 50., 10.),
                candidate("hda", 90., 70., 5.),
            ],
        );
        assert_eq!(phase(&input), Some(("VTURN".into(), Phase::Complete)));
        // Equal keys: the first candidate wins like Python's min().
        let input = inputs(
            100.,
            "",
            vec![
                candidate("bump", 30., 30., 50.),
                candidate("section", 30., 30., 50.),
            ],
        );
        assert_eq!(phase(&input).unwrap().0, "BUMP");
        // Unknown distance sorts after a known one.
        let input = inputs(
            100.,
            "",
            vec![
                candidate("bump", 30., 30., -1.),
                candidate("school", 30., 30., 50.),
            ],
        );
        assert_eq!(phase(&input).unwrap().0, "SCHOOL");
    }

    #[test]
    fn badge_confirms_curve_green_and_blinks_while_applied() {
        let mut badge = Badge::default();
        let verdict = |phase, source: &str| Verdict {
            label: "ROUTE".into(),
            phase,
            source: source.into(),
        };
        let route = verdict(Phase::Complete, "route");
        assert_eq!(badge.step(Some(&route), 10.).unwrap().1, ORANGE);
        assert_eq!(badge.step(Some(&route), 10.29).unwrap().1, ORANGE);
        assert_eq!(badge.step(Some(&route), 10.3).unwrap().1, GREEN);
        // Cameras turn green at once.
        let camera = verdict(Phase::Complete, "cam");
        assert_eq!(badge.step(Some(&camera), 10.3).unwrap().1, GREEN);
        let applied = verdict(Phase::Decelerating, "cam");
        assert_eq!(badge.step(Some(&applied), 20.).unwrap().1, ORANGE);
        assert_eq!(badge.step(Some(&applied), 20.59).unwrap().1, ORANGE);
        assert_eq!(badge.step(Some(&applied), 20.6).unwrap().1, WHITE);
        assert_eq!(badge.step(Some(&applied), 21.).unwrap().1, ORANGE);
        let waiting = verdict(Phase::Waiting, "cam");
        assert_eq!(badge.step(Some(&waiting), 22.).unwrap().1, WHITE);
        // A clock step back restarts the period; none clears it.
        assert_eq!(badge.step(Some(&applied), 21.).unwrap().1, ORANGE);
        assert_eq!(badge.step(None, 21.), None);
        assert_eq!(badge.active, None);
        let rect = box_rect(Rect {
            x: 0.,
            y: 0.,
            width: 536.,
            height: 240.,
        });
        assert_eq!(
            (rect.x, rect.y, rect.width, rect.height),
            (136., 162., 76., 26.)
        );
    }
}
