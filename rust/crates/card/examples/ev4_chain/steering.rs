//! Offline counterfactuals only. No clock or output from these trials is fed
//! into the primary replay. A match under a perturbation is not a timestamp.
use super::{car_control, car_state, Hyundai, Result};
use openpilot_card::brands::hyundai::steering_handover::{
    Input, ModelFreshness, State, SteeringHandover,
};
use openpilot_cereal::log_capnp::model_data_v2;
use serde::Serialize;

const OFFSET: u64 = 300_000;
const PULSES_US: [i32; 4] = [-300, -100, 100, 300];
pub(super) fn clamp_time(stamp: u64, earliest: u64, step: usize) -> f64 {
    let advance = if step % 2 == 0 { 0 } else { OFFSET };
    stamp.saturating_sub(advance).max(earliest.min(stamp)) as f64 * 1e-9
}

#[derive(Default)]
pub(super) struct Trace {
    rows: Vec<Row>,
    model: ModelFreshness,
}
struct Row {
    start: u64,
    end: u64,
    input: Input,
    cap: f64,
    wire: Option<Wire>,
}
#[derive(Clone, Copy)]
struct Wire {
    control: u64,
    angle: i16,
    recorded_angle: i16,
    torque: u8,
    recorded_torque: u8,
}

#[derive(Default, Serialize)]
pub(super) struct Report {
    compared: usize,
    #[serde(skip)]
    targets: std::collections::BTreeSet<u64>,
    angle_commands: usize,
    torque_runs: Vec<Run>,
}
#[derive(Serialize)]
struct Run {
    first: usize,
    count: usize,
    matching_offsets_us: Vec<i32>,
}

impl Trace {
    pub(super) fn apply(
        &mut self,
        vehicle: &Hyundai,
        cc: car_control::Reader<'_>,
        model: model_data_v2::Reader<'_>,
        start: u64,
        end: u64,
        now: u64,
    ) -> Result<()> {
        let settings = &vehicle.controller.settings;
        if settings.ev4_shudder
            || !(start..=end).contains(&now)
            || start >= end
            || self.rows.last().is_some_and(|r| r.end >= start)
        {
            return Err("expected ordered EV4 apply windows with damping disabled".into());
        }
        let cs = vehicle
            .state
            .out
            .get_root_as_reader::<car_state::Reader>()?;
        let measured = f64::from(cs.get_steering_angle_deg());
        let std = model.get_position()?.get_y_std()?;
        let fresh = self.model.update(
            Some(model.get_frame_id()),
            (std.len() > 10).then(|| f64::from(std.get(10))),
            now,
        );
        let steering = &vehicle.controller.steering;
        let input = Input {
            mode: steering.handover.mode,
            now: now as f64 * 1e-9,
            baseline: steering.authority.max_torque,
            minimum: 25.,
            maximum: 250.,
            driver: f64::from(cs.get_steering_torque()),
            threshold: settings.limits.threshold,
            pressed: cs.get_steering_pressed(),
            assisting: steering.authority.bypasses_handover(),
            target_error: f64::from(cc.get_actuators()?.get_steering_angle_deg()) - measured,
            command_error: steering.angle - measured,
            speed: f64::from(cs.get_v_ego_raw()),
            wheelbase: vehicle.state.config.wheelbase,
            steer_ratio: vehicle.state.config.steer_ratio,
            active: cc.get_lat_active(),
            valid: fresh
                && cs.get_can_valid()
                && !cs.get_steer_fault_temporary()
                && !cs.get_steer_fault_permanent(),
        };
        // Waiting/inactive may return baseline without storing it in cap.
        let cap = if steering.handover.state == State::Waiting {
            input.baseline
        } else {
            steering.handover.cap
        };
        self.rows.push(Row {
            start,
            end,
            input,
            cap,
            wire: None,
        });
        Ok(())
    }
    pub(super) fn frame(
        &mut self,
        control: u64,
        angle: i16,
        recorded_angle: i16,
        torque: u8,
        recorded_torque: u8,
    ) -> Result<()> {
        let row = self.rows.last_mut().ok_or("steering without apply")?;
        if row.wire.is_some() || quantize(row.cap) != torque {
            return Err("unverified steering output".into());
        }
        row.wire = Some(Wire {
            control,
            angle,
            recorded_angle,
            torque,
            recorded_torque,
        });
        Ok(())
    }
    pub(super) fn compare(&self, alternate: &Trace) -> Result<[usize; 2]> {
        if self.rows.len() != alternate.rows.len() {
            return Err("different replay lengths".into());
        }
        let mut new = [0; 2];
        for (row, other) in self.rows.iter().zip(&alternate.rows) {
            if (row.start, row.end) != (other.start, other.end) {
                return Err("unverified steering history".into());
            }
            let (a, b) = match (row.wire, other.wire) {
                (None, None) => continue,
                (Some(a), Some(b))
                    if (a.control, a.recorded_angle, a.recorded_torque)
                        == (b.control, b.recorded_angle, b.recorded_torque) =>
                {
                    (a, b)
                }
                _ => return Err("unaligned steering histories".into()),
            };
            new[0] += usize::from(a.angle == a.recorded_angle && b.angle != b.recorded_angle);
            new[1] += usize::from(a.torque == a.recorded_torque && b.torque != b.recorded_torque);
        }
        Ok(new)
    }
    pub(super) fn analyze(&self) -> Result<Report> {
        let mut report = Report::default();
        let mut reference = SteeringHandover::default();
        for (i, row) in self.rows.iter().enumerate() {
            if reference.update(row.input) != row.cap {
                return Err("unverified handover inputs".into());
            }
            let Some(a) = row.wire else { continue };
            report.compared += 1;
            if a.angle != a.recorded_angle {
                report.targets.insert(a.control);
            }
            if a.torque != a.recorded_torque {
                if let Some(run) = report
                    .torque_runs
                    .last_mut()
                    .filter(|r| r.first + r.count == i + 1)
                {
                    run.count += 1;
                } else {
                    report.torque_runs.push(Run {
                        first: i + 1,
                        count: 1,
                        matching_offsets_us: vec![],
                    });
                }
            }
        }
        report.angle_commands = report.targets.len();
        if report.compared == 0 {
            return Err("empty steering comparison".into());
        }
        // Bound work even for a pathological recording. Trials do not carry
        // state across mismatch groups or change the historical command.
        if report.torque_runs.len() > 512 {
            return Err("too many torque runs for diagnosis".into());
        }
        for run in &mut report.torque_runs {
            let i = run.first - 1;
            let from = self.rows[..i]
                .iter()
                .rposition(|r| !r.input.active)
                .unwrap_or(0);
            let rows = &self.rows[from..i + run.count];
            for us in PULSES_US {
                if matches_run(rows, i - from, us) {
                    run.matching_offsets_us.push(us);
                }
            }
        }
        Ok(report)
    }
}
impl Report {
    // Deliberately fitted, never a source of actual controller timestamps.
    // Test the half-second leading up to each mismatching command.
    pub(super) fn probe_clamp(&self, ns: u64) -> bool {
        self.targets
            .range(ns..=ns.saturating_add(500_000_000))
            .next()
            .is_some()
    }
    pub(super) fn probe_apply(&self, tick: usize, start: u64, end: u64) -> Result<u64> {
        let offset = self
            .torque_runs
            .binary_search_by_key(&tick, |r| r.first)
            .ok()
            .and_then(|idx| {
                self.torque_runs[idx]
                    .matching_offsets_us
                    .iter()
                    .min_by_key(|n| n.abs())
            })
            .copied()
            .unwrap_or(0);
        let delta = OFFSET.saturating_add_signed(i64::from(offset) * 1000);
        start
            .checked_add(delta)
            .filter(|ns| *ns <= end)
            .ok_or_else(|| "clock probe outside apply window".into())
    }
}
fn quantize(v: f64) -> u8 {
    (v + 0.5).floor() as u8
}

// Hold the chosen model, validity, target and driver history fixed. Translate
// the clock origin equally for every sample so a negative relative pulse
// never precedes carState. Change only the first time of a consecutive run.
fn matches_run(rows: &[Row], first: usize, us: i32) -> bool {
    let mut handover = SteeringHandover::default();
    for (i, row) in rows.iter().enumerate() {
        let ns = if i == first {
            OFFSET.saturating_add_signed(i64::from(us) * 1000)
        } else {
            OFFSET
        };
        if ns > row.end - row.start {
            return false;
        }
        let value = handover.update(Input {
            now: (row.start + ns) as f64 * 1e-9,
            ..row.input
        });
        if i < first {
            if quantize(value) != quantize(row.cap) {
                return false;
            }
        } else if row
            .wire
            .is_none_or(|w| quantize(value) != w.recorded_torque)
        {
            return false;
        }
    }
    true
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample(recorded: u8) -> Trace {
        let input = Input {
            mode: 3,
            now: 1.,
            baseline: 25.,
            minimum: 25.,
            maximum: 250.,
            driver: 0.,
            threshold: 250.,
            pressed: false,
            assisting: false,
            target_error: 0.,
            command_error: 0.,
            speed: 10.,
            wheelbase: 2.83,
            steer_ratio: 14.5,
            active: true,
            valid: true,
        };
        let mut t = Trace::default();
        t.rows.push(Row {
            start: 1_000_000_000,
            end: 1_002_000_000,
            input,
            cap: 25.,
            wire: None,
        });
        t.frame(4, 15, 15, 25, recorded).unwrap();
        t
    }

    #[test]
    fn driver_release_uses_elapsed_apply_time_across_reused_commands() {
        // Python SteeringHandover, same command throughout. The median makes
        // tick 36 the first qualifying tick. A 1 ns shift at tick 38 changes
        // the 30 ms decision and therefore the subsequent recovery history.
        for (ns, expected) in [
            (1_379_999_999_u64, [25, 26, 27, 32, 36]),
            (1_380_000_001_u64, [26, 27, 28, 33, 37]),
        ] {
            let mut state = SteeringHandover::default();
            let mut input = sample(25).rows[0].input;
            for tick in 0..=42 {
                let stamp = if tick == 38 {
                    ns
                } else {
                    1_000_000_000 + tick * 10_000_000
                };
                input.now = stamp as f64 * 1e-9;
                input.pressed = tick < 35;
                input.driver = if input.pressed { 400. } else { 0. };
                let cap = state.update(input);
                if tick < 38 {
                    assert_eq!(cap, 25.);
                } else {
                    assert_eq!(quantize(cap), expected[(tick - 38) as usize]);
                }
            }
        }
    }

    #[test]
    fn fixed_output_corruption_cannot_be_explained_by_time() {
        let t = sample(26);
        let d = t.analyze().unwrap();
        assert_eq!(d.compared, 1);
        assert_eq!(d.torque_runs.len(), 1);
        assert!(d.torque_runs[0].matching_offsets_us.is_empty());
        assert_eq!(d.probe_apply(1, 10, 500_000).unwrap(), 300_010);
        assert_eq!(t.rows[0].wire.unwrap().recorded_torque, 26);
    }

    #[test]
    fn compare_rejects_realignment_and_counts_new_differences() {
        let t = sample(25);
        let mut s = sample(25);
        s.rows[0].wire.as_mut().unwrap().angle = 16;
        assert_eq!(t.compare(&s).unwrap(), [1, 0]);
        s.rows[0].wire.as_mut().unwrap().control = 5;
        assert!(t.compare(&s).is_err());
        assert!(t.compare(&sample(26)).is_err());
        assert!(t.compare(&Trace::default()).is_err());
        assert!(Trace::default().analyze().is_err());
    }

    #[test]
    fn clock_probes_stay_in_window_and_do_not_repeat_a_pulse() {
        let mut d = Report::default();
        d.targets.insert(1_000_000_000);
        assert!(d.probe_clamp(500_000_000));
        assert!(!d.probe_clamp(499_999_999));
        assert!(!d.probe_clamp(1_000_000_001));
        assert_eq!(clamp_time(1_000_000, 900_000, 1), 900_000. * 1e-9);
        assert_eq!(clamp_time(1_000_000, 900_000, 2), 1_000_000. * 1e-9);
        d.torque_runs.push(Run {
            first: 2,
            count: 7,
            matching_offsets_us: vec![-300, -100],
        });
        assert_eq!(d.probe_apply(2, 10, 300_010).unwrap(), 200_010);
        assert_eq!(d.probe_apply(3, 10, 300_010).unwrap(), 300_010);
        assert!(d.probe_apply(2, 10, 200_009).is_err());
    }
}
