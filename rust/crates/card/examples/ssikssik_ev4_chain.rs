//! For hash-checked input use rust/tools/ssikssik_verified_replay.py.
//! File-only EV4 replay. No sockets, hardware, transmitters or production parameter store.
//! Use one ordered sequence of trusted zstd rlog segments per invocation. Report differences from historical
//! decisions separately from violations of the bounds on the recomputed output.
//! --require-match rejects incomplete/mixed routes, missing/duplicate clocks, substituted commands,
//! mismatched validity, upstream commands and all CAN batch differences.
//! Append --require-direct to --require-match for recordings made after
//! sendcanApplyMonoTime was introduced. Older recordings use carOutput only.
//! --recorded-control only substitutes the input to Hyundai::apply, so we can
//! distinguish controller differences from timing and vehicle interface effects.
//! Legacy only: --model-delay-us=N accounts for the gap from model creation
//! to availability at the card subscriber. --before-high-speed-curve replays
//! the pre-feature policy. --before-ev4-transition selects speed feedback
//! before db903b2817. No legacy option is allowed with --require-match.
//! --diagnose-window accepts one partial stamped recording. Prefix counter
//! synchronization is diagnostic only and cannot be used with --require-match.
//! --diagnose-steering isolates clock sensitivity on unstamped EV4 recordings.
//! Always fails closed. The unmodified replay remains the primary report.
#[path = "ev4_chain/audit.rs"]
mod audit;
#[path = "ev4_chain/route.rs"]
mod route;
#[path = "ev4_chain/steering.rs"]
mod steering;
#[path = "ev4_chain/window.rs"]
mod window;
use audit::{CanAudit, Clocks, Differences};
use capnp::{dynamic_value, message::ReaderOptions, serialize};
use openpilot_can::{Frame, Packet};
use openpilot_card::brands::hyundai::{flags, ApplyInput, Hyundai, Setup};
use openpilot_cereal::{
    car_capnp::{car_control, car_state},
    log_capnp::event,
};
use openpilot_control_policy::numerics::Numerics;
use openpilot_controlsd::{
    config::Config, controller::Controls, input_decode, interface::ControlInterface, publication,
    SERVICES,
};
use openpilot_messaging::state::{Options, Poll, State};
use openpilot_params::Params;
use std::{error::Error, fs::File, io::Read, path::Path};

type Result<T> = std::result::Result<T, Box<dyn Error>>;

// Startup can legitimately report an invalid bus. Both publications must
// preserve the validity of the exact carState used in that cycle.
fn check_can_valid(name: &str, ev: event::Reader<'_>, cs: car_state::Reader<'_>) -> Result<()> {
    if ev.get_valid() != cs.get_can_valid() {
        let ns = ev.get_log_mono_time();
        return Err(format!("{name} validity differs from canValid at {ns}").into());
    }
    Ok(())
}

fn angle(data: &[u8]) -> Result<(i16, u8, u8)> {
    if data.len() != 24 {
        return Err("unexpected LFA_ALT length".into());
    }
    let signed = (i16::from_le_bytes([data[4], data[5]]) << 2) >> 2;
    Ok((signed, (data[3] >> 4) & 3, data[6]))
}

// Hyundai SCC_CONTROL fields from the bundled CAN-FD DBC, in 0.01 m/s².
fn acceleration(data: &[u8]) -> Result<(u16, u16)> {
    if data.len() != 32 {
        return Err("unexpected SCC_CONTROL length".into());
    }
    Ok((
        (u16::from_le_bytes([data[17], data[18]]) >> 4) & 0x7ff,
        u16::from_le_bytes([data[16], data[17]]) & 0x7ff,
    ))
}

// Python publishes the input timestamps in controlsState immediately before
// carControl. Never substitute a newer plan that arrived during computation.
#[derive(Default)]
struct Stream {
    pending: std::collections::VecDeque<(u64, Vec<u8>)>,
    consumed: u64,
}

impl Stream {
    fn push(&mut self, ns: u64, packet: Vec<u8>) {
        if self.pending.len() == 64 {
            self.pending.pop_front();
        }
        self.pending.push_back((ns, packet));
    }

    fn take(&mut self, target: u64) -> Result<Option<Vec<u8>>> {
        if target == self.consumed {
            return Ok(None);
        }
        if target < self.consumed {
            return Err("input time reversed".into());
        }
        let Some(i) = self.pending.iter().position(|v| v.0 == target) else {
            return Err("missing referenced input".into());
        };
        self.pending.drain(..i);
        self.consumed = target;
        Ok(self.pending.pop_front().map(|v| v.1))
    }
}

// Keep a short history because a new publication may race with card's
// subscriber poll. A nonzero receipt never falls back to the newest packet.
#[derive(Default)]
struct History<T>(std::collections::VecDeque<(u64, T)>);
impl<T: Clone> History<T> {
    fn push(&mut self, ns: u64, value: T) {
        if self.0.len() == 32 {
            self.0.pop_front();
        }
        self.0.push_back((ns, value));
    }
    fn sample(&self, stamp: u64, legacy: bool) -> Option<T> {
        if legacy {
            return self.0.back().map(|x| x.1.clone());
        }
        self.0
            .iter()
            .rev()
            .find(|x| x.0 == stamp && stamp != 0)
            .map(|x| x.1.clone())
    }
}

// Python Hyundai copies these fields unchanged into the NEXT carOutput.
// Never use steering angle, torque, acceleration or any sendcan byte as a
// pairing key. Only a unique match can refine a legacy publication estimate.
// Inferred matches still fail the explicit receipt requirement in strict mode.
#[derive(Clone, Copy, PartialEq, Debug)]
struct Signature([u32; 5]);
fn signature(a: car_control::actuators::Reader<'_>) -> Result<Signature> {
    Ok(Signature([
        a.get_curvature().to_bits(),
        a.get_a_target().to_bits(),
        a.get_jerk().to_bits(),
        a.get_long_control_state()? as u32,
        u32::from(a.get_smooth_lead_stop()),
    ]))
}
fn unique_receipt(
    history: &std::collections::VecDeque<(u64, Signature)>,
    prior: Option<u64>,
    now: u64,
    source: Signature,
) -> Option<u64> {
    let mut found = history.iter().rev().filter(|(t, s)| {
        *s == source
            && *t >= prior.unwrap_or(0)
            && now.checked_sub(*t).is_some_and(|age| age <= 100_000_000)
    });
    let first = found.next()?.0;
    found.next().is_none().then_some(first)
}

#[derive(Default, serde::Serialize)]
struct Stats {
    #[serde(skip_serializing_if = "Option::is_none")]
    diagnostic_window: Option<window::Window>,
    control_audit: audit::ControlAudit,
    can_audit: CanAudit,
    can_valid: Differences,
    can_timeout: Differences,
    last_apply_unstamped: bool,
    missing_apply_receipts: usize,
    missing_clamp_receipts: usize,
    orphan_apply_receipts: usize,
    missing_control: usize,
    recorded_control: bool,
    before_high_speed_curve: bool,
    before_ev4_transition: bool,
    current_transition_inputs: usize,
    model_delay_us: u64,
    input_stamps: usize,
    apply_stamps: usize,
    direct_apply_stamps: usize,
    terminal_direct_apply: bool,
    late_apply_receipts: usize,
    model_deferred_at_card: usize,
    warmup: usize,
    steps: usize,
    applied: usize,
    stale: usize,
    reused: usize,
    superseded: usize,
    ambiguous: usize,
    stamped_ticks: usize,
    inferred_ticks: usize,
    deferred_car: usize,
    deferred_live: usize,
    deferred_navigation: usize,
    unresolved_sensor: usize,
    inferred_older: usize,
    startup_can_packets: usize,
    inferred_ready_delay: Option<usize>,
    accel_peak_tick: usize,
    angle_peak_tick: usize,
    torque_peak_tick: usize,
    unmatched_can: usize,
    recorded_steering: usize,
    recorded_accel: usize,
    accel_missing: usize,
    accel_extra: usize,
    steering_extra: usize,
    other_ticks: usize,
    aligned: usize,
    deferred_model: usize,
    deferred_plan: usize,
    paddle_ticks: usize,
    paddle_violations: usize,
    unanchored: usize,
    max_control_age_us: u64,
    max_torque_delta: u8,
    angle_diff_same_command: usize,
    torque_diff_same_command: usize,
    torque_diff_with_authority: usize,
    torque_diff_explained_by_caps: usize,
    ambiguous_mode_diff: usize,
    ambiguous_torque_diff: usize,
    ambiguous_accel_diff: usize,
    ambiguous_angle_diff: usize,
    first_can_mismatch: usize,
    max_raw_delta_hundredths: u16,
    driver_pressed: usize,
    releases: usize,
    lat_active: usize,
    long_active: usize,
    lateral_decision_diff: usize,
    rust_only_active: usize,
    lateral_diff_after_warmup: usize,
    rust_only_long: usize,
    longitudinal_decision_diff: usize,
    frames: usize,
    steering: usize,
    missing: usize,
    compared: usize,
    angle_diff: usize,
    active_diff: usize,
    active_diff_matches_logged_decision: usize,
    angle_delta_over_one_degree: usize,
    accel_delta_over_half: usize,
    torque_diff: usize,
    max_angle_delta_tenths: u16,
    accel_frames: usize,
    accel_compared: usize,
    accel_raw_diff: usize,
    accel_value_diff: usize,
    accel_diff_same_request: usize,
    accel_diff_same_request_and_raw: usize,
    accel_diff_same_request_after_value_diff: usize,
    accel_diff_reused: usize,
    angle_diff_reused: usize,
    large_angle_diff_same_command: usize,
    max_accel_delta_hundredths: u16,
    max_tenths: u16,
    max_accel_diff: f32,
    violations: usize,
    peak_authority: u8,
}

impl Stats {
    fn check_apply_sources(&self, require_direct: bool) -> Result<()> {
        if self.late_apply_receipts != 0 {
            return Err("late carOutput after direct EV4 apply".into());
        }
        if (require_direct || self.direct_apply_stamps != 0)
            && self.direct_apply_stamps != self.applied
        {
            return Err("missing direct sendcan apply clock".into());
        }
        Ok(())
    }

    // Absence from the bounded lookahead is only EOF if no later poll
    // arrives, including across segment boundaries.
    fn observe_poll(&mut self) {
        self.late_apply_receipts += usize::from(self.terminal_direct_apply);
        self.terminal_direct_apply = false;
    }

    fn require_match(&self, require_direct: bool) -> Result<()> {
        self.check_apply_sources(require_direct)?;
        if self.diagnostic_window.is_some()
            || self.applied == 0
            || self.can_audit.ticks != self.applied
            || self.last_apply_unstamped
            || self.missing_apply_receipts > 0
            || self.missing_clamp_receipts > 0
            || self.orphan_apply_receipts > 0
            || self.missing_control > 0
            || self.stamped_ticks != self.applied
            || self.input_stamps != self.steps
            || self.apply_stamps != self.applied
            || self.steps + self.warmup != self.aligned
            || self.unanchored > 0
            || self.stale > 0
            || self.unmatched_can > 0
            || self.missing > 0
            || self.accel_missing > 0
            || self.steering_extra > 0
            || self.accel_extra > 0
        {
            return Err("incomplete comparison or unstamped card inputs".into());
        }
        if self.can_audit.different_ticks > 0
            || self.can_valid.different > 0
            || self.can_timeout.different > 0
        {
            return Err("EV4 CAN validity or complete frame batch differs".into());
        }
        if self.control_audit.command_angle.different > 0
            || self.control_audit.command_accel.different > 0
            || self.control_audit.command_target.different > 0
            || self.control_audit.authority.different > 0
        {
            return Err("EV4 command or authority differs".into());
        }
        if self.angle_diff > 0
            || self.torque_diff > 0
            || self.active_diff > 0
            || self.accel_raw_diff > 0
            || self.accel_value_diff > 0
        {
            return Err("EV4 steering or acceleration fields differ".into());
        }
        Ok(())
    }
}

// The nonblocking ControlsReady write is asynchronous. The camera parser
// reports the actual ready counter independently of the transmitted frames.
// logmessaged delivery can lag, so use the earliest bound among observations.
// Never infer a delay outside the first 100 ms of initialization.
fn ready_delay(times: &[u64], first: u64, markers: &[(u64, usize)]) -> Option<usize> {
    let start = times.partition_point(|t| *t <= first);
    markers
        .iter()
        .filter_map(|(ns, count)| {
            let n = times.partition_point(|t| t <= ns);
            let offset = n.checked_sub(start)?.checked_sub(*count)?;
            (offset <= 10 && times.get(start + offset)?.checked_sub(first)? <= 100_000_000)
                .then_some(offset)
        })
        .min()
}

// Match only measured curvature (controlsState.curvature), unrelated to
// desiredCurvature and to the request/actuator outputs being evaluated.
// A legacy poll can race both carState and the learned vehicle parameters.
#[derive(Default)]
struct Sensors {
    cars: History<Vec<u8>>,
    live: History<Vec<u8>>,
    used: [u64; 2],
}
impl Sensors {
    fn resolve(
        &self,
        stamp: u64,
        poll: u64,
        observed: f32,
        config: &Config,
        tuning: [f64; 3],
    ) -> Result<Option<[u64; 2]>> {
        use openpilot_control_policy::{drive, vehicle::VehicleModel};
        let mut late = None;
        for (ct, c) in self.cars.0.iter().rev().take(3) {
            if *ct < self.used[0] || *ct > stamp || stamp - ct > 30_000_000 {
                continue;
            }
            let msg = serialize::read_message_from_flat_slice(&mut &c[..], ReaderOptions::new())?;
            let event::CarState(cs) = msg.get_root::<event::Reader>()?.which()? else {
                unreachable!()
            };
            let cs = cs?;
            let speed = f64::from(cs.get_v_ego());
            for (lt, l) in self.live.0.iter().rev().take(2) {
                if *lt < self.used[1] || *lt > stamp || stamp - lt > 250_000_000 {
                    continue;
                }
                let msg =
                    serialize::read_message_from_flat_slice(&mut &l[..], ReaderOptions::new())?;
                let event::LiveParameters(lp) = msg.get_root::<event::Reader>()?.which()? else {
                    unreachable!()
                };
                let lp = lp?;
                let mut vm = VehicleModel::new(config.physical.clone());
                vm.update_geometry(f64::from(lp.get_center_to_front_ratio()));
                let base =
                    drive::steer_ratio(f64::from(lp.get_steer_ratio()), tuning[0], tuning[1]);
                let ratio = openpilot_controlsd::controller::speed_ratio(base, tuning[2], speed);
                vm.update(f64::from(lp.get_stiffness_factor()).max(0.1), ratio);
                let angle = (f64::from(cs.get_steering_angle_deg())
                    - f64::from(lp.get_angle_offset_deg()))
                .to_radians();
                if (-vm.curvature(angle, speed, f64::from(lp.get_roll()))? as f32) == observed {
                    // Multiple states can produce exactly the same Float32
                    // curvature. Prefer the most recent matching pair already
                    // published when selfdriveState woke controlsd. A unique
                    // later match remains possible when scheduling was delayed.
                    if *ct <= poll && *lt <= poll {
                        return Ok(Some([*ct, *lt]));
                    }
                    late.get_or_insert([*ct, *lt]);
                }
            }
        }
        Ok(late)
    }
}
// On older logs a producer stamps carrotMan before filling the message.
// If the logger saw the selected carState and then selfdriveState, use
// the navigation publication it had actually seen at this boundary. When
// the logger drains services in batches the selected carState may not yet
// be present. In that case retain the original poll-time estimate.
#[derive(Default)]
struct LegacyPoll {
    car: Option<u64>,
    nav: Option<u64>,
}

impl LegacyPoll {
    fn observe(&mut self, name: &str, stamp: u64) -> Option<(u64, u64)> {
        match name {
            "carState" => self.car = Some(stamp),
            "carrotMan" => self.nav = Some(stamp),
            "selfdriveState" => return self.car.take().zip(self.nav),
            _ => {}
        }
        None
    }
}

fn nav_cutoff(poll: u64, observed: Option<(u64, u64)>, selected_car: u64) -> u64 {
    match observed {
        Some((car, nav)) if car == selected_car && car <= poll => nav.min(poll),
        _ => poll,
    }
}

// The wire uses floor(x + 0.5) on the original double. carOutput
// preserves only a Float32, so a tie here is evidence, not a pairing key.
fn matches_cap(cap: f32, byte: u8) -> bool {
    (f64::from(cap) + 0.5).floor() == f64::from(byte)
}

// The next carOutput describes the previous apply cycle. Capture both
// values at the poll, while the sorted segment lookahead is still present.
// sendcan may arrive after the segment's working set has been discarded.
#[derive(Clone, Copy)]
struct ApplyReceipt {
    stamp: Option<u64>,
    authority: f32,
}

impl ApplyReceipt {
    fn from_next(output: openpilot_cereal::car_capnp::car_output::Reader<'_>) -> Result<Self> {
        let stamp = output.get_previous_apply_mono_time();
        Ok(Self {
            stamp: (stamp != 0).then_some(stamp),
            authority: output.get_actuators_output()?.get_torque_output_can(),
        })
    }
}

// The model and longitudinal plan are stored outside ev4Inputs, but
// both were selected before the same evaluation.
fn control_clock(evaluation: u64, clamp: u64, published: u64, plans: [u64; 2]) -> Result<()> {
    if evaluation == 0
        || evaluation > published
        || (clamp != 0 && !(evaluation..=published).contains(&clamp))
        || plans.iter().any(|&stamp| stamp > evaluation)
    {
        return Err("invalid EV4 input clock".into());
    }
    Ok(())
}

// Lateral activation alone does not imply that the EV4 slew limiter ran.
// A replay using the default evaluation clock cannot certify a missing stamp.
fn replay_used_clamp(bytes: &[u8]) -> Result<bool> {
    let msg = serialize::read_message(bytes, ReaderOptions::new())?;
    let event::ControlsState(cs) = msg.get_root::<event::Reader>()?.which()? else {
        return Err("expected replayed controlsState".into());
    };
    let cs = cs?;
    if !cs.has_ev4_inputs() {
        return Err("missing replayed EV4 inputs".into());
    }
    Ok(cs.get_ev4_inputs()?.get_clamp() != 0)
}

// A final send can be the last complete event. Never substitute its
// publication time for an apply, or silently choose between conflicting clocks.
fn apply_stamp(direct: u64, next: Option<ApplyReceipt>) -> Result<Option<u64>> {
    let following = next.and_then(|receipt| receipt.stamp);
    if direct == 0 {
        return Ok(following);
    }
    if next.is_some() && following != Some(direct) {
        return Err("sendcan and carOutput apply clocks disagree".into());
    }
    Ok(Some(direct))
}

fn apply_clock(stamp: Option<u64>, state: u64, send: u64) -> Result<u64> {
    match stamp {
        None => Ok(state),
        Some(t) if (state..=send).contains(&t) => Ok(t),
        _ => Err("apply outside state/send interval".into()),
    }
}

fn main() -> Result<()> {
    let args: Vec<_> = std::env::args_os().skip(1).collect();
    if args.first().is_some_and(|a| a == "--diagnose-steering") {
        if args[1..]
            .iter()
            .any(|a| a.to_string_lossy().starts_with("--"))
        {
            return Err("steering diagnosis requires unmodified legacy inputs".into());
        }
        let mut trace = steering::Trace::default();
        let baseline = replay(&args[1..], Some(&mut trace), None)?;
        let diagnostic = trace.analyze()?;
        if baseline.missing != 0
            || baseline.steering_extra != 0
            || baseline.active_diff != 0
            || baseline.stale != 0
        {
            return Err("incomplete legacy steering comparison".into());
        }
        let mut shifted = steering::Trace::default();
        let alternate = replay(&args[1..], Some(&mut shifted), Some(&diagnostic))?;
        let comparison = trace.compare(&shifted)?;
        #[derive(serde::Serialize)]
        struct Diagnosis {
            diagnostic_only: bool,
            baseline: Stats,
            timing_assumptions: steering::Report,
            fitted_command_angle_diff: usize,
            fitted_authority_diff: usize,
            fitted_can_different_ticks: usize,
            fitted_angle_diff: usize,
            fitted_torque_diff: usize,
            new_differences: [usize; 2],
        }
        println!(
            "{}",
            serde_json::to_string(&Diagnosis {
                diagnostic_only: true,
                baseline,
                timing_assumptions: diagnostic,
                fitted_command_angle_diff: alternate.control_audit.command_angle.different,
                fitted_authority_diff: alternate.control_audit.authority.different,
                fitted_can_different_ticks: alternate.can_audit.different_ticks,
                fitted_angle_diff: alternate.angle_diff,
                fitted_torque_diff: alternate.torque_diff,
                new_differences: comparison,
            })?
        );
        return Err("unstamped steering diagnosis only, not a strict match".into());
    }
    replay(&args, None, None).map(|_| ())
}

fn replay(
    args: &[std::ffi::OsString],
    mut trace: Option<&mut steering::Trace>,
    shift: Option<&steering::Report>,
) -> Result<Stats> {
    let strict = args.first().is_some_and(|a| a == "--require-match");
    let args = &args[usize::from(strict)..];
    let require_direct = args.first().is_some_and(|a| a == "--require-direct");
    if require_direct && !strict {
        return Err("--require-direct requires --require-match".into());
    }
    let args = &args[usize::from(require_direct)..];
    if args.iter().any(|a| a == "--diagnose-steering") {
        return Err("steering diagnosis must be the only option".into());
    }
    let diagnose = args.first().is_some_and(|a| a == "--diagnose-window");
    let args = &args[usize::from(diagnose)..];
    let recorded_control = args.first().is_some_and(|a| a == "--recorded-control");
    let args = &args[usize::from(recorded_control)..];
    let before_high_speed_curve = args
        .first()
        .is_some_and(|a| a == "--before-high-speed-curve");
    let args = &args[usize::from(before_high_speed_curve)..];
    let before_ev4_transition = args.first().is_some_and(|a| a == "--before-ev4-transition");
    let args = &args[usize::from(before_ev4_transition)..];
    let delay = args
        .first()
        .and_then(|s| s.to_str()?.strip_prefix("--model-delay-us="));
    let model_delay_us = delay
        .map(str::parse::<u64>)
        .transpose()?
        .unwrap_or_default();
    if model_delay_us > 20_000
        || (strict
            && (recorded_control
                || before_high_speed_curve
                || before_ev4_transition
                || delay.is_some()))
    {
        return Err("invalid legacy replay options".into());
    }
    let [root, first, rest @ ..] = &args[usize::from(delay.is_some())..] else {
        return Err("expected standalone package root and rlog.zst".into());
    };
    if diagnose
        && (strict
            || !rest.is_empty()
            || before_high_speed_curve
            || before_ev4_transition
            || delay.is_some())
    {
        return Err("window diagnosis requires a single non-strict stamped segment".into());
    }
    let root = Path::new(root);
    let tmp = tempfile::tempdir()?;
    let mut p = Params::open(tmp.path(), "d")?;
    for (name, value) in [
        ("HyundaiCameraSCC", "1"),
        ("EV4ShudderDamping", "1"),
        ("IsMetric", "1"),
        ("ControlsReady", "0"),
        ("FingerPrints", "{0:{},1:{},2:{},3:{},4:{},5:{},6:{},7:{}}"),
    ] {
        p.put(name, value.as_bytes())?;
    }

    let mut stats = Stats {
        diagnostic_window: diagnose.then(window::Window::default),
        recorded_control,
        model_delay_us,
        before_high_speed_curve,
        before_ev4_transition,
        ..Stats::default()
    };
    // SubMaster delivers at most one update per topic per poll.
    let mut batch = std::collections::BTreeMap::new();
    let mut can = vec![];
    let mut commands = History::default();
    let mut signatures = std::collections::VecDeque::new();
    let mut clocks = Clocks::default();
    let mut previous_send = false;
    let mut state_count = 0;
    let mut first_state = true;
    let mut latched = None;
    let mut sensors = Sensors::default();
    const OTHER: [&str; 5] = [
        "carrotMan",
        "radarState",
        "lateralPlan",
        "selfdriveState",
        "onroadEvents",
    ];
    let mut queues: [Stream; 5] = std::array::from_fn(|_| Stream::default());
    let mut trigger = 0;
    let mut observed_at_poll = None;
    let mut stream_order = LegacyPoll::default();
    let mut model_queue = Stream::default();
    let mut plan_queue = Stream::default();
    let mut output_queue = Stream::default();
    let mut anchors = None;
    let mut prior_control = None;
    let mut previous_accel_diff = false;
    let mut card_state = None;
    let mut model = History::default();
    let mut radar = History::default();
    let mut snapshot = None;
    let mut controls_since_tick = 0usize;
    let mut active = false;

    let mut chain = None;
    let mut events = vec![];
    let mut last = None;
    let mut prior_end = None;
    let mut route = route::Route::default();
    for (index, segment) in std::iter::once(first).chain(rest).enumerate() {
        let mut data = vec![];
        let read = zstd::Decoder::new(File::open(segment)?)?
            .take(256 << 20)
            .read_to_end(&mut data);
        match (&mut stats.diagnostic_window, read) {
            (Some(w), Err(e)) if e.kind() == std::io::ErrorKind::UnexpectedEof => {
                w.truncated_zstd = true
            }
            (_, out) => {
                out?;
            }
        }
        if data.len() == 256 << 20 {
            return Err("oversized segment".into());
        }
        let mut stream = data.as_slice();
        if stream.is_empty() {
            return Err(format!("empty segment {index}").into());
        }

        let mut params = vec![];
        let mut settings = std::collections::BTreeMap::new();
        let mut markers = Vec::new();
        while !stream.is_empty() {
            let start = stream;
            let msg =
                match serialize::read_message_from_flat_slice(&mut stream, ReaderOptions::new()) {
                    Err(e)
                        if stats
                            .diagnostic_window
                            .as_ref()
                            .is_some_and(|w| w.truncated_zstd)
                            && matches!(
                                e.kind,
                                capnp::ErrorKind::PrematureEndOfFile
                                    | capnp::ErrorKind::MessageEndsPrematurely(..)
                            ) =>
                    {
                        if let Some(w) = &mut stats.diagnostic_window {
                            w.tail_bytes = start.len();
                        }
                        break;
                    }
                    result => result?,
                };
            let ev = msg.get_root::<event::Reader>()?;
            let wire = &start[..start.len() - stream.len()];
            if strict {
                route
                    .observe(ev, wire, stream.is_empty(), index == rest.len())
                    .map_err(|e| format!("segment {index}: {e}"))?;
            }
            let dynamic_value::Reader::Struct(d) = ev.into() else {
                unreachable!()
            };
            let Some(field) = d.which()? else { continue };
            let name = field.get_proto().get_name()?.to_str()?;
            if index == 0 && name == "logMessage" {
                if let event::LogMessage(raw) = ev.which()? {
                    let raw = raw?.to_str().unwrap_or_default();
                    if raw.contains("CAN-FD camera TX template ready:") {
                        if let Ok(info) = serde_json::from_str::<serde_json::Value>(raw) {
                            if let Some(count) = info["msg"]
                                .as_str()
                                .and_then(|v| v.strip_prefix("CAN-FD camera TX template ready: "))
                                .and_then(|v| v.split_once(" bus=2 ready_count="))
                                .and_then(|(_, n)| n.parse::<usize>().ok())
                                .filter(|n| (121..=200).contains(n))
                            {
                                markers.push((ev.get_log_mono_time(), count));
                            }
                        }
                    }
                }
            } else if let event::InitData(init) = ev.which()? {
                // Only controller scalars. Never copy the device parameter directory.
                for entry in init?.get_params()?.get_entries()?.iter() {
                    let key = entry.get_key()?.to_str()?;
                    if matches!(
                        key,
                        "AlwaysLateral"
                            | "CustomSR"
                            | "SteerRatioRate"
                            | "SteerRatioHighSpeedRate"
                            | "LatAccelMaxLow"
                            | "LatAccelMaxHigh"
                            | "LatJerkMax"
                            | "ClampEnable"
                            | "ClampMinDistLane"
                            | "ClampMinDistEdge"
                            | "ClampSteerGain"
                            | "ClampSteerAlert"
                            | "CameraOffset"
                            | "EV4ShudderDamping"
                            | "SteerActuatorDelay"
                            | "LatSmoothSec"
                            | "LanelessCentering"
                            | "LatSuspendAngleDeg"
                            | "UseLaneLineCurveSpeed"
                            | "LongTuningKf"
                            | "LongTuningKpV"
                            | "LongTuningKiV"
                            | "CenterToFrontRatio"
                            | "StoppingAccel"
                            | "IsMetric"
                            | "HyundaiCameraSCC"
                            | "CcncClusterDisplay"
                            | "CcncTrafficBackground"
                            | "CcncFrontRadarSide"
                            | "LaneLineCheck"
                            | "CanfdDebug"
                            | "EnableCornerRadar"
                            | "HDPuse"
                            | "PaddleMode"
                            | "AutoTurnControlSpeedTurn"
                            | "JetlinkLaneChangeBoost"
                            | "PocketLaneHold"
                            | "AutoCruiseControl"
                            | "StopGoLongAssist"
                            | "SmoothFinalStop"
                            | "SmoothLeadStop"
                            | "StopGoStartStrength"
                            | "CanfdBlinkerKick"
                            | "CanfdBlinkerKickMode"
                            | "CanfdBlinkerKickModelMode"
                            | "CanfdBlinkerSpas2Only"
                            | "CanfdBlinkerControl"
                            | "AutoBlinkerControl"
                            | "CanfdBlinkerMenuTest"
                            | "CanfdHazardTest"
                            | "SpasSteerTest"
                            | "SpasSteerAssist"
                    ) {
                        let value = entry.get_value()?;
                        if !std::str::from_utf8(value)?.parse::<f64>()?.is_finite() {
                            return Err("invalid setting".into());
                        }
                        settings.insert(key.to_owned(), value.to_vec());
                    }
                }
            } else if name == "carParams" {
                if let event::CarParams(cp) = ev.which()? {
                    let mut builder = capnp::message::Builder::new_default();
                    builder.set_root(cp?)?;
                    params = serialize::write_message_to_words(&builder);
                }
            } else if SERVICES.contains(&name)
                || matches!(name, "can" | "carControl" | "sendcan" | "controlsState")
            {
                // Different publishers interleave. Check each individual stream
                // before sorting, or a reversed frame could look well ordered.
                if strict || diagnose {
                    clocks.publish(name, ev.get_log_mono_time())?;
                }
                events.push((
                    ev.get_log_mono_time(),
                    name,
                    wire.to_vec(),
                    stream_order.observe(name, ev.get_log_mono_time()),
                ));
            }
        }
        events.sort_by_key(|e| e.0);
        if index == 0 {
            if let Some((first, _, _, _)) = events.iter().find(|e| e.1 == "sendcan") {
                let times: Vec<_> = events
                    .iter()
                    .filter(|e| e.1 == "carState")
                    .map(|e| e.0)
                    .collect();
                stats.inferred_ready_delay = ready_delay(&times, *first, &markers);
            }
        }
        if let Some(end) = prior_end {
            if !events
                .iter()
                .any(|(ns, _, _, _)| *ns > end && *ns - end <= 1_000_000_000)
            {
                return Err("missing or out-of-order segment".into());
            }
        }
        let config = Config::decode(&params)?;
        if config.fingerprint != "KIA_EV4" || !config.angle || config.flags & flags::CAMERA_SCC == 0
        {
            return Err("expected camera SCC angle-control EV4".into());
        }

        if let Some(t) = last {
            let start = events.first().ok_or("empty segment")?.0;
            if start < t || start - t > 1_000_000_000 {
                return Err("non-contiguous segments".into());
            }
        }
        let end = events.last().ok_or("empty segment")?.0;
        prior_end = Some(end);
        // Logs interleave publishers across segment boundaries. Retain a tail to
        // sort with the next segment without buffering a whole drive.
        let split = if index == rest.len() {
            events.len()
        } else {
            events.partition_point(|x| x.0 < end.saturating_sub(500_000_000))
        };
        let mut receipts = std::collections::BTreeMap::new();
        let mut previous_output = None;
        let mut apply_receipts = std::collections::BTreeMap::new();
        for (stamp, name, buf, _) in &events {
            if *name != "carOutput" {
                continue;
            }
            let msg = serialize::read_message(&buf[..], ReaderOptions::new())?;
            let event::CarOutput(o) = msg.get_root::<event::Reader>()?.which()? else {
                unreachable!()
            };
            let o = o?;
            if let Some((before, legacy)) = previous_output {
                if stamp - before <= 100_000_000 {
                    if legacy {
                        receipts.insert(before, signature(o.get_actuators_output()?)?);
                    }
                    apply_receipts.insert(before, ApplyReceipt::from_next(o)?);
                }
            }
            previous_output = Some((*stamp, o.get_car_control_mono_time() == 0));
        }
        let current = events.drain(..split);
        let tuning = ["SteerRatioRate", "CustomSR", "SteerRatioHighSpeedRate"].map(|k| {
            settings
                .get(k)
                .and_then(|v| std::str::from_utf8(v).ok()?.parse::<f64>().ok())
                .unwrap_or_default()
        });
        for (key, value) in settings {
            p.put(&key, &value)?;
        }
        if chain.is_none() {
            let interface = ControlInterface::new(
                &config,
                &mut p,
                &root.join("opendbc/car/torque_data"),
                Numerics::load(&root.join("rust/bin/controlsd-numerics"))?,
            )?;
            let controls = Controls::new(config, interface, &mut p)?;
            let vehicle = Hyundai::new(Setup {
                params_bytes: &params,
                settings: Params::open(tmp.path(), "d")?,
                dbc_root: &root.join("rust/bin/radarcan-dbc"),
                fingerprints: &[],
                now_ns: current.as_slice().first().ok_or("empty segment")?.0,
            })?;
            let state = State::new(
                &SERVICES,
                Options {
                    poll: Poll::One("selfdriveState".into()),
                    ..Options::default()
                },
            )?;

            chain = Some((controls, vehicle, state));
        }
        let (controls, vehicle, state) = chain.as_mut().unwrap();
        for (ns, name, packet_bytes, observed_nav) in current {
            last = Some(ns);
            let mut bytes = packet_bytes.as_slice();
            // card reads its subscribers before publishing carOutput, then
            // publishes carState and applies once. carControl is independent:
            // it may arrive during apply, repeat, or be superseded before the next tick.
            match name {
                "selfdriveState" => {
                    trigger = ns;
                    observed_at_poll = observed_nav;
                }

                "modelV2" => {
                    model.push(ns, packet_bytes.clone());
                    model_queue.push(ns, packet_bytes);
                    continue;
                }
                "longitudinalPlan" => {
                    plan_queue.push(ns, packet_bytes);
                    continue;
                }
                "controlsState" => {
                    let m =
                        serialize::read_message_from_flat_slice(&mut bytes, ReaderOptions::new())?;
                    let event::ControlsState(cs) = m.get_root::<event::Reader>()?.which()? else {
                        unreachable!()
                    };
                    let cs = cs?;
                    let times = if cs.has_ev4_inputs() {
                        if trace.is_some()
                            || before_high_speed_curve
                            || before_ev4_transition
                            || model_delay_us != 0
                        {
                            return Err("legacy override with stamped inputs".into());
                        }
                        let t = cs.get_ev4_inputs()?;
                        let sensor = [t.get_car_state(), t.get_live_parameters()];
                        let other = [
                            t.get_carrot_man(),
                            t.get_radar_state(),
                            t.get_lateral_plan(),
                            t.get_selfdrive_state(),
                            t.get_onroad_events(),
                        ];
                        let now = t.get_evaluation();
                        if strict || diagnose {
                            clocks.publish("EV4 evaluation", now)?;
                            if t.get_clamp() != 0 {
                                clocks.publish("EV4 clamp", t.get_clamp())?;
                            }
                        }
                        control_clock(
                            now,
                            t.get_clamp(),
                            ns,
                            [
                                cs.get_lateral_plan_mono_time(),
                                cs.get_longitudinal_plan_mono_time(),
                            ],
                        )?;
                        if sensor.iter().chain(&other).any(|&s| s > now) {
                            return Err("invalid EV4 input clock".into());
                        }
                        Some((sensor, other, now, t.get_clamp()))
                    } else {
                        None
                    };
                    stats.missing_control += usize::from(anchors.is_some());
                    anchors = Some((
                        ns,
                        cs.get_lateral_plan_mono_time(),
                        cs.get_longitudinal_plan_mono_time(),
                        cs.get_curvature(),
                        trigger,
                        observed_at_poll,
                        times,
                    ));
                    continue;
                }
                "radarState" => radar.push(ns, packet_bytes.clone()),
                "carOutput" => {
                    let packet =
                        serialize::read_message_from_flat_slice(&mut bytes, ReaderOptions::new())?;
                    let event::CarOutput(o) = packet.get_root::<event::Reader>()?.which()? else {
                        unreachable!()
                    };
                    let o = o?;
                    let command = o.get_car_control_mono_time();
                    let model_time = o.get_model_mono_time();
                    let radar_time = o.get_radar_state_mono_time();
                    if strict || diagnose {
                        clocks.poll(ns, [command, model_time, radar_time])?;
                    }
                    stats.orphan_apply_receipts +=
                        usize::from(!previous_send && o.get_previous_apply_mono_time() != 0);
                    stats.observe_poll();
                    previous_send = false;
                    stats.last_apply_unstamped = false;
                    let legacy = command == 0 && model_time == 0 && radar_time == 0;
                    let inferred = if legacy {
                        receipts
                            .get(&ns)
                            .and_then(|s| unique_receipt(&signatures, prior_control, ns, *s))
                    } else {
                        None
                    };
                    latched =
                        commands.sample(inferred.unwrap_or(command), legacy && inferred.is_none());
                    snapshot = Some((
                        ns,
                        if legacy && model_delay_us > 0 {
                            let cutoff = ns.saturating_sub(model_delay_us * 1000);
                            stats.model_deferred_at_card +=
                                usize::from(model.0.back().is_some_and(|p| p.0 > cutoff));
                            model
                                .0
                                .iter()
                                .rev()
                                .find(|p| p.0 <= cutoff)
                                .map(|p| p.1.clone())
                        } else {
                            model.sample(model_time, legacy)
                        },
                        radar.sample(radar_time, legacy),
                        inferred.map(|stamp| signatures.back().is_some_and(|e| e.0 != stamp)),
                        legacy,
                        apply_receipts.remove(&ns),
                        [
                            commands.0.back().map_or(0, |p| p.0),
                            model.0.back().map_or(0, |p| p.0),
                            radar.0.back().map_or(0, |p| p.0),
                        ],
                    ));
                    card_state = None;
                    stats.superseded += controls_since_tick.saturating_sub(1usize);
                    controls_since_tick = 0;
                }
                "carState" => {
                    let m =
                        serialize::read_message_from_flat_slice(&mut bytes, ReaderOptions::new())?;
                    let state_event = m.get_root::<event::Reader>()?;
                    let event::CarState(cs) = state_event.which()? else {
                        unreachable!()
                    };
                    let cs = cs?;
                    if strict || diagnose {
                        check_can_valid("carState", state_event, cs)?;
                    }
                    let r = cs.get_radar_input()?;
                    let end = r.get_last_can_mono_time();
                    if first_state && r.get_first_can_mono_time() != 0 {
                        let skip = can.partition_point(|pkt: &Packet| {
                            pkt.mono_time < r.get_first_can_mono_time()
                        });
                        stats.startup_can_packets = skip;
                        can.drain(..skip);
                        first_state = false;
                    }
                    let n = can.partition_point(|pkt: &Packet| pkt.mono_time <= end);
                    let count = r.get_can_packet_count() as usize;
                    if count != n
                        || (n != 0
                            && (can[0].mono_time != r.get_first_can_mono_time()
                                || can[n - 1].mono_time != end))
                    {
                        stats.unmatched_can += 1;
                        stats.first_can_mismatch += usize::from(stats.aligned == 0);
                    }
                    let observed = vehicle.update(&can[..n], ns)?;
                    let observed = observed.get_root_as_reader::<car_state::Reader>()?;
                    state_count += 1;
                    stats.can_valid.record(
                        state_count,
                        f64::from(observed.get_can_valid() != cs.get_can_valid()),
                    );
                    stats.can_timeout.record(
                        state_count,
                        f64::from(observed.get_can_timeout() != cs.get_can_timeout()),
                    );
                    // card::core::step projects the recorded tail into vehicle
                    // state every cycle, even when there is no apply that tick.
                    // commit_state alone does not update Hyundai's soft-hold latch.
                    vehicle.set_soft_hold(cs.get_soft_hold_active());
                    vehicle.commit_state(cs)?;
                    can.drain(..n);
                    card_state = Some((ns, packet_bytes.clone()));
                }
                _ => {}
            }
            if name == "carState" {
                sensors.cars.push(ns, packet_bytes);
                continue;
            }
            if name == "liveParameters" {
                sensors.live.push(ns, packet_bytes);
                continue;
            }
            if let Some(i) = OTHER.iter().position(|&k| k == name) {
                queues[i].push(ns, packet_bytes);
                continue;
            }
            if name == "carOutput" {
                output_queue.push(ns, packet_bytes);
                continue;
            }
            if SERVICES.contains(&name) {
                batch.insert(name, packet_bytes);
                continue;
            }
            let msg = serialize::read_message_from_flat_slice(&mut bytes, ReaderOptions::new())?;
            let root = msg.get_root::<event::Reader>()?;
            match root.which()? {
                event::Can(list) => {
                    let mut frames = vec![];
                    for f in list?.iter() {
                        frames.push(Frame {
                            address: f.get_address(),
                            bus: f.get_src(),
                            data: f.get_dat()?.to_vec(),
                        });
                    }
                    can.push(Packet {
                        mono_time: ns,
                        frames,
                    });
                }
                event::CarControl(original) => {
                    let Some((stamp, mt, lt, observed, poll, nav, times)) = anchors.take() else {
                        stats.unanchored += 1;
                        continue;
                    };
                    let reference = original?;
                    if times.is_some_and(|t| t.3 != 0) && !reference.get_lat_active() {
                        return Err("EV4 clamp timestamp while lateral control inactive".into());
                    }
                    if ns - stamp > 100_000_000 || mt > stamp || lt > stamp {
                        return Err("invalid controller timestamps".into());
                    }
                    if let Some(w) = &mut stats.diagnostic_window {
                        let (sensor, other, _, _) =
                            times.ok_or("window requires stamped controls")?;
                        let available = |q: &Stream, t: u64| {
                            t != 0 && (t == q.consumed || q.pending.iter().any(|v| v.0 == t))
                        };
                        let complete = available(&model_queue, mt)
                            && available(&plan_queue, lt)
                            && queues.iter().zip(other).all(|(q, t)| available(q, t))
                            && [&sensors.cars, &sensors.live]
                                .into_iter()
                                .zip(sensor)
                                .all(|(q, t)| t != 0 && q.0.iter().any(|v| v.0 == t));
                        if !w.complete_input(complete, stats.aligned > 0)? {
                            continue;
                        }
                    }
                    stats.deferred_model +=
                        usize::from(model_queue.pending.back().is_some_and(|v| v.0 > mt));
                    stats.deferred_plan +=
                        usize::from(plan_queue.pending.back().is_some_and(|v| v.0 > lt));
                    if let Some(b) = model_queue.take(mt)? {
                        batch.insert("modelV2", b);
                    }
                    if let Some(b) = plan_queue.take(lt)? {
                        batch.insert("longitudinalPlan", b);
                    }
                    let resolved = if let Some((sensor, _, _, _)) = times {
                        Some(sensor)
                    } else {
                        sensors.resolve(stamp, poll, observed, &controls.config, tuning)?
                    };
                    stats.unresolved_sensor += usize::from(resolved.is_none());
                    for (i, (name, history)) in [
                        ("carState", &sensors.cars),
                        ("liveParameters", &sensors.live),
                    ]
                    .into_iter()
                    .enumerate()
                    {
                        if let Some((latest, _)) = history.0.back() {
                            let t = resolved.map_or(*latest, |s| s[i]);
                            if t < sensors.used[i] {
                                return Err("sensor time reversed".into());
                            }
                            if t != *latest {
                                if i == 0 {
                                    stats.deferred_car += 1;
                                } else {
                                    stats.deferred_live += 1;
                                }
                            }
                            if sensors.used[i] != t {
                                batch.insert(
                                    name,
                                    history.sample(t, false).ok_or("missing sensor")?,
                                );
                                sensors.used[i] = t;
                            }
                        } else if times.is_some_and(|t| t.0[i] != 0) {
                            return Err("missing stamped sensor".into());
                        }
                    }
                    for (i, q) in queues.iter_mut().enumerate() {
                        // controlsd polls selfdriveState. A navigation update
                        // created during computation belongs to the next poll.
                        let target = if let Some((_, other, _, _)) = times {
                            other[i]
                        } else {
                            let cutoff = if OTHER[i] == "carrotMan" {
                                let t = nav_cutoff(poll, nav, sensors.used[0]);
                                stats.deferred_navigation += usize::from(
                                    q.pending
                                        .iter()
                                        .any(|(stamp, _)| *stamp > t && *stamp <= poll),
                                );
                                t
                            } else {
                                ns
                            };
                            q.pending
                                .iter()
                                .rev()
                                .find(|(t, _)| *t <= cutoff)
                                .map_or(q.consumed, |v| v.0)
                        };
                        if let Some(b) = q.take(target)? {
                            batch.insert(OTHER[i], b);
                        }
                    }
                    let output_cutoff = times.map_or(poll, |(_, other, _, _)| other[3]);
                    let output_cutoff = if output_cutoff != 0 { output_cutoff } else { ns };
                    let output_target = output_queue
                        .pending
                        .iter()
                        .rev()
                        .find(|(t, _)| *t <= output_cutoff)
                        .map_or(output_queue.consumed, |v| v.0);
                    if let Some(b) = output_queue.take(output_target)? {
                        batch.insert("carOutput", b);
                    }
                    stats.aligned += 1;
                    let now = times.map_or(ns, |v| v.2) as f64 * 1e-9;
                    state.update(now, &batch.values().map(|b| b.to_vec()).collect::<Vec<_>>())?;
                    batch.clear();

                    if ![
                        "carState",
                        "modelV2",
                        "longitudinalPlan",
                        "lateralPlan",
                        "selfdriveState",
                        "liveParameters",
                    ]
                    .iter()
                    .all(|k| state.topic(k).is_ok_and(|t| t.seen))
                    {
                        stats.warmup += 1;
                        continue;
                    }
                    let event::CarState(cs) = state.topic("carState")?.event()?.which()? else {
                        unreachable!()
                    };
                    let cs = cs?;

                    let mut input = input_decode::decode(state, now)?;
                    if let Some((sensor, other, _, clamp)) = times {
                        if !sensor.contains(&0) && !other.contains(&0) && mt != 0 && lt != 0 {
                            stats.input_stamps += 1;
                        }
                        input.clamp_time = (clamp != 0).then_some(clamp as f64 * 1e-9);
                    }
                    if before_high_speed_curve {
                        input.curve_clear = false;
                    }
                    stats.current_transition_inputs += usize::from(input.transition.current);
                    if before_ev4_transition {
                        input.transition.current = false;
                    }
                    if shift.is_some_and(|s| s.probe_clamp(ns)) {
                        // Clamp is evaluated before controlsState is constructed.
                        let earliest = [poll, mt, lt, sensors.used[0], sensors.used[1]]
                            .into_iter()
                            .max()
                            .unwrap_or(0);
                        input.clamp_time = Some(steering::clamp_time(stamp, earliest, stats.steps));
                    }
                    let command = controls.control(&input, &mut p)?;
                    if !command.errors.is_empty() {
                        return Err("control error".into());
                    }
                    let published =
                        publication::publish(controls, &input, &command, &mut p, || ns)?;
                    if times.is_some_and(|t| t.3 == 0) && replay_used_clamp(&published[0])? {
                        stats.missing_clamp_receipts += 1;
                    }
                    let packet = serialize::read_message(&published[1][..], ReaderOptions::new())?;
                    let event::CarControl(cc) = packet.get_root::<event::Reader>()?.which()? else {
                        unreachable!()
                    };
                    let cc = cc?;
                    if let Some(w) = &mut stats.diagnostic_window {
                        w.command(cc, reference)?;
                    }
                    stats.control_audit.command(
                        stats.steps + 1,
                        &input,
                        tuning[1].is_finite() && tuning[1] > 10.,
                        cc.get_actuators()?,
                        reference.get_actuators()?,
                    )?;
                    if cs.get_paddle_pause() {
                        stats.paddle_ticks += 1;
                        stats.paddle_violations += usize::from(
                            cc.get_actuators()?.get_accel() != 0.
                                || cc.get_actuators()?.get_long_control_state()?
                                    != car_control::actuators::LongControlState::Off,
                        );
                    }
                    if signatures.len() == 32 {
                        signatures.pop_front();
                    }
                    signatures.push_back((ns, signature(reference.get_actuators()?)?));
                    commands.push(ns, (ns, packet_bytes.clone(), published[1].clone()));
                    controls_since_tick += 1;
                    stats.steps += 1;
                    if cc.get_lat_active() && !reference.get_lat_active() {
                        stats.rust_only_active += 1;
                    }
                    stats.lateral_diff_after_warmup += usize::from(
                        stats.steps > 300 && cc.get_lat_active() != reference.get_lat_active(),
                    );
                    stats.rust_only_long +=
                        usize::from(cc.get_long_active() && !reference.get_long_active());
                    stats.driver_pressed += usize::from(cs.get_steering_pressed());
                    stats.releases += usize::from(active && !cc.get_lat_active());
                    active = cc.get_lat_active();
                    stats.lat_active += usize::from(active);
                    stats.long_active += usize::from(cc.get_long_active());
                    stats.lateral_decision_diff +=
                        usize::from(active != reference.get_lat_active());
                    stats.longitudinal_decision_diff +=
                        usize::from(cc.get_long_active() != reference.get_long_active());
                    stats.max_accel_diff = stats.max_accel_diff.max(
                        (cc.get_actuators()?.get_accel() - reference.get_actuators()?.get_accel())
                            .abs(),
                    );
                }
                event::Sendcan(list) => {
                    previous_send = true;
                    let frames = list?;
                    let mut steering = frames
                        .iter()
                        .filter(|f| f.get_src() == 0 && f.get_address() == 0xcb);
                    let mut accel = frames
                        .iter()
                        .filter(|f| f.get_src() == 0 && f.get_address() == 0x1a0);
                    let frame = steering.next();
                    let scc = accel.next();
                    stats.recorded_accel += usize::from(scc.is_some());
                    if steering.next().is_some() || accel.next().is_some() {
                        return Err("duplicate control frame".into());
                    }
                    // card sets ControlsReady after the first initialized state
                    // update. Empty startup cycles still advance the controller.
                    if stats.applied == stats.inferred_ready_delay.unwrap_or(0) {
                        p.put("ControlsReady", b"1")?;
                    }
                    if frame.is_none() && scc.is_none() {
                        stats.other_ticks += 1;
                    }
                    stats.recorded_steering += usize::from(frame.is_some());
                    let (
                        Some((out_ns, Some(m), Some(r), inferred, legacy, receipt, latest)),
                        Some((cs_ns, cs)),
                        Some((control_ns, original, recomputed)),
                    ) = (snapshot.take(), card_state.take(), latched.take())
                    else {
                        if diagnose && stats.applied != 0 {
                            return Err("missing card input inside EV4 window".into());
                        }
                        stats.stale += 1;
                        continue;
                    };
                    if !(control_ns <= out_ns
                        && out_ns <= cs_ns
                        && cs_ns <= ns
                        && ns - control_ns <= 100_000_000
                        && ns - cs_ns <= 100_000_000)
                    {
                        if diagnose && stats.applied != 0 {
                            return Err("missing card input inside EV4 window".into());
                        }
                        stats.stale += 1;
                        continue;
                    }
                    stats.max_control_age_us =
                        stats.max_control_age_us.max((ns - control_ns) / 1000);
                    let reused = prior_control == Some(control_ns);
                    stats.reused += usize::from(reused);
                    prior_control = Some(control_ns);
                    macro_rules! read_event {
                        ($buf:ident, $kind:ident) => {
                            let $buf = serialize::read_message(&$buf[..], ReaderOptions::new())?;
                            let event::$kind($buf) = $buf.get_root::<event::Reader>()?.which()?
                            else {
                                unreachable!()
                            };
                            let $buf = $buf?;
                        };
                    }
                    read_event!(cs, CarState);
                    if strict || diagnose {
                        check_can_valid("sendcan", root, cs)?;
                    }
                    read_event!(original, CarControl);
                    read_event!(recomputed, CarControl);
                    read_event!(m, ModelV2);
                    read_event!(r, RadarState);
                    stats.stamped_ticks += usize::from(!legacy);
                    let ambiguous =
                        legacy && control_ns > cs.get_radar_input()?.get_receive_mono_time();
                    if ambiguous {
                        stats.ambiguous += 1;
                    }
                    stats.applied += 1;
                    stats.inferred_ticks += usize::from(inferred.is_some());
                    stats.inferred_older += usize::from(inferred == Some(true));
                    let cc = recomputed;
                    let reference = original;
                    let applied = if recorded_control { reference } else { cc };
                    let direct = root.get_sendcan_apply_mono_time();
                    let apply_time = apply_stamp(direct, receipt)?;
                    stats.direct_apply_stamps += usize::from(direct != 0);
                    stats.terminal_direct_apply = direct != 0 && receipt.is_none();
                    stats.apply_stamps += usize::from(apply_time.is_some());
                    stats.missing_apply_receipts += usize::from(apply_time.is_none());
                    stats.last_apply_unstamped = apply_time.is_none();
                    let applied_ns = match shift {
                        Some(s) => s.probe_apply(stats.applied, cs_ns, ns)?,
                        None => apply_clock(apply_time, cs_ns, ns)?,
                    };
                    let output = vehicle.apply(ApplyInput {
                        // Synthetic apply offsets have no validated diagnostic clock.
                        park_can_ns: None,
                        control: applied,
                        now_ns: applied_ns,
                        monotonic_ns: applied_ns,
                        model: Some(m),
                        radar: Some(r),
                        subscribers: None,
                        initialized: true,
                        lateral_ready: true,
                        impact_reboot: false,
                        vision: None,
                    })?;
                    if let Some(trace) = trace.as_deref_mut() {
                        if !legacy || apply_time.is_some() {
                            return Err("expected unstamped card input".into());
                        }
                        trace.apply(&vehicle, applied, m, cs_ns, ns, applied_ns)?;
                    }
                    vehicle.take_logs();
                    let act = output
                        .actuators
                        .get_root_as_reader::<car_control::actuators::Reader>()?;
                    let expected = frames
                        .iter()
                        .map(|f| {
                            Ok(Frame {
                                address: f.get_address(),
                                bus: f.get_src(),
                                data: f.get_dat()?.to_vec(),
                            })
                        })
                        .collect::<Result<Vec<_>>>()?;
                    let timing = audit::Window {
                        received: cs.get_radar_input()?.get_receive_mono_time(),
                        output: out_ns,
                        latest,
                        legacy,
                        applied: apply_time.is_some(),
                        reused,
                    };
                    stats.can_audit.compare_window(
                        &expected,
                        &output.can,
                        &vehicle.state.inputs.pt.dbc,
                        timing,
                    )?;
                    if let Some(w) = &mut stats.diagnostic_window {
                        let c = &mut vehicle.controller;
                        w.observe(
                            &mut c.writer.packer,
                            &mut c.frame,
                            f64::from(cs.get_steering_torque()),
                            &expected,
                            &output.can,
                            timing,
                        )?;
                    }
                    stats.frames += output.can.len();
                    if let Some(ApplyReceipt { authority, .. }) = receipt {
                        stats.control_audit.authority.record(
                            stats.applied,
                            f64::from(act.get_torque_output_can() - authority),
                        );
                    }
                    let degrees = act.get_steering_angle_deg();
                    if !degrees.is_finite() || degrees.abs() > 175. || !act.get_accel().is_finite()
                    {
                        stats.violations += 1;
                    }
                    let generated = output.can.iter().find(|f| f.bus == 0 && f.address == 0x1a0);
                    stats.accel_frames += usize::from(generated.is_some());
                    if let (Some(f), Some(g)) = (generated, scc) {
                        let (raw, value) = acceleration(&f.data)?;
                        let (rr, v) = acceleration(g.get_dat()?)?;
                        stats.accel_compared += 1;
                        stats.accel_delta_over_half += usize::from(v.abs_diff(value) > 50);
                        stats.accel_raw_diff += usize::from(rr != raw);
                        stats.accel_value_diff += usize::from(v != value);
                        if v != value {
                            let same = applied.get_long_active() == reference.get_long_active()
                                && applied.get_actuators()?.get_accel()
                                    == reference.get_actuators()?.get_accel();
                            stats.accel_diff_same_request += usize::from(same);
                            stats.accel_diff_same_request_and_raw += usize::from(same && rr == raw);
                            stats.accel_diff_same_request_after_value_diff +=
                                usize::from(same && previous_accel_diff);
                            stats.accel_diff_reused += usize::from(reused);
                        }
                        // The jerk limiter can carry a difference across SCC publications.
                        previous_accel_diff = v != value;
                        stats.ambiguous_accel_diff += usize::from(ambiguous && v != value);
                        stats.max_raw_delta_hundredths =
                            stats.max_raw_delta_hundredths.max(rr.abs_diff(raw));
                        if v.abs_diff(value) > stats.max_accel_delta_hundredths {
                            stats.accel_peak_tick = stats.applied;
                        }
                        stats.max_accel_delta_hundredths =
                            stats.max_accel_delta_hundredths.max(v.abs_diff(value));
                    }
                    if let Some(f) = output.can.iter().find(|f| f.bus == 0 && f.address == 0xcb) {
                        let (raw, mode, torque) = angle(&f.data)?;
                        stats.steering += 1;
                        stats.max_tenths = stats.max_tenths.max(raw.unsigned_abs());
                        stats.peak_authority = stats.peak_authority.max(torque);
                        if torque > 250
                            || raw.unsigned_abs() > 1750
                            || (!applied.get_lat_active() && (mode == 2 || torque != 0))
                            || (mode == 2 && (f32::from(raw) * 0.1 - degrees).abs() > 0.051)
                        {
                            stats.violations += 1;
                        }
                        let Some(frame) = frame else { continue };
                        let reference_active = reference.get_lat_active();
                        let (r, m, t) = angle(frame.get_dat()?)?;
                        if let Some(trace) = trace.as_deref_mut() {
                            trace.frame(control_ns, raw, r, torque, t)?;
                        }
                        stats.compared += 1;
                        if raw.abs_diff(r) > stats.max_angle_delta_tenths {
                            stats.angle_peak_tick = stats.applied;
                        }
                        if t.abs_diff(torque) > stats.max_torque_delta {
                            stats.torque_peak_tick = stats.applied;
                        }
                        stats.max_angle_delta_tenths =
                            stats.max_angle_delta_tenths.max(raw.abs_diff(r));
                        // Diagnostic only. Equal current requests do not imply
                        // equal previous state or the same model receipt.
                        let same_command = applied.get_lat_active() == reference.get_lat_active()
                            && applied.get_actuators()?.get_steering_angle_deg()
                                == reference.get_actuators()?.get_steering_angle_deg();
                        stats.angle_diff_same_command += usize::from(raw != r && same_command);
                        stats.torque_diff_same_command += usize::from(torque != t && same_command);
                        if torque != t {
                            if let Some(ApplyReceipt { authority: cap, .. }) = receipt {
                                stats.torque_diff_with_authority += 1;
                                stats.torque_diff_explained_by_caps += usize::from(
                                    matches_cap(cap, t)
                                        && matches_cap(act.get_torque_output_can(), torque),
                                );
                            }
                        }
                        stats.angle_diff_reused += usize::from(reused && raw != r);
                        stats.large_angle_diff_same_command +=
                            usize::from(same_command && raw.abs_diff(r) > 10);
                        stats.angle_diff += usize::from(raw != r);
                        stats.ambiguous_angle_diff += usize::from(ambiguous && raw != r);
                        stats.ambiguous_mode_diff += usize::from(ambiguous && mode != m);
                        stats.ambiguous_torque_diff += usize::from(ambiguous && torque != t);
                        stats.active_diff += usize::from(mode != m);
                        stats.active_diff_matches_logged_decision +=
                            usize::from(mode != m && (mode == 2) == reference_active);
                        stats.angle_delta_over_one_degree += usize::from(raw.abs_diff(r) > 10);
                        stats.max_torque_delta = stats.max_torque_delta.max(t.abs_diff(torque));
                        stats.torque_diff += usize::from(torque != t);
                        stats.control_audit.torque(
                            stats.applied,
                            cs.get_steering_pressed(),
                            vehicle.controller.steering.authority.recovering,
                            reused,
                            apply_time.is_some(),
                            i16::from(torque) - i16::from(t),
                        );
                    }
                }
                _ => {}
            }
        }
    }
    stats.missing_control += usize::from(anchors.is_some());
    stats.missing = stats.recorded_steering - stats.compared;
    stats.accel_missing = stats.recorded_accel - stats.accel_compared;
    stats.accel_extra = stats.accel_frames - stats.accel_compared;
    stats.steering_extra = stats.steering - stats.compared;
    if trace.is_none() {
        println!("{}", serde_json::to_string(&stats)?);
    }
    if let Some(w) = &stats.diagnostic_window {
        stats.check_apply_sources(false)?;
        if !w.agrees()
            || stats.paddle_violations != 0
            || stats.violations != 0
            || stats.unanchored != 0
            || stats.missing_control != 0
            || stats.missing_clamp_receipts != 0
            || stats.input_stamps != stats.steps
            || stats.apply_stamps != stats.applied
            || stats.stamped_ticks != stats.applied
        {
            return Err("incomplete or differing EV4 diagnostic suffix".into());
        }
        return Err("partial recording diagnosis only, not a strict match".into());
    }
    if stats.lateral_decision_diff != 0 || stats.longitudinal_decision_diff != 0 {
        return Err("activation decisions differ".into());
    }
    if stats.paddle_violations != 0
        || stats.violations != 0
        || stats.compared == 0
        || stats.steps == 0
        || stats.steering == 0
        || stats.accel_compared == 0
    {
        return Err("invalid output or no comparable steering data".into());
    }
    if strict {
        stats.require_match(require_direct)?;
    }
    Ok(stats)
}

#[cfg(test)]
mod tests {
    #[test]
    fn publication_validity_follows_the_latched_bus_state() {
        for valid in [false, true] {
            for bus in [false, true] {
                let mut state = capnp::message::Builder::new_default();
                let mut root = state.init_root::<event::Builder>();
                root.set_valid(valid);
                root.init_car_state().set_can_valid(bus);
                let ev = state.get_root_as_reader::<event::Reader>().unwrap();
                let event::CarState(cs) = ev.which().unwrap() else {
                    unreachable!();
                };
                let cs = cs.unwrap();
                assert_eq!(check_can_valid("carState", ev, cs).is_ok(), valid == bus);
                let mut send = capnp::message::Builder::new_default();
                let mut root = send.init_root::<event::Builder>();
                root.set_valid(valid);
                root.init_sendcan(0);
                let ev = send.get_root_as_reader::<event::Reader>().unwrap();
                assert_eq!(check_can_valid("sendcan", ev, cs).is_ok(), valid == bus);
            }
        }
    }

    #[test]
    fn apply_receipt_survives_a_segment_split_between_poll_and_send() {
        use capnp::message::Builder;
        let mut message = Builder::new_default();
        let mut output = message.init_root::<event::Builder>().init_car_output();
        output.set_previous_apply_mono_time(105);
        output.init_actuators_output().set_torque_output_can(157.25);
        let bytes = serialize::write_message_to_words(&message);
        let snapshot = {
            let msg = serialize::read_message(&bytes[..], ReaderOptions::new()).unwrap();
            let event::CarOutput(o) = msg.get_root::<event::Reader>().unwrap().which().unwrap()
            else {
                unreachable!()
            };
            let mut lookahead = std::collections::BTreeMap::new();
            lookahead.insert(100, ApplyReceipt::from_next(o.unwrap()).unwrap());
            lookahead.remove(&100)
        };
        let receipt = snapshot.unwrap();
        assert_eq!(apply_clock(receipt.stamp, 103, 106).unwrap(), 105);
        assert_eq!(receipt.authority, 157.25);
        assert!(apply_clock(receipt.stamp, 106, 107).is_err());
        let mut missing = Builder::new_default();
        let output = missing
            .init_root::<openpilot_cereal::car_capnp::car_output::Builder>()
            .into_reader();
        assert!(ApplyReceipt::from_next(output).unwrap().stamp.is_none());
    }

    #[test]
    fn selected_plans_precede_evaluation_and_slew_precedes_publication() {
        for clamp in [0, 20, 23, 25] {
            assert!(control_clock(20, clamp, 25, [19, 20]).is_ok());
        }
        for clamp in [19, 26] {
            assert!(control_clock(20, clamp, 25, [19, 20]).is_err());
        }
        for plans in [[21, 20], [19, 21]] {
            assert!(control_clock(20, 22, 25, plans).is_err());
        }
    }

    #[test]
    fn replay_distinguishes_skipped_slew_from_a_substituted_clock() {
        for clamp in [0, 20] {
            let mut msg = capnp::message::Builder::new_default();
            msg.init_root::<event::Builder>().init_controls_state();
            assert!(replay_used_clamp(&serialize::write_message_to_words(&msg)).is_err());
            let mut cs = msg.init_root::<event::Builder>().init_controls_state();
            let mut inputs = cs.reborrow().init_ev4_inputs();
            inputs.set_evaluation(20);
            inputs.set_clamp(clamp);
            assert_eq!(
                replay_used_clamp(&serialize::write_message_to_words(&msg)).unwrap(),
                clamp != 0
            );
        }
    }

    #[test]
    fn delayed_camera_log_does_not_shift_earliest_observation() {
        let times: Vec<_> = (0..200).map(|i| i * 10_000_000).collect();
        assert_eq!(
            ready_delay(&times, 1, &[(1_250_000_000, 121), (1_290_000_000, 122)]),
            Some(4)
        );
        assert_eq!(ready_delay(&times, 1, &[(1_450_000_000, 121)]), None);
        assert_eq!(ready_delay(&times, 1, &[]), None);
    }

    use super::*;
    #[test]
    fn next_output_must_not_hide_missing_direct_clocks_or_late_polls() {
        let mut stats = Stats {
            applied: 2,
            apply_stamps: 2,
            ..Stats::default()
        };
        // An entirely old recording can still be inspected in its own mode.
        assert!(stats.check_apply_sources(false).is_ok());
        assert!(stats.check_apply_sources(true).is_err());
        stats.direct_apply_stamps = 1;
        assert!(stats.check_apply_sources(false).is_err());
        stats.direct_apply_stamps = 2;
        stats.terminal_direct_apply = true;
        assert!(stats.check_apply_sources(true).is_ok());
        stats.observe_poll();
        stats.observe_poll();
        assert_eq!(stats.late_apply_receipts, 1);
        assert!(!stats.terminal_direct_apply);
        assert!(stats.check_apply_sources(false).is_err());
    }

    #[test]
    fn strict_matching_rejects_unstamped_missing_extra_and_mismatched_fields() {
        let valid = || {
            let mut stats = Stats {
                applied: 1,
                steps: 1,
                aligned: 1,
                stamped_ticks: 1,
                input_stamps: 1,
                apply_stamps: 1,
                ..Stats::default()
            };
            stats.can_audit.ticks = 1;
            stats
        };
        assert!(valid().require_match(false).is_ok());
        assert!(valid().require_match(true).is_err());
        let mut new = valid();
        new.direct_apply_stamps = 1;
        assert!(new.require_match(true).is_ok());
        let faults: &[fn(&mut Stats)] = &[
            |s| s.diagnostic_window = Some(window::Window::default()),
            |s| s.stamped_ticks = 0,
            |s| s.last_apply_unstamped = true,
            |s| s.missing_control = 1,
            |s| s.orphan_apply_receipts = 1,
            |s| s.missing_clamp_receipts = 1,
            |s| s.missing_apply_receipts = 1,
            |s| s.can_audit.different_ticks = 1,
            |s| s.control_audit.command_accel.record(1, 0.1),
            |s| s.input_stamps = 0,
            |s| s.apply_stamps = 0,
            |s| s.accel_missing = 1,
            |s| s.steering_extra = 1,
            |s| s.torque_diff = 1,
            |s| s.active_diff = 1,
            |s| s.accel_raw_diff = 1,
        ];
        for fault in faults {
            let mut stats = valid();
            fault(&mut stats);
            assert!(stats.require_match(false).is_err());
        }
    }

    #[test]
    fn navigation_publication_races_the_control_poll() {
        let mut order = LegacyPoll::default();
        order.observe("carrotMan", 10);
        order.observe("carState", 15);
        let receipt = order.observe("selfdriveState", 20);
        // The new message was created at 19 but logged after the poll.
        order.observe("carrotMan", 19);
        assert_eq!(nav_cutoff(20, receipt, 15), 10);
        // No coherent carState boundary in a batch of selfdriveState events.
        assert_eq!(nav_cutoff(21, order.observe("selfdriveState", 21), 15), 21);
        assert_eq!(nav_cutoff(20, receipt, 12), 20);
        assert_eq!(nav_cutoff(20, Some((15, 25)), 15), 20);
        order.observe("carState", 25);
        assert_eq!(nav_cutoff(30, order.observe("selfdriveState", 30), 25), 19);
    }

    #[test]
    fn tied_curvature_uses_pre_poll_state_without_discarding_unique_late_input() {
        use openpilot_cereal::car_capnp::car_params;
        let mut params = capnp::message::Builder::new_default();
        let mut cp = params.init_root::<car_params::Builder<'_>>();
        cp.set_brand("hyundai");
        cp.set_car_fingerprint("KIA_EV4");
        cp.set_mass(1800.);
        cp.set_wheelbase(3.);
        cp.set_center_to_front(1.5);
        cp.set_tire_stiffness_front(80000.);
        cp.set_tire_stiffness_rear(80000.);
        cp.set_steer_ratio(15.);
        let config = Config::decode(&serialize::write_message_to_words(&params)).unwrap();
        let mut sensors = Sensors::default();
        let mut live = capnp::message::Builder::new_default();
        let mut lp = live
            .init_root::<event::Builder<'_>>()
            .init_live_parameters();
        lp.set_steer_ratio(15.);
        lp.set_stiffness_factor(1.);
        sensors
            .live
            .push(4, serialize::write_message_to_words(&live));
        for (t, v) in [(10, 12.), (20, 12.5)] {
            let mut msg = capnp::message::Builder::new_default();
            msg.init_root::<event::Builder<'_>>()
                .init_car_state()
                .set_v_ego(v);
            sensors
                .cars
                .push(t, serialize::write_message_to_words(&msg));
        }
        assert_eq!(
            sensors.resolve(22, 15, 0., &config, [0.; 3]).unwrap(),
            Some([10, 4])
        );
        assert_eq!(
            sensors.resolve(22, 21, 0., &config, [0.; 3]).unwrap(),
            Some([20, 4])
        );
        sensors.used = [20, 4];
        assert_eq!(
            sensors.resolve(22, 15, 0., &config, [0.; 3]).unwrap(),
            Some([20, 4])
        );
    }

    #[test]
    fn authority_diagnostic_rounds_without_truncation_or_tolerance() {
        assert!(matches_cap(234.5, 235));
        assert!(!matches_cap(234.5, 234));
        assert!(matches_cap(234.499, 234));
        assert!(!matches_cap(f32::NAN, 0));
    }

    #[test]
    fn direct_apply_survives_eof_and_cross_checks_following_output() {
        let next = Some(ApplyReceipt {
            stamp: Some(105),
            authority: 0.,
        });
        assert_eq!(apply_stamp(105, None).unwrap(), Some(105));
        assert_eq!(apply_stamp(105, next).unwrap(), Some(105));
        assert_eq!(apply_stamp(0, next).unwrap(), Some(105));
        assert_eq!(apply_stamp(0, None).unwrap(), None);
        assert!(apply_stamp(106, next).is_err());
        assert!(apply_stamp(
            105,
            Some(ApplyReceipt {
                stamp: None,
                authority: 0.
            })
        )
        .is_err());
    }

    #[test]
    fn apply_time_belongs_to_exactly_one_tick() {
        assert_eq!(apply_clock(Some(15), 10, 20).unwrap(), 15);
        assert_eq!(apply_clock(None, 10, 20).unwrap(), 10);
        assert!(apply_clock(Some(9), 10, 20).is_err());
        assert!(apply_clock(Some(21), 10, 20).is_err());
    }
    #[test]
    fn receipt_must_be_unique_recent_and_monotonic() {
        let key = Signature([0; 5]);
        let mut samples = std::collections::VecDeque::from([(7, key), (9, Signature([1; 5]))]);
        assert_eq!(unique_receipt(&samples, None, 10, key), Some(7));
        assert_eq!(unique_receipt(&samples, Some(8), 10, key), None);
        assert_eq!(unique_receipt(&samples, None, 100_000_008, key), None);
        samples.push_back((11, key));
        assert_eq!(unique_receipt(&samples, None, 12, key), None);
    }
    #[test]
    fn never_substitute_a_later_command_for_a_missing_receipt() {
        let mut history = History::default();
        history.push(100, 1);
        history.push(105, 2);
        assert_eq!(history.sample(100, false), Some(1));
        assert_eq!(history.sample(101, false), None);
        assert_eq!(history.sample(0, false), None);
        assert_eq!(history.sample(0, true), Some(2));
    }

    #[test]
    fn recorded_plan_defers_newer_input_and_rejects_missing_or_reversed_time() {
        let mut stream = Stream::default();
        stream.push(5, vec![1]);
        stream.push(10, vec![2]);
        stream.push(12, vec![3]);
        assert_eq!(stream.take(10).unwrap(), Some(vec![2]));
        assert_eq!(stream.take(10).unwrap(), None);
        assert!(stream.take(9).is_err());
        assert!(stream.take(11).is_err());
        assert_eq!(stream.take(12).unwrap(), Some(vec![3]));
    }

    #[test]
    fn reject_short_frames_and_decode_signed_angles_and_both_accelerations() {
        assert!(angle(&[0; 23]).is_err());
        assert!(acceleration(&[0; 31]).is_err());
        let mut lfa = [0; 24];
        lfa[3..7].copy_from_slice(&[0x20, 0x2a, 0x39, 90]);
        assert_eq!(angle(&lfa).unwrap(), (-1750, 2, 90));
        let mut scc = [0; 32];
        scc[16..19].copy_from_slice(&[0xff, 0x03, 0x40]);
        assert_eq!(acceleration(&scc).unwrap(), (1024, 1023));
    }
}
