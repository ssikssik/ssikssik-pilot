"""Hyundai CAN FD stop sequence, without automatic StopReq release/retry.

Normally zero aReq at StopReq. EV4 final taper can carry braking across entry.
The separate stop-and-go assist brakes motion after an unconfirmed stop.

Thresholds below are experimental, not OEM acceptance conditions. This controller
cannot guarantee stopping; ECU response must be measured on the vehicle.
"""
from dataclasses import dataclass
from enum import StrEnum
from math import isfinite

from opendbc.car.hyundai.canfd_signals import EV4_STOP_MAX_AGE_NS, Ev4StopMotion


DT = 0.02  # SCC_CONTROL is transmitted at 50 Hz
ENTRY_SPEED = 0.1  # m/s; retain approach braking until nearly stopped, then request stop
STOP_SPEED = 0.05
MOVING_SPEED = 0.10
STOP_CONFIRM_TIME = 0.2
APPROACH_ACCEL = -0.5
STOP_LOWER_BAND = 0.20  # fixed during active ACC, including before StopReq; never copied from stock
# SmoothFinalStop: below FINAL_TAPER_SPEED the approach request is released toward FINAL_TAPER_ACCEL at a constant
# rate (linear in time), like a driver easing off the brake, so the wheels do not stop while ~0.35 m/s^2 is still
# applied (EV4 route 0000034a--4: aEgo -0.35 -> 0 in 0.3 s at 0.4 km/h). The ramp starts from the value last sent,
# so the hand-off from the LoC stop entry never steps, and each frame picks the rate that would reach
# FINAL_TAPER_ACCEL exactly at ENTRY_SPEED if the request were followed: when the car under-delivers and slows
# later, the release slows with it instead of finishing early (a speed-indexed taper did both: EV4 0000034b--12
# released -0.53 -> -0.38 in one step, then crawled at ~0.1 m/s^3, then stepped -0.15 -> 0 at StopReq).
FINAL_TAPER_SPEED = 0.8  # m/s (~2.9 km/h)
FINAL_TAPER_ACCEL = -0.15  # approach target and EV4's initial braking request across StopReq
FINAL_TAPER_MAX_RATE = 1.0  # m/s^3: release-rate cap; a -0.96 hold entering at 0.75 m/s needs ~0.8
FINAL_TAPER_MAX_TIME = 3.0  # s: the release never takes longer; afterwards FINAL_TAPER_ACCEL holds until StopReq
# The car may deliver only part of a small request (EV4 at crawl speed: ~40-60%), which would make the ramp front-load
# its release and then crawl. Scale the expected deceleration by the measured share, filtered over ~0.5 s.
FINAL_TAPER_TRACKING_TAU = 0.5  # s
FINAL_TAPER_TRACKING_MIN = 0.3
FINAL_TAPER_TRACKING_MAX = 1.2
FINAL_TAPER_URGENT_ACCEL = -1.0  # a stronger request (urgent stop) is never tapered
EV4_STOP_RELEASE_RATE = 0.5  # m/s^3, release the remaining 0.15 over 0.3 s after standstill
EV4_BRAKE_HANDOVER_SPEED = 0.3  # m/s
EV4_REBUILD_TIME = 1.0  # s, limit the initial brake request to the remaining speed over this interval
CREEP_WINDOW_NS = 400_000_000
CREEP_DECEL = 0.05  # m/s^2, about two wheel-speed counts over the observation window
CREEP_STOP_DECEL = 0.02  # after StopReq require less than one count over 400 ms
CREEP_BUILD_RATE = 0.10  # m/s^3
CREEP_BRAKE_MAX = 0.20  # m/s^2 in addition to the ordinary -0.15, never beyond demand
SCC_ACCEL_RESOLUTION = 0.01  # m/s^2
SCC_STOP_JERK_UPPER = 2.0  # m/s^3, camera SCC stop and release of residual EV4 braking


class StopPhase(StrEnum):
  idle = "idle"
  approach = "approach"
  request = "request"
  held = "held"


@dataclass(frozen=True)
class StopCommand:
  stop_req: int
  raw: float
  value: float
  lower: float
  jerk_upper: float | None = None


@dataclass
class _CreepBrake:
  last: int
  start: int
  speed: float
  entered: bool = False
  weak: bool = False
  extra: float = 0.

  def observe(self, stamp, speed, a_ego, accel):
    # Repeated wheel samples never earn authority. Both the speed trend and
    # measured acceleration must show weak braking before increasing it.
    dt = min((stamp - self.last) * 1e-9, 2 * DT)
    self.last = stamp
    if speed <= STOP_SPEED or a_ego <= -2 * CREEP_DECEL:
      self.weak = False
      self.start, self.speed = stamp, speed
      # Only unwind the previous correction near rest. Confirmed hold,
      # stationary wheels or loss of direction discard the observation.
      rate = 0.05 if speed <= STOP_SPEED else 0.20  # m/s^3
      self.extra = max(0., self.extra - rate * dt)
    elif not self.entered and speed <= ENTRY_SPEED:
      # Never carry approach evidence across the stop boundary, even on
      # the expiry tick. Keep earned braking but restart the observation.
      self.weak = False
      self.start, self.speed = stamp, speed
    else:
      elapsed = stamp - self.start
      if elapsed >= CREEP_WINDOW_NS:
        threshold = CREEP_STOP_DECEL if self.entered else CREEP_DECEL
        self.weak = abs(self.speed - speed) < threshold * elapsed * 1e-9
        self.start, self.speed = stamp, speed
      # The acceleration estimate can lag a change in wheel speed.
      elif abs(self.speed - speed) >= CREEP_DECEL * CREEP_WINDOW_NS * 1e-9:
        self.weak = False
      if self.weak and abs(a_ego) < CREEP_DECEL:
        self.extra = min(CREEP_BRAKE_MAX, self.extra + CREEP_BUILD_RATE * dt)
    self.entered = self.entered or speed <= ENTRY_SPEED
    self.extra = min(self.extra, FINAL_TAPER_ACCEL - accel)
    return self.extra


class CanfdStopping:
  def __init__(self):
    # Packet history survives episode resets; it follows the final StopReq,
    # including approach and interlock overrides.
    self.last_scc_stop_req = 0
    self.last_scc_jerk_upper = 1.0
    # StopGoLongAssist >= 1 (carcontroller sets it from the setting): brake motion after a stop the SCC never confirmed as
    # held. Off = the carrot-wip stop sequence unchanged (zero aReq once StopReq is set).
    self.unheld_brake = False
    # SmoothFinalStop (carcontroller sets it from the setting). Off = approach floor unchanged.
    self.final_taper = False
    self.taper_value = None
    self.taper_tracking = 1.0
    self.taper_min_rate = 0.0
    self.reset()

  def limit_scc_jerk_upper(self, stop_req: int, jerk_upper: float) -> float:
    """Separate an Upper increase from the first StopReq frame, not its onset."""
    if stop_req == 1 and self.last_scc_stop_req != 1:
      jerk_upper = min(jerk_upper, self.last_scc_jerk_upper)
    self.last_scc_stop_req = stop_req
    self.last_scc_jerk_upper = jerk_upper
    return jerk_upper

  def reset(self):
    self.stop_object_active = False
    self.phase = StopPhase.idle
    self.reason = "inactive"
    self.stopped_time = 0.0
    self.unheld_motion = False
    self.scc_held_seen = False
    self.ev4_rolling_entry = False
    self.creep_brake: _CreepBrake | None = None
    self.taper_value = None
    self.reverse_stamp = None
    self.reverse_confirmed = False
    self.ev4_extra_brake = 0.

  def enter(self, phase: StopPhase, reason: str):
    self.phase = phase
    self.reason = reason

  def _creep_correction(self, stamp, speed, a_ego, accel, previous_value):
    if (stamp <= 0 or not 0. < speed < FINAL_TAPER_SPEED or self.ev4_rolling_entry or self.unheld_motion or
        a_ego is None or accel > FINAL_TAPER_ACCEL or
        previous_value > FINAL_TAPER_ACCEL + SCC_ACCEL_RESOLUTION / 2):
      self.creep_brake = None
      return 0.
    if self.creep_brake is None or not 0 <= stamp - self.creep_brake.last <= EV4_STOP_MAX_AGE_NS:
      # An isolated creep indication within the stop zone cannot arm braking.
      approaching = self.phase == StopPhase.approach and speed <= EV4_BRAKE_HANDOVER_SPEED
      self.creep_brake = _CreepBrake(stamp, stamp, speed) if approaching else None
      return 0.
    return self.creep_brake.observe(stamp, speed, a_ego, accel)

  def _ev4_handoff(self, motion: Ev4StopMotion, speed, accel, previous_value, jerk_u, jerk_l, correction):
    # Two separate, consecutive wheel samples must agree. A near-zero
    # unsigned speed alone can also describe rolling backwards on a grade.
    if not motion.reversing:
      self.reverse_stamp = None
      self.reverse_confirmed = False
    elif motion.wheel_stamp != self.reverse_stamp:
      self.reverse_confirmed = self.reverse_stamp is not None and 0 < motion.wheel_stamp - self.reverse_stamp <= EV4_STOP_MAX_AGE_NS
      self.reverse_stamp = motion.wheel_stamp
    if motion.stationary and (self.stopped_time >= STOP_CONFIRM_TIME or (speed <= STOP_SPEED and previous_value >= 0.)):
      target = 0.
    else:
      # The direction indication can outlast motion. Do not leave the stronger
      # request in effect as wheel speed falls to the noise floor.
      fraction = max(0., min(1., (speed - STOP_SPEED) / (MOVING_SPEED - STOP_SPEED))) if self.reverse_confirmed else 0.
      limit = FINAL_TAPER_ACCEL + fraction * (APPROACH_ACCEL - FINAL_TAPER_ACCEL) - correction
      target = min(0., max(accel, limit))
    # Start from what was actually sent, even when the driver has just
    # handed braking back to ACC. Never add propulsion or toggle StopReq.
    value = min(0., max(previous_value - jerk_l * DT, min(target, previous_value + min(jerk_u, EV4_STOP_RELEASE_RATE) * DT)))
    return StopCommand(1, value, value, STOP_LOWER_BAND)

  def update(self, *, active: bool, requested: bool, speed: float, held: bool,
             accel: float, previous_value: float, jerk_u: float, jerk_l: float,
             smooth_lead_stop: bool = False, a_ego: float | None = None,
             ev4_motion: Ev4StopMotion | None = None, allow_ev4_release: bool = False, allow_feedback: bool = False) -> StopCommand | None:
    # The packet builder also blocks invalid sensors. Do not let a direct
    # call contaminate the retained response estimate or restart history.
    if a_ego is not None and not isfinite(a_ego):
      self.reset()
      return None
    # Caller validates sensor values and applies pedal/CAN/hold interlocks.
    # A single reverse wheel, mixed directions or absent data cannot authorize
    # faster release. Require a consistent observation across the transition.
    can_release = (allow_ev4_release and self.final_taper and not smooth_lead_stop and not held
                   and ev4_motion is not None and speed <= EV4_BRAKE_HANDOVER_SPEED
                   and (ev4_motion.forward or (ev4_motion.stationary and speed <= STOP_SPEED)))
    extra_brake = self.ev4_extra_brake if can_release else 0.
    self.ev4_extra_brake = 0.
    if not active or not requested:
      self.reset()
      # Keep the stop rate only to unwind braking added by the EV4 handoff.
      # Never cross zero with it or alter the planner's target. A cancelled
      # departure or a change of direction discards the remaining allowance.
      if active and extra_brake > 0. and accel >= SCC_ACCEL_RESOLUTION and 0. < jerk_u < SCC_STOP_JERK_UPPER:
        normal = previous_value + jerk_u * DT
        release = min(extra_brake, (SCC_STOP_JERK_UPPER - jerk_u) * DT, -normal)
        # A rounding residue must not prolong the higher packet limit.
        if release >= SCC_ACCEL_RESOLUTION / 2:
          self.ev4_extra_brake = extra_brake - release
          return StopCommand(0, accel, normal + release, STOP_LOWER_BAND, SCC_STOP_JERK_UPPER)
      return None

    if self.phase == StopPhase.idle:
      # Only a new stop with little or no braking can rebuild. Keep the
      # episode across a brief return above the 0.8 m/s taper boundary.
      self.ev4_rolling_entry = speed < FINAL_TAPER_SPEED and previous_value > FINAL_TAPER_ACCEL
      self.enter(StopPhase.approach if speed > ENTRY_SPEED else StopPhase.request, "stop_requested")
    if self.phase == StopPhase.approach and speed <= ENTRY_SPEED:
      self.enter(StopPhase.request, "entry_speed")

    self.stopped_time = self.stopped_time + DT if speed <= STOP_SPEED else 0.0
    stopped = (held and speed <= MOVING_SPEED) or self.stopped_time >= STOP_CONFIRM_TIME
    if held:
      self.unheld_motion = False
      self.scc_held_seen = True
    if stopped:
      if self.phase != StopPhase.held:
        self.enter(StopPhase.held, "stop_observed")
    elif self.phase == StopPhase.held:
      # Motion changes diagnostics only. Never release StopReq to retry, even
      # when speed rises above the initial entry threshold after a request.
      self.enter(StopPhase.request, "motion_after_hold")
      # The SCC never confirmed a hold in this stop, so zero aReq lets the car roll (Ioniq 5 PE route 0000007c:
      # 1.55 m back on a red). With unheld_brake, brake at APPROACH_ACCEL until the SCC reports the hold; StopReq
      # stays set. After a confirmed hold, motion stays diagnostic only (unchanged).
      self.unheld_motion = self.unheld_motion or not self.scc_held_seen

    if not self.final_taper or smooth_lead_stop or accel < FINAL_TAPER_URGENT_ACCEL or self.scc_held_seen:
      ev4_motion = None
    self.ev4_rolling_entry = (self.ev4_rolling_entry and ev4_motion is not None and ev4_motion.forward
                              and not ev4_motion.reversing and not ev4_motion.stationary and speed > EV4_BRAKE_HANDOVER_SPEED)
    if ev4_motion is None:
      self.reverse_stamp = None
      self.reverse_confirmed = False
    stamp = 0
    if allow_feedback and ev4_motion is not None and ev4_motion.forward and not ev4_motion.reversing and not ev4_motion.stationary:
      stamp = ev4_motion.wheel_stamp
    correction = self._creep_correction(stamp, speed, a_ego, accel, previous_value)
    if self.unheld_brake and self.phase in (StopPhase.request, StopPhase.held) and self.unheld_motion:
      value = min(0.0, max(previous_value - jerk_l * DT, APPROACH_ACCEL))
      return StopCommand(1, APPROACH_ACCEL, value, STOP_LOWER_BAND)
    if self.phase in (StopPhase.request, StopPhase.held):
      if ev4_motion is not None:
        cmd = self._ev4_handoff(ev4_motion, speed, accel, previous_value, jerk_u, jerk_l, correction)
        if can_release and FINAL_TAPER_ACCEL <= cmd.value < 0.:
          self.ev4_extra_brake = -cmd.value
        return cmd
      # Match the observed Ioniq stock entry: both aReq fields become zero in
      # the FIRST StopReq frame, bypassing the ordinary aReqValue jerk ramp.
      return StopCommand(1, 0.0, 0.0, STOP_LOWER_BAND)

    # Preserve the existing approach deceleration until initial low-speed entry.
    raw = min(accel, 0.0 if smooth_lead_stop else APPROACH_ACCEL)
    if self.final_taper and not smooth_lead_stop and accel >= FINAL_TAPER_URGENT_ACCEL and speed < FINAL_TAPER_SPEED:
      if self.taper_value is None:
        extra_brake = 0.
        self.taper_value = min(0.0, previous_value)
        self.taper_tracking = 1.0
        self.taper_min_rate = max(0.0, (FINAL_TAPER_ACCEL - self.taper_value) / FINAL_TAPER_MAX_TIME)
      if self.ev4_rolling_entry:
        # Follow a fresh negative request within the ordinary approach limit.
        # Use the existing measured response to ease off as speed falls. Do
        # not grant accelerated restart or release the taper a second time.
        target = min(0., max(accel, APPROACH_ACCEL, -speed / (EV4_REBUILD_TIME * self.taper_tracking)))
        self.taper_value = max(self.taper_value - min(jerk_l, FINAL_TAPER_MAX_RATE) * DT,
                               min(target, self.taper_value + min(jerk_u, FINAL_TAPER_MAX_RATE) * DT))
      elif ev4_motion is not None and speed <= EV4_BRAKE_HANDOVER_SPEED and self.taper_value >= FINAL_TAPER_ACCEL:
        before = self.taper_value
        self.taper_value = min(self.taper_value, max(accel, FINAL_TAPER_ACCEL, self.taper_value - jerk_l * DT))
        if can_release:
          self.ev4_extra_brake = extra_brake + (before - self.taper_value)
      if a_ego is not None and self.taper_value < -0.05:
        share = min(max(a_ego / self.taper_value, FINAL_TAPER_TRACKING_MIN), FINAL_TAPER_TRACKING_MAX)
        self.taper_tracking += (share - self.taper_tracking) * min(1.0, DT / FINAL_TAPER_TRACKING_TAU)
      if not self.ev4_rolling_entry and self.taper_value < FINAL_TAPER_ACCEL:
        remaining_dv = max(speed - ENTRY_SPEED, 0.0)
        # A constant-rate release from a to FINAL covers dv = T * k * |a + FINAL| / 2, k = delivered share.
        mean_decel = max(-(self.taper_value + FINAL_TAPER_ACCEL) / 2.0 * self.taper_tracking, 0.03)
        time_left = remaining_dv / mean_decel
        rate = (FINAL_TAPER_ACCEL - self.taper_value) / time_left if time_left > DT else FINAL_TAPER_MAX_RATE
        rate = min(max(rate, self.taper_min_rate), FINAL_TAPER_MAX_RATE)
        self.taper_value = min(FINAL_TAPER_ACCEL, self.taper_value + rate * DT)
      if correction:
        # Preserve any stronger ordinary braking. A missed tick may account
        # for at most two SCC periods, still bounded by the active jerk limit.
        floor = max(FINAL_TAPER_ACCEL - correction, previous_value - min(jerk_l, 2 * CREEP_BUILD_RATE) * DT)
        self.taper_value = min(self.taper_value, floor)
      return StopCommand(0, self.taper_value, self.taper_value, STOP_LOWER_BAND)
    self.taper_value = None
    value = min(0.0, max(previous_value - jerk_l * DT, min(raw, previous_value + jerk_u * DT)))
    return StopCommand(0, raw, value, STOP_LOWER_BAND)
