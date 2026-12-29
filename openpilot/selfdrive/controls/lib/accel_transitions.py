"""One-sided comfort limits on the final cruise request. All speeds here are SI unless marked kph."""
import math

from openpilot.selfdrive.controls.lib.desire_lib.ev4_overtake import radar_fault


class TransitionClock:
  """Compare cereal publications on MONOTONIC. BOOTTIME only detects sleep."""
  def __init__(self):
    self.last = self.quiet_until = 0
    self.offset = None

  def read(self, monotonic, boottime_ns):
    # A preemption between reads can look like sleep. Retry once and
    # reject the pair if the clocks still cannot be sampled together.
    for _ in range(2):
      start = int(monotonic() * 1e9)
      boot = boottime_ns()
      end = int(monotonic() * 1e9)
      if 0 <= end - start <= 1_000_000:
        return self.sample(end, boot)
    return self.sample(end, 0)

  def sample(self, mono_ns, boot_ns):
    # A constant offset from sleep before startup is normal. Discard old
    # state on a discontinuity and let even the 20 Hz liveness windows expire.
    offset = boot_ns - mono_ns
    if (self.offset is not None and (mono_ns <= self.last or abs(offset - self.offset) > 5_000_000)) or min(mono_ns, boot_ns) <= 0:
      self.quiet_until = mono_ns + 500_000_000
      self.offset = None
    if self.offset is None:
      self.offset = offset
    self.last = mono_ns
    return mono_ns if mono_ns > self.quiet_until else 0


def selected_goal(nav, bump_distance):
  """Only corroborate an already selected stock limit. Never promote an unselected warning."""
  if nav.externalRouteActive:
    return None
  source = nav.desiredSource
  if source == 'hda_atc' and nav.vehicleNaviAtcActive and nav.xTurnInfo in (1, 2):
    distance = nav.xDistToTurn
  elif source == 'hda_bump':
    distance = bump_distance
  else:
    return None
  candidates = nav.decelerationCandidates
  if not 0. < distance <= 150. or len(candidates) > 16:
    return None
  found = None
  for candidate in candidates:
    if candidate.source != source:
      continue
    if (found is not None or not 10. <= candidate.targetKph <= 35.
        or not 0. < candidate.distanceM <= 150. or not abs(candidate.distanceM - distance) <= 3.
        or not abs(candidate.speedKph - nav.desiredSpeed) <= 1.):
      return None
    found = (candidate.targetKph, candidate.distanceM)
  return found


class AccelTransitions:
  def __init__(self):
    self.clock = TransitionClock()
    self.clear()

  def clear(self):
    self.stamp = self.last_limit = 0
    self.speed_trim = self.positive_error = 0.
    self.bump_trim = 0.
    self.handoff = False
    self.previous = 0.
    self.recovering = False
    self.reset_bump()

  def reset_bump(self):
    self.since = self.last_nav = self.release = self.sightings = 0
    self.limit = self.nearest = 0.
    self.active = False

  def bump_cap(self, stamp, nav_stamp, bump, want, goal, speed):
    if not (0 < nav_stamp <= stamp and stamp - nav_stamp <= 200_000_000 and nav_stamp >= self.last_nav
            and 4. <= speed <= 14. and 0. < want <= 200.):
      self.reset_bump()
      return None
    if self.last_nav and nav_stamp - self.last_nav > 200_000_000:
      self.reset_bump()
    fresh = self.last_nav != nav_stamp
    self.last_nav = nav_stamp
    # Arm only on a sustained, selected bump at its endpoint. A re-selection
    # far ahead is a new constraint, not a fresh release.
    if bump and goal is not None and goal[1] <= 12. and abs(want - goal[0]) <= 2.:
      self.since = self.since or nav_stamp
      self.sightings += int(fresh)
      self.nearest = 0.
      self.limit = want
      self.release = 0
      self.active = False
      return None
    if self.since:
      if self.sightings >= 4 and nav_stamp - self.since >= 200_000_000 and want >= self.limit + 4.:
        self.release = nav_stamp
      self.since = self.sightings = 0
    if not self.release:
      return None
    age = stamp - self.release
    # A second bump can take a few navigation updates to become controlling.
    if age > 8_000_000_000 or (not self.active and age > 1_250_000_000):
      self.reset_bump()
      return None
    if goal is None or not 12. < goal[1] <= 145.:
      if self.active:
        self.reset_bump()
      return None
    target, distance = goal
    # Do not transfer the old release to a different or faster goal. Allow
    # the same +/-3 m position tolerance on both observations.
    if target > self.limit + 3. or (self.active and distance > self.nearest + 6.):
      self.reset_bump()
      return None
    if not self.active and (want < self.limit + 4. or self.previous > .1):
      return None
    self.nearest = min(self.nearest, distance) if self.active else distance
    self.active = True
    # Reserve 3 s and braking distance at 1 m/s². Only scale *propulsion*
    # with the time left, never replace the actual planner braking profile.
    reserve = max(0., speed**2 - (target / 3.6)**2) / 2.
    return .35 * min(1., max(0., ((distance - reserve) / speed - 3.) / 9.))

  def step(self, stamp, requested, target_speed, speed, acceleration, rise, cap, approach=None, margin=None, fcw=False,
           *, takeover=False, release_rate=None):
    """Use actual sample spacing, including faster radar wakeups."""
    elapsed = stamp - self.stamp if self.stamp else 0
    dt = elapsed * 1e-9
    self.stamp = stamp
    if (not 0 < elapsed <= 150_000_000 or not all(map(math.isfinite, (requested, target_speed, acceleration, speed)))
        or (fcw and not ((self.recovering or self.handoff or self.speed_trim > 0.) and requested > 0.))):
      self.clear()
      self.stamp = stamp
      self.previous = requested if math.isfinite(requested) else 0.
      return requested, target_speed
    result = requested
    previous = self.previous
    if takeover:
      # Only keep an active goal if it is still selected and corroborated.
      # A signal, merge or lead plan must not arm a new bump or passing limit.
      self.handoff = True
      margin = None
      if not self.active or (approach is not None and (approach[3] is None or approach[3][1] <= 12.)):
        approach = None
    if fcw:
      # An alert must not release an existing propulsion cap upwards.
      self.handoff = True
      self.reset_bump()
      result = min(result, max(0., previous))
    elif approach is None:
      self.reset_bump()
    else:
      bound = self.bump_cap(stamp, *approach, speed)
      if bound is not None:
        # Only unwind existing braking, for the first second and by at most
        # 0.5 m/s² relative to the request. A new brake demand always wins.
        # Do not prolong a separate owner's brake after it releases.
        if not self.handoff and stamp - self.release <= 1_000_000_000 and previous < 0.:
          result = min(requested, max(requested - .5, previous + 1.5 * dt))
        result = min(result, max(bound, previous - 1.25 * dt))
    # The existing gap already projects 1.5 s ahead. A second time-based
    # projection would cut boost even during a clean pass.
    if margin is not None and 0. < margin < 1.5 and requested > 0. and not fcw:
      result = min(result, max(previous - 1.5 * dt, cap * margin / 1.5))
    if (self.recovering or self.handoff) and result > 0.:
      # When navigation or the lead clears, ease back into ordinary cruise.
      recovery = rise if self.active or margin is not None else min(.5, rise)
      # Mirror an active yield from the published propulsion without feeding
      # the change back into MPC state, or creating any new braking.
      bound = max(0., previous - release_rate * dt) if release_rate is not None else max(0., previous) + recovery * dt
      result = min(result, bound)
    self.recovering = result < requested
    self.previous = result

    # Avoid replacing the removed acceleration with positive PID speed error.
    excess = max(0., target_speed - speed)
    if self.recovering:
      self.last_limit = stamp
    braking = self.active and result < 0. and self.last_limit != 0 and stamp - self.last_limit <= 1_000_000_000
    prior_trim = max(self.speed_trim, self.bump_trim)
    if braking or (self.recovering and result == 0.):
      self.speed_trim = excess
    elif self.recovering:
      self.speed_trim = min(excess, self.speed_trim + dt)
    else:
      self.speed_trim = min(excess, max(0., self.speed_trim - .35 * dt))
    corrected = target_speed - self.speed_trim
    if braking and excess > 0.:
      # Measured speed can still fall before the next planner cycle.
      # Allow 0.01 m/s for speed quantisation at 20 Hz.
      corrected = min(corrected, max(0., speed + max(-1.5, min(-.2, acceleration)) * min(.05, dt)))
    if self.handoff:
      # A short signal request may trim vTargetNow to ego speed. Its release
      # must not restore all the removed PID speed error in a single sample.
      growth = 0. if self.recovering or fcw or release_rate is not None else .35 * dt
      corrected = min(corrected, speed + self.positive_error + growth)
      self.handoff = release_rate is not None or self.recovering or corrected < target_speed
    self.positive_error = max(0., corrected - speed)

    # Keep the published bump adjustment separate from the speed error and
    # trim used to admit or end a handoff to a lead, signal or FCW.
    self.bump_trim = 0.
    if self.active and not takeover and not self.handoff and margin is None and release_rate is None and result > 0.:
      # Hold only the existing trim while propulsion is falling, then
      # unwind at the usual rate even if the same cap applies again.
      falling = not self.recovering and result < previous and self.last_limit and stamp - self.last_limit <= 200_000_000
      self.bump_trim = min(excess, prior_trim if falling else max(0., prior_trim - .35 * dt))
      if self.recovering and corrected > speed and acceleration < -.5:
        # Falling speed can restore positive PID error between plans.
        # Account for half a period without adding negative error.
        drift = min(1.5, -acceleration - .5) * .5 * min(.05, dt)
        corrected = max(speed, corrected - min(drift, .25 * result))
      corrected = min(corrected, target_speed - self.bump_trim)
    return result, corrected

  def _bypass(self, planner):
    self.clear()
    return planner.output_a_target, planner.output_v_target_now

  def update(self, sm, profile, planner, driving, blocked, stamp, *, predecel=False):
    # Reject inactive paths before opening any vehicle or radar readers.
    if (blocked or not stamp or not profile.accel_transitions or not profile.propulsion_guard or not profile.lane_change_rise_mps3
        or planner.mpc.mode != 'acc' or planner.mpc.source not in ('cruise', 'lead0', 'lead1') or planner.mpc.solution_status != 0
        or planner.output_should_stop or planner.coasting_target > 0.
        or not sm['carControl'].longActive or not sm['selfdriveState'].enabled
        or not sm.all_checks(['carState', 'carControl', 'selfdriveState', 'controlsState', 'modelV2', 'radarState'])
        or not 0 <= stamp - sm.logMonoTime['carState'] <= 150_000_000):
      return self._bypass(planner)

    cs = sm['carState']
    if (cs.gearShifter != "drive" or cs.canTimeout or cs.regenBraking or cs.paddlePause
        or not cs.canValid or cs.vehicleSensorsInvalid or cs.gasPressed or cs.brakePressed or cs.standstill
        or cs.parkingBrake or cs.brakeHoldActive or cs.paddleStopActive or cs.softHoldActive or driving.soft_hold_active
        or (driving.start_decision and driving.start_decision.hold)):
      return self._bypass(planner)

    can_handoff = self.active or self.recovering or self.handoff or self.speed_trim > 0.
    takeover = predecel or driving.prepare_control_active or planner._model_course_active or planner.mpc.source != 'cruise'
    if takeover and not can_handoff:
      return self._bypass(planner)

    radar = sm['radarState']
    if radar_fault(radar):
      return self._bypass(planner)
    closing = radar.closingMerge
    hazard = closing or predecel or radar.leadCutInRisk.status or len(radar.leadsCutIn) > 0
    if hazard and not can_handoff:
      return self._bypass(planner)
    takeover = takeover or hazard
    release_rate = None
    if closing:
      release_rate = .75
    elif hazard or planner._model_course_active:
      release_rate = 0.
    if driving.prepare_control_active and not getattr(driving.prepare_decision, 'recovering', False):
      # Same propulsion rates as PrepareAccel. Its own braking and MPC history
      # remain authoritative, even when the light clears a frame later.
      release_rate = 1.5 if planner._signal_prepare_accel.easing else .25
    approach = None
    if ((not takeover or self.active) and not driving.lane_change_active and not driving.lane_change_ignore_lead_active
        and sm.valid.get('carrotMan', False) and sm.alive.get('carrotMan', False)):
      nav = sm['carrotMan']
      approach = (sm.logMonoTime['carrotMan'], nav.desiredSource == 'hda_bump', nav.desiredSpeed, selected_goal(nav, cs.speedBumpDistance))
    return self.step(stamp, planner.output_a_target, planner.output_v_target_now, cs.vEgo, cs.aEgo, profile.lane_change_rise_mps3,
                     profile.ignored_lead_cap_mps2, approach, getattr(driving, 'lane_change_follow_margin', None), planner.fcw,
                     takeover=takeover, release_rate=release_rate)
