"""Use a deferred ACC model once when the next live poll loses the selected lead."""
import math
from typing import Any


MIN_LONGITUDINAL_PLAN_INTERVAL_NS = 25_000_000
MAX_HANDOFF_NS = 15_000_000
_CONTROL = ('carState', 'carControl', 'controlsState', 'selfdriveState')
_INPUTS = _CONTROL + ('modelV2', 'liveTracks', 'radarState')


def _healthy(sm: Any, now: int) -> bool:
  car = sm['carState']
  if not car.canValid or car.canTimeout or car.vehicleSensorsInvalid or str(car.gearShifter) != 'drive':
    return False
  if not sm.all_checks(_INPUTS) or not all(sm.seen[k] and 0 < sm.logMonoTime[k] <= now for k in _INPUTS):
    return False
  if any(now - sm.logMonoTime[k] >= 100_000_000 for k in _CONTROL):
    return False
  radar, live = sm.logMonoTime['radarState'], sm.logMonoTime['liveTracks']
  if not 0 <= live - radar <= 150_000_000 or now - live > 100_000_000:
    return False
  return not any(e.canError or e.radarFault or e.wrongConfig or e.radarUnavailableTemporary
                 for e in (sm['radarState'].radarErrors, sm['liveTracks'].errors))


def _usable(model: Any) -> bool:
  # Only check the deferred trajectory when claiming it. It cannot have
  # changed since the model-only poll, and normal fast polls stay cheap.
  t = model.position.t
  axes = (model.position.x, model.position.y, t, model.position.z, model.velocity.x,
          model.velocity.y, model.velocity.z, model.acceleration.x, model.orientation.z, model.orientationRate.z)
  return (all(len(a) == 33 and all(map(math.isfinite, a)) for a in axes)
          and all(t[i] < t[i + 1] for i in range(32)) and len(model.orientation.x) == 33
          and math.isfinite(model.action.desiredAcceleration) and math.isfinite(model.action.desiredVelocity))


class ModelHandoff:
  def __init__(self) -> None:
    self._previous = 0
    self._last_solve = 0
    self._pending = 0

  def update(self, sm: Any, *, radar_acc: bool, lead_ready: bool, run: bool, last_source: int, now: int) -> bool:
    pending, self._pending = self._pending, 0  # one poll, including timeout, duplicate or fault
    previous = self._previous
    model = sm.logMonoTime['modelV2']
    if sm.updated['modelV2'] and sm.valid['modelV2'] and previous < model <= now:
      self._previous = model
    if run:
      self._last_solve = now
      return False
    limit = model - MIN_LONGITUDINAL_PLAN_INTERVAL_NS
    if not radar_acc or not 0 < last_source <= limit or not 0 < self._last_solve <= limit or not 0 <= now - model <= MAX_HANDOFF_NS:
      return False

    if sm.updated['modelV2']:
      if (lead_ready and not sm.updated['liveTracks'] and sm.logMonoTime['liveTracks'] < model
          and previous and 40_000_000 <= model - previous <= 60_000_000 and _healthy(sm, now)):
        self._pending = model
    elif (pending == model and pending and not lead_ready and sm.updated['liveTracks'] and sm.updated['radarState']
          and sm['radarState'].mdMonoTime == model < sm.logMonoTime['radarState']
          and _healthy(sm, now) and _usable(sm['modelV2'])):
      self._last_solve = now
      return True
    return False
