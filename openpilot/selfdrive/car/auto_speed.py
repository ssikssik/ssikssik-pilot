"""Select the longitudinal policy once, before card publishes CarParams."""
from opendbc.car.hyundai.values import is_ray_pedal_control
from opendbc.car.tesla.values import TeslaFlags


def use_auto_speed(cp, requested: bool) -> bool:
  if not requested or not cp.openpilotLongitudinalControl or cp.passive or cp.dashcamOnly or cp.notCar:
    return False
  # Keep the pedal-specific controller and Tesla's CAN stop-line supervision intact.
  return not is_ray_pedal_control(cp) and not (cp.brand == "tesla" and cp.flags & TeslaFlags.CAN_TRAFFIC_STOP)
