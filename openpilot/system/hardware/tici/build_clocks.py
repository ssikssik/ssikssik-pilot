"""Temporary CPU/GPU clock modes for comma four startup builds, before hardwared runs."""
import select
from contextlib import contextmanager
import sys
from pathlib import Path

from openpilot.cereal import log
from openpilot.system.hardware.base import next_cpu_thermal_cap
from openpilot.system.hardware.tici.hardware import CPU_CLOCK_MODE_UNLOCK, GPU_CLOCK_MODE_UNLOCK, Tici
from openpilot.system.hardware.tici.pins import GPIO

FAN_GPIO = Path(f"/sys/class/gpio/gpio{GPIO.SOM_ST_IO}")


@contextmanager
def boot_fan():
  # Before pandad starts, cuatro firmware uses this line for its 30% fan request.
  direction = FAN_GPIO / "direction"
  value = FAN_GPIO / "value"
  restore = None
  enabled = False
  try:
    previous = direction.read_text().strip()
    if previous == "in":
      restore = "in"
    elif previous == "out":
      restore = {"0": "low", "1": "high"}[value.read_text().strip()]
    else:
      raise ValueError(f"unknown GPIO direction {previous!r}")
    direction.write_text("high")  # Select output-high atomically, without pulsing low.
    enabled = direction.read_text().strip() == "out" and value.read_text().strip() == "1"
    if not enabled:
      print("Build fan request did not latch", file=sys.stderr, flush=True)
  except (OSError, ValueError, KeyError) as exc:
    print(f"Build fan request unavailable: {exc}", file=sys.stderr, flush=True)
  try:
    yield enabled
  finally:
    if restore is not None:
      try:
        direction.write_text(restore)
      except OSError as exc:
        print(f"Could not restore build fan GPIO: {exc}", file=sys.stderr, flush=True)


def thermal_cap(zones, capped):
  try:
    # Use hardwared's component groups. Missing readings must not authorize a boost.
    readings = [z.read() for z in (*zones.cpu, *zones.gpu, zones.memory, *zones.pmic)]
    if any(t <= 0 for t in readings):
      return True
    return next_cpu_thermal_cap(capped, max(readings), log.DeviceState.ThermalStatus.green)
  except (OSError, ValueError):
    return True


def saved_mode(params_dir, key):
  # Params itself can be the target of this build.
  try:
    mode = int((params_dir / key).read_bytes())
  except (OSError, ValueError):
    return 0
  return mode if mode in (0, 1, 2) else 0


def monitor(hardware, finished, params_dir=Path("/data/params/d")):
  if hardware.get_device_type() != "mici" or finished(0):
    return
  zones = hardware.get_thermal_config()
  capped = None
  last_error = None
  with boot_fan() as fan_requested:
    try:
      while True:
        new_cap = not fan_requested or thermal_cap(zones, capped is not False)
        if new_cap != capped:
          try:
            hardware.apply_clock_modes(CPU_CLOCK_MODE_UNLOCK, GPU_CLOCK_MODE_UNLOCK, thermal_capped=new_cap)
            capped, last_error = new_cap, None
          except OSError as exc:
            # A sleeping CPU policy can temporarily reject writes. Keep cooling
            # and sample temperature again before retrying the clock settings.
            if str(exc) != last_error:
              print(f"Build clock setting unavailable: {exc}", file=sys.stderr, flush=True)
            capped, last_error = None, str(exc)
        if finished(1):
          break
    finally:
      try:
        hardware.apply_clock_modes(saved_mode(params_dir, "CpuClockMode"), saved_mode(params_dir, "GpuClockMode"),
                                   thermal_capped=thermal_cap(zones, capped is not False))
      except OSError as exc:
        print(f"Could not restore all build clock settings: {exc}", file=sys.stderr, flush=True)


if __name__ == "__main__":
  monitor(Tici(), lambda timeout: bool(select.select([sys.stdin], [], [], timeout)[0]))
