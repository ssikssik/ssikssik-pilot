"""Temporary CPU/GPU clock modes for comma four startup builds, before hardwared runs."""
import select
import sys
from pathlib import Path

from openpilot.cereal import log
from openpilot.system.hardware.base import next_cpu_thermal_cap
from openpilot.system.hardware.tici.hardware import CPU_CLOCK_MODE_UNLOCK, GPU_CLOCK_MODE_UNLOCK, Tici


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
  try:
    while True:
      new_cap = thermal_cap(zones, capped is not False)
      if new_cap != capped:
        hardware.apply_clock_modes(CPU_CLOCK_MODE_UNLOCK, GPU_CLOCK_MODE_UNLOCK, thermal_capped=new_cap)
        capped = new_cap
      if finished(1):
        break
  finally:
    hardware.apply_clock_modes(saved_mode(params_dir, "CpuClockMode"), saved_mode(params_dir, "GpuClockMode"),
                               thermal_capped=thermal_cap(zones, capped is not False))


if __name__ == "__main__":
  monitor(Tici(), lambda timeout: bool(select.select([sys.stdin], [], [], timeout)[0]))
