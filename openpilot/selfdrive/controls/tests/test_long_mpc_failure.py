"""Use the native solver. A bad lead must not poison subsequent finite plans."""
from types import SimpleNamespace as NS

import numpy as np
import pytest

from openpilot.cereal import log


@pytest.fixture
def native(monkeypatch):
  m = pytest.importorskip("openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc")
  warnings = []
  clock = [10.]
  monkeypatch.setattr(m, "cloudlog", NS(warning=warnings.append))
  monkeypatch.setattr(m, "time", NS(monotonic=lambda: clock[0]))
  return m, warnings, clock


@pytest.mark.parametrize("stamp, now, speed, accel, expected", [
  (1, 1, 10., -1., True),
  (0, 1, 10., -1., False),
  (2, 1, 10., -1., False),
  (1, 100_000_000, 10., -1., True),
  (1, 100_000_001, 10., -1., False),
  (1, 1, 0., -1., False),
  (1, 1, np.inf, -1., False),
  (1, 1, 10., np.nan, False),
])
def test_recovery_uses_only_recent_car_state(native, stamp, now, speed, accel, expected):
  from openpilot.selfdrive.controls.lib.longitudinal_planner import fresh_recovery_sample
  assert fresh_recovery_sample(stamp, now, speed, accel) == expected


def update(mpc, field=None, second=False):
  radar = log.RadarState.new_message()
  lead = radar.init("leadTwo" if second else "leadOne")
  lead.status = lead.radar = True
  lead.radarTrackId = 33
  lead.dRel, lead.vLead, lead.aLeadK, lead.aLeadTau = 32.45, 27.18, -.025, 1.5
  if field:
    setattr(lead, field, float("nan"))
  plan = NS(mode="acc", comfort_brake=2.5, stop_distance=6., v_cruise=26.4, stop_dist=1000.,
            trafficStopDistanceAdjust=0., get_T_FOLLOW=lambda *args: .77, jerk_factor=.5,
            leadAccelResponse=0, lane_change_active=False, myDrivingMode=3, stopGoAssist=0)
  mpc.set_accel_limits(-1.2, 2.)
  mpc.set_cur_state(28.2, -.4)
  mpc.update(plan, False, radar, 26.4, *(np.zeros(13) for _ in range(4)))
  assert lead.status and lead.radarTrackId == 33


@pytest.mark.parametrize("field", ["dRel", "vLead", "aLeadK", "aLeadTau"])
@pytest.mark.parametrize("second", [False, True])
def test_invalid_lead_is_reported_and_the_next_finite_plan_recovers(native, field, second):
  m, warnings, clock = native
  mpc = m.LongitudinalMpc()
  update(mpc, second=second)
  for t in (10., 10.05, 15., 15.05):
    clock[0] = t
    update(mpc, field, second)
    assert mpc.solution_status == 1 and mpc.solve_time == 0.
    assert np.isfinite(mpc.predicted_danger_margin)
  assert len(warnings) == 2
  update(mpc, second=second)
  assert mpc.solution_status == 0 and np.isfinite(mpc.x_sol).all()
  assert mpc.v_solution[0] == pytest.approx(28.2)
  update(mpc, field, second)
  assert len(warnings) == 2 and mpc.solution_status == 1
  update(mpc, second=second)
  assert mpc.solution_status == 0 and np.isfinite(mpc.u_sol).all()


def test_native_failure_preserves_status_and_respects_warning_cooldown(native):
  m, warnings, clock = native
  mpc = m.LongitudinalMpc()
  mpc._reset_after_failure(4)
  assert mpc.solution_status == 4
  clock[0] += .05
  update(mpc, "dRel")
  assert mpc.solution_status == 1 and len(warnings) == 1
  update(mpc)
  assert mpc.solution_status == 0
