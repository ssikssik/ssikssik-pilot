from types import SimpleNamespace

import pytest

from opendbc.car.rear_opening import SignedRearGap
from openpilot.cereal import log
from openpilot.selfdrive.controls.tests.test_bus_lane_overtake import _helper, _car, _model, _radar, _cm


def track(i):
  return (9, -28 - i / 10, 3.5, -2.)


@pytest.mark.parametrize("conflict", [(9, -32.1, 3.5, 1.), (9, -31.9, 3.5, -2.), (10, -32.1, 3.5, -2.),
                                      (9, -32.1, 4.5, -2.), (9, -35., 3.5, -2.), (9, -32.1, 3.5, float("nan"))])
def test_rear_track_continuity_and_speed(conflict):
  gap = SignedRearGap()
  for i in range(41):
    assert gap.update((100 + i) * 50_000_000, [track(i)]) == (i < 40)
  assert gap.update(7_050_000_000, [conflict])


def test_second_track_missing_packets_and_duplicates():
  gap = SignedRearGap()
  for i in range(41):
    assert gap.update((100 + i) * 50_000_000, [track(i)] * 2) == (i < 40)
  assert gap.update(7_050_000_000, [track(41), (10, -12., 3.2, 2.)])
  assert gap.invalidate()
  for i in range(41):
    assert gap.update((200 + i) * 50_000_000, []) == (i < 40)
  assert gap.update(12_050_000_000, [(11, -60., 3., 16.)])
  assert gap.update(12_050_000_000, [])


@pytest.mark.parametrize("name,bit", [("Left", 1), ("Right", 2)])
@pytest.mark.parametrize("car_name", ["OTHER", "KIA_EV4"])
def test_signed_radar_path_without_model_allowlist(monkeypatch, name, bit, car_name):
  h, radar, cs = _helper(car_name), _radar(), _car()
  monkeypatch.setattr("openpilot.selfdrive.controls.lib.desire_helper.time.monotonic_ns", lambda: now)
  cs.rearGapBlocked = 3 - bit
  for i in range(41):
    now = radar.mdMonoTime = (100 + i) * 50_000_000
    lead = SimpleNamespace(status=True, radar=True, radarTrackId=9, dRel=track(i)[1], dPath=3.5 if bit == 1 else -3.5, vRel=-2.)
    setattr(radar, "leads" + name, [lead])
    setattr(radar, "lead" + name, lead)
    h._update_rear_gaps(cs, radar)
    assert h.rear_gap_blocked == (3 if i < 40 else 3-bit)
  now += 250_000_000
  h._update_rear_gaps(cs, radar)
  assert h.rear_gap_blocked == 3


@pytest.mark.parametrize("mask", [0, 1, 2, 3])
def test_generic_assisted_start_respects_requested_side(mask):
  h, radar, cs = _helper("OTHER"), _radar(), _car()
  cs.rearGapBlocked = mask
  h.autoOvertakeEnabled = False
  h.update(cs, _model(), True, .1, _cm(), radar)
  cs.leftBlinker = True
  cs.leftBlinkerStalkCount += 1
  for _ in range(6):
    h.update(cs, _model(), True, .1, _cm(), radar)
  assert (h.lane_change_state == log.LaneChangeState.laneChangeStarting) == (mask in (0, 2))


def test_lost_target_after_opening_requires_new_empty_samples():
  gap = SignedRearGap()
  for i in range(41):
    gap.update((100 + i) * 50_000_000, [track(i)])
  assert not gap.blocked
  assert gap.update(7_050_000_000, [])
  for i in range(41):
    assert gap.update((141 + i) * 50_000_000, []) == (i < 40)


def test_front_only_input_and_independent_veto():
  h, cs, radar = _helper("OTHER"), _car(), _radar()
  radar.rearGapBlocked = 2
  cs.rearGapBlocked = 1
  h._update_rear_gaps(cs, radar)
  assert h.rear_gap_blocked == 3
  gap = SignedRearGap()
  assert not gap.update(5_000_000_000, [(7, 15., 3.5, -3.)])
