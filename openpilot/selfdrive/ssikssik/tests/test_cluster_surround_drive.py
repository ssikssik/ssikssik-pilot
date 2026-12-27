"""Screen 9 visual cues only. Tests run without a display or a vehicle."""
from dataclasses import replace
from pathlib import Path
import math
import sys
from types import SimpleNamespace as NS

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "cluster"))

from cluster_live import OpenpilotLiveSource, standby_state
from cluster_route_replay import RouteLogParser, blend_frames, frame_to_state
from cluster_surround_drive import _beam_quads, command_readout, warning_pulse, warning_side


@pytest.mark.parametrize("left,right,lamps,expected", [
  (True, False, None, -1),
  (False, True, (False, False, False), 1),
  (False, False, (True, False, True), -1),
  (False, False, None, 0),
  (True, True, None, 0),
  (False, False, (True, True, False), 0),
  (True, False, (False, True, False), 0),
])
def test_warning_on_one_side_only(left, right, lamps, expected):
  state = replace(standby_state(), left_signal=left, right_signal=right, rear_lamps=lamps,
                  left_blindspot=True, right_blindspot=True, blindspot_data_valid=True)
  assert warning_side(state) == expected
  assert warning_side(replace(state, blindspot_data_valid=False)) == 0
  if expected:
    assert warning_side(replace(state, left_blindspot=expected > 0, right_blindspot=expected < 0)) == 0
  assert .4 < warning_pulse(.975) < warning_pulse(.325) <= 1.
  assert warning_pulse(.325) == pytest.approx(warning_pulse(1.625))


def test_command_lamps_and_deadband():
  state = replace(standby_state(), assist_activity=(True, True), sent_accel_mps2=-.75)
  def read(**kwargs):
    return command_readout(replace(state, **kwargs), True, True)
  dark = read(rear_lamps=(False, False, False))
  lit = read(rear_lamps=(False, False, True))
  unknown = read(rear_lamps=None)
  assert dark[:2] == lit[:2] == unknown[:2] == ("감속", -.375)
  assert len({dark[2], lit[2], unknown[2]}) == 3
  assert read(sent_accel_mps2=3.)[:2] == ("가속", 1.)
  for value in (-.05, .0, .05):
    assert read(sent_accel_mps2=value)[:2] == ("타력", 0.)
  for value in (None, math.nan, math.inf):
    assert read(sent_accel_mps2=value) is None
  assert read(assist_activity=(True, False)) is None
  assert read(assist_activity=None) is None


def test_live_and_replay_use_only_fresh_output_while_longitudinal_control_is_active():
  parser = RouteLogParser(recompute_cutins=False)
  source = object.__new__(OpenpilotLiveSource)
  source.parser = parser
  source.sm = {
    "selfdriveState": NS(enabled=True, active=True),
    "carControl": NS(longActive=True, latActive=False, actuators=NS(accel=2.)),
    "carOutput": NS(actuatorsOutput=NS(accel=-.35)),
  }
  cs = NS(canValid=True, aEgo=1.8)
  for name in source.sm:
    source._apply_service_update(name, 1.)
  previous = parser._frame_from_car_state(cs, .98)
  live = parser._frame_from_car_state(cs, 1.02)
  assert frame_to_state(live).sent_accel_mps2 == -.35
  assert blend_frames(previous, live, .95).sent_accel_mps2 is None
  assert blend_frames(previous, live, 1.).sent_accel_mps2 == -.35
  assert parser._frame_from_car_state(cs, 1.05, car_state_valid=False).sent_accel_mps2 is None
  assert parser._frame_from_car_state(NS(canValid=True, canTimeout=True), 1.05).sent_accel_mps2 is None
  assert parser._frame_from_car_state(cs, 1.12).sent_accel_mps2 is None
  parser._update_car_output(source.sm["carOutput"], 1.13, valid=True)
  assert parser._frame_from_car_state(cs, 1.14).sent_accel_mps2 is None
  source._apply_service_update("carControl", 1.15)
  assert parser._frame_from_car_state(cs, 1.16).sent_accel_mps2 == -.35
  assert parser._frame_from_car_state(cs, 1.21).sent_accel_mps2 is None
  source._apply_service_update("selfdriveState", 1.22)
  parser._update_car_output(source.sm["carOutput"], 1.22, valid=False)
  assert parser._frame_from_car_state(cs, 1.23).sent_accel_mps2 is None
  for active, enabled, valid, long in [(False, True, True, True), (True, False, True, True),
                                        (True, True, False, True), (True, True, True, False)]:
    parser._update_selfdrive_state(NS(enabled=enabled, active=active), 2., valid=valid)
    parser._update_car_control(NS(longActive=long, latActive=True), 2.)
    source._apply_service_update("carOutput", 2.)
    assert parser._frame_from_car_state(cs, 2.01).sent_accel_mps2 is None


def test_native_mesh_is_cached_mirrored_and_fades_out():
  faces = _beam_quads()
  assert 0 < len(faces) <= 256 and faces is _beam_quads()
  points = {(round(x, 5), round(y, 5)) for face, _, _ in faces for x, y, _ in face}
  assert {(-x, y) for x, y in points} == points
  assert all(0 <= outer[3] < inner[3] <= 255 for _, inner, outer in faces)
  assert faces[-1][2][3] == 0
