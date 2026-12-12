from types import SimpleNamespace

import pytest

from opendbc.car.hyundai.carcontroller import apply_steer_angle_limits_physics
from opendbc.car.hyundai.values import CarControllerParams


@pytest.mark.parametrize("kph", [0, 5, 15, 20, 30, 35, 40, 50, 110])
@pytest.mark.parametrize("sign", [-1, 1])
def test_standard_angle_max(kph, sign):
  limit = CarControllerParams.ANGLE_LIMITS.STEER_ANGLE_MAX
  assert limit == 175
  for active in (False, True):
    angle = apply_steer_angle_limits_physics(sign * 200, sign * 175, kph / 3.6, sign * 190, active, 2.83, 14.5, limit, ev4=True)
    assert 0 < angle * sign <= 175
    if not active or kph == 0:
      assert angle == sign * 175


@pytest.mark.parametrize("sign", [-1, 1])
def test_large_angle_unwind(sign):
  def command(last, target, kph=10, ev4=True):
    return sign * apply_steer_angle_limits_physics(sign * target, sign * last, kph / 3.6, sign * last,
                                                   True, 2.83, 14.5, 175., ev4=ev4)

  assert command(100, 0) == pytest.approx(97.6)
  assert command(100, 0, ev4=False) == pytest.approx(97.8)
  assert command(85, 0) == pytest.approx(82.6)
  assert command(100, 99) == pytest.approx(99)
  for last, target, kph in ((84, 0, 10), (100, 150, 10), (100, 0, 30)):
    assert command(last, target, kph) == command(last, target, kph, ev4=False)


def test_park_assist_stand_aside_only_at_parking_speeds():
  from opendbc.car.hyundai.carcontroller import park_assist_active
  cs = lambda value63, kph: SimpleNamespace(lfa={'VALUE63': value63}, out=SimpleNamespace(vEgoRaw=kph / 3.6))
  assert park_assist_active(cs(15, 2))
  assert not park_assist_active(cs(15, 20))      # never on the road, even if the flag stays latched
  assert not park_assist_active(cs(0, 2))
  assert not park_assist_active(SimpleNamespace(lfa=None, out=SimpleNamespace(vEgoRaw=0.)))


def test_steer_angle_test_sends_an_active_angle_without_engagement():
  from opendbc.can import CANPacker
  from opendbc.can.parser import get_raw_value
  from opendbc.car.hyundai import hyundaicanfd
  packer = CANPacker('hyundai_canfd_generated')
  definition = packer.dbc.name_to_msg['LFA_ALT']
  state = SimpleNamespace(mdps=None, adrv_0x161=None, lfa=None, steer_touch_2af=None,
                          lfa_alt={key: 0 for key in definition.sigs})
  cc = SimpleNamespace(latActive=False)
  for override, active, torque in ((False, 1, 0), (True, 2, 100)):
    msgs = hyundaicanfd.create_steering_messages_camera_scc(0, packer, None, SimpleNamespace(CAM=2, ECAN=0), cc, False, 0, state,
                                                            120.0, 100, True, lat_override=override)
    _, data, _ = next(m for m in msgs if m[0] == definition.address)
    assert get_raw_value(data, definition.sigs['LKAS_ANGLE_ACTIVE']) == active
    assert get_raw_value(data, definition.sigs['LKAS_ANGLE_MAX_TORQUE']) == torque
