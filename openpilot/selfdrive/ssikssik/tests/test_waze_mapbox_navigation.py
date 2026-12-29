import math
from types import SimpleNamespace as NS

import pytest

from openpilot.cereal import car, log
from openpilot.selfdrive.ssikssik import ssikssik_serv
from openpilot.selfdrive.ssikssik.ssikssik_man import SsikssikMan
from openpilot.selfdrive.navigation.source import RouteSource


@pytest.fixture
def navigation(monkeypatch):
  values = {'AtcCityPreLaneChangeDistance': 500, 'VehicleNaviAtcCityPreLaneChangeDistance': 500,
            'IsMetric': 1, 'AutoTurnControl': 2, 'AutoTurnControlSpeedTurn': 30,
                'AutoTurnControlTurnEnd': 5, 'AutoNaviSpeedDecelRate': 150,
                'AutoNaviSpeedCtrlMode': 2, 'AutoNaviSpeedCtrlEnd': 6,
                'AutoNaviSpeedSafetyFactor': 100, 'AutoRoadSpeedLimitOffset': -1}

  class Params:
    def __init__(self, *_):
      pass

    def get(self, key):
      return str(values.get(key, 0))

    def get_int(self, key):
      return int(self.get(key))

    def get_float(self, key):
      return float(self.get(key))

    def get_bool(self, key):
      return bool(self.get_int(key))

  monkeypatch.setattr(ssikssik_serv, 'Params', Params)
  serv = ssikssik_serv.SsikssikServ()
  monkeypatch.setattr(serv, '_update_gps', lambda *_: 0.)

  class SM(dict):
    @property
    def logMonoTime(self):  # every read is a new message
      self.stamp = getattr(self, 'stamp', 0) + 1
      return {'modelV2': self.stamp}

    def __init__(self):
      super().__init__(carState=car.CarState.new_message(vEgo=20.),
                       carControl=car.CarControl.new_message(longActive=True, latActive=True),
                       selfdriveState=NS(distanceTraveled=0.),
                       navInstruction=log.NavInstruction.new_message(
                         distanceRemaining=5000, timeRemaining=300, speedLimit=80 / 3.6,
                         maneuverDistance=250, maneuverPrimaryText='Mapbox right',
                         maneuverType='turn', maneuverModifier='right',
                         allManeuvers=[{'type': 'turn', 'modifier': 'right', 'distance': 250}]))
      self.alive = {'carState': True, 'selfdriveState': True, 'navInstruction': True, 'carrotNavi': False}
      self.alive['carControl'] = True
      self.recv_time = {}
      self.valid = self.alive.copy()
      self.updated = self.alive.copy()

  sm, sent = SM(), {}

  def update():
    sm.recv_time['carControl'] = ssikssik_serv.time.monotonic()
    serv.update_navi('', sm, NS(send=lambda name, msg: sent.update({name: msg})),
                     250., [], [], 250., 'gpsLocationExternal')
    return sent['carrotMan'].carrotMan, sent['navInstructionCarrot']

  return serv, sm, values, update


@pytest.mark.parametrize("side,angle", [(1, 110.), (2, -90.)])
def test_no_mid_turn_rejoin_or_relight_after_long_resume(navigation, side, angle):
  _, sm, values, update = navigation
  values["VehicleNaviRouteDrive"] = 1
  sm.alive["navInstruction"] = sm.valid["navInstruction"] = False
  cs = sm["carState"]
  cs.vehicleNaviTurnInfo, cs.vehicleNaviTurnDistance = side, 14
  cs.brakePressed, cs.steeringAngleDeg = True, angle
  assert update()[0].vehicleNaviAtcBlocked
  cs.brakePressed = False
  for steering in (angle, 20., 0.):
    cs.steeringAngleDeg = steering
    msg, guide = update()
    assert msg.atcType == "none" and msg.vehicleNaviAtcBlocked
    assert msg.xTurnInfo == side and guide.valid
  cs.vehicleNaviTurnDistance = 85
  assert not update()[0].vehicleNaviAtcBlocked
  cs.steeringAngleDeg, cs.vehicleNaviTurnDistance = angle, 14
  assert not update()[0].vehicleNaviAtcBlocked


@pytest.mark.parametrize("side,angle", [(1, 39.), (2, -0.5)])
def test_passed_stock_turn_can_continue_but_cannot_restart(sharp_right, side, angle):
  serv, sm, _, update = sharp_right
  serv.update_params()
  cs = sm['carState']
  cs.vehicleNaviTurnInfo, cs.vehicleNaviTurnDisplayType, cs.vehicleNaviTurnDistance = side, 0x46 if side == 1 else 0x43, 0.
  assert not update()[0].vehicleNaviAtcBlocked
  cs.vehicleNaviTurnInfo, cs.vehicleNaviTurnDisplayType, cs.vehicleNaviTurnDistance = 3 - side, 0x43 if side == 1 else 0x46, 700.
  sm['selfdriveState'].distanceTraveled += 10.
  msg, _ = update()
  assert msg.xTurnInfo == side and msg.xDistToTurn < 0 and not msg.vehicleNaviAtcBlocked
  sm['carControl'].longActive = False
  assert update()[0].vehicleNaviAtcBlocked
  sm['carControl'].longActive = True
  cs.steeringAngleDeg = angle
  for _ in range(5):
    sm['selfdriveState'].distanceTraveled += 4.
    msg, _ = update()
    assert msg.xTurnInfo == side and msg.xDistToTurn < 0
    assert msg.vehicleNaviAtcBlocked and msg.atcType == 'none'
  sm['selfdriveState'].distanceTraveled += 10.
  msg, _ = update()
  assert msg.xTurnInfo == 3 - side and not msg.vehicleNaviAtcBlocked


@pytest.mark.parametrize('interrupted,allow', [(True, False), (False, False), (True, True)])
def test_held_positive_turn_is_not_a_fresh_turn_after_long_resume(sharp_right, interrupted, allow):
  serv, sm, values, update = sharp_right
  values['VehicleNaviAllowWithoutLong'] = int(allow)
  serv.update_params()
  cs = sm['carState']
  cs.vehicleNaviTurnInfo, cs.vehicleNaviTurnDisplayType, cs.vehicleNaviTurnDistance = 1, 0x47, 15.
  assert not update()[0].vehicleNaviAtcBlocked
  sm['carControl'].longActive = not interrupted
  update()
  cs.vehicleNaviTurnInfo, cs.vehicleNaviTurnDisplayType, cs.vehicleNaviTurnDistance = 2, 0x42, 5288.
  sm['selfdriveState'].distanceTraveled += 12.
  sm['carControl'].longActive = True
  for _ in range(3):
    msg, guide = update()
    assert msg.xTurnInfo == 1 and msg.xDistToTurn == 3 and guide.valid
    assert msg.vehicleNaviAtcBlocked == (interrupted and not allow)
    assert (msg.atcType == 'none') == msg.vehicleNaviAtcBlocked
  sm['selfdriveState'].distanceTraveled += 40.
  msg, _ = update()
  assert msg.xTurnInfo == 2 and not msg.vehicleNaviAtcBlocked


@pytest.mark.parametrize('seconds,travel,interrupted,blocked', [
  (1.5, 9.8, True, True), (1.5, 9.8, False, False), (12., 0., True, False),
  (1.5, 7., True, False), (.4, 9.8, True, False),
])
def test_stale_zero_turn_requires_time_and_forward_motion(sharp_right, monkeypatch, seconds, travel, interrupted, blocked):
  serv, sm, _, update = sharp_right
  serv.update_params()
  now = 100.
  monkeypatch.setattr(ssikssik_serv.time, 'monotonic', lambda: now)
  cs = sm['carState']
  cs.vehicleNaviTurnInfo, cs.vehicleNaviTurnDisplayType, cs.vehicleNaviTurnDistance = 2, 0x42, 0.
  sm['carControl'].longActive = not interrupted
  update()
  for tick in range(1, 31):
    now = 100. + seconds * tick / 30
    sm['selfdriveState'].distanceTraveled = travel * tick / 30
    msg, _ = update()
  sm['carControl'].longActive = True
  for _ in range(2):
    msg, _ = update()
    assert msg.vehicleNaviAtcBlocked == blocked
    assert (msg.atcType == 'none') == blocked
  cs.vehicleNaviTurnDistance = 7.
  assert not update()[0].vehicleNaviAtcBlocked


def test_first_zero_does_not_include_distance_traveled_before_the_zero(sharp_right, monkeypatch):
  serv, sm, _, update = sharp_right
  serv.update_params()
  now = 100.
  monkeypatch.setattr(ssikssik_serv.time, 'monotonic', lambda: now)
  cs = sm['carState']
  cs.vehicleNaviTurnInfo, cs.vehicleNaviTurnDisplayType, cs.vehicleNaviTurnDistance = 2, 0x42, 10.
  sm['carControl'].longActive = False
  update()
  now += 1.5
  sm['selfdriveState'].distanceTraveled += 10.
  cs.vehicleNaviTurnDistance = 0.
  sm['carControl'].longActive = True
  assert not update()[0].vehicleNaviAtcBlocked


def test_ten_oclock_replaces_a_spent_interrupted_turn(sharp_right):
  serv, sm, _, update = sharp_right
  serv.update_params()
  cs = sm['carState']
  cs.vehicleNaviTurnInfo, cs.vehicleNaviTurnDisplayType, cs.vehicleNaviTurnDistance = 1, 0x47, 0.
  sm['carControl'].longActive = False
  assert update()[0].xTurnInfo == 1
  sm['selfdriveState'].distanceTraveled += 12.
  cs.vehicleNaviTurnInfo, cs.vehicleNaviTurnDisplayType = -1, 0x45
  assert update()[0].xDistToTurn < 0
  cs.vehicleNaviTurnNoticeDistance = 568.
  msg, inst = update()
  assert inst.navInstructionCarrot.maneuverPrimaryText == '10시 방향 좌회전'
  assert msg.xTurnInfo == -1 and msg.atcType == 'none' and serv.vehicle_navi_tbt_hold is None
  assert msg.desiredSource != 'hda_atc'


@pytest.mark.parametrize("allow", [False, True])
def test_steering_only_opt_in_is_stock_only(navigation, allow):
  _, sm, values, update = navigation
  values.update(VehicleNaviRouteDrive=1, VehicleNaviAllowWithoutLong=int(allow))
  sm.alive["navInstruction"] = sm.valid["navInstruction"] = False
  sm["carControl"].longActive = False
  sm["carState"].vehicleNaviTurnInfo, sm["carState"].vehicleNaviTurnDistance = 2, 35
  msg, guide = update()
  assert msg.vehicleNaviAtcActive and guide.valid
  assert (msg.atcType != "none") == allow
  assert msg.vehicleNaviAtcBlocked != allow
  sm.alive["navInstruction"] = sm.valid["navInstruction"] = True
  external, _ = update()
  assert not external.vehicleNaviAtcRequiresLong and not external.vehicleNaviAtcBlocked
  assert external.atcType != "none"


@pytest.mark.parametrize(("turn", "junction_side", "lane", "taper_distance", "advance"), (
  (4, 2, 4, 130, True), (3, 1, 1, 130, True), (4, 1, 4, 130, False),
  (4, 2, 2, 130, False), (4, 2, 4, 10, False),
))
def test_armed_ramp_speed_anticipates_only_the_confirmed_exit_taper(navigation, turn, junction_side, lane, taper_distance, advance):
  serv, sm, values, update = navigation
  values.update(VehicleNaviRouteDrive=1, VehicleNaviRampCurveControl=1,
                VehicleNaviCurveMppControl=1, VehicleNaviCurveCtrlEnd=3)
  sm.alive['navInstruction'] = sm.valid['navInstruction'] = False
  cs = sm['carState']
  cs.canValid = cs.vehicleNaviControlledAccessRoad = cs.vehicleNaviCurveRoadAllowed = True
  cs.vEgo = 96 / 3.6
  cs.vehicleNaviTurnInfo, cs.vehicleNaviTurnDisplayType, cs.vehicleNaviTurnDistance = turn, 0x93 if turn == 4 else 0x41, 285
  cs.vehicleNaviJunctionType, cs.vehicleNaviJunctionSide = 1, junction_side
  cs.vehicleNaviJunctionDistance, cs.vehicleNaviJunctionLane = taper_distance, 5 if junction_side == 2 else 1
  cs.vehicleNaviCurrentLane, cs.vehicleNaviLaneCount = lane, 4
  cs.vehicleNaviCurveIsRamp, cs.vehicleNaviCurveRouteState = True, 0
  cs.vehicleNaviCurveSpeed, cs.vehicleNaviCurveDistance, cs.vehicleNaviCurveCurvature = 47, 415, 0.007

  result, _ = update()
  baseline = serv.calculate_current_speed(result.xDistToTurn - serv.atcDist, serv.atcSpeed, 2, serv.autoNaviSpeedDecelRate)
  assert result.desiredSource == 'hda_atc'
  if advance:
    assert serv.atcSpeed <= result.desiredSpeed + 1 < baseline
  else:
    assert result.desiredSpeed == int(baseline)


@pytest.mark.parametrize(("turn", "junction_side", "taper_distance", "ramp", "mainline", "slows"), (
  (3, 2, 249, False, True, False),  # 000003c7 17:42: fork left, branch on the right -> mainline, no slowdown
  (3, 1, 249, False, True, True), (3, 2, 249, True, True, True), (3, 2, 20, False, True, True),  # our side/ramp/far
  (3, 2, 249, False, False, True),  # 000003d0 21:00:56: a split on an IC/JC ramp keeps its slowdown
  (4, 2, 249, False, True, True), (4, 1, 249, False, True, True),
))
def test_freeway_fork_left_staying_on_mainline_does_not_slow(navigation, turn, junction_side, taper_distance, ramp, mainline,
                                                            slows):
  serv, sm, values, update = navigation
  values.update(VehicleNaviRouteDrive=1)
  sm.alive['navInstruction'] = sm.valid['navInstruction'] = False
  cs = sm['carState']
  cs.canValid = cs.vehicleNaviCurveRoadAllowed = True
  cs.vehicleNaviControlledAccessRoad = mainline
  cs.vEgo = 103 / 3.6
  cs.vehicleNaviTurnInfo, cs.vehicleNaviTurnDisplayType, cs.vehicleNaviTurnDistance = turn, 0x93 if turn == 4 else 0x41, 408
  cs.vehicleNaviJunctionType, cs.vehicleNaviJunctionSide, cs.vehicleNaviJunctionDistance = 1, junction_side, taper_distance
  cs.vehicleNaviCurveIsRamp = ramp
  result, _ = update()
  assert ('fork' in result.atcType) and (result.desiredSource == 'hda_atc') == slows
  # The latch survives the junction side going unknown nearer the gore.
  cs.vehicleNaviJunctionSide, cs.vehicleNaviJunctionDistance, cs.vehicleNaviTurnDistance = 0, 500, 60
  result, _ = update()
  assert (result.desiredSource == 'hda_atc') == slows


@pytest.fixture
def sharp_right(navigation):
  serv, sm, values, update = navigation
  values.update(VehicleNaviRouteDrive=1, AutoTurnControlSpeedTurn=25, AutoNaviSpeedDecelRate=120, LanguageSetting='ko')
  sm.alive['navInstruction'] = sm.valid['navInstruction'] = False
  cs = sm['carState']
  cs.canValid = cs.vehicleNaviAvailable = True
  cs.vehicleNaviTurnSource, cs.vehicleNaviTurnInfo, cs.vehicleNaviTurnDisplayType = 1, 12, 0x44
  cs.vehicleNaviTurnDistance = 22.
  cs.vEgo = 37.6 / 3.6
  return serv, sm, values, update


@pytest.mark.parametrize('info, display', [(1, 0x46), (2, 0x43), (12, 0x44)])
@pytest.mark.parametrize('vision', [250., 35.])
def test_turn_resumes_on_first_released_frame_even_under_vision_override(sharp_right, info, display, vision):
  serv, sm, values, _ = sharp_right
  values.update(TurnSpeedControlMode=1, AutoCurveSpeedLowerLimit=10)
  serv.update_params()
  cs = sm['carState']
  cs.vehicleNaviTurnInfo, cs.vehicleNaviTurnDisplayType = info, display
  sent = {}

  def advance(distance, gas):
    cs.vehicleNaviTurnDistance, cs.gasPressed = distance, gas
    sm.recv_time['carControl'] = ssikssik_serv.time.monotonic()
    serv.update_navi('', sm, NS(send=lambda name, msg: sent.update({name: msg})), vision, [], [], 250., 'gpsLocationExternal')
    return sent['carrotMan'].carrotMan

  cs.vEgo = 73.6 / 3.6
  advance(99., False)
  advance(96., True)
  assert advance(95., True).desiredSource == 'gas'
  for distance in (92., 73., 48.):
    result = advance(distance, False)
    candidate, = [c for c in result.decelerationCandidates if c.source == 'hda_atc']
    assert result.desiredSpeed <= int(candidate.speedKph)
    if vision == 250. or distance == 48.:
      assert (result.desiredSource, result.desiredSpeed) == ('hda_atc', int(candidate.speedKph))


@pytest.mark.parametrize('mode', [0, 1, 2, 3])
def test_ev4_ten_oclock_left_legacy_notice_alone_cannot_request_speed(sharp_right, mode):
  serv, sm, values, update = sharp_right
  values['AutoTurnControl'] = mode
  serv.update_params()
  cs = sm['carState']
  cs.vehicleNaviTurnInfo, cs.vehicleNaviTurnDisplayType, cs.vehicleNaviTurnDistance = -1, 0x45, 0.
  assert not update()[1].valid  # An older producer has no notice field.
  for distance in (558., 90., 22., 0.):
    cs.vehicleNaviTurnNoticeDistance = distance
    result, inst = update()
    nav = inst.navInstructionCarrot
    assert inst.valid and (nav.maneuverType, nav.maneuverModifier, nav.maneuverDistance) == ('notification', 'slight left', distance)
    assert nav.maneuverPrimaryText == result.szTBTMainText == '10시 방향 좌회전'
    assert len(nav.allManeuvers) == 0 and serv.vehicle_navi_tbt_hold is None
    assert result.xTurnInfo == -1 and result.atcType == 'none' and not result.vehicleNaviAtcActive
    assert result.desiredSource != 'hda_atc' and all(q.source != 'hda_atc' for q in result.decelerationCandidates)
  cs.vehicleNaviTurnInfo, cs.vehicleNaviTurnDisplayType, cs.vehicleNaviTurnDistance = 1, 0x46, 159.
  result, inst = update()
  assert result.xTurnInfo == 1 and inst.navInstructionCarrot.maneuverPrimaryText == '좌회전'


@pytest.mark.parametrize('field,value', [
  ('vehicleNaviControlledAccessRoad', True), ('vehicleNaviCurveRoadAllowed', True), ('vehicleNaviAvailable', False),
  ('vehicleNaviMainline', True), ('naviMotorway', True), ('naviRoundabout', True), ('canValid', False),
  ('canTimeout', True), ('vehicleNaviTurnSource', 2), ('vehicleNaviTurnDisplayType', 0x44),
  ('vehicleNaviTurnNoticeDistance', float('nan')), ('vehicleNaviTurnNoticeDistance', -1.), ('vehicleNaviTurnNoticeDistance', 1000.),
])
def test_ev4_ten_oclock_left_notice_requires_car_input(sharp_right, field, value):
  serv, sm, _, update = sharp_right
  serv.update_params()
  cs = sm['carState']
  cs.vehicleNaviTurnInfo, cs.vehicleNaviTurnDisplayType, cs.vehicleNaviTurnDistance = -1, 0x45, 0.
  cs.vehicleNaviTurnNoticeDistance = 80.
  setattr(cs, field, value)
  result, inst = update()
  assert not inst.valid and result.desiredSource != 'hda_atc' and result.xTurnInfo == -1


def test_ev4_ten_oclock_left_waits_for_prior_hold_and_yields_to_navigation_owner(sharp_right):
  serv, sm, values, update = sharp_right
  serv.update_params()
  cs = sm['carState']
  cs.vehicleNaviTurnInfo, cs.vehicleNaviTurnDisplayType, cs.vehicleNaviTurnDistance = 1, 0x47, 0.
  assert update()[0].xTurnInfo == 1
  cs.vehicleNaviTurnInfo, cs.vehicleNaviTurnDisplayType, cs.vehicleNaviTurnNoticeDistance = -1, 0x45, 558.
  assert update()[1].navInstructionCarrot.maneuverPrimaryText == '좌측 방향'
  sm['selfdriveState'].distanceTraveled += 36.
  result, inst = update()
  assert result.xTurnInfo == -1 and inst.navInstructionCarrot.maneuverPrimaryText == '10시 방향 좌회전'
  sm.alive['navInstruction'] = sm.valid['navInstruction'] = True
  assert update()[1].navInstructionCarrot.maneuverPrimaryText == 'Mapbox right'
  sm.alive['navInstruction'] = sm.valid['navInstruction'] = False
  for invalid, connected in [(True, False), (False, True)]:
    sm.valid['carState'] = not invalid
    serv.active_count = 80 if connected else 0
    result, inst = update()
    assert not inst.valid and not result.szTBTMainText
  serv.active_count = 0
  values['VehicleNaviRouteDrive'] = 0
  serv.update_params()
  assert not update()[1].valid


@pytest.fixture
def ten_oclock(sharp_right):
  _, sm, _, _ = sharp_right
  cs = sm['carState']
  cs.vehicleNaviTurnInfo, cs.vehicleNaviTurnDisplayType, cs.vehicleNaviTurnDistance = -1, 0x45, 0.
  cs.vehicleNaviTurnNoticeDistance, cs.vehicleNaviTurnNoticeSpeedValid = 47., True
  return sharp_right


@pytest.mark.parametrize('mode', [0, 1, 2, 3])
@pytest.mark.parametrize('target,end,rate', [(25, 5, 120), (31, 3, 150)])
def test_ten_oclock_uses_configured_speed_without_directional_atc(ten_oclock, mode, target, end, rate):
  serv, sm, values, update = ten_oclock
  values.update(AutoTurnControl=mode, AutoTurnControlSpeedTurn=target, AutoTurnControlTurnEnd=end, AutoNaviSpeedDecelRate=rate)
  serv.update_params()
  for distance in (100., 82., 65., 47., 37., 2.):
    sm['carState'].vehicleNaviTurnNoticeDistance = distance
    result, inst = update()
    nav = inst.navInstructionCarrot
    assert inst.valid and (nav.maneuverType, nav.maneuverModifier, nav.maneuverDistance) == ('notification', 'slight left', distance)
    assert nav.maneuverPrimaryText == result.szTBTMainText == '10시 방향 좌회전'
    assert not nav.allManeuvers and serv.vehicle_navi_tbt_hold is None
    assert result.xTurnInfo == -1 and result.atcType == 'none' and not result.vehicleNaviAtcActive
    candidates = [q for q in result.decelerationCandidates if q.source == 'hda_atc']
    if mode in (2, 3):
      expected = serv.calculate_current_speed(distance - end * target / 3.6, target, 2, rate / 100)
      assert (result.desiredSource, result.desiredSpeed) == ('hda_atc', int(expected))
      assert len(candidates) == 1
      assert (candidates[0].targetKph, candidates[0].distanceM) == (target, distance)
      assert candidates[0].speedKph == pytest.approx(expected)
    else:
      assert result.desiredSource != 'hda_atc' and not candidates


@pytest.mark.parametrize('field,value', [
  ('vehicleNaviTurnNoticeSpeedValid', False), ('vehicleNaviTurnDistanceUnconfirmed', True),
  ('vehicleNaviTurnNoticeDistance', 0.), ('vehicleNaviTurnNoticeDistance', 101.), ('vehicleNaviTurnNoticeDistance', float('nan')),
  ('vehicleNaviTurnDisplayType', 0x44), ('vehicleNaviTurnSource', 2), ('vehicleNaviAvailable', False),
  ('vehicleNaviMainline', True), ('vehicleNaviControlledAccessRoad', True), ('vehicleNaviCurveRoadAllowed', True),
  ('naviMotorway', True), ('naviRoundabout', True), ('canValid', False), ('canTimeout', True),
])
def test_ten_oclock_speed_released_on_bad_input(ten_oclock, field, value):
  serv, sm, _, update = ten_oclock
  serv.update_params()
  assert update()[0].desiredSource == 'hda_atc'
  setattr(sm['carState'], field, value)
  result, _ = update()
  assert result.desiredSource != 'hda_atc'
  assert all(q.source != 'hda_atc' for q in result.decelerationCandidates)


@pytest.mark.parametrize('key', ['AutoTurnControlSpeedTurn', 'AutoNaviSpeedDecelRate'])
def test_ten_oclock_speed_needs_positive_settings(ten_oclock, key):
  serv, sm, values, update = ten_oclock
  serv.update_params()
  assert update()[0].desiredSource == 'hda_atc'
  values[key] = 0
  serv.update_params()
  result, inst = update()
  assert inst.navInstructionCarrot.maneuverPrimaryText == '10시 방향 좌회전'
  assert result.desiredSource != 'hda_atc' and all(q.source != 'hda_atc' for q in result.decelerationCandidates)


def test_ten_oclock_yields_to_lower_caps_and_navigation_owner(ten_oclock):
  serv, sm, values, update = ten_oclock
  values.update(TurnSpeedControlMode=1, AutoCurveSpeedLowerLimit=10)
  serv.update_params()
  sent = {}
  serv.update_navi('', sm, NS(send=lambda name, msg: sent.update({name: msg})), -18., [], [], 250., 'gpsLocationExternal')
  result = sent['carrotMan'].carrotMan
  assert (result.desiredSource, result.desiredSpeed) == ('vturn', 18)
  assert any(q.source == 'hda_atc' and q.targetKph == 25. for q in result.decelerationCandidates)
  sm.alive['navInstruction'] = sm.valid['navInstruction'] = True
  result, inst = update()
  assert inst.navInstructionCarrot.maneuverPrimaryText == 'Mapbox right' and result.desiredSource != 'hda_atc'
  sm.alive['navInstruction'] = sm.valid['navInstruction'] = False
  for invalid, connected in [(True, False), (False, True)]:
    sm.valid['carState'] = not invalid
    serv.active_count = 80 if connected else 0
    result, inst = update()
    assert not inst.valid and all(q.source != 'hda_atc' for q in result.decelerationCandidates)
  serv.active_count = 0
  values['VehicleNaviRouteDrive'] = 0
  serv.update_params()
  assert not update()[1].valid and update()[0].desiredSource != 'hda_atc'


def test_turn_radius_diagnostic_clears_without_current_evidence(sharp_right, monkeypatch):
  serv, sm, _, update = sharp_right
  cs = sm['carState']
  cs.vehicleNaviTurnInfo, cs.vehicleNaviTurnDisplayType, cs.vehicleNaviTurnDistance = 1, 0x46, 60.
  status = {'type': 'turn', 'modifier': 'left', 'distance': 60., 'angle': 90., 'curve': [60., 16.], 'mono': 99.8}
  monkeypatch.setattr(ssikssik_serv.time, 'monotonic', lambda: 100.)
  for evidence, code in [(status, 6), (None, 1), (dict(status, modifier='right'), 2), (dict(status, curve=None), 3),
                         (dict(status, mono=98.), 4), (dict(status, distance=90., curve=[90., 16.]), 5)]:
    serv.atc_turn_status_read = 0.
    monkeypatch.setattr(ssikssik_serv, 'read_turn_status', lambda e=evidence: e)
    result, _ = update()
    assert (result.atcCityCurveStatus, result.atcCityRadiusM) == (code, 16. if code == 6 else 0.)
  cs.naviTunnel = True
  assert update()[0].atcCityCurveStatus == 0


def test_ten_oclock_does_not_change_other_sources_pedal_history(ten_oclock):
  serv, sm, values, _ = ten_oclock
  values.update(TurnSpeedControlMode=1, AutoCurveSpeedLowerLimit=10)
  serv.update_params()
  cs = sm['carState']
  sent = {}

  def advance():
    serv.update_navi('', sm, NS(send=lambda name, msg: sent.update({name: msg})), 35., [], [], 250., 'gpsLocationExternal')
    result = sent['carrotMan'].carrotMan
    return result.desiredSource, result.desiredSpeed

  cs.vehicleNaviTurnNoticeSpeedValid = False
  cs.vEgo = 40.5 / 3.6
  assert advance() == ('vturn', 35)
  cs.gasPressed = True
  assert advance() == ('gas', 40)
  cs.gasPressed = False
  cs.vehicleNaviTurnNoticeSpeedValid = True
  assert advance() == ('hda_atc', 25)
  cs.vehicleNaviTurnNoticeSpeedValid = False
  cs.vehicleNaviTurnNoticeDistance = 0.
  assert advance() == ('gas', 40)
  cs.brakePressed = True
  assert advance() == ('vturn', 35)


def test_ten_oclock_resumes_after_pedal_without_affecting_next_turn(ten_oclock):
  serv, sm, _, update = ten_oclock
  serv.update_params()
  cs = sm['carState']
  cs.gasPressed = True
  cs.vEgo = 32.5 / 3.6
  for distance in (65., 56., 47.):
    cs.vehicleNaviTurnNoticeDistance = distance
    result, _ = update()
    assert result.desiredSpeed >= 32
  cs.gasPressed = False
  cs.vehicleNaviTurnNoticeDistance = 37.
  result, _ = update()
  assert (result.desiredSource, result.desiredSpeed) == ('hda_atc', 25)
  cs.vehicleNaviTurnInfo, cs.vehicleNaviTurnDisplayType, cs.vehicleNaviTurnDistance = 1, 0x46, 159.
  result, inst = update()
  assert result.xTurnInfo == 1 and inst.navInstructionCarrot.maneuverPrimaryText == '좌회전'
  assert all(q.source != 'hda_atc' or q.distanceM == 159. for q in result.decelerationCandidates)


@pytest.mark.parametrize('mode', [0, 1, 2, 3])
def test_ev4_sharp_right_notice_and_speed_only(sharp_right, mode):
  serv, sm, values, update = sharp_right
  values['AutoTurnControl'] = mode
  serv.update_params()
  for distance in (68., 53., 22.):
    sm['carState'].vehicleNaviTurnDistance = distance
    result, inst = update()
    assert inst.valid
    nav = inst.navInstructionCarrot
    assert (nav.maneuverType, nav.maneuverModifier, nav.maneuverDistance) == ('notification', 'sharp right', distance)
    assert nav.maneuverPrimaryText == '4시 방향 우회전'
    assert result.szTBTMainText == nav.maneuverPrimaryText
    assert len(nav.allManeuvers) == 0
    assert result.xTurnInfo == -1 and result.atcType == 'none' and not result.vehicleNaviAtcActive
    assert serv.vehicle_navi_tbt_hold is None
    candidates = [q for q in result.decelerationCandidates if q.source == 'hda_atc']
    if mode in (2, 3):
      expected = serv.calculate_current_speed(distance - 5 * 25 / 3.6, 25, 2, 1.2)
      assert (result.desiredSource, result.desiredSpeed) == ('hda_atc', int(expected))
      assert len(candidates) == 1
      assert (candidates[0].targetKph, candidates[0].distanceM) == (25., distance)
    else:
      assert result.desiredSource != 'hda_atc' and not candidates


@pytest.mark.parametrize('field,value', [
  ('vehicleNaviTurnDistanceUnconfirmed', True), ('vehicleNaviControlledAccessRoad', True),
  ('vehicleNaviMainline', True), ('vehicleNaviAvailable', False),
  ('vehicleNaviCurveRoadAllowed', True), ('naviMotorway', True), ('naviRoundabout', True),
  ('canValid', False), ('canTimeout', True), ('vehicleNaviTurnSource', 2), ('vehicleNaviTurnDisplayType', 0x45),
  ('vehicleNaviTurnDistance', float('nan')), ('vehicleNaviTurnDistance', 101.), ('vehicleNaviTurnDistance', 0.),
])
def test_ev4_sharp_right_no_untrusted_speed(sharp_right, field, value):
  serv, sm, _, update = sharp_right
  serv.update_params()
  setattr(sm['carState'], field, value)
  result, _ = update()
  assert result.desiredSource != 'hda_atc'
  assert all(q.source != 'hda_atc' for q in result.decelerationCandidates)


def test_ev4_sharp_right_respects_lower_limit_and_live_navigation_owner(sharp_right):
  serv, sm, values, update = sharp_right
  values.update(TurnSpeedControlMode=1, AutoCurveSpeedLowerLimit=10)
  serv.update_params()
  sent = {}
  serv.update_navi('', sm, NS(send=lambda name, msg: sent.update({name: msg})), -18., [], [], 250., 'gpsLocationExternal')
  cm = sent['carrotMan'].carrotMan
  assert (cm.desiredSource, cm.desiredSpeed) == ('vturn', 18)
  assert any(q.source == 'hda_atc' and q.targetKph == 25 for q in cm.decelerationCandidates)
  for invalid, connected in [(True, False), (False, True)]:
    sm.valid['carState'] = not invalid
    serv.active_count = 80 if connected else 0
    result, inst = update()
    assert not inst.valid and result.desiredSource != 'hda_atc'
    assert not result.szTBTMainText
    assert all(q.source != 'hda_atc' for q in result.decelerationCandidates)


def test_ev4_sharp_right_releases_for_any_next_maneuver(sharp_right):
  serv, sm, values, update = sharp_right
  serv.update_params()
  cs = sm['carState']
  cs.vehicleNaviTurnInfo, cs.vehicleNaviTurnDisplayType, cs.vehicleNaviTurnDistance = 2, 0x42, 0.
  assert update()[0].xTurnInfo == 2
  cs.vehicleNaviTurnInfo, cs.vehicleNaviTurnDisplayType, cs.vehicleNaviTurnDistance = 12, 0x44, 22.
  assert update()[0].desiredSpeed == 25
  cs.vehicleNaviTurnInfo, cs.vehicleNaviTurnDisplayType, cs.vehicleNaviTurnDistance = 2, 0x42, 572.
  result, inst = update()
  assert result.xTurnInfo == 2 and inst.navInstructionCarrot.maneuverDistance == 572
  assert result.desiredSpeed > 25
  sm.alive['navInstruction'] = sm.valid['navInstruction'] = True
  cs.vehicleNaviTurnInfo, cs.vehicleNaviTurnDisplayType, cs.vehicleNaviTurnDistance = 12, 0x44, 22.
  result, inst = update()
  assert inst.navInstructionCarrot.maneuverPrimaryText == 'Mapbox right'
  assert result.desiredSource != 'hda_atc'
  sm.alive['navInstruction'] = sm.valid['navInstruction'] = False
  values['VehicleNaviRouteDrive'] = 0
  serv.update_params()
  result, inst = update()
  assert not inst.valid and result.desiredSource != 'hda_atc'


@pytest.mark.parametrize('code, modifier', [(0x44, 'right'), (0x45, 'left'), (0x66, ''),
                                           (0x43, 'right'), (0x60, ''), (0x61, ''), (0x68, ''), (0x69, ''), (0x6B, '')])
def test_roundabout_guidance_does_not_enable_atc(navigation, code, modifier):
  serv, sm, values, update = navigation
  values['VehicleNaviRouteDrive'] = 1
  sm.alive['navInstruction'] = sm.valid['navInstruction'] = False
  if code in (0x43, 0x60, 0x61, 0x68, 0x69, 0x6B):
    sm['carState'].vehicleNaviTurnInfo = 2
    sm['carState'].vehicleNaviTurnDisplayType = 0x43
    sm['carState'].vehicleNaviTurnDistance = 15
    assert update()[0].desiredSource == 'hda_atc'
  sm['carState'].vehicleNaviTurnInfo = 10
  sm['carState'].vehicleNaviTurnDisplayType = code
  sm['carState'].vehicleNaviTurnDistance = 12

  result, inst = update()
  assert result.xTurnInfo == -1 and result.atcType == 'none' and not result.vehicleNaviAtcActive
  assert result.desiredSource != 'hda_atc'
  assert inst.valid
  assert inst.navInstructionCarrot.maneuverType == 'roundabout'
  assert inst.navInstructionCarrot.maneuverModifier == modifier
  assert inst.navInstructionCarrot.maneuverDistance == 12
  assert inst.navInstructionCarrot.maneuverPrimaryText

  sm['carState'].vehicleNaviTurnInfo = -1
  assert not update()[1].valid
  assert serv.vehicle_navi_guidance is None


@pytest.mark.parametrize('metric', [True, False])
def test_waze_limit_and_camera_coexist_with_mapbox_turn(navigation, metric):
  serv, sm, values, update = navigation
  values['IsMetric'] = int(metric)
  serv.update_params()
  road_limit = 60 if metric else 40
  serv.update_kisa({'kisawazeroadspdlimit': road_limit, 'kisawazereportid': 'camera', 'kisawazealertdist': '100'})
  result, inst = update()
  expected_limit = 60 if metric else 40 * 1.609344
  assert result.nRoadLimitSpeed == int(expected_limit)
  assert result.xSpdType == 101
  assert result.desiredSource == 'waze'
  assert result.xTurnInfo == 2 and result.xDistToTurn == 250
  assert result.atcType == 'turn right prepare'
  assert not result.externalRouteActive
  assert inst.valid and inst.navInstructionCarrot.maneuverPrimaryText == 'Mapbox right'
  assert inst.navInstructionCarrot.speedLimit == pytest.approx(expected_limit / 3.6)
  assert inst.navInstructionCarrot.allManeuvers[0].modifier == 'right'
  assert sm['navInstruction'].speedLimit == pytest.approx(80 / 3.6)  # never mutate the input


def test_waze_disconnect_resumes_mapbox_speed_without_losing_turn(navigation):
  serv, _, _, update = navigation
  serv.update_kisa({'kisawazeroadspdlimit': 60})
  assert update()[0].nRoadLimitSpeed == 60
  serv.active_kisa_count = 1
  result, inst = update()
  assert result.nRoadLimitSpeed == 80
  assert result.xTurnInfo == 2 and inst.valid
  assert inst.navInstructionCarrot.speedLimit == pytest.approx(80 / 3.6)


@pytest.mark.parametrize('lost', ['alive', 'valid'])
def test_mapbox_loss_clears_turn_while_waze_remains(navigation, lost):
  serv, sm, _, update = navigation
  serv.update_kisa({'kisawazeroadspdlimit': 60})
  assert update()[0].xTurnInfo == 2
  getattr(sm, lost)['navInstruction'] = False
  result, inst = update()
  assert result.nRoadLimitSpeed == 60
  assert result.xTurnInfo == -1 and result.xDistToTurn == 0
  assert result.atcType == 'none' and not inst.valid
  getattr(sm, lost)['navInstruction'] = True
  assert update()[0].xTurnInfo == 2


@pytest.mark.parametrize('source', ['legacy', 'v2'])
@pytest.mark.parametrize('guidance', [True, False])
def test_ssikssik_owns_guidance_with_or_without_a_turn(navigation, source, guidance):
  serv, sm, _, update = navigation
  serv.update_kisa({'kisawazeroadspdlimit': 60})
  update()
  if source == 'legacy':
    # Legacy road-limit debounce is unchanged; supply repeated fresh packets.
    for _ in range(6):
      serv.update({'nRoadLimitSpeed': 50, 'nTBTTurnType': 12 if guidance else -1,
                       'nTBTDist': 100 if guidance else 0, 'szTBTMainText': 'ssikssik left',
                       'nTBTDistNext': 400, 'nTBTTurnTypeNext': 13})
  else:
    sm['carrotNavi'] = {'schemaVersion': 1, 'connected': True, 'sessionId': 'carrot',
                           'speed': {'meta': {'present': True, 'sequence': 1}, 'roadLimitValid': True, 'roadLimitKph': 50},
                           'guidanceCurrent': {'meta': {'present': guidance, 'sequence': 1},
                                                'distanceM': 100, 'turnType': 12, 'mainText': 'ssikssik left'},
                           'guidanceNext': {'meta': {'present': True, 'sequence': 1}, 'distanceM': 400, 'turnType': 13}}
    sm.alive['carrotNavi'] = sm.valid['carrotNavi'] = sm.updated['carrotNavi'] = True
  result, inst = update()
  assert result.externalRouteActive
  assert result.nRoadLimitSpeed == 50
  assert result.xTurnInfo == (1 if guidance else -1)
  assert inst.valid and inst.navInstructionCarrot.maneuverPrimaryText != 'Mapbox right'
  serv.update_kisa({'kisawazeroadspdlimit': 90, 'kisawazereportid': 'camera', 'kisawazealertdist': '50'})
  result, _ = update()
  assert result.nRoadLimitSpeed == 50 and result.xSpdType != 101
  if source == 'legacy':
    serv.active_count = 1
  else:
    sm.alive['carrotNavi'] = False
  result, inst = update()
  assert not result.externalRouteActive
  assert result.xTurnInfo == 2 and serv.xTurnInfoNext == -1
  assert result.nRoadLimitSpeed == 80 and inst.valid
  serv.update_kisa({'kisawazeroadspdlimit': 60})
  assert update()[0].nRoadLimitSpeed == 60


def test_route_geometry_follows_guidance_owner(navigation):
  serv, _, _, update = navigation
  man = SsikssikMan.__new__(SsikssikMan)
  man.ssikssik_serv = serv
  man.route_source = RouteSource()
  man.route_source.mapbox = ((37., 127.), (37.1, 127.1))
  published = []
  man.send_routes = lambda points, **_: published.append(points)
  serv.update_kisa({'kisawazeroadspdlimit': 60})
  update()
  man._select_navigation_route(None)
  assert man.navi_points == [(127., 37.), (127.1, 37.1)]
  serv.active_count = 80
  man._select_navigation_route(None)
  assert not man.navi_points  # connected ssikssik without geometry still owns the route
  man.route_source.legacy = ((38., 128.),)
  man._select_navigation_route(None)
  assert man.navi_points == [(128., 38.)]
  serv.active_count = 0
  man._select_navigation_route(None)
  assert man.navi_points == [(127., 37.), (127.1, 37.1)]


@pytest.mark.parametrize("external", [False, True])
@pytest.mark.parametrize("mode", [0, 1, 2, 3])
def test_stock_and_external_use_common_atc_despite_legacy_overrides(navigation, external, mode):
  serv, sm, values, update = navigation
  values.update(AutoTurnControl=mode, VehicleNaviRouteDrive=1, VehicleNaviAtcSeparateSettings=1,
                VehicleNaviAtcMode=3-mode, VehicleNaviAtcTurnSpeed=15,
                VehicleNaviAtcTurnEnd=12, VehicleNaviAtcMapChange=1)
  sm["carState"].vehicleNaviTurnInfo = 2
  sm["carState"].vehicleNaviTurnDistance = 35
  sm["carState"].vehicleNaviTurnDisplayType = 0x43
  sm.alive["navInstruction"] = sm.valid["navInstruction"] = external
  serv.atc_activate_count = 1
  result, _ = update()
  assert result.vehicleNaviAtcActive == (not external)
  assert (result.atcType != "none") == (mode in (1, 2))
  assert serv.atcSpeed == 30
  assert serv.atcDist == pytest.approx(5 * 30 / 3.6)
  if not external:
    assert (result.desiredSource == "hda_atc") == (mode in (2, 3))
    assert not (result.carrotCmd == "DISPLAY" and result.carrotArg == "MAP")


@pytest.mark.parametrize("separate,stock_highway,stock_speed,expected", [
  (True, True, 70, 65),
  (True, True, 0, 57.6), # no fixed highway speed: adaptive, 80% of the 72 km/h approach (floor 50)
  (True, False, 70, 30),
  (False, True, 70, 65),
  (False, False, 70, 30),
])
def test_stock_atc_highway_speed_follows_road_class_and_settings(
    navigation, separate, stock_highway, stock_speed, expected):
  serv, sm, values, update = navigation
  values.update(AutoTurnControlHighwaySpeed=65 if stock_speed else 0, VehicleNaviRouteDrive=1,
                VehicleNaviAtcSeparateSettings=int(separate), VehicleNaviAtcMode=2,
                VehicleNaviAtcTurnSpeed=15, VehicleNaviAtcHighwaySpeed=stock_speed)
  state = sm["carState"]
  state.vehicleNaviControlledAccessRoad = stock_highway
  state.vehicleNaviTurnInfo = 2
  state.vehicleNaviTurnDistance = 20
  state.vehicleNaviTurnDisplayType = 0x43
  sm.alive["navInstruction"] = sm.valid["navInstruction"] = False
  update()
  assert serv.atcSpeed == pytest.approx(expected)


@pytest.mark.parametrize("turn_info,expected", [(4, 65), (6, 100), (9, 0)])
def test_highway_speed_changes_forks_but_preserves_tollgates_and_straight_guidance(navigation, turn_info, expected):
  serv, sm, values, _ = navigation
  values["AutoTurnControlHighwaySpeed"] = 65
  serv.update_params()
  serv.nRoadLimitSpeed = 100
  assert serv.update_auto_turn(100, sm, turn_info, 100, highway=True)[2] == expected


@pytest.mark.parametrize('inactive_field', ['alive', 'valid'])
def test_active_mapbox_instruction_keeps_priority_over_stock_navi_near_arrival(navigation, inactive_field):
  serv, sm, values, update = navigation
  values["VehicleNaviRouteDrive"] = 1
  sm["carState"].vehicleNaviTurnInfo = 2
  sm["carState"].vehicleNaviTurnDistance = 35
  sm["carState"].vehicleNaviTurnDisplayType = 0x43
  sm.alive["navInstruction"] = sm.valid["navInstruction"] = True
  sm["navInstruction"].distanceRemaining = 0.4
  sm["navInstruction"].maneuverType = "arrive"
  sm["navInstruction"].maneuverModifier = "straight"
  sm["navInstruction"].maneuverDistance = 0.4
  result, inst = update()
  assert not result.vehicleNaviAtcActive
  assert inst.valid and inst.navInstructionCarrot.maneuverType == "arrive"
  # Arrival priority must not latch after the Mapbox route ends or goes stale.
  getattr(sm, inactive_field)['navInstruction'] = False
  result, inst = update()
  assert result.vehicleNaviAtcActive
  assert inst.valid and inst.navInstructionCarrot.maneuverType == 'turn'


@pytest.mark.parametrize("use_hipass,expected_speed,expect_no_decel", [
  (0, 40, False),
  (1, 0, True),
])
def test_use_hipass_skips_tollgate_atc_deceleration_and_preserves_legacy_when_off(
  navigation, use_hipass, expected_speed, expect_no_decel,
):
  serv, sm, values, update = navigation
  values.update(UseHiPass=use_hipass, AutoTurnControl=2, VehicleNaviRouteDrive=1, AutoTurnControlTurnEnd=5)
  state = sm["carState"]
  state.vEgo = 70.0 / 3.6
  state.speedLimit = 40.0
  state.vehicleNaviTurnInfo = 6
  state.vehicleNaviTurnDistance = 60.0
  state.vehicleNaviTurnDisplayType = 0x30
  sm.alive["navInstruction"] = sm.valid["navInstruction"] = False
  ssikssik_man = update()[0]
  assert serv.atcSpeed == expected_speed
  assert ssikssik_man.xTurnInfo == 6
  assert ssikssik_man.atcType == "straight"
  if expect_no_decel:
    assert ssikssik_man.desiredSource != "hda_atc"
    assert ssikssik_man.desiredSpeed >= 200
  else:
    assert ssikssik_man.desiredSource == "hda_atc"
    assert ssikssik_man.desiredSpeed == 40
  # Forks remain unaffected even when UseHiPass is enabled.
  assert serv.update_auto_turn(90, sm, 4, 120, highway=True)[2] > 0


@pytest.mark.parametrize("roadcate,age,expected", [(0, 0, 65), (1, 0, 65), (5, 0, 30),
                                                   (None, 0, 30), (1, 11, 30)])
def test_legacy_atc_requires_explicit_recent_road_category(navigation, monkeypatch, roadcate, age, expected):
  serv, sm, values, update = navigation
  values["AutoTurnControlHighwaySpeed"] = 65
  now = 100.
  monkeypatch.setattr(ssikssik_serv.time, "monotonic", lambda: now)
  payload = {"nRoadLimitSpeed": 100}
  if roadcate is not None:
    payload["roadcate"] = roadcate
  serv.update(payload)
  serv.xTurnInfo, serv.xDistToTurn = 2, 100
  now += age
  update()
  assert serv.atcSpeed == expected


@pytest.mark.parametrize("approach,road,expected", [
  (79., 40., 63.2),   # 00000380 s30: ramp fork, 40 km/h sign, nearly straight -> keep 80% of 79 km/h
  (68., 40., 54.4),   # 0000039c s11
  (76., 40., 60.8),   # 000003a2 s8
  (55., 40., 50.0),   # slow approach: 50 km/h floor
  (104., 100., 100.), # main-line fork at the posted 100: unchanged
])
def test_adaptive_highway_fork_speed_keeps_approach_speed(navigation, approach, road, expected):
  serv, sm, values, _ = navigation
  values["AutoTurnControlHighwaySpeed"] = 0
  serv.update_params()
  serv.nRoadLimitSpeed = road
  serv.atc_approach = None
  # Approach speed is tracked until 400 m and frozen inside it, so the car's own braking does not lower the target.
  serv.update_auto_turn(approach, sm, 4, 600, True, highway=False, controlled_access=True)
  speed = serv.update_auto_turn(approach, sm, 4, 380, True, highway=False, controlled_access=True)[2]
  assert speed == pytest.approx(expected)
  assert serv.update_auto_turn(45., sm, 4, 120, True, highway=False, controlled_access=True)[2] == pytest.approx(expected)
  # A new maneuver restarts the approach measurement.
  assert serv.update_auto_turn(45., sm, 3, 900, True, highway=False, controlled_access=True)[2] == pytest.approx(max(road, 50.))


@pytest.mark.parametrize("turn,side", [(1, "left"), (2, "right")])
@pytest.mark.parametrize("separate", [False, True])
def test_stock_city_lane_window_preserves_speed_map_and_turn(navigation, turn, side, separate):
  serv, sm, values, _ = navigation
  values.update(VehicleNaviAtcSeparateSettings=int(separate), AtcPreLaneChange=1,
                VehicleNaviAtcPreLaneChange=int(separate))
  serv.update_params()
  serv.nRoadLimitSpeed = 50
  serv.vehicle_navi_tbt_active = True
  sm["carState"].canValid = True

  def phase(distance):
    return serv.update_auto_turn(45., sm, turn, distance, True)

  assert phase(249)[1] == f"turn {side} prepare"
  in_window = phase(248)
  assert in_window[1] == f"atc {side}"
  assert serv.atc_activate_count <= 0
  assert phase(30)[1] == f"turn {side}"
  values.update(AtcPreLaneChange=0, VehicleNaviAtcPreLaneChange=1)
  serv.update_params()
  baseline = phase(248)
  assert baseline[1] == f"turn {side} prepare"
  assert baseline[0] == in_window[0] and baseline[2:] == in_window[2:]


def test_city_lane_lookahead_is_capped_at_55_metres(navigation):
  serv, sm, values, _ = navigation
  values["AtcPreLaneChange"] = 1
  serv.update_params()
  serv.vehicle_navi_tbt_active = sm["carState"].canValid = True
  serv.nRoadLimitSpeed = 70  # ordinary-road near phase normally begins at 260 m
  assert serv.update_auto_turn(55., sm, 2, 316., True)[1] == "turn right prepare"
  assert serv.update_auto_turn(55., sm, 2, 315., True)[1] == "atc right"


@pytest.mark.parametrize("block", ["external", "highway", "ramp", "motorway", "tunnel", "roundabout",
                                    "invalidCAN", "stale", "knownLane", "next", "fork"])
def test_early_city_lane_window_only_applies_to_current_unpositioned_surface_turn(navigation, block):
  serv, sm, values, _ = navigation
  values["AtcPreLaneChange"] = 1
  serv.update_params()
  serv.nRoadLimitSpeed = 50
  serv.vehicle_navi_tbt_active = block != "external"
  cs = sm["carState"]
  cs.canValid = block != "invalidCAN"
  sm.valid["carState"] = block != "stale"
  cs.naviMotorway, cs.naviTunnel, cs.naviRoundabout = block == "motorway", block == "tunnel", block == "roundabout"
  if block == "knownLane":
    cs.vehicleNaviCurrentLane, cs.vehicleNaviLaneCount = 2, 2
  turn = 4 if block == "fork" else 2
  result = serv.update_auto_turn(50., sm, turn, 235., block != "next", highway=block == "highway", controlled_access=block == "ramp")
  assert result[1] == ("fork right prepare" if block == "fork" else "turn right prepare")


def test_camera_confirmed_gentle_turn_keeps_more_speed_within_the_limit_and_angle(navigation, monkeypatch):
  # 000004d8--13: a 0x42 bend with a radius of about 120 m was driven at 45-53 km/h while ATC asked for 40.
  serv, sm, values, _ = navigation
  values.update(AutoTurnControlSpeedTurn=25, AutoTurnControlHighwaySpeed=0)
  serv.update_params()
  serv.nRoadLimitSpeed = 60
  serv.vehicle_navi_tbt_active, serv.vehicle_navi_tbt_display_type = True, 0x42
  serv.xTurnInfo, serv.xDistToTurn = 2, 70.
  times = [10. * (i / 32.) ** 2 for i in range(33)]
  sm.alive.update(carState=True, modelV2=True)
  sm.valid.update(carState=True, modelV2=True)
  model = NS(position=NS(x=[t * 13. for t in times]), velocity=NS(x=[13.] * 33),
                          orientationRate=NS(z=[13. / 120. if t < 6. else 0. for t in times]))
  monkeypatch.setitem(sm, 'modelV2', model)

  def speed(turn=2, check=True):
    return serv.update_auto_turn(50., sm, turn, 70., check)[2]
  assert speed() == 40
  for i in range(12):
    serv._observe_gentle_turn(sm, 100. + i * 0.05)
  assert speed() == pytest.approx(3.6 * (1.6 * 120.) ** 0.5)
  assert speed(check=False) == 40                                        # the following turn is not confirmed yet
  serv.nRoadLimitSpeed = 45
  assert speed() == 45
  serv.nRoadLimitSpeed = 60
  monkeypatch.setattr(serv, "_atc_city_turn_angle", lambda *_args: 75.)  # the map says it is sharp
  assert speed() == 40
  serv.vehicle_navi_tbt_display_type = 0x43                              # plain right turn
  serv._observe_gentle_turn(sm, 100.6)
  assert speed() == 25


def test_camera_confirmed_wide_left_turn_is_eased_within_the_limit(navigation, monkeypatch):
  # 000004db--3: a wide left turn was driven at 40 km/h while ATC asked for 25.
  serv, sm, values, _ = navigation
  values.update(AutoTurnControlSpeedTurn=25, AutoTurnControlHighwaySpeed=0)
  serv.update_params()
  serv.vehicle_navi_tbt_active = True
  times = [10. * (i / 32.) ** 2 for i in range(33)]
  sm.alive.update(carState=True, modelV2=True)
  sm.valid.update(carState=True, modelV2=True)

  def speed(turn, display_type, limit, radius, now):
    serv.nRoadLimitSpeed = limit
    serv.xTurnInfo, serv.xDistToTurn, serv.vehicle_navi_tbt_display_type = turn, 40., display_type
    monkeypatch.setitem(sm, 'modelV2', NS(position=NS(x=[t * 6. for t in times]), velocity=NS(x=[6.] * 33),
                                          orientationRate=NS(z=[6. / radius if t < 7. else 0. for t in times])))
    for i in range(25):
      serv._observe_gentle_turn(sm, now + i * 0.05)
    return serv.update_auto_turn(22., sm, turn, 40., True)[2]
  assert speed(1, 0x46, 60, -50., 100.) == pytest.approx(3.6 * (1.93 * 50.) ** 0.5)
  assert speed(1, 0x46, 30, -50., 110.) == 30
  assert speed(1, 0x46, 60, -20., 120.) == 25
  assert speed(2, 0x43, 60, 50., 130.) == 25


def test_city_turns_keep_configured_speed_and_slight_turns_are_eased(navigation):
  serv, sm, values, _ = navigation
  values.update(AutoTurnControlSpeedTurn=25, AutoTurnControlHighwaySpeed=0)
  serv.update_params()
  serv.nRoadLimitSpeed = 60
  assert serv.update_auto_turn(50., sm, 2, 100, True)[2] == 25          # 90 deg city turn: unchanged
  serv.vehicle_navi_tbt_active = True
  serv.vehicle_navi_tbt_display_type = 0x47                              # bear left
  assert serv.update_auto_turn(50., sm, 1, 100, True)[2] == 40
  for exit_disp in (0x51, 0x2C):                                         # overpass right side-road exit (0x51 -> 0x2C dir=0x0C)
    serv.vehicle_navi_tbt_display_type = exit_disp
    assert serv.update_auto_turn(55., sm, 2, 100, True)[2] == 40
    assert serv._vehicle_navi_tbt_label(exit_disp, 2) in ("Right exit", "우측 출구", "右侧出口")
    assert serv._vehicle_navi_tbt_maneuver(exit_disp, 2) == ("off ramp", "right")
  serv.vehicle_navi_tbt_display_type = 0x47
  serv.nRoadLimitSpeed = 30
  assert serv.update_auto_turn(50., sm, 1, 100, True)[2] == 30          # never above the posted limit
  # A fixed highway ATC speed still wins on freeways.
  values["AutoTurnControlHighwaySpeed"] = 70
  serv.update_params()
  assert serv.update_auto_turn(100., sm, 4, 100, True, highway=True)[2] == 70


@pytest.mark.parametrize("main_limit,approach,expected", [
  (110., 70., 66.0),  # expressway, slowed by traffic: floor 0.6 x 110
  (100., 70., 60.0),  # expressway: floor 60
  (80., 70., 56.0),   # motorway-only road: 80% of approach (floor 50)
  (100., 100., 80.0), # expressway at 100 km/h: 80 km/h at the ramp fork
  (80., 80., 64.0),   # motorway-only road at 80 km/h: 64 km/h
])
def test_adaptive_fork_floor_is_higher_on_expressways(navigation, main_limit, approach, expected):
  serv, sm, values, _ = navigation
  values["AutoTurnControlHighwaySpeed"] = 0
  serv.update_params()
  serv.atc_approach = None
  serv.nRoadLimitSpeed = main_limit
  serv.update_auto_turn(approach, sm, 4, 700, True, controlled_access=True)
  serv.nRoadLimitSpeed = 40     # the ramp's sign appears as the car reaches the fork
  assert serv.update_auto_turn(approach, sm, 4, 300, True, controlled_access=True)[2] == pytest.approx(expected)
  assert serv.update_auto_turn(45., sm, 4, 80, True, controlled_access=True)[2] == pytest.approx(expected)


@pytest.mark.parametrize("angle,road,approach,expected", [
  (None, 60., 60., 25.),  # no map measurement: configured speed
  (90., 60., 60., 25.),   # real 90 deg corner
  (70., 60., 60., 25.),
  (50., 60., 60., 32.5),  # halfway between 40 and 25
  (30., 60., 60., 40.),
  (22.5, 60., 60., 44.),  # blend toward 80% of approach
  (10., 60., 60., 48.),   # near-straight "turn": 80% of 60 km/h
  (10., 30., 60., 30.),   # never above the posted limit
  (10., 60., 40., 40.),   # slow approach keeps the moderate 40 km/h
])
def test_atc_city_turn_speed_follows_junction_angle(angle, road, approach, expected):
  assert ssikssik_serv.atc_city_turn_speed(angle, 25., road, approach) == pytest.approx(expected)


def test_stock_city_turn_uses_measured_angle_and_latches_sharpest(navigation, monkeypatch):
  serv, sm, values, _ = navigation
  values.update(AutoTurnControlSpeedTurn=25, AutoTurnControlHighwaySpeed=0)
  serv.update_params()
  serv.nRoadLimitSpeed = 60
  serv.vehicle_navi_tbt_active = True
  serv.vehicle_navi_tbt_display_type = 0x43
  now = [100.]
  status = {"type": "turn", "modifier": "right", "distance": 180., "angle": 12., "mono": now[0]}
  monkeypatch.setattr(ssikssik_serv.time, "monotonic", lambda: now[0])
  monkeypatch.setattr(ssikssik_serv, "read_turn_status", lambda: dict(status))

  serv.update_auto_turn(62., sm, 2, 500, True)                     # approach measured before braking
  assert serv.update_auto_turn(62., sm, 2, 180, True)[2] == pytest.approx(49.6)
  # The measurement for the other side, a stale one, or a far-off distance is ignored (latched value kept).
  status.update(modifier="left", angle=90.)
  now[0] += 1.
  assert serv.update_auto_turn(50., sm, 2, 120, True)[2] == pytest.approx(49.6)
  status.update(modifier="right", angle=85., distance=100., mono=now[0] - 5.)
  now[0] += 1.
  assert serv.update_auto_turn(45., sm, 2, 100, True)[2] == pytest.approx(49.6)
  # A sharper junction found closer in wins and never relaxes again.
  status.update(mono=now[0] + .5, distance=80.)
  now[0] += 1.
  assert serv.update_auto_turn(40., sm, 2, 80, True)[2] == 25
  status.update(angle=10., mono=now[0] + .5, distance=60.)
  now[0] += 1.
  assert serv.update_auto_turn(35., sm, 2, 60, True)[2] == 25
  # A new turn starts over; without a measurement the configured speed is used.
  monkeypatch.setattr(ssikssik_serv, "read_turn_status", lambda: None)
  now[0] += 1.
  assert serv.update_auto_turn(50., sm, 1, 300, True)[2] == 25


@pytest.mark.parametrize("disp_type,expected", [
  (0x11, 84.0),  # Dunnae IC right off-ramp exit: 80% of 105 km/h approach (not raised back to 100 km/h mainline limit)
  (0xA4, 84.0),
  (0x51, 84.0),
  (0x93, 84.0),
  (0x95, 84.0),
  (0x2C, 84.0),  # close-range off-ramp exit (turn_info=4)
  (0x42, 100.0), # mainline highway fork stays at posted 100 km/h
])
def test_stock_off_ramp_exit_uses_adaptive_speed_below_mainline_limit(navigation, disp_type, expected):
  serv, sm, values, _ = navigation
  values["AutoTurnControlHighwaySpeed"] = 0
  serv.update_params()
  serv.atc_approach = None
  serv.vehicle_navi_tbt_active = True
  serv.vehicle_navi_tbt_display_type = disp_type
  serv.nRoadLimitSpeed = 100
  serv.update_auto_turn(105., sm, 4, 600, True, highway=True, controlled_access=True)
  assert serv.update_auto_turn(105., sm, 4, 300, True, highway=True, controlled_access=True)[2] == pytest.approx(expected)
  # When a 40 km/h ramp sign appears near the fork, adaptive speed is still held (no panic drop to 40 km/h).
  serv.nRoadLimitSpeed = 40
  assert serv.update_auto_turn(80., sm, 4, 150, True, highway=True, controlled_access=True)[2] == pytest.approx(84.0)


def _ramp_curve(serv, state, curve_dist, ref_speed):
  serv.vehicle_navi_tbt_active = True
  serv.external_navigation_active = False
  serv.vehicleNaviRampCurveControl = serv.vehicleNaviCurveMppControl = True
  serv.vehicleNaviCurveSpeedFactor = 1.0
  serv.vehicleNaviCurveControlEnd = 3.0
  serv.autoNaviSpeedDecelRate = 1.0
  serv.autoCurveSpeedLowerLimit = 30
  state.vehicleNaviCurveRoadAllowed = True
  state.vehicleNaviCurveRouteActive = False
  state.vehicleNaviCurveRouteState = 0
  state.vehicleNaviCurveIsRamp = curve_dist is not None
  state.vehicleNaviCurveDistance = curve_dist or 0.
  state.vehicleNaviCurveSpeed = ref_speed
  state.vehicleNaviCurveCurvature = -0.01


@pytest.mark.parametrize("highway_speed", [0, 65])
def test_freeway_fork_speed_follows_ramp_curve(navigation, highway_speed):
  serv, sm, values, _ = navigation
  values["AutoTurnControlHighwaySpeed"] = highway_speed
  serv.update_params()
  serv.nRoadLimitSpeed = 100
  serv.atc_approach = serv.atc_ramp_fork = None
  state = sm["carState"]
  # Gentle ramp: 70 km/h curve 600 m past the fork -> keep the 95 km/h approach through the fork.
  _ramp_curve(serv, state, 900., 70.)
  serv.update_auto_turn(95., sm, 4, 450, True, highway=True, controlled_access=True)
  assert serv.update_auto_turn(95., sm, 4, 300, True, highway=True, controlled_access=True)[2] == pytest.approx(95.)
  # A 40 km/h loop 120 m past the fork: the fork speed still lets the car brake down to 40 by the loop.
  state.vehicleNaviCurveDistance, state.vehicleNaviCurveSpeed = 420., 40.
  speed = serv.update_auto_turn(95., sm, 4, 300, True, highway=True, controlled_access=True)[2]
  assert speed == pytest.approx(serv.calculate_current_speed(120., 40., 3.0, 1.0))
  assert 40. < speed < 65.
  # The ramp profile dropping out keeps the curve-based target instead of jumping back to the fixed speed.
  state.vehicleNaviCurveIsRamp = False
  assert serv.update_auto_turn(80., sm, 4, 250, True, highway=True, controlled_access=True)[2] == pytest.approx(speed)
  # A new fork without ramp curve data uses the existing fork speed.
  expected = highway_speed if highway_speed else max(100., 50., 0.8 * 95.)
  serv.update_auto_turn(95., sm, 3, 900, True, highway=True, controlled_access=True)
  assert serv.update_auto_turn(95., sm, 3, 300, True, highway=True, controlled_access=True)[2] == pytest.approx(expected)


def test_freeway_fork_uses_armed_ramp_curves_before_the_tbt_point(navigation):
  serv, sm, values, _ = navigation
  values["AutoTurnControlHighwaySpeed"] = 65
  serv.update_params()
  serv.nRoadLimitSpeed = 100
  serv.atc_approach = serv.atc_ramp_fork = None
  state = sm["carState"]
  # 0000035d s139: TBT counts 430 m to the gore while the armed ramp profile's 84 km/h curve is 180 m ahead.
  _ramp_curve(serv, state, 180., 84.)
  assert serv.update_auto_turn(93., sm, 4, 430, True, highway=True, controlled_access=True)[2] == pytest.approx(84.)
  # A main-line curve (no armed ramp profile) never sets the fork speed.
  serv.atc_ramp_fork = None
  state.vehicleNaviCurveIsRamp = False
  assert serv.update_auto_turn(93., sm, 4, 900, True, highway=True, controlled_access=True)[2] == 65
  # Ramp curve control off: the fixed highway speed is kept.
  serv.atc_ramp_fork = None
  _ramp_curve(serv, state, 900., 70.)
  serv.vehicleNaviRampCurveControl = False
  assert serv.update_auto_turn(95., sm, 4, 300, True, highway=True, controlled_access=True)[2] == 65


def _map_ramp_setup(serv, state, monkeypatch, status):
  _ramp_curve(serv, state, None, 0.)          # stock navi: no curve data at all (route state 3)
  state.vehicleNaviCurveRouteState = 3
  serv.map_ramp_time = None
  serv.map_ramp_read = -1.
  serv.map_ramp_odo = 0.
  serv.map_ramp_apexes, serv.map_ramp_fresh_odo, serv.map_ramp_curves = [], None, []
  monkeypatch.setattr(ssikssik_serv, "read_ramp_status", lambda: status[0])


def test_map_ramp_curves_slow_for_the_loop_without_stock_curve_data(navigation, monkeypatch):
  serv, sm, values, _ = navigation
  state = sm["carState"]
  status = [{"mono": 100., "curves": [[300., 60.]]}]   # 60 m radius loop 300 m ahead -> 50 km/h table speed
  _map_ramp_setup(serv, state, monkeypatch, status)
  curves = serv._update_map_ramp_curves(state, 25., now=100.)
  assert curves == [(pytest.approx(300.), pytest.approx(ssikssik_serv.curve_speed_for_radius(60.)))]
  assert serv._map_ramp_curve_speed() == pytest.approx(serv.calculate_current_speed(300., curves[0][1], 3.0, 1.0))
  # The map goes quiet: the apex is tracked on odometry for up to 150 m.
  status[0] = None
  for t in (101., 102., 103., 104.):                      # 100 m travelled
    serv._update_map_ramp_curves(state, 25., now=t)
  assert serv.map_ramp_curves[0][0] == pytest.approx(200.)
  for t in range(105, 118):
    serv._update_map_ramp_curves(state, 25., now=float(t))
  assert serv.map_ramp_curves == []                       # beyond the hold distance
  # Steering away from the fork drops the ramp curves at once.
  status[0] = {"mono": 120., "curves": [[300., 60.]]}
  assert serv._update_map_ramp_curves(state, 25., now=120.) != []
  serv.atc_paused = True
  status[0] = None
  assert serv._update_map_ramp_curves(state, 25., now=121.) == []
  serv.atc_paused = False


def test_map_ramp_curves_stay_off_when_stock_curve_data_exists(navigation, monkeypatch):
  serv, sm, values, _ = navigation
  state = sm["carState"]
  status = [{"mono": 100., "curves": [[300., 60.]]}]
  _map_ramp_setup(serv, state, monkeypatch, status)
  _ramp_curve(serv, state, 900., 70.)                      # stock ramp profile present
  assert serv._update_map_ramp_curves(state, 25., now=100.) == []
  _map_ramp_setup(serv, state, monkeypatch, status)
  serv.vehicleNaviRampCurveControl = False
  assert serv._update_map_ramp_curves(state, 25., now=100.) == []
  _map_ramp_setup(serv, state, monkeypatch, [{"mono": 90., "curves": [[300., 60.]]}])   # stale
  assert serv._update_map_ramp_curves(state, 25., now=100.) == []


def test_freeway_fork_uses_map_ramp_curves_when_stock_has_none(navigation, monkeypatch):
  serv, sm, values, _ = navigation
  values["AutoTurnControlHighwaySpeed"] = 65
  serv.update_params()
  serv.nRoadLimitSpeed = 100
  serv.atc_approach = serv.atc_ramp_fork = None
  state = sm["carState"]
  # Gentle ramp: 300 m radius 400 m past the fork -> keep the approach speed instead of the fixed 65.
  _map_ramp_setup(serv, state, monkeypatch, [{"mono": 100., "curves": [[700., 300.]]}])
  serv._update_map_ramp_curves(state, 26., now=100.)
  assert serv.update_auto_turn(95., sm, 4, 300, True, highway=True, controlled_access=True)[2] == pytest.approx(95.)
  # A 60 m loop 120 m past the fork.
  serv.atc_ramp_fork = None
  _map_ramp_setup(serv, state, monkeypatch, [{"mono": 100., "curves": [[420., 60.]]}])
  serv._update_map_ramp_curves(state, 26., now=100.)
  target = ssikssik_serv.curve_speed_for_radius(60.)
  assert serv.update_auto_turn(95., sm, 4, 300, True, highway=True, controlled_access=True)[2] == \
    pytest.approx(serv.calculate_current_speed(120., target, 3.0, 1.0))


def test_ic_link_fork_accelerating_from_tollgate_uses_upcoming_curve(navigation):
  """000003b9 s2 (Dunnae IC): accelerating out of tollgate inside 350 m must not trap approach at 43 km/h or brake to 50 before a straight fork."""
  serv, sm, values, _ = navigation
  values["AutoTurnControlHighwaySpeed"] = 0
  serv.update_params()
  serv.nRoadLimitSpeed = 40
  serv.atc_approach = serv.atc_ramp_fork = None
  state = sm["carState"]
  _ramp_curve(serv, state, 157., 95.)
  state.vehicleNaviCurveIsRamp = False
  serv.vehicleNaviCurveControl = True

  # Exiting tollgate at 43 km/h, 292 m to fork, gentle 95 km/h curve before fork -> accelerating to 68 km/h raises approach.
  serv.update_auto_turn(43., sm, 3, 292, True, highway=False, controlled_access=True)
  serv.update_auto_turn(65., sm, 3, 200, True, highway=False, controlled_access=True)
  assert serv.atc_approach[2] == pytest.approx(65.)

  # At 184 m to fork, stock navi announces the actual 50 km/h ramp curve 200 m BEYOND the fork (381 m ahead).
  state.vehicleNaviCurveDistance, state.vehicleNaviCurveSpeed = 381., 50.
  atc_desired, atc_type, atc_speed, _ = serv.update_auto_turn(68., sm, 3, 184, True, highway=False, controlled_access=True)
  assert atc_type == "fork left prepare"
  assert atc_speed == pytest.approx(68.)
  assert atc_desired >= 68.

  # Approaching right up to the fork (20 m left, curve still 220 m ahead): no 50 km/h braking before the fork.
  state.vehicleNaviCurveDistance, state.vehicleNaviCurveSpeed = 220., 50.
  atc_desired_near, atc_type_near, atc_speed_near, _ = serv.update_auto_turn(68., sm, 3, 20, True, highway=False, controlled_access=True)
  assert atc_type_near == "fork left"
  assert atc_speed_near == pytest.approx(68.)
  assert atc_desired_near >= 68.

  # If a sharp 40 km/h curve lies only 60 m past the fork, the fork still slows down to meet it safely.
  serv.atc_approach = serv.atc_ramp_fork = None
  state.vehicleNaviCurveDistance, state.vehicleNaviCurveSpeed = 244., 40.
  _, _, tight_speed, _ = serv.update_auto_turn(68., sm, 3, 184, True, highway=False, controlled_access=True)
  assert tight_speed == pytest.approx(serv.calculate_current_speed(60., 40., 3.0, 1.0))
  assert 40. < tight_speed < 60.


def test_canceled_fork_releases_atc_deceleration(navigation):
  """000003bc s33: steering away from fork right cancels ATC and must release the 40 km/h speed limit."""
  serv, sm, values, _ = navigation
  values["AutoTurnControlHighwaySpeed"] = 0
  serv.update_params()
  serv.nRoadLimitSpeed = 40
  serv.atc_approach = serv.atc_ramp_fork = None
  serv.atc_paused = False
  state = sm["carState"]
  state.steeringPressed = False
  state.steeringTorque = 0.0

  # Before canceling: fork right active and slowing toward 40 km/h.
  des_before, typ_before, _, _ = serv.update_auto_turn(60., sm, 4, 80, True, highway=False, controlled_access=False)
  assert typ_before == "fork right"
  assert des_before < 60.

  # Driver steers left (positive torque) away from fork right -> canceled and speed limit released.
  state.steeringPressed = True
  state.steeringTorque = 1.5
  des_after, typ_after, _, _ = serv.update_auto_turn(60., sm, 4, 75, True, highway=False, controlled_access=False)
  assert typ_after == "fork right canceled"
  assert des_after == 250


def test_stock_active_route_uses_path8_curve_for_highway_fork_and_carplay_0x42_slight_right(navigation):
  """Stock route (routeState=1) uses its path-8 curve past the fork like CarPlay path-9; CarPlay 0x42 surface slight-right eases to 40."""
  serv, sm, values, _ = navigation
  values["AutoTurnControlHighwaySpeed"] = 80
  values["AutoTurnControlSpeedTurn"] = 30
  serv.update_params()
  serv.nRoadLimitSpeed = 100
  serv.atc_approach = serv.atc_ramp_fork = None
  state = sm["carState"]
  _ramp_curve(serv, state, 462., 47.)
  state.vehicleNaviCurveIsRamp = False
  state.vehicleNaviCurveRouteActive = True
  state.vehicleNaviCurveRouteState = 1
  serv.vehicleNaviCurveControl = True
  # 3c7 s12: 47 km/h curve 165 m past the fork on stock active route -> slows to meet curve instead of fixed 80.
  expected = serv.calculate_current_speed(165., 47., 3.0, 1.0)
  assert serv.update_auto_turn(100., sm, 4, 297, True, highway=True, controlled_access=True)[2] == pytest.approx(expected)

  # Surface-road CarPlay TMAP 0x42 (turn_info=2): eased to slight-turn 40 km/h instead of 30 km/h 90-deg turn.
  serv.nRoadLimitSpeed = 60
  serv.vehicle_navi_tbt_active = True
  serv.vehicle_navi_tbt_display_type = 0x42
  assert serv.update_auto_turn(55., sm, 2, 100, True)[2] == 40


def test_arterial_slight_turn_avoids_city_40kph_drop(navigation, monkeypatch):
  """000003f6 s55: 70+ km/h arterial CarPlay 0x42 (LinkClass 0/5 -> turn_info=2) keeps arterial ramp speed, not 40."""
  serv, sm, values, _ = navigation
  values["AutoTurnControlSpeedTurn"] = 30
  serv.update_params()
  serv.vehicle_navi_tbt_active = True
  serv.vehicle_navi_tbt_display_type = 0x42

  # 70 km/h arterial approaching at 75.6 km/h (s55): 80% approach = 60.48 km/h instead of 40 km/h.
  serv.nRoadLimitSpeed = 70
  serv.atc_approach = serv.atc_ramp_fork = None
  monkeypatch.setattr(serv, "_atc_city_turn_angle", lambda *a, **kw: None)
  assert serv.update_auto_turn(75.6, sm, 2, 350, True)[2] == pytest.approx(75.6 * 0.8)

  # Slow traffic on 70 km/h arterial still gets the 55 km/h arterial floor; fast approach caps at posted limit.
  serv.atc_approach = None
  assert serv.update_auto_turn(50.0, sm, 2, 350, True)[2] == pytest.approx(55.0)
  serv.atc_approach = None
  assert serv.update_auto_turn(95.0, sm, 2, 350, True)[2] == pytest.approx(70.0)

  # 80 km/h arterial approaching at 80 km/h keeps 64 km/h.
  serv.nRoadLimitSpeed = 80
  serv.atc_approach = None
  assert serv.update_auto_turn(80.0, sm, 2, 350, True)[2] == pytest.approx(64.0)

  # Ordinary 90-deg right turn (0x43) on a 70 km/h road keeps the configured 30 km/h turn speed.
  serv.nRoadLimitSpeed = 70
  serv.vehicle_navi_tbt_display_type = 0x43
  serv.atc_approach = None
  assert serv.update_auto_turn(75.0, sm, 2, 350, True)[2] == 30

  # If mapsd measures a sharp/moderate angle (>= 30 deg) on a 70 km/h 0x42, keep the city slight-turn floor (40).
  serv.vehicle_navi_tbt_display_type = 0x42
  serv.atc_approach = None
  monkeypatch.setattr(serv, "_atc_city_turn_angle", lambda *a, **kw: 75.0)
  assert serv.update_auto_turn(75.0, sm, 2, 350, True)[2] == 40


def test_post_exit_off_ramp_speed_hold_bridges_gore_and_cancels_cleanly(navigation):
  """000003f7 s1 (Seowonju IC): hold exit speed past 0 m gore (0x93 -> 0x41) instead of surging back to cruise."""
  serv, sm, values, _ = navigation
  values["AutoTurnControl"] = 2
  values["VehicleNaviAtcSeparateSettings"] = 1
  values["VehicleNaviAtcMode"] = 0
  serv.update_params()
  state = sm["carState"]
  state.gasPressed = False
  state.cruiseCancelState = False
  state.vehicleNaviTurnDisplayType = 0x93

  # Approaching Seowonju IC gore at 75.4 km/h under 80 km/h ATC: arms hold at 75.4 km/h.
  serv.vehicle_navi_tbt_active = True
  serv.vehicle_navi_tbt_display_type = 0x93
  serv.xTurnInfo, serv.xDistToTurn = 4, 2.0
  assert serv._update_atc_post_exit_hold(state, 75.4, 2.0, 2, True, 80.0, 80.0, now=100.0) == 250.0
  assert serv.atc_post_exit_arm["speed"] == pytest.approx(75.4)

  # Gore crossed: 0x2A3 switches 0x93 -> 0x41, ATC clears -> hold activates at 75.4 km/h.
  serv.vehicle_navi_tbt_active = False
  serv.vehicle_navi_tbt_display_type = 0
  serv.xTurnInfo, serv.xDistToTurn = -1, 0.0
  state.vehicleNaviTurnDisplayType = 0x41
  assert serv._update_atc_post_exit_hold(state, 75.8, 21.0, 2, True, 250.0, 0.0, now=101.0) == pytest.approx(75.4)
  assert serv._update_atc_post_exit_hold(state, 75.5, 100.0, 2, True, 250.0, 0.0, now=105.0) == pytest.approx(75.4)
  # Distance exhaustion (> 160 m total) releases hold cleanly.
  assert serv._update_atc_post_exit_hold(state, 75.5, 50.0, 2, True, 250.0, 0.0, now=106.0) == 250.0
  assert serv.atc_post_exit_hold is None

  # Gas override releases an active hold immediately.
  serv.vehicle_navi_tbt_active, serv.vehicle_navi_tbt_display_type = True, 0x93
  serv.xTurnInfo, serv.xDistToTurn = 4, 15.0
  state.vehicleNaviTurnDisplayType = 0x93
  serv._update_atc_post_exit_hold(state, 55.0, 1.5, 2, True, 80.0, 80.0, now=200.0)
  assert serv.atc_post_exit_arm["speed"] == pytest.approx(70.0)  # slow lead cleared: bounded to atc_speed - 10
  serv.vehicle_navi_tbt_active, serv.vehicle_navi_tbt_display_type, serv.xTurnInfo = False, 0, -1
  state.vehicleNaviTurnDisplayType = 0x41
  assert serv._update_atc_post_exit_hold(state, 60.0, 10.0, 2, True, 250.0, 0.0, now=201.0) == pytest.approx(70.0)
  state.gasPressed = True
  assert serv._update_atc_post_exit_hold(state, 65.0, 10.0, 2, True, 250.0, 0.0, now=201.5) == 250.0
  assert serv.atc_post_exit_hold is None
  state.gasPressed = False

  # Reroute (0x09) or steer-away cancel (atc_paused) never holds.
  serv.vehicle_navi_tbt_active, serv.vehicle_navi_tbt_display_type = True, 0x93
  serv.xTurnInfo, serv.xDistToTurn = 4, 10.0
  state.vehicleNaviTurnDisplayType = 0x93
  serv._update_atc_post_exit_hold(state, 75.0, 2.0, 2, True, 80.0, 80.0, now=300.0)
  serv.vehicle_navi_tbt_active, serv.vehicle_navi_tbt_display_type, serv.xTurnInfo = False, 0, -1
  state.vehicleNaviTurnDisplayType = 0x09
  assert serv._update_atc_post_exit_hold(state, 75.0, 10.0, 2, True, 250.0, 0.0, now=301.0) == 250.0
  assert serv.atc_post_exit_hold is None

  # Mainline fork (0x42) does not arm off-ramp post-exit hold.
  serv.vehicle_navi_tbt_active, serv.vehicle_navi_tbt_display_type = True, 0x42
  serv.xTurnInfo, serv.xDistToTurn = 4, 10.0
  state.vehicleNaviTurnDisplayType = 0x42
  serv._update_atc_post_exit_hold(state, 85.0, 2.0, 2, True, 80.0, 80.0, now=400.0)
  assert serv.atc_post_exit_arm is None


def test_non_tbt_ramp_post_exit_hold_bridges_gore_and_guards_false_positives(navigation):
  """GV80 00000086--11: hold stock ADASIS ramp speed past the 0 m exit gore when 0x2A3 TBT is absent."""
  serv, sm, values, _ = navigation
  values["VehicleNaviRampCurveControl"] = 1
  serv.update_params()
  state = sm["carState"]
  state.canValid = True
  state.gasPressed = False
  state.cruiseCancelState = False
  state.vehicleNaviJunctionType = 1
  state.vehicleNaviJunctionDistance = 0.0
  serv.external_navigation_active = False
  serv.vehicle_navi_tbt_active = False

  # Armed at exit gore (0 m) under 58 km/h ramp decel (v_ego=64 km/h).
  assert serv._update_ramp_post_exit_hold(state, 64.0, 1.5, True, 58.0, True, now=100.0) == 250.0
  assert serv.ramp_post_exit_arm["speed"] == pytest.approx(58.0)

  # Gore crossed: ramp flag drops as next distant junction (158 m) appears -> holds 58 km/h.
  state.vehicleNaviJunctionDistance = 158.0
  assert serv._update_ramp_post_exit_hold(state, 62.4, 20.0, True, 79.0, False, now=100.5) == pytest.approx(58.0)
  assert serv._update_ramp_post_exit_hold(state, 60.0, 100.0, True, 75.0, False, now=104.0) == pytest.approx(58.0)
  # Distance exhaustion (> 160 m total) releases hold cleanly.
  assert serv._update_ramp_post_exit_hold(state, 58.0, 50.0, True, 70.0, False, now=106.0) == 250.0
  assert serv.ramp_post_exit_hold is None

  # Early blinker cancel before gore (40 m -> 35 m) must NOT trigger hold.
  state.vehicleNaviJunctionDistance = 40.0
  serv._update_ramp_post_exit_hold(state, 70.0, 1.0, True, 60.0, True, now=200.0)
  assert serv.ramp_post_exit_arm is not None
  state.vehicleNaviJunctionDistance = 35.0
  assert serv._update_ramp_post_exit_hold(state, 70.0, 5.0, True, 250.0, False, now=200.5) == 250.0
  assert serv.ramp_post_exit_hold is None

  # Gas override releases active hold immediately.
  state.vehicleNaviJunctionDistance = 5.0
  serv._update_ramp_post_exit_hold(state, 52.0, 1.0, True, 60.0, True, now=300.0)
  assert serv.ramp_post_exit_arm["speed"] == pytest.approx(52.0)
  state.vehicleNaviJunctionDistance = 200.0
  assert serv._update_ramp_post_exit_hold(state, 55.0, 10.0, True, 250.0, False, now=300.5) == pytest.approx(52.0)
  state.gasPressed = True
  assert serv._update_ramp_post_exit_hold(state, 58.0, 10.0, True, 250.0, False, now=301.0) == 250.0
  assert serv.ramp_post_exit_hold is None
  state.gasPressed = False

  # Leaving controlled-access roads (road_allowed=False) or TBT-active vehicles stay untouched.
  state.vehicleNaviJunctionDistance = 0.0
  serv._update_ramp_post_exit_hold(state, 60.0, 1.0, True, 55.0, True, now=400.0)
  state.vehicleNaviJunctionDistance = 200.0
  assert serv._update_ramp_post_exit_hold(state, 60.0, 10.0, False, 250.0, False, now=400.5) == 250.0
  assert serv.ramp_post_exit_hold is None

  serv.vehicle_navi_tbt_active = True
  state.vehicleNaviJunctionDistance = 0.0
  assert serv._update_ramp_post_exit_hold(state, 60.0, 1.0, True, 55.0, True, now=500.0) == 250.0
  assert serv.ramp_post_exit_arm is None


def test_map_ramp_curves_persist_past_gore_during_post_exit_hold(navigation, monkeypatch):
  serv, sm, values, _ = navigation
  state = sm["carState"]
  status = [{"mono": 100., "curves": [[150., 60.]]}]
  _map_ramp_setup(serv, state, monkeypatch, status)
  assert serv._update_map_ramp_curves(state, 20., now=100.) != []

  # TBT flips 0x93 -> 0x41 at the gore while post-exit hold bridges into the ramp.
  serv.vehicle_navi_tbt_active = False
  serv.atc_post_exit_hold = {"speed": 75.0, "remaining_m": 150.0, "expires": 108.0}
  status[0] = None
  serv._update_map_ramp_curves(state, 20., now=101.)
  curves = serv._update_map_ramp_curves(state, 20., now=102.)
  assert len(curves) == 1
  assert curves[0][0] == pytest.approx(110.)

  # Once post-exit hold ends with no TBT active, map ramp curves clear.
  serv.atc_post_exit_hold = None
  assert serv._update_map_ramp_curves(state, 20., now=103.) == []




@pytest.mark.parametrize("separate", [False, True])
def test_city_lookahead_respects_active_distance(navigation, separate):
  serv, sm, values, _ = navigation
  values.update(AtcPreLaneChange=1, VehicleNaviAtcPreLaneChange=1, VehicleNaviAtcSeparateSettings=int(separate))
  key = "AtcCityPreLaneChangeDistance"
  serv.vehicle_navi_tbt_active = sm["carState"].canValid = True
  for limit in (0, 200, 235):
    values[key] = limit
    serv.update_params()
    assert serv.stock_city_distance == limit
    serv.nRoadLimitSpeed = 50
    assert serv.update_auto_turn(50., sm, 2, 235., True)[1] == ("atc right" if limit == 235 else "turn right prepare")


def test_navigation_settings_are_reread_at_most_once_per_interval(navigation, monkeypatch):
  serv, _sm, values, update = navigation
  directory = NS(st_dev=1, st_ino=2, st_mtime_ns=3)
  now = [1000.0]
  monkeypatch.setattr(serv.params, 'get_param_path', lambda: '/params', raising=False)
  monkeypatch.setattr(ssikssik_serv, 'os', NS(stat=lambda _path: directory))
  monkeypatch.setattr(ssikssik_serv, 'time', NS(monotonic=lambda: now[0]))
  reads = []
  update_params = serv.update_params
  monkeypatch.setattr(serv, 'update_params', lambda: (reads.append(now[0]), update_params())[1])

  # First update records the directory stamp and schedules the 0.5 s fallback.
  update()
  assert reads == [1000.0]

  values['AutoTurnControlSpeedTurn'] = 45
  for i in range(1, 10):  # 20 Hz for 0.45 s with unchanged directory: old value stays in use
    now[0] = 1000.0 + i * 0.05
    update()
  assert reads == [1000.0] and serv.autoTurnControlSpeedTurn == 30
  now[0] = 1000.5  # 0.5 s periodic fallback after the last read
  update()
  assert reads == [1000.0, 1000.5] and serv.autoTurnControlSpeedTurn == 45
  now[0] = 1000.75
  update()
  assert reads == [1000.0, 1000.5]

  # A directory change triggers an immediate refresh before the 0.5 s fallback.
  values['AutoTurnControlSpeedTurn'] = 55
  directory.st_mtime_ns += 1
  now[0] = 1000.8
  update()
  assert reads == [1000.0, 1000.5, 1000.8] and serv.autoTurnControlSpeedTurn == 55

  # A read that raises does not advance the stamp or refresh time, so the next call reads again.
  values['IsMetric'] = 'bad'
  now[0] = 1001.3
  with pytest.raises(ValueError):
    update()
  values['IsMetric'] = 1
  now[0] = 1001.35
  update()
  assert reads == [1000.0, 1000.5, 1000.8, 1001.3, 1001.35]

  # A clock that jumps backwards also forces a fresh read.
  now[0] -= 10.0
  update()
  assert reads[-1] == now[0]


def test_waze_conversion_uses_the_current_unit_setting(navigation):
  serv, _sm, values, _update = navigation
  assert serv.is_metric
  # Switch to imperial without a settings refresh: Waze values are converted
  # once and kept, so they must not use the cached metric setting.
  values['IsMetric'] = 0
  serv.update_kisa({'kisawazeroadspdlimit': 40, 'kisawazereportid': 'camera', 'kisawazealertdist': '300 ft'})
  assert serv.nRoadLimitSpeed == pytest.approx(40 * 1.609344)
  assert not serv.is_metric


def test_ev4_isolated_ic_speed_does_not_leak_to_other_forks(navigation):
  serv, sm, _, _ = navigation
  cs = sm['carState']
  _ramp_curve(serv, cs, 210., 50.)
  cs.vehicleNaviCurveIsRamp = False
  cs.vehicleNaviJunctionDistance = 30.
  cs.canValid = serv.vehicleNaviCurveControl = True
  serv.nRoadLimitSpeed = 40

  def speed():
    return serv.update_auto_turn(75., sm, 4, 25., True, controlled_access=True)[0]

  assert speed() == pytest.approx(75.)
  cs.vehicleNaviIsolatedRightFork = True
  assert speed() == pytest.approx(60.)
  cs.vehicleNaviJunctionDistance = 50.
  assert speed() == pytest.approx(75.)
  cs.vehicleNaviJunctionDistance = 30.
  serv.vehicleNaviRampCurveControl = False
  assert speed() == pytest.approx(75.)
  serv.vehicleNaviRampCurveControl = True
  assert speed() == pytest.approx(60.)
  cs.vehicleNaviIsolatedRightFork = False
  assert speed() == pytest.approx(75.)


def test_turn_probe_reason_is_observational_and_clears_each_tick(sharp_right, monkeypatch, tmp_path):
  from openpilot.selfdrive.navigation.vehicle_navi_route import read_turn_probe, write_turn_status

  serv, sm, _, update = sharp_right
  path = tmp_path / 'turn.json'
  angle = {'type': 'notification', 'modifier': 'sharp right', 'distance': 22., 'mono': 100., 'angle': 120.}
  monkeypatch.setattr(ssikssik_serv.time, 'monotonic', lambda: 100.)
  monkeypatch.setattr(ssikssik_serv, 'read_turn_status', lambda: read_turn_probe(path))

  def check(status, reason, radius=0.):
    serv.atc_turn_status_read = 0.
    msg, _ = update()
    assert (msg.atcCityCurveStatus, msg.atcCityCurveReason, msg.atcCityRadiusM) == (status, reason, radius)
    if status:
      candidate, = [v for v in msg.decelerationCandidates if v.source == 'hda_atc']
      assert candidate.targetKph == pytest.approx(20. if radius else 25.)

  check(1, 1)
  path.write_text('{}')
  check(1, 2)
  path.write_text('{')
  check(1, 3)
  write_turn_status(None, path, reason=12)
  check(1, 12)
  write_turn_status(angle, path, reason=17)
  check(3, 17)
  write_turn_status(angle, path)
  check(3, 4)
  write_turn_status(dict(angle, curve=[22.]), path)
  check(3, 3)
  write_turn_status(dict(angle, curve=[22., 16.]), path)
  check(6, 0, 16.)
  sm['carState'].vehicleNaviTurnDisplayType = 0
  check(0, 0)


@pytest.mark.parametrize('turn,display,kind,modifier', [
  (1, 0x46, 'turn', 'left'), (2, 0x43, 'turn', 'right'), (1, 0x47, 'turn', 'slight left'),
  (-1, 0x45, 'notification', 'slight left'), (12, 0x44, 'notification', 'sharp right'),
])
@pytest.mark.parametrize('setting,end,radius,target', [
  (25, 5, 10., 25 * math.sqrt(.4)), (25, 5, 25., 25.), (25, 5, 49., 35.),
  (10, 0, 36., 12.), (10, 1, 64., 16.),
])
def test_atc_city_curve_speed_and_entry_distance(sharp_right, monkeypatch, turn, display, kind, modifier, setting, end, radius, target):
  serv, sm, values, update = sharp_right
  values.update(AutoTurnControlSpeedTurn=setting, AutoTurnControlTurnEnd=end)
  cs = sm['carState']
  cs.vehicleNaviRoadLimit, cs.vEgo = 60., 60 / 3.6
  cs.vehicleNaviTurnInfo, cs.vehicleNaviTurnDisplayType = turn, display
  cs.vehicleNaviTurnNoticeSpeedValid = turn == -1
  monkeypatch.setattr(ssikssik_serv.time, 'monotonic', lambda: 100.)
  for distance in (93., 75., 60., 25., 12.):
    cs.vehicleNaviTurnDistance = distance if turn != -1 else 0.
    cs.vehicleNaviTurnNoticeDistance = distance if turn == -1 else -1.
    status = {"type": kind, "modifier": modifier, "distance": distance, "angle": 25., "curve": [distance - 7., radius], "mono": 99.8}
    serv.atc_turn_status_read = 0.
    monkeypatch.setattr(ssikssik_serv, 'read_turn_status', lambda s=status: s)
    result, inst = update()
    nav = inst.navInstructionCarrot
    assert (nav.maneuverType, nav.maneuverModifier, nav.maneuverDistance) == (kind, modifier, distance)
    assert bool(nav.allManeuvers) == (kind == 'turn')
    assert result.vehicleNaviAtcActive == (kind == 'turn')
    assert result.xTurnInfo == (turn if kind == 'turn' else -1)
    if kind == 'notification':
      assert result.atcType == 'none' and serv.vehicle_navi_tbt_hold is None
    candidate, = [q for q in result.decelerationCandidates if q.source == 'hda_atc']
    assert candidate.targetKph == pytest.approx(target)
    assert (result.atcCityCurveStatus, result.atcCityRadiusM) == (6, radius)
    expected = serv.calculate_current_speed(distance - 7. - (end + 2.) * setting / 3.6, target, 0., 1.2)
    assert candidate.speedKph == pytest.approx(expected)
    assert (result.desiredSource, result.desiredSpeed) == ('hda_atc', int(expected))


@pytest.mark.parametrize('change', [
  {'curve': None}, {'curve': []}, {'curve': [60.]}, {'curve': ['60', 11]}, {'curve': [60, True]},
  {'curve': [60, 0]}, {'curve': [60, math.inf]}, {'curve': [60, 151]}, {'curve': [60, math.nan]},
  {'curve': [44, 10]}, {'curve': [76, 10]}, {'distance': 100}, {'distance': math.nan}, {'mono': 98.},
  {'mono': 100.1}, {'type': 'notification'}, {'modifier': 'left'}, {'modifier': 'sharp right'},
  {'type': 123}, {'modifier': ['right']}, {'curve': [60., 10**350]}, {'angle': 10**350},
])
def test_atc_city_curve_needs_exact_current_guidance(sharp_right, monkeypatch, change):
  serv, sm, _, update = sharp_right
  cs = sm['carState']
  cs.vehicleNaviTurnInfo, cs.vehicleNaviTurnDisplayType, cs.vehicleNaviTurnDistance = 2, 0x43, 60.
  status = {"type": "turn", "modifier": "right", "distance": 60., "angle": 90., "curve": [60., 10.], "mono": 99.8}
  status.update(change)
  monkeypatch.setattr(ssikssik_serv.time, 'monotonic', lambda: 100.)
  monkeypatch.setattr(ssikssik_serv, 'read_turn_status', lambda: status)
  update()
  assert serv.atcSpeed == 25.


@pytest.mark.parametrize('field,value', [
  ('canValid', False), ('canTimeout', True), ('vehicleNaviAvailable', False), ('vehicleNaviTurnSource', 2),
  ('naviRoundabout', True), ('naviMotorway', True), ('vehicleNaviMainline', True), ('naviTunnel', True),
])
def test_atc_city_curve_requires_live_surface_street(sharp_right, monkeypatch, field, value):
  serv, sm, _, update = sharp_right
  cs = sm['carState']
  cs.vehicleNaviTurnInfo, cs.vehicleNaviTurnDisplayType, cs.vehicleNaviTurnDistance = 2, 0x43, 60.
  setattr(cs, field, value)
  status = {"type": "turn", "modifier": "right", "distance": 60., "angle": 90., "curve": [60., 10.], "mono": 99.8}
  monkeypatch.setattr(ssikssik_serv.time, 'monotonic', lambda: 100.)
  monkeypatch.setattr(ssikssik_serv, 'read_turn_status', lambda: status)
  update()
  assert serv.atcSpeed == 25.


@pytest.mark.parametrize('field,value', [
  ('vehicleNaviTurnDistance', 125.), ('naviTunnel', True), ('naviRoundabout', True),
])
def test_city_turn_hold_or_road_change_retires_old_radius(sharp_right, monkeypatch, field, value):
  serv, sm, _, update = sharp_right
  cs = sm['carState']
  cs.vehicleNaviTurnInfo, cs.vehicleNaviTurnDisplayType, cs.vehicleNaviTurnDistance = 1, 0x46, 25.
  clock = [100.]
  status = {"type": "turn", "modifier": "left", "distance": 25., "angle": 90., "curve": [25., 12.], "mono": 99.9}
  monkeypatch.setattr(ssikssik_serv.time, 'monotonic', lambda: clock[0])
  monkeypatch.setattr(ssikssik_serv, 'read_turn_status', lambda: dict(status))
  update()
  assert serv.atcSpeed < 25.
  saved = getattr(cs, field)
  setattr(cs, field, value)
  clock[0] = 100.05
  update()
  assert serv.xDistToTurn == 25. and serv.atcSpeed == 25.
  setattr(cs, field, saved)
  clock[0] = 100.3
  update()
  assert serv.atcSpeed == 25.
  clock[0] = status['mono'] = 100.6
  update()
  assert serv.atcSpeed < 25.


def test_gentle_city_turn_needs_current_limit_and_current_approach(sharp_right, monkeypatch):
  serv, sm, _, update = sharp_right
  cs = sm['carState']
  cs.vehicleNaviTurnInfo, cs.vehicleNaviTurnDisplayType, cs.vehicleNaviTurnDistance = 2, 0x43, 60.
  status = {"type": "turn", "modifier": "right", "distance": 60., "angle": 90., "curve": [60., 49.], "mono": 99.9}
  monkeypatch.setattr(ssikssik_serv.time, 'monotonic', lambda: status['mono'])
  monkeypatch.setattr(ssikssik_serv, 'read_turn_status', lambda: dict(status))

  def target(speed, limit):
    status['mono'] += .3
    cs.vehicleNaviRoadLimit, cs.vEgo = limit, speed / 3.6
    update()
    return serv.atcSpeed

  serv.nRoadLimitSpeed = 90.
  assert target(50., 0.) == 30.  # No road-limit feed on this approach. Ignore a high cached value.
  assert target(50., 50.) == 35.
  assert target(30., 50.) == 35.  # Do not follow our own braking down.
  cs.speedLimit = 50.
  assert target(30., 0.) == 25.  # No live limit, despite a remembered limit and a camera speed.
  assert target(30., -1.) == 35.  # Legacy car without a separate road-limit field.
  cs.naviTunnel = True
  assert target(28., 50.) == 25.
  cs.naviTunnel = False
  assert target(28., 50.) == pytest.approx(28.)  # No old approach speed.
  assert target(28., 20.) == 20.
  assert target(28., 0.) == 20.  # Dropping a low sign cannot relax the target.


@pytest.mark.parametrize('speed,setting,previous,expected', [(50., 20, 90., 25.), (29., 25, 60., 29.), (60., 25, 20., 20.)])
def test_gentle_notice_without_a_road_limit_feed(sharp_right, monkeypatch, speed, setting, previous, expected):
  serv, sm, values, update = sharp_right
  serv.nRoadLimitSpeed = previous
  values['AutoTurnControlSpeedTurn'] = setting
  sm['carState'].vehicleNaviRoadLimit = 0.
  sm['carState'].vEgo = speed / 3.6
  status = {"type": "notification", "modifier": "sharp right", "distance": 22., "angle": 65., "curve": [22., 60.], "mono": 99.9}
  monkeypatch.setattr(ssikssik_serv.time, 'monotonic', lambda: 100.)
  monkeypatch.setattr(ssikssik_serv, 'read_turn_status', lambda: status)
  result, _ = update()
  candidate, = [c for c in result.decelerationCandidates if c.source == 'hda_atc']
  assert candidate.targetKph == pytest.approx(expected)


def test_atc_city_curve_speed_bounds():
  speed = ssikssik_serv.atc_city_curve_speed
  for setting in (15., 20., 25.):
    speeds = [speed(r, setting, 60., 55.) for r in (6., 12., 20., 25., 30., 45., 80., 150.)]
    assert speeds == sorted(speeds)
    assert 10. <= speeds[0] < setting == speeds[3] < speeds[-1] <= min(setting * 1.6, 40.)
  assert speed(75., 25., 30., 55.) == 30.
  assert speed(75., 25., 50., 28.) == 28.
  assert speed(75., 25., 0., 55.) == 25.
  assert speed(10., 60., 80., 60.) == 18.
  assert speed(75., 0., 50., 55.) == 0.


@pytest.mark.parametrize('field,bad', [
  ('vehicleNaviTurnNoticeSpeedValid', False), ('vehicleNaviTurnNoticeDistance', 0.),
  ('vehicleNaviTurnDistanceUnconfirmed', True), ('canValid', False),
])
def test_same_notice_needs_a_new_measurement_after_interruption(ten_oclock, monkeypatch, field, bad):
  serv, sm, values, update = ten_oclock
  cs = sm['carState']
  clock = [100.]
  status = {"type": "notification", "modifier": "slight left", "distance": 47., "angle": 24., "curve": [47., 12.], "mono": 99.9}
  monkeypatch.setattr(ssikssik_serv.time, 'monotonic', lambda: clock[0])
  monkeypatch.setattr(ssikssik_serv, 'read_turn_status', lambda: dict(status))

  def target():
    result, _ = update()
    return next((c.targetKph for c in result.decelerationCandidates if c.source == 'hda_atc'), None)

  assert target() < 25.
  saved = getattr(cs, field)
  setattr(cs, field, bad)
  clock[0] = 100.05
  assert target() is None
  setattr(cs, field, saved)
  clock[0] = 100.1
  assert target() == 25.
  clock[0] = 100.3
  assert target() == 25.
  clock[0] = status['mono'] = 100.6
  assert target() < 25.
  clock[0] = 102.2
  assert target() == 25.
  values['AutoTurnControlSpeedTurn'] = 0
  clock[0] = status['mono'] = 102.5
  assert target() is None


@pytest.mark.parametrize('mode,configured', [(0, 25), (1, 25), (2, 0), (3, 0)])
def test_gentle_city_curve_cannot_reenable_disabled_speed(sharp_right, monkeypatch, mode, configured):
  _, sm, values, update = sharp_right
  cs = sm['carState']
  cs.vehicleNaviTurnInfo, cs.vehicleNaviTurnDisplayType, cs.vehicleNaviTurnDistance = 2, 0x42, 60.
  values.update(AutoTurnControl=mode, AutoTurnControlSpeedTurn=configured)
  status = {"type": "turn", "modifier": "right", "distance": 60., "angle": 18., "curve": [60., 55.], "mono": 99.9}
  monkeypatch.setattr(ssikssik_serv.time, 'monotonic', lambda: 100.)
  monkeypatch.setattr(ssikssik_serv, 'read_turn_status', lambda: status)
  result, _ = update()
  assert result.desiredSource != 'hda_atc' and not any(c.source == 'hda_atc' for c in result.decelerationCandidates)


def test_city_curve_rounded_distance_correction_only_loosens_alignment_for_lower_target(sharp_right, monkeypatch):
  serv, sm, _, update = sharp_right
  sm['carState'].vehicleNaviTurnDistance = 87.
  status = {"type": "notification", "modifier": "sharp right", "distance": 78., "angle": 50., "curve": [78., 12.], "mono": 99.8}
  monkeypatch.setattr(ssikssik_serv.time, 'monotonic', lambda: 100.)
  monkeypatch.setattr(ssikssik_serv, 'read_turn_status', lambda: status)
  for radius, expected in [(12., 25. * math.sqrt(12. / 25.)), (55., 25.)]:
    status['curve'][1] = radius
    result, _ = update()
    candidate, = [c for c in result.decelerationCandidates if c.source == 'hda_atc']
    assert candidate.targetKph == pytest.approx(expected)
    if radius < 25.:
      assert candidate.speedKph == pytest.approx(serv.calculate_current_speed(78. - 7. * 25. / 3.6, expected, 0., 1.2))
