import pytest

from types import SimpleNamespace

from openpilot.common.constants import CV
from openpilot.selfdrive.ssikssik.ssikssik_serv import SsikssikServ


def _meta(sequence, present=True):
  return {"present": present, "sequence": sequence}


class _SubMaster:
  def __init__(self, data):
    self.data = data
    self.alive = {"carrotNavi": True}
    self.valid = {"carrotNavi": True}
    self.updated = {"carrotNavi": True}

  def __getitem__(self, service):
    assert service == "carrotNavi"
    return self.data


class _MemoryParams:
  def __init__(self):
    self.writes = []
    self.removed = []

  def put_nonblocking(self, key, value):
    self.writes.append((key, value))

  def remove(self, key):
    self.removed.append(key)


def _serv():
  serv = SsikssikServ.__new__(SsikssikServ)
  serv.ssikssik_navi_session_id = ""
  serv.ssikssik_navi_speed_sequence = -1
  serv.ssikssik_navi_current_sequence = -1
  serv.ssikssik_navi_next_sequence = -1
  serv.ssikssik_navi_vehicle_sequence = -1
  serv.ssikssik_navi_route_sequence = -1
  serv.ssikssik_navi_active = False
  serv.external_navigation_active = False
  serv.ssikssik_navi_has_control = False
  serv.ssikssik_navi_road_limit_valid = False
  serv.ssikssik_navi_off_route = False
  serv.ssikssik_navi_traffic_active = False
  serv.ssikssik_navi_control = None
  serv.active_count = 0
  serv.active_sdi_count = 0
  serv.active_sdi_count_max = 200
  serv.carrotIndex = 0
  serv.nRoadLimitSpeed_counter = 0
  serv.active_kisa_count = 0
  serv.autoNaviSpeedCtrlMode = 3
  serv.vehicleNaviCanControl = True
  serv.autoNaviSpeedSafetyFactor = 1.0
  serv.autoNaviSpeedBumpSpeed = 20
  serv.autoNaviSpeedBumpEndDistance = 0.0
  serv.is_metric = True
  # update_kisa reads the unit setting directly; follow serv.is_metric here.
  serv.params = SimpleNamespace(get_bool=lambda key: serv.is_metric if key == "IsMetric" else False)
  serv.roadcate = 8
  serv.nRoadLimitSpeed = 30
  serv.params_memory = _MemoryParams()

  defaults = {
    "nSdiType": -1,
    "nSdiSpeedLimit": 0,
    "nSdiSection": -1,
    "nSdiDist": 0,
    "nSdiBlockType": -1,
    "nSdiBlockSpeed": 0,
    "nSdiBlockDist": 0,
    "nSdiPlusType": -1,
    "nSdiPlusSpeedLimit": 0,
    "nSdiPlusDist": 0,
    "nSdiPlusBlockType": -1,
    "nSdiPlusBlockSpeed": 0,
    "nSdiPlusBlockDist": 0,
    "xSpdType": -1,
    "xSpdLimit": 0,
    "xSpdDist": 0,
    "nTBTDist": 0,
    "nTBTTurnType": -1,
    "nTBTDistNext": 0,
    "nTBTTurnTypeNext": -1,
    "nTBTNextRoadWidth": 0,
    "szTBTMainText": "",
    "szNearDirName": "",
    "szFarDirName": "",
    "szTBTMainTextNext": "",
    "xTurnInfo": -1,
    "xDistToTurn": 0,
    "xTurnInfoNext": -1,
    "xDistToTurnNext": 0,
    "navType": "invalid",
    "navModifier": "",
    "navTypeNext": "invalid",
    "navModifierNext": "",
    "nGoPosDist": 0,
    "nGoPosTime": 0,
    "vpPosPointLatNavi": 0.0,
    "vpPosPointLonNavi": 0.0,
    "nPosAngle": 0.0,
    "nPosSpeed": 0.0,
    "szPosRoadName": "",
    "last_update_gps_time_navi": 0.0,
    "last_calculate_gps_time": 0.0,
  }
  for name, value in defaults.items():
    setattr(serv, name, value)
  return serv


def _message():
  return {
    "schemaVersion": 1,
    "connected": True,
    "sessionId": "session",
    "speed": {
      "meta": _meta(1),
      "roadLimitValid": True,
      "roadLimitKph": 80,
      "sdiPresent": True,
      "sdiType": 1,
      "sdiDistanceM": 420,
      "sdiSpeedLimitKph": 60,
    },
    "guidanceCurrent": {"meta": _meta(2), "distanceM": 131, "turnType": 117},
    "guidanceNext": {"meta": _meta(3), "distanceM": 3339, "turnType": 104},
    "laneCurrent": {"meta": _meta(1, present=False)},
    "navigationStatus": {"meta": _meta(1, present=False)},
  }


@pytest.mark.parametrize("disconnect", ("connected", "alive", "valid"))
def test_7714_connected_without_guidance_owns_navigation_until_disconnect(disconnect):
  serv = _serv()
  sm = _SubMaster({"schemaVersion": 1, "connected": True, "sessionId": "idle"})
  assert not serv._update_ssikssik_navi(sm)
  assert serv._external_navigation_connected()
  assert serv._update_navigation_source()
  assert serv.external_navigation_active
  sm.updated["carrotNavi"] = False
  assert not serv._update_ssikssik_navi(sm)
  assert serv._external_navigation_connected()

  sm.updated["carrotNavi"] = True
  if disconnect == "connected":
    sm.data["connected"] = False
  else:
    getattr(sm, disconnect)["carrotNavi"] = False
  assert not serv._update_ssikssik_navi(sm)
  assert serv._update_navigation_source()
  assert not serv.external_navigation_active


def test_applies_new_navi_control_without_resetting_distance_on_heartbeat():
  serv = _serv()
  sm = _SubMaster(_message())

  assert serv._update_ssikssik_navi(sm)
  assert (serv.nRoadLimitSpeed, serv.xSpdType, serv.xSpdLimit, serv.xSpdDist) == (80, 1, 60, 420)
  assert (serv.xTurnInfo, serv.xDistToTurn) == (4, 131)
  assert (serv.xTurnInfoNext, serv.xDistToTurnNext) == (4, 3470)

  serv.xSpdDist = 400
  serv.xDistToTurn = 100
  serv.xDistToTurnNext = 3400
  assert serv._update_ssikssik_navi(sm)
  assert (serv.xSpdDist, serv.xDistToTurn, serv.xDistToTurnNext) == (400, 100, 3400)


def test_disconnect_clears_7714_control_state():
  serv = _serv()
  data = _message()
  sm = _SubMaster(data)
  assert serv._update_ssikssik_navi(sm)

  data["connected"] = False
  assert not serv._update_ssikssik_navi(sm)
  assert not serv.ssikssik_navi_active
  assert serv.active_count == 0
  assert serv.xSpdType == -1
  assert serv.xTurnInfo == -1


def test_active_section_uses_existing_section_speed_control():
  serv = _serv()
  data = _message()
  data["speed"] = {
    "meta": _meta(4),
    "roadLimitValid": True,
    "roadLimitKph": 100,
    "sectionPresent": True,
    "sectionActive": True,
    "sectionSpeedLimitKph": 80,
    "sectionRemainingDistanceM": 2345.6,
  }

  assert serv._update_ssikssik_navi(_SubMaster(data))
  assert serv.xSpdType == 4
  assert serv.xSpdLimit == 80
  assert serv.xSpdDist == 2346


def test_applies_7714_vehicle_route_traffic_and_secondary_sdi():
  serv = _serv()
  data = _message()
  data.update({
    "vehicle": {
      "meta": _meta(10),
      "latitude": 37.5,
      "longitude": 127.1,
      "headingDeg": 92.0,
      "speedKph": 42.5,
      "roadName": "Test road",
    },
    "speed": {
      "meta": _meta(11),
      "roadLimitValid": True,
      "roadLimitKph": 50,
      "sdiPresent": True,
      "sdiType": 1,
      "sdiDistanceM": 420,
      "sdiSpeedLimitKph": 50,
      "sdiBlockType": 2,
      "sdiBlockSpeedKph": 40,
      "sdiBlockDistanceM": 390,
      "secondarySdiPresent": True,
      "secondarySdiType": 22,
      "secondarySdiDistanceM": 93,
    },
    "route": {
      "meta": _meta(12),
      "remainingDistanceM": 12500,
      "remainingTimeSec": 1320,
      "polyline": [{"latitude": 37.5, "longitude": 127.1}],
    },
    "trafficSignal": {
      "meta": _meta(13),
      "visible": True,
      "distanceM": 145,
      "source": "ssinf",
      "redValid": True,
      "redOn": True,
      "redRemainSec": 18,
    },
    "navigationStatus": {"meta": _meta(14), "guidanceActive": True},
  })

  sm = _SubMaster(data)
  assert serv._update_ssikssik_navi(sm)
  assert (serv.vpPosPointLatNavi, serv.vpPosPointLonNavi, serv.nPosAngle) == (37.5, 127.1, 92.0)
  assert serv.szPosRoadName == "Test road"
  assert serv.last_update_gps_time_navi > 0
  assert (serv.nGoPosDist, serv.nGoPosTime) == (12500, 1320)
  assert (serv.nSdiBlockType, serv.nSdiBlockSpeed, serv.nSdiBlockDist) == (2, 40, 390)
  assert (serv.nSdiPlusType, serv.nSdiPlusDist) == (22, 93)
  assert serv.params_memory.writes[-1][0] == "TrafficLight"
  assert '"lamp": "red"' in serv.params_memory.writes[-1][1]

  first_gps_update = serv.last_update_gps_time_navi
  assert serv._update_ssikssik_navi(sm)
  assert serv.last_update_gps_time_navi == first_gps_update
  assert len(serv.params_memory.writes) == 2

  data["connected"] = False
  assert not serv._update_ssikssik_navi(sm)
  assert serv.last_update_gps_time_navi == 0
  assert serv.szPosRoadName == ""
  assert (serv.nGoPosDist, serv.nGoPosTime) == (0, 0)
  assert serv.params_memory.removed[-1] == "TrafficLight"


@pytest.mark.parametrize("receipt_ns", (0, 9_800_000_000))
def test_vehicle_heartbeat_does_not_restart_dead_reckoning(monkeypatch, receipt_ns):
  from openpilot.selfdrive.ssikssik import ssikssik_serv

  serv = _serv()
  data = _message()
  data["vehicle"] = {"meta": {**_meta(1), "receivedMonoTimeNanos": receipt_ns},
                     "latitude": 37.5, "longitude": 127.1, "headingDeg": 0.0, "speedKph": 36.0}
  sm = _SubMaster(data)
  monkeypatch.setattr(ssikssik_serv.time, "monotonic", lambda: 10.)
  serv._update_ssikssik_navi(sm)
  first_fix = serv.last_calculate_gps_time
  assert first_fix == (9.8 if receipt_ns else 10.)

  # At 10 m/s a repeated item must not rewind the extrapolation by five meters.
  for now in (10.5, 11., 13.):
    monkeypatch.setattr(ssikssik_serv.time, "monotonic", lambda now=now: now)
    serv._update_ssikssik_navi(sm)
    assert serv.last_calculate_gps_time == serv.last_update_gps_time_navi == first_fix
    predicted, _ = serv.estimate_position(37.5, 127.1, 10., 0., now - serv.last_calculate_gps_time)
    expected, _ = serv.estimate_position(37.5, 127.1, 10., 0., now - first_fix)
    assert predicted == expected
  assert 13. - serv.last_calculate_gps_time >= 3.  # heartbeats cannot grant map freshness

  # A genuinely new fix can have identical coordinates (stationary/quantized).
  data["vehicle"]["meta"] = {**_meta(2), "receivedMonoTimeNanos": 12_900_000_000}
  serv._update_ssikssik_navi(sm)
  assert serv.last_calculate_gps_time == 12.9
  data["sessionId"] = "reconnected"
  data["vehicle"]["meta"] = {**_meta(1), "receivedMonoTimeNanos": 12_950_000_000}
  serv._update_ssikssik_navi(sm)
  assert serv.last_calculate_gps_time == 12.95


def test_future_vehicle_receipt_cannot_create_a_fix(monkeypatch):
  from openpilot.selfdrive.ssikssik import ssikssik_serv

  serv = _serv()
  data = _message()
  data["vehicle"] = {"meta": {**_meta(1), "receivedMonoTimeNanos": 11_000_000_000},
                     "latitude": 37.5, "longitude": 127.1}
  monkeypatch.setattr(ssikssik_serv.time, "monotonic", lambda: 10.)
  serv._update_ssikssik_navi(_SubMaster(data))
  assert serv.last_calculate_gps_time == 0.


def test_legacy_7713_navigation_update_path_remains_operational():
  serv = _serv()
  legacy = {
    "nRoadLimitSpeed": 50,
    "nSdiType": 1,
    "nSdiSpeedLimit": 40,
    "nSdiSection": 0,
    "nSdiDist": 240,
    "nSdiBlockType": 2,
    "nSdiBlockSpeed": 40,
    "nSdiBlockDist": 210,
    "nSdiPlusType": 22,
    "nSdiPlusSpeedLimit": 20,
    "nSdiPlusDist": 80,
    "nTBTDist": 310,
    "nTBTTurnType": 12,
    "szTBTMainText": "Legacy left",
    "szNearDirName": "Legacy near",
    "szFarDirName": "Legacy far",
    "nTBTDistNext": 940,
    "nTBTTurnTypeNext": 13,
    "nGoPosDist": 8700,
    "nGoPosTime": 720,
    "szPosRoadName": "Legacy road",
    "vpPosPointLat": 37.4,
    "vpPosPointLon": 126.9,
    "nPosAngle": 183.0,
    "nPosSpeed": 31.0,
    "roadcate": 6,
  }
  for _ in range(7):
    serv.update(legacy)

  assert serv.nRoadLimitSpeed == 50
  assert (serv.nSdiType, serv.nSdiDist, serv.nSdiPlusType) == (1, 240, 22)
  assert (serv.nTBTDist, serv.nTBTTurnType, serv.nTBTDistNext) == (310, 12, 940)
  assert (serv.nGoPosDist, serv.nGoPosTime) == (8700, 720)
  assert (serv.szPosRoadName, serv.vpPosPointLatNavi, serv.vpPosPointLonNavi) == ("Legacy road", 37.4, 126.9)


@pytest.mark.parametrize(
  ("is_metric", "report_id", "road_limit", "alert_distance", "expected_type", "expected_limit_kph", "expected_distance_m"),
  (
    (True, "camera", 50, "300 m", 101, 52.5, 300),
    (False, "police", 25, "1000 ft", 100, 25 * CV.MPH_TO_KPH * 1.05, 304),
  ),
)
def test_waze_alert_uses_navi_speed_limit_ratio(is_metric, report_id, road_limit, alert_distance,
                                                expected_type, expected_limit_kph, expected_distance_m):
  serv = _serv()
  serv.is_metric = is_metric
  serv.autoNaviSpeedSafetyFactor = 1.05

  serv.update_kisa({
    "kisawazeroadspdlimit": road_limit,
    "kisawazereportid": report_id,
    "kisawazealertdist": alert_distance,
  })

  assert serv.xSpdType == expected_type
  assert serv.xSpdLimit == pytest.approx(expected_limit_kph)
  assert serv.xSpdDist == expected_distance_m


def test_waze_alert_without_road_limit_has_no_speed_target():
  serv = _serv()
  serv.nRoadLimitSpeed = 0
  serv.autoNaviSpeedSafetyFactor = 1.05

  serv.update_kisa({
    "kisawazereportid": "camera",
    "kisawazealertdist": "200 m",
  })

  assert serv.xSpdType == 101
  assert serv.xSpdLimit == 0
  assert serv.xSpdDist == 200


def test_vehicle_navi_speed_bump_requires_both_settings_and_distance():
  serv = _serv()
  car_state = SimpleNamespace(speedBumpDistance=120.0)

  assert serv._vehicle_speed_bump_enabled(car_state)

  serv.vehicleNaviCanControl = False
  assert not serv._vehicle_speed_bump_enabled(car_state)

  serv.vehicleNaviCanControl = True
  serv.autoNaviSpeedCtrlMode = 1
  assert not serv._vehicle_speed_bump_enabled(car_state)

  serv.autoNaviSpeedCtrlMode = 2
  car_state.speedBumpDistance = 0.0
  assert not serv._vehicle_speed_bump_enabled(car_state)


def _navigation_service(monkeypatch, **values):
  from openpilot.selfdrive.ssikssik import ssikssik_serv

  class Params:
    def __init__(self, *_args):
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
  serv = SsikssikServ()
  monkeypatch.setattr(serv, '_update_gps', lambda *_args: 0.)
  return serv


@pytest.mark.parametrize('auto_speed', [False, True])
@pytest.mark.parametrize('mode, expected_source, expected_speed', [(0, 'road', 200), (1, 'vturn', 110), (2, 'route', 70), (3, 'route', 70)])
def test_curve_selection_ignores_retired_model_speed(monkeypatch, mode, expected_source, expected_speed, auto_speed):
  serv = _navigation_service(monkeypatch, AutoCurveSpeedLowerLimit=20, TurnSpeedControlMode=mode, MapTurnSpeedFactor=100, ModelTurnSpeedFactor=80)
  monkeypatch.setattr(serv, '_update_ssikssik_navi', lambda _sm: False)
  monkeypatch.setattr(serv, 'update_nav_instruction', lambda _sm: None)
  monkeypatch.setattr(serv, 'update_auto_turn', lambda *_args, **_kwargs: (250., 'none', 250., 0.))
  monkeypatch.setattr(serv, '_vehicle_navigation_display', lambda _cs: (False, 0, False))

  class SubMaster(dict):
    valid = {"carState": True}
    alive = {'carState': False, 'selfdriveState': False, 'navInstruction': False}

  sm = SubMaster(modelV2=SimpleNamespace(meta=SimpleNamespace(modelTurnSpeed=16.)))
  if auto_speed:
    from openpilot.cereal import car
    sm.alive = {**SubMaster.alive, 'carState': True, 'selfdriveState': True}
    sm['carState'] = car.CarState.new_message(autoSpeed=True, vEgo=20.)
    sm['selfdriveState'] = SimpleNamespace(distanceTraveled=0.)
    if mode == 1:
      expected_source, expected_speed = 'road', 200
  sent = {}
  pm = SimpleNamespace(send=lambda name, message: sent.update({name: message}))
  serv.update_navi('', sm, pm, 110., [], [], 70., 'gpsLocationExternal')
  result = sent['carrotMan'].carrotMan
  assert (result.desiredSource, result.desiredSpeed) == (expected_source, expected_speed)
  # The old 120 km/h gate must not produce a new source or a 20 km/h target.
  serv.update_navi('', sm, pm, 125., [], [], 70., 'gpsLocationExternal')
  result = sent['carrotMan'].carrotMan
  assert result.desiredSource == expected_source
  assert result.desiredSpeed == (125 if mode == 1 and not auto_speed else expected_speed)


@pytest.fixture
def atc_lanes(monkeypatch):
  from openpilot.cereal import car, messaging
  from openpilot.selfdrive.ssikssik import ssikssik_serv

  monkeypatch.setattr(ssikssik_serv.time, "monotonic", lambda: 100.)
  serv = _navigation_service(monkeypatch, AutoTurnControl=2, AutoTurnControlSpeedTurn=30, AutoNaviSpeedDecelRate=150)

  class SM(dict):
    alive = {"carState": True, "selfdriveState": True, "navInstruction": False, "carrotNavi": True}
    valid = alive.copy()
    seen = alive.copy()
    updated = alive.copy()
    recv_time = {"carrotNavi": 100.}

  sm = SM(carState=car.CarState.new_message(vEgo=20., canValid=True), selfdriveState=SimpleNamespace(distanceTraveled=0.))
  sent = {}
  pm = SimpleNamespace(send=lambda name, msg: sent.update({name: msg}))
  data = _message()
  data["navigationStatus"] = {"meta": _meta(1), "guidanceActive": True}
  data["guidanceCurrent"]["meta"]["receivedMonoTimeNanos"] = 99_000_000_000
  data["laneCurrent"] = {
    "meta": {**_meta(8), "receivedMonoTimeNanos": 99_500_000_000},
    "visible": True, "count": 4, "distanceM": 131, "currentLane": -1,
    "turnInfo": [8, 24, 24, 32], "available": [0, 16, 16, 32], "etcInfo": [0, 0, 129, 128],
  }

  def publish():
    msg = messaging.new_message("carrotNavi")
    msg.carrotNavi = data
    sm["carrotNavi"] = msg.as_reader().carrotNavi
    serv.update_navi("", sm, pm, 250., [], [], 250., "gpsLocationExternal")
    result = sent["carrotMan"].as_reader().carrotMan
    return result.atcLaneCount, result.atcRecommendedLaneMask

  return data, sm, publish


def test_7714_atc_recommendations_follow_current_turn_and_left_to_right_lane_order(atc_lanes):
  data, _, publish = atc_lanes
  # A compatible but non-recommended lane (lane 2) must not be included.
  assert publish() == (4, 0b1100)
  data["guidanceCurrent"].update(turnType=12, distanceM=300)
  data["guidanceCurrent"]["meta"]["sequence"] += 1
  assert publish() == (0, 0)
  data["laneCurrent"].update(distanceM=325, turnInfo=[2, 12, 8, 8], available=[2, 4, 0, 0], etcInfo=[128, 128, 0, 0])
  data["laneCurrent"]["meta"]["sequence"] += 1
  assert publish() == (4, 0b0011)


@pytest.mark.parametrize("count", [1, 2, 14, 15])
def test_7714_atc_rejects_out_of_range_counts_even_with_full_arrays(atc_lanes, count):
  data, _, publish = atc_lanes
  data["laneCurrent"].update(count=count, turnInfo=[8] * (count - 1) + [32],
                             available=[0] * (count - 1) + [32], etcInfo=[0] * (count - 1) + [128])
  assert publish() == ((count, 1 << (count - 1)) if 2 <= count <= 14 else (0, 0))


@pytest.mark.parametrize("key, value", [
  ("visible", False), ("count", 3), ("distanceM", 0), ("distanceM", 157),
  ("turnInfo", [8, 24, 24]), ("available", [0, 16, 16]), ("etcInfo", [0, 0, 128, 128, 0]),
  ("available", [0, 16, 32, 16]), ("available", [0, 16, 0, 0]), ("etcInfo", [0, 0, 0, 0]),
  ("available", [0, 16, 8, 32]), ("turnInfo", [64, 24, 24, 32]), ("etcInfo", [0, 0, -1, 384]),
])
def test_7714_atc_ignores_unusable_lane_groups(atc_lanes, key, value):
  data, _, publish = atc_lanes
  data["laneCurrent"][key] = value
  assert publish() == (0, 0)


@pytest.mark.parametrize("loss", ["clear", "disconnect", "off_route", "inactive", "session", "direction", "passed", "distance", "transport"])
def test_7714_atc_drops_previous_recommendations(atc_lanes, loss):
  data, sm, publish = atc_lanes
  assert publish() == (4, 0b1100)
  if loss == "clear":
    data["laneAhead"] = [data["laneCurrent"]]
    data["laneCurrent"] = {"meta": _meta(9, present=False)}
  elif loss == "disconnect":
    data["connected"] = False
  elif loss == "off_route":
    data["navigationStatus"]["offRoute"] = True
  elif loss == "inactive":
    data["navigationStatus"]["guidanceActive"] = False
  elif loss == "session":
    data["sessionId"] = ""
  elif loss == "direction":
    data["guidanceCurrent"]["turnType"] = 12
    data["guidanceCurrent"]["meta"]["sequence"] += 1
  elif loss in ("passed", "distance"):
    sm.updated["carrotNavi"] = False
    sm["selfdriveState"].distanceTraveled = 132. if loss == "passed" else 26.
  else:
    sm.updated["carrotNavi"] = False
    sm.recv_time["carrotNavi"] = 97.99
  assert publish() == (0, 0)


@pytest.mark.parametrize("lane_s, turn_s, expected", [
  (90, 92, (4, 0b1100)), (89, 91, (0, 0)), (91, 89, (0, 0)),
  (96, 99, (0, 0)), (99, 96, (0, 0)), (101, 99, (0, 0)), (99, 101, (0, 0)),
])
def test_7714_atc_uses_original_lane_and_turn_receipts_despite_fresh_heartbeat(atc_lanes, lane_s, turn_s, expected):
  data, _, publish = atc_lanes
  data["laneCurrent"]["meta"]["receivedMonoTimeNanos"] = lane_s * 10**9
  data["guidanceCurrent"]["meta"]["receivedMonoTimeNanos"] = turn_s * 10**9
  assert publish() == expected
