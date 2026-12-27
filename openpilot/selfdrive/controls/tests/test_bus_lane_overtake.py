from datetime import datetime
from functools import partial
from types import SimpleNamespace

from openpilot.cereal import log
from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper
from openpilot.selfdrive.controls.lib.desire_lib.bus_lane import (
  KST,
  gyeongbu_bus_lane_operating,
  gyeongbu_bus_lane_zone,
)


def _helper(fingerprint="KIA_EV4") -> DesireHelper:
  helper = DesireHelper(has_rear_bsm=True, fingerprint=fingerprint)
  helper.update = partial(helper.update, assistant_valid=True)  # Fresh vehicle and radar inputs from modeld.
  helper.laneChangeDelay = 0.0
  helper.laneChangeNeedTorque = 0
  helper.laneChangeBsd = 0
  helper.autoOvertakeEnabled = True
  helper.autoOvertakeReturnEnabled = True
  helper.autoOvertakeMinSpeedKph = 60
  helper.autoOvertakeSpeedDropPct = 10
  helper.autoOvertakeFastSpeedDiffKph = 20
  helper.autoOvertakeSlowTime = 5
  helper.autoOvertakeCooldown = 5
  helper.left.lane_available = True
  helper.left.lane_line_info_mod = 0
  helper.left.lane_change_available_geom = True
  helper.left.lane_change_available = True
  helper.right.lane_available = True
  helper.right.lane_line_info_mod = 0
  helper.right.lane_change_available_geom = True
  helper.right.lane_change_available = True
  helper._update_params_periodic = lambda: None
  helper._process_sides = lambda *a, **k: None
  return helper


def _car(*, lat=37.3926, lon=127.9336, hdg=180.0, gps_valid=True,
         lane=2, count=4, left_line=10, controlled=True, v_kph=95.0, v_cruise_kph=110.0):
  return SimpleNamespace(
    vEgo=v_kph / 3.6,
    aEgo=0.0,
    vCruise=v_cruise_kph,
    cruiseState=SimpleNamespace(enabled=True, speed=v_cruise_kph / 3.6),
    leftBlinker=False,
    rightBlinker=False,
    leftBlinkerStalkCount=0,
    rightBlinkerStalkCount=0,
    leftBlindspot=False,
    rightBlindspot=False,
    leftBlindspotOnnx=False,
    rightBlindspotOnnx=False,
    leftLongDist=0.0,
    rightLongDist=0.0,
    leftRearLongDist=23.0,
    rightRearLongDist=23.0,
    leftLaneLine=left_line,
    rightLaneLine=10,
    steeringPressed=False,
    steeringTorque=0.0,
    steeringAngleDeg=0.0,
    trailerConnected=False,
    cruiseCancelState=False,
    canValid=True,
    vehicleNaviControlledAccessRoad=controlled,
    vehicleNaviCurrentLane=lane,
    vehicleNaviLaneCount=count,
    vehicleNaviJunctionType=0,
    vehicleNaviJunctionSide=0,
    vehicleNaviJunctionDistance=0.0,
    vehicleNaviFrwInfo=0,
    naviTunnel=False,
    naviRoundabout=False,
    tbtRearInputsAvailable=True,
    ev4RearDisplayActive=True,
    tbtLeftRearBlocked=False,
    tbtRightRearBlocked=False,
    vehicleGps=SimpleNamespace(
      valid=gps_valid,
      latitude=lat,
      longitude=lon,
      headingDeg=hdg,
      headingValid=hdg is not None,
    ),
  )


def _model():
  return SimpleNamespace(
    meta=SimpleNamespace(desireState=[0.0] * 8),
    orientationRate=SimpleNamespace(z=[0.0] * 33),
    laneLineProbs=[0.95, 0.98, 0.98, 0.95],
    laneLines=[
      SimpleNamespace(y=[-5.1]),
      SimpleNamespace(y=[-1.7]),
      SimpleNamespace(y=[1.7]),
      SimpleNamespace(y=[5.1]),
    ],
    leadsV3=[],
  )


def _radar(v_lead_kph=80.0, d_rel=55.0):
  return SimpleNamespace(
    radarErrors=SimpleNamespace(canError=False, radarFault=False, wrongConfig=False, radarUnavailableTemporary=False),
    leadOne=SimpleNamespace(status=True, radar=True, radarTrackId=35, dRel=d_rel, vLead=v_lead_kph / 3.6, aLeadK=0.0),
    leadLeft=SimpleNamespace(status=False),
    leadRight=SimpleNamespace(status=False),
    leadsLeft=[],
    leadsLeft2=[],
    leadsRight=[],
    leadsRight2=[],
    leadsCutIn=[],
    leadCutInRisk=SimpleNamespace(status=False),
  )


def _cm(sdi_type=0, sdi_dist=0, sdi_descr=""):
  return SimpleNamespace(
    atcType="none",
    xDistToTurn=0.0,
    carrotCmdIndex=0,
    carrotCmd="",
    carrotArg="",
    xSpdType=sdi_type,
    xSpdDist=sdi_dist,
    szSdiDescr=sdi_descr,
    positionSource="none",
    xPosLat=0.0,
    xPosLon=0.0,
    xPosAngle=0.0,
    positionHeadingValid=False,
  )


def test_gyeongbu_corridor_geometry_and_heading_rejection():
  # Pangyo-Singal mainline heading southbound (180 deg) -> weekday zone.
  assert gyeongbu_bus_lane_zone(37.3652, 127.1032, 180.0) == "weekday"
  # Heading northbound (0 deg) -> also weekday zone.
  assert gyeongbu_bus_lane_zone(37.3652, 127.1032, 2.0) == "weekday"
  # Perpendicular Yeongdong Expressway crossing Singal JC (eastbound 90 deg) -> rejected!
  assert gyeongbu_bus_lane_zone(37.2885, 127.1038, 90.0) == ""
  # South of Anseong IC near Cheonan (36.8236, 127.1670) -> weekend_ext zone.
  assert gyeongbu_bus_lane_zone(36.8236, 127.1670, 185.0) == "weekend_ext"
  # Yeongdong Expressway near Wonju/Dunnae -> outside corridor.
  assert gyeongbu_bus_lane_zone(37.3926, 127.9336, 198.8) == ""


def test_gyeongbu_operating_hours_option_a():
  # Weekday 14:00 KST (Wed 2026-12-02)
  wed_day = datetime(2026, 12, 2, 14, 0, tzinfo=KST)
  assert gyeongbu_bus_lane_operating("weekday", wed_day)
  assert not gyeongbu_bus_lane_operating("weekend_ext", wed_day)

  # Weekday 22:00 KST (off-hours)
  wed_night = datetime(2026, 12, 2, 22, 0, tzinfo=KST)
  assert not gyeongbu_bus_lane_operating("weekday", wed_night)
  assert not gyeongbu_bus_lane_operating("weekend_ext", wed_night)

  # Weekend (Sat 2026-12-05 10:00 KST) -> both zones active
  sat_day = datetime(2026, 12, 5, 10, 0, tzinfo=KST)
  assert gyeongbu_bus_lane_operating("weekday", sat_day)
  assert gyeongbu_bus_lane_operating("weekend_ext", sat_day)

  # KR public holiday on a weekday (2026-08-17 substitute Liberation Day, Mon 15:00 KST) -> weekend_ext active
  holiday_mon = datetime(2026, 8, 17, 15, 0, tzinfo=KST)
  assert gyeongbu_bus_lane_operating("weekend_ext", holiday_mon)

  # Chuseok extended hours (2026-09-25 23:30 KST and next morning 00:30 KST active; 02:00 KST inactive)
  assert gyeongbu_bus_lane_operating("weekend_ext", datetime(2026, 9, 25, 23, 30, tzinfo=KST))
  assert gyeongbu_bus_lane_operating("weekend_ext", datetime(2026, 9, 26, 0, 30, tzinfo=KST))
  assert not gyeongbu_bus_lane_operating("weekend_ext", datetime(2026, 9, 26, 2, 0, tzinfo=KST))


def test_gyeongbu_weekday_blocks_lane2_to_lane1_only_and_allows_lane3_and_night():
  # 1. Weekday 14:00 on Gyeongbu (Seoul TG) in Lane 2 -> blocks entering Lane 1 even if camera reads white line.
  h = _helper()
  h._bus_lane_now_kst = datetime(2026, 12, 2, 14, 0, tzinfo=KST)
  for _ in range(120):
    h.update(_car(lat=37.3652, lon=127.1032, hdg=180.0, lane=2, count=4, left_line=10), _model(), True, 0.0, _cm(), _radar())
  assert not h.auto_overtake_in_progress

  # 2. Same time & place, but in Lane 3 (moving left enters Lane 2, not Lane 1) -> auto-overtake ALLOWED!
  h2 = _helper()
  h2._bus_lane_now_kst = datetime(2026, 12, 2, 14, 0, tzinfo=KST)
  for _ in range(40):
    h2.update(_car(lat=37.3652, lon=127.1032, hdg=180.0, lane=3, count=4, left_line=10), _model(), True, 0.0, _cm(), _radar())
  assert h2.auto_overtake_in_progress

  # 3. Weekday 22:00 (off-hours) on Gyeongbu in Lane 2, even with painted blue dashed line (30) -> ALLOWED (Option A)!
  h3 = _helper()
  h3._bus_lane_now_kst = datetime(2026, 12, 2, 22, 0, tzinfo=KST)
  for _ in range(40):
    h3.update(_car(lat=37.3652, lon=127.1032, hdg=180.0, lane=2, count=4, left_line=30), _model(), True, 0.0, _cm(), _radar())
  assert h3.auto_overtake_in_progress

  # 4. Weekend 14:00 south of Anseong (Cheonan) in Lane 2 -> BLOCKED; weekday 14:00 same spot -> ALLOWED.
  h4 = _helper()
  h4._bus_lane_now_kst = datetime(2026, 12, 5, 14, 0, tzinfo=KST)  # Saturday
  for _ in range(40):
    h4.update(_car(lat=36.8236, lon=127.1670, hdg=185.0, lane=2, count=4, left_line=10), _model(), True, 0.0, _cm(), _radar())
  assert not h4.auto_overtake_in_progress

  h5 = _helper()
  h5._bus_lane_now_kst = datetime(2026, 12, 2, 14, 0, tzinfo=KST)  # Wednesday
  for _ in range(40):
    h5.update(_car(lat=36.8236, lon=127.1670, hdg=185.0, lane=2, count=4, left_line=10), _model(), True, 0.0, _cm(), _radar())
  assert h5.auto_overtake_in_progress


def test_camera_blue_lane_line_blocks_with_flicker_hold():
  h = _helper()
  h._bus_lane_now_kst = datetime(2026, 12, 2, 14, 0, tzinfo=KST)
  # Outside Gyeongbu (e.g. Yeongdong / arterial bus lane): blue dashed line (30) blocks immediately.
  for _ in range(5):
    h.update(_car(left_line=30, lane=2, count=3), _model(), True, 0.0, _cm(), _radar())
  assert not h.auto_overtake_in_progress
  assert h.auto_overtake_blue_lane_hold > 9.5

  # Flicker back to white dashed (10) for 5 s (< 10 s hold) must STILL block.
  for _ in range(100):
    h.update(_car(left_line=10, lane=2, count=3), _model(), True, 0.0, _cm(), _radar())
  assert not h.auto_overtake_in_progress
  assert h.auto_overtake_blue_lane_hold > 4.5

  # After the 10 s hold fully expires on white dashed line, auto-overtake is allowed again.
  for _ in range(150):
    h.update(_car(left_line=10, lane=2, count=3), _model(), True, 0.0, _cm(), _radar())
    if h.auto_overtake_in_progress:
      break  # Faster admission may finish the maneuver before the full observation window ends.
  assert h.auto_overtake_in_progress


def test_external_sdi_type9_blocks_lane2_but_allows_lane3():
  h = _helper()
  h._bus_lane_now_kst = datetime(2026, 12, 2, 14, 0, tzinfo=KST)
  for _ in range(40):
    h.update(_car(lane=2, count=4, left_line=10), _model(), True, 0.0, _cm(sdi_type=9, sdi_dist=250), _radar())
  assert not h.auto_overtake_in_progress

  h2 = _helper()
  h2._bus_lane_now_kst = datetime(2026, 12, 2, 14, 0, tzinfo=KST)
  for _ in range(40):
    h2.update(_car(lane=3, count=4, left_line=10), _model(), True, 0.0, _cm(sdi_type=9, sdi_dist=250), _radar())
  assert h2.auto_overtake_in_progress
