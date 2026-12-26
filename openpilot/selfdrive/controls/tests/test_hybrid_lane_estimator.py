from types import SimpleNamespace

from openpilot.selfdrive.controls.lib.desire_helper import BLINKER_NONE, BLINKER_RIGHT, DesireHelper
from openpilot.selfdrive.controls.lib.desire_lib.lane_estimator import HybridLaneEstimator


def test_stock_navi_priority_and_seamless_dropout_anchoring():
  est = HybridLaneEstimator()

  # 1. Valid stock navi takes priority with confidence 1.0 and anchors the background EMA.
  pos = est.update(
      navi_current_lane=2,
      navi_lane_count=4,
      lane_width_m=3.5,
      left_road_edge_m=5.2,
      right_road_edge_m=8.8,
      left_lane_available=True,
      right_lane_available=True,
  )
  assert (pos.current_lane, pos.total_lanes) == (2, 4)
  assert pos.source == "navi" and pos.confidence == 1.0 and pos.label == "2/4"

  # 2. Stock navi drops to 0/0 (e.g. tunnel or new road): sensor fallback continues seamlessly at 2/4.
  pos_drop = est.update(
      navi_current_lane=0,
      navi_lane_count=0,
      lane_width_m=3.5,
      left_road_edge_m=5.2,
      right_road_edge_m=8.8,
      left_lane_available=True,
      right_lane_available=True,
  )
  assert (pos_drop.current_lane, pos_drop.total_lanes) == (2, 4)
  assert pos_drop.source == "sensor" and pos_drop.confidence >= 0.65

  # 3. Completing a right lane change shifts EMA immediately to 3/4.
  est.notify_lane_change_completed("right", lane_w=3.5)
  pos_after = est.update(
      navi_current_lane=0,
      navi_lane_count=0,
      lane_width_m=3.5,
      left_road_edge_m=8.7,
      right_road_edge_m=5.3,
      left_lane_available=True,
      right_lane_available=True,
  )
  assert (pos_after.current_lane, pos_after.total_lanes) == (3, 4)
  assert pos_after.lanes_right == 1


def test_multi_sensor_fallback_uses_yellow_line_and_radar_tracks():
  est = HybridLaneEstimator()
  right_far_car = SimpleNamespace(status=True, dRel=45.0, yRel=-7.2)

  # Left yellow centerline -> Lane 1; radar vehicle 2 lanes to the right -> at least 3 total lanes.
  pos = est.update(
      navi_current_lane=0,
      navi_lane_count=0,
      lane_width_m=3.5,
      left_road_edge_m=1.8,
      right_road_edge_m=5.0,
      left_lane_available=False,
      right_lane_available=True,
      left_line_yellow=True,
      right_radar_leads=[right_far_car],
  )
  assert pos.current_lane == 1
  assert pos.total_lanes >= 3
  assert pos.source == "sensor"


def test_desire_helper_uses_fallback_for_highway_pre_lane_and_overtake_guard():
  h = DesireHelper(has_rear_bsm=True, fingerprint="KIA_EV4")
  h.atcPreLaneChange = True
  # Simulate anchored 2/4 estimate during a temporary stock-navi 0/0 dropout.
  h.lane_position = h.lane_estimator.update(
      navi_current_lane=2, navi_lane_count=4, lane_width_m=3.5,
      left_road_edge_m=5.2, right_road_edge_m=8.8,
      left_lane_available=True, right_lane_available=True,
  )
  h.lane_position = h.lane_estimator.update(
      navi_current_lane=0, navi_lane_count=0, lane_width_m=3.5,
      left_road_edge_m=5.2, right_road_edge_m=8.8,
      left_lane_available=True, right_lane_available=True,
  )
  h.right.lane_available = True
  h.right.lane_change_available_geom = True
  h.right.lane_exist_count.counter = 10

  cs = SimpleNamespace(
      canValid=True,
      vEgo=28.0,
      vehicleNaviControlledAccessRoad=True,
      vehicleNaviCurrentLane=0,
      vehicleNaviLaneCount=0,
  )
  nav = SimpleNamespace(atcType="fork right prepare", xDistToTurn=2400.0)

  # A vision estimate of two remaining lanes cannot extend the selected right window.
  assert h._atc_pre_lane_direction(cs, nav, True, True, 1000) == BLINKER_NONE
  nav.xDistToTurn = 1000
  assert h._atc_pre_lane_direction(cs, nav, True, True, 1000) == BLINKER_RIGHT
  assert h._right_exit_blocks_left_overtake(cs, nav)

  # Stock navi Lane 2/4 immediately prevents false Lane-1 keep-right even if left vision momentarily drops.
  cs_lane2 = SimpleNamespace(canValid=True, vehicleNaviCurrentLane=2, vehicleNaviLaneCount=4)
  cs_lane1 = SimpleNamespace(canValid=True, vehicleNaviCurrentLane=1, vehicleNaviLaneCount=4)
  h.left.lane_exist_count.counter = 0
  h.left.lane_change_available_geom = False
  assert not h._in_highway_lane1(cs_lane2, None)
  assert h._in_highway_lane1(cs_lane1, None)
  assert h._atc_pre_lane_direction(
      SimpleNamespace(canValid=True, vEgo=28.0, vehicleNaviControlledAccessRoad=True,
                      vehicleNaviCurrentLane=4, vehicleNaviLaneCount=4),
      nav, True, True, 1000,
  ) == BLINKER_NONE


def test_mainline_map_disagreement_preserves_lane_without_inventing_total():
  estimator = HybridLaneEstimator()
  estimate = estimator.update(navi_current_lane=3, navi_lane_count=6, mapped_lane_count=4)
  assert (estimate.current_lane, estimate.total_lanes, estimate.label) == (3, 0, "3/?")
  assert estimator.update(navi_current_lane=5, navi_lane_count=6, mapped_lane_count=4).label == "?/?"
  assert estimator.update(navi_current_lane=4, navi_lane_count=5, mapped_lane_count=5).label == "4/5"


def test_mainline_camera_extra_lanes_do_not_extend_exit_approach():
  h = DesireHelper(has_rear_bsm=True, fingerprint="KIA_EV4")
  cs = SimpleNamespace(canValid=True, vehicleNaviControlledAccessRoad=True,
                       vehicleNaviCurrentLane=3, vehicleNaviLaneCount=6, vehicleNaviMappedLaneCount=4)
  nav = SimpleNamespace(atcType="fork right prepare", xDistToTurn=3000)
  assert h._atc_pre_lane_direction(cs, nav, True, True, 2000) == BLINKER_NONE
  nav.xDistToTurn = 1795
  cs.vehicleNaviCurrentLane, cs.vehicleNaviLaneCount, cs.vehicleNaviMappedLaneCount = 4, 5, 5
  assert h._atc_pre_lane_direction(cs, nav, True, True, 2000) == BLINKER_RIGHT
  cs.vehicleNaviCurrentLane = 5
  cs.vehicleNaviMappedLaneCount = 6
  assert h._atc_pre_lane_direction(cs, nav, True, True, 2000) == BLINKER_NONE


def test_mapped_lane_count_anchors_edge_and_interior_lanes():
  # 4차로 고속도로 끝차로(오른쪽 실선 + 우측 차로 없음): 비전이 왼쪽을 좁게 봐도 4/4로 확정.
  est_right = HybridLaneEstimator()
  pos_r = est_right.update(
      navi_current_lane=0,
      navi_lane_count=0,
      mapped_lane_count=4,
      lane_width_m=3.5,
      left_road_edge_m=5.0,
      right_road_edge_m=1.8,
      left_lane_available=True,
      right_lane_available=False,
      right_line_solid=True,
  )
  assert (pos_r.current_lane, pos_r.total_lanes, pos_r.label) == (4, 4, "4/4")
  assert pos_r.confidence >= 0.85

  # 4차로 고속도로 1차로(왼쪽 흰색 실선 + 좌측 차로 없음): 비전이 오른쪽을 좁게 봐도 1/4로 확정.
  est_left = HybridLaneEstimator()
  pos_l = est_left.update(
      navi_current_lane=0,
      navi_lane_count=0,
      mapped_lane_count=4,
      lane_width_m=3.5,
      left_road_edge_m=1.9,
      right_road_edge_m=5.2,
      left_lane_available=False,
      right_lane_available=True,
      left_line_solid=True,
  )
  assert (pos_l.current_lane, pos_l.total_lanes, pos_l.label) == (1, 4, "1/4")

  # 4차로 고속도로 3차로(오른쪽 벽이 더 가까움): 오른쪽 경계 기준 3/4로 보정.
  est_mid = HybridLaneEstimator()
  pos_m = est_mid.update(
      navi_current_lane=0,
      navi_lane_count=0,
      mapped_lane_count=4,
      lane_width_m=3.5,
      left_road_edge_m=9.5,
      right_road_edge_m=5.2,
      left_lane_available=True,
      right_lane_available=True,
      left_line_dashed=True,
      right_line_dashed=True,
  )
  assert (pos_m.current_lane, pos_m.total_lanes, pos_m.label) == (3, 4, "3/4")


def test_bsd_and_dashed_line_prevent_false_edge_lane():
  est = HybridLaneEstimator()
  # 비전이 우측 경계를 좁게 보더라도 우측 BSD에 차가 감지되면 끝차로(n_right=0)로 착각하지 않음.
  pos = est.update(
      navi_current_lane=0,
      navi_lane_count=0,
      mapped_lane_count=3,
      lane_width_m=3.5,
      left_road_edge_m=5.2,
      right_road_edge_m=2.0,
      left_lane_available=True,
      right_lane_available=False,
      right_blindspot=True,
  )
  assert pos.current_lane == 2
  assert pos.total_lanes == 3
  assert pos.lanes_right >= 1

  # 왼쪽이 노란선(중앙선)이면 반대편 차량으로 BSD가 울려도 1차로 유지.
  est_y = HybridLaneEstimator()
  pos_y = est_y.update(
      navi_current_lane=0,
      navi_lane_count=0,
      mapped_lane_count=3,
      lane_width_m=3.5,
      left_road_edge_m=1.8,
      right_road_edge_m=8.5,
      left_lane_available=False,
      right_lane_available=True,
      left_line_yellow=True,
      left_blindspot=True,
  )
  assert (pos_y.current_lane, pos_y.total_lanes) == (1, 3)


def test_outdated_map_lane_count_does_not_shrink_wide_road():
  # 구버전 지도가 2차로로 보내더라도 양쪽 도로 경계가 선명한 4차로 도로면 2차로로 강제 축소하지 않음.
  est = HybridLaneEstimator()
  pos = est.update(
      navi_current_lane=0,
      navi_lane_count=0,
      mapped_lane_count=2,
      lane_width_m=3.5,
      left_road_edge_m=5.2,
      right_road_edge_m=8.8,
      left_lane_available=True,
      right_lane_available=True,
      left_line_dashed=True,
      right_line_dashed=True,
  )
  assert (pos.current_lane, pos.total_lanes) == (2, 4)


def test_map_count_without_any_road_edge_is_not_trusted_for_lane_control():
  for solid, blindspot in (("left_line_solid", "right_blindspot"), ("right_line_solid", "left_blindspot")):
    pos = HybridLaneEstimator().update(
        mapped_lane_count=4,
        left_lane_available=True,
        right_lane_available=True,
        **{solid: True, blindspot: True},
    )
    assert pos.confidence < 0.65


def test_map_count_does_not_invent_position_when_both_sides_are_closed():
  # 3차로 도로의 어느 차로인지 모르는 상태를 1/3로 확정하지 않는다.
  pos = HybridLaneEstimator().update(
      mapped_lane_count=3,
      lane_width_m=3.5,
      left_road_edge_m=5.2,
      right_road_edge_m=5.2,
      left_line_solid=True,
      right_line_solid=True,
  )
  assert pos.total_lanes < 2


def test_six_lane_cap_keeps_the_lane_confirmed_on_the_right():
  pos = HybridLaneEstimator().update(
      lane_width_m=3.5,
      left_road_edge_m=19.25,
      right_road_edge_m=1.75,
      left_lane_available=True,
      right_lane_available=False,
      right_blindspot=True,
  )
  assert (pos.current_lane, pos.total_lanes, pos.lanes_right) == (5, 6, 1)


def test_atc_prep_plan_uses_confident_sensor_position_when_stock_camera_absent():
  from types import SimpleNamespace as NS
  from openpilot.selfdrive.controls.lib.desire_lib.lane_estimator import atc_prep_plan

  cs = NS(
      canValid=True, vEgo=25.0,
      vehicleNaviCurrentLane=0, vehicleNaviLaneCount=0, vehicleNaviMappedLaneCount=4,
      vehicleNaviJunctionType=0, vehicleNaviJunctionSide=0, vehicleNaviJunctionDistance=0,
  )
  nav = NS(
      vehicleNaviAtcActive=False, externalRouteActive=True,
      atcType='fork right prepare', xTurnInfo=4, xDistToTurn=900.0,
      atcLaneCount=4, atcRecommendedLaneMask=0b1100, nRoadLimitSpeed=100,
  )
  plan = atc_prep_plan(cs, nav, freeway=True, max_distance=2000.0,
                       sensor_lane=2, sensor_count=4, confidence_percent=75)
  assert plan is not None
  assert (plan.target, plan.changes, plan.start_distance, plan.wait) == (3, 1, 600.0, True)

  nav.xDistToTurn = 600.0
  plan_ready = atc_prep_plan(cs, nav, freeway=True, max_distance=2000.0,
                             sensor_lane=2, sensor_count=4, confidence_percent=75)
  assert plan_ready is not None and not plan_ready.wait

  # Low confidence or count mismatch must fall back to None.
  assert atc_prep_plan(cs, nav, freeway=True, max_distance=2000.0,
                       sensor_lane=2, sensor_count=4, confidence_percent=64) is None
  assert atc_prep_plan(cs, nav, freeway=True, max_distance=2000.0,
                       sensor_lane=2, sensor_count=3, confidence_percent=80) is None
  # Partial stock camera lane data (lane=0, count=4) must not substitute sensor data.
  cs.vehicleNaviLaneCount = 4
  assert atc_prep_plan(cs, nav, freeway=True, max_distance=2000.0,
                       sensor_lane=2, sensor_count=4, confidence_percent=85) is None


def test_city_pre_lane_and_last_lane_arming_use_hybrid_sensor_position(monkeypatch):
  from types import SimpleNamespace as NS
  from openpilot.cereal import car, log
  from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper

  monkeypatch.setattr('openpilot.selfdrive.controls.lib.desire_helper.Params', lambda: NS())
  monkeypatch.setattr('openpilot.selfdrive.controls.lib.desire_helper.CommandReader', lambda *a, **kw: NS(read=lambda **kw: None))
  monkeypatch.setattr('openpilot.selfdrive.controls.lib.desire_helper.read_json', lambda *a: {})

  now = [10.0]
  monkeypatch.setattr('openpilot.selfdrive.controls.lib.desire_helper.time.monotonic', lambda: now[0])

  def make_helper(*, ev4=False):
    h = DesireHelper(has_rear_bsm=True, fingerprint="KIA_EV4" if ev4 else "")
    h._update_params_periodic = lambda: None
    h._check_desire_state = lambda *args: None
    h.atcPreLaneChange = True
    h.atcCityPreLaneChangeDistance = 500
    h.atcPreLaneChangeDistance = 2000
    return h

  def run_city(mapped_count, left_edge, right_edge, left_line, right_line, *, ev4=False, outer=1.0, direct=False, probs=None):
    h = make_helper(ev4=ev4)
    cs = car.CarState.new_message(
        canValid=True, gearShifter='drive', vEgo=15.0,
        tbtRearInputsAvailable=True, tbtRightRearBlocked=False,
        vehicleNaviMappedLaneCount=mapped_count,
        leftLaneLine=left_line, rightLaneLine=right_line,
    )
    md = log.ModelDataV2.new_message()
    md.laneLines = [{'x': list(range(33)), 'y': [y] * 33} for y in (-5.4, -1.8, 1.8, 5.4)]
    md.roadEdges = [{'x': list(range(33)), 'y': [y] * 33} for y in (left_edge, right_edge)]
    md.laneLineProbs = probs or [1.0, 1.0, 0.911, outer]
    md.meta.desireState = [0.0] * 8
    radar = log.RadarState.new_message()
    nav = NS(atcType='atc right' if direct else 'turn right prepare', xTurnInfo=2, xDistToTurn=250.0,
             carrotCmdIndex=0, carrotCmd='', carrotArg='')
    for _ in range(35):
      now[0] += 0.05
      cs.laneLineInfoMonoTime = int((now[0] - 0.01) * 1e9)
      h.update(cs, md, True, 0.5, nav, radar, atc_valid=True, indicator_valid=True)
      if h.lane_change_state == log.LaneChangeState.laneChangeStarting:
        return True, h
    return False, h

  # Anchored by mapped_lane_count=3 (conf >= 0.75) at lane 1/3 -> starts city pre-lane and records start lane.
  started, h_ok = run_city(3, -1.8, 8.8, 21, 15)
  assert started and h_ok.city_pre_lane_start == 1
  assert h_ok.lane_position.source == 'sensor' and h_ok.lane_position.confidence >= 0.75

  # The dashed divider can border a parking strip. A plausible width and lane
  # count alone do not establish a continuous outer boundary.
  assert not run_city(3, -1.8, 8.8, 21, 10, ev4=True, outer=0.035)[0]
  assert run_city(3, -1.8, 8.8, 21, 10, ev4=True)[0]
  assert run_city(3, -1.8, 8.8, 21, 10, outer=0.035)[0]

  # Direct city guidance can survive a crossing where all modeled lines vanish.
  weak = [0.01, 0.09, 0.315, 0.075]
  assert run_city(3, -1.8, 8.8, 21, 10, ev4=True, direct=True, probs=[.1, .75, .315, .075])[0]
  assert not run_city(3, -1.8, 8.8, 21, 10, ev4=True, direct=True, probs=weak)[0]

  # Unanchored vision roadEdges only (mapped=0, dashed both sides, conf=0.65 < 0.75) -> stays off on city streets.
  started_unanchored, h_un = run_city(0, -5.2, 5.2, 10, 15)
  assert not started_unanchored and h_un.lane_position.confidence == 0.65

  # Already in rightmost lane (3/3) -> stays off.
  started_edge, _ = run_city(3, -8.8, 1.8, 10, 15)
  assert not started_edge

  # Interior sensor estimate (2/4, conf >= 0.65) prevents false last-lane arming when vision briefly loses right lane.
  h_int = make_helper()
  cs = car.CarState.new_message(
      canValid=True, gearShifter='drive', vEgo=25.0,
      tbtRearInputsAvailable=True, tbtRightRearBlocked=False,
      vehicleNaviControlledAccessRoad=True, vehicleNaviMappedLaneCount=4,
      leftLaneLine=10, rightLaneLine=11, rightBlindspot=True,
  )
  md = log.ModelDataV2.new_message()
  md.laneLines = [{'x': list(range(33)), 'y': [y] * 33} for y in (-5.4, -1.8, 1.8, 2.8)]
  md.roadEdges = [{'x': list(range(33)), 'y': [y] * 33} for y in (-5.2, 5.2)]
  md.laneLineProbs = [1.0, 1.0, 1.0, 0.0]
  md.meta.desireState = [0.0] * 8
  radar = log.RadarState.new_message()
  nav = NS(atcType='fork right', xTurnInfo=4, xDistToTurn=300.0,
           carrotCmdIndex=0, carrotCmd='', carrotArg='')
  for _ in range(30):
    now[0] += 0.05
    cs.laneLineInfoMonoTime = int((now[0] - 0.01) * 1e9)
    h_int.update(cs, md, True, 0.0, nav, radar, atc_valid=True, indicator_valid=True)
  assert h_int.lane_position.current_lane < h_int.lane_position.total_lanes
  assert h_int.lane_position.confidence >= 0.65
  assert not h_int.auto_lane_change_enable


def test_external_lane_count_corroborates_without_stretching_two_edge_width():
  # Matching two-edge road width + TMAP lane count -> +0.10 confidence (0.65 -> 0.75).
  pos_match = HybridLaneEstimator().update(
      mapped_lane_count=0,
      external_lane_count=3,
      lane_width_m=3.5,
      left_road_edge_m=5.2,
      right_road_edge_m=5.2,
      left_lane_available=True,
      right_lane_available=True,
      left_line_dashed=True,
      right_line_dashed=True,
  )
  assert (pos_match.current_lane, pos_match.total_lanes, pos_match.confidence) == (2, 3, 0.75)

  # Mismatched TMAP count must NOT stretch a clearly visible 4-lane road into 5 lanes.
  pos_mismatch = HybridLaneEstimator().update(
      mapped_lane_count=0,
      external_lane_count=5,
      lane_width_m=3.5,
      left_road_edge_m=9.0,
      right_road_edge_m=5.4,
      left_lane_available=True,
      right_lane_available=True,
      left_line_dashed=True,
      right_line_dashed=True,
  )
  assert (pos_mismatch.current_lane, pos_mismatch.total_lanes, pos_mismatch.confidence) == (3, 4, 0.65)

  # Single occluded road edge + yellow left anchor -> TMAP fills the occluded side total.
  pos_occluded = HybridLaneEstimator().update(
      mapped_lane_count=0,
      external_lane_count=4,
      lane_width_m=3.5,
      left_road_edge_m=1.8,
      right_road_edge_m=0.0,
      left_lane_available=False,
      right_lane_available=True,
      left_line_yellow=True,
  )
  assert (pos_occluded.current_lane, pos_occluded.total_lanes) == (1, 4)


def test_city_signal_direction_and_candidate_use_effective_hybrid_position():
  from types import SimpleNamespace as NS
  from openpilot.selfdrive.controls.lib.desire_lib.city_lane_signal import CityLaneSignal, city_signal_direction

  cs = NS(
      canValid=True, vEgo=15.0, gearShifter='drive',
      vehicleNaviControlledAccessRoad=False, naviMotorway=False, vehicleNaviCurveRoadAllowed=False,
      vehicleNaviCurrentLane=0, vehicleNaviLaneCount=0,
      turnSignalDriverValid=True, turnSignalDriverDirection=0,
      blinkerLever=0, steeringPressed=False, steerFaultTemporary=False, steerFaultPermanent=False,
      cruiseCancelState=False, naviTunnel=False, naviRoundabout=False,
      tbtRearInputsAvailable=True, leftBlindspot=False, leftBlindspotOem=False,
      rightBlindspot=False, rightBlindspotOem=False, tbtRightRearBlocked=False,
      laneLineInfoMonoTime=int(9.99 * 1e9),
  )
  nav = NS(vehicleNaviAtcActive=True, externalRouteActive=False,
           atcType='turn right prepare', xTurnInfo=2, xDistToTurn=250.0)
  assert city_signal_direction(cs, nav, True, 500.0, effective_lane=2, effective_count=4) == 2
  assert city_signal_direction(cs, nav, True, 500.0, effective_lane=4, effective_count=4) == 0
  # Partial stock camera lane data (0/4) must not substitute sensor fallback.
  cs.vehicleNaviLaneCount = 4
  assert city_signal_direction(cs, nav, True, 500.0, effective_lane=2, effective_count=4) == 0
  cs.vehicleNaviLaneCount = 0

  side = NS(
      object_detected_count=0, lane_line_info_raw=15,
      dist_to_edge=5.0, dist_to_edge_far=5.0,
      lane_available=True, lane_change_available_geom=True,
  )
  sig = CityLaneSignal()
  assert sig.candidate(cs, side, 2, 10.0, 250.0, True, False, effective_lane=2, effective_count=4)
  assert not sig.candidate(cs, side, 2, 10.0, 250.0, True, False, effective_lane=4, effective_count=4)


def test_highway_shoulder_compensation_and_solid_edge_anchoring():
  # Rightmost lane of a 2-lane highway with ~2.8 m shoulder (re=4.6 m) and solid outer line -> 2/2, not 2/3.
  est_r = HybridLaneEstimator()
  pos_r = est_r.update(
      controlled=True,
      mapped_lane_count=0,
      lane_width_m=3.45,
      left_road_edge_m=6.4,
      right_road_edge_m=4.6,
      left_lane_available=True,
      right_lane_available=True,
      left_line_dashed=True,
      right_line_solid=True,
  )
  assert (pos_r.current_lane, pos_r.total_lanes) == (2, 2)

  # Rightmost lane of a 4-lane highway with map=4 and shoulder re=4.8 m -> 4/4, not 3/4.
  est_r4 = HybridLaneEstimator()
  pos_r4 = est_r4.update(
      controlled=True,
      mapped_lane_count=4,
      lane_width_m=3.45,
      left_road_edge_m=12.5,
      right_road_edge_m=4.8,
      left_lane_available=True,
      right_lane_available=True,
      left_line_dashed=True,
      right_line_solid=True,
  )
  assert (pos_r4.current_lane, pos_r4.total_lanes) == (4, 4)

  # Lane 2/4 with ~1.0 m left median clearance (le=6.9 m) -> 2/4, not 3/4.
  est_l = HybridLaneEstimator()
  pos_l = est_l.update(
      controlled=True,
      mapped_lane_count=4,
      lane_width_m=3.45,
      left_road_edge_m=6.9,
      right_road_edge_m=9.5,
      left_lane_available=True,
      right_lane_available=True,
      left_line_dashed=True,
      right_line_dashed=True,
  )
  assert (pos_l.current_lane, pos_l.total_lanes) == (2, 4)

  # Adjacent-lane truck at 5.2 m must only assert 1 right lane (does not inflate a 2-lane map to 3).
  est_rad = HybridLaneEstimator()
  wide_truck = SimpleNamespace(status=True, dRel=25.0, yRel=-5.2)
  pos_rad = est_rad.update(
      controlled=True,
      mapped_lane_count=2,
      lane_width_m=3.45,
      left_road_edge_m=2.9,
      right_road_edge_m=7.8,
      left_lane_available=False,
      right_lane_available=True,
      left_line_solid=True,
      right_line_dashed=True,
      right_radar_leads=[wide_truck],
  )
  assert (pos_rad.current_lane, pos_rad.total_lanes) == (1, 2)


def test_undecided_raw2_is_not_solid_and_non_ev4_highway_dusk_20_is_not_blocked():
  from openpilot.selfdrive.controls.lib.desire_lib.lane_estimator import is_solid_lane_line

  assert not is_solid_lane_line(0)
  assert not is_solid_lane_line(2)
  assert not is_solid_lane_line(6)
  assert not is_solid_lane_line(10)
  assert not is_solid_lane_line(20)
  assert is_solid_lane_line(11)
  assert is_solid_lane_line(21)
  assert is_solid_lane_line(14)

  # Non-EV4 (e.g. GV80) on highway with dusk-misread 20 on left/right:
  # - _update_lane_position must NOT false-anchor lane 1
  # - _process_sides (laneLineCheck == 0) must allow 20 on controlled highway interior, but still block in city.
  h = DesireHelper(has_rear_bsm=True, fingerprint="GENESIS_GV80")
  h.laneLineCheck = 0
  h.left.lane_available = h.left.edge_available = True
  h.right.lane_available = h.right.edge_available = True
  h.left.update_lane_line_info(20)
  h.right.update_lane_line_info(20)

  md = SimpleNamespace(
      laneLines=[SimpleNamespace(y=[-5.2]), SimpleNamespace(y=[-1.7]), SimpleNamespace(y=[1.7]), SimpleNamespace(y=[5.2])],
      laneLineProbs=[1.0, 1.0, 1.0, 1.0],
      roadEdges=[SimpleNamespace(y=[-6.4]), SimpleNamespace(y=[8.0])],
  )
  radar = SimpleNamespace(leadsLeft=[], leadsLeft2=[], leadsRight=[], leadsRight2=[])
  cs_hwy = SimpleNamespace(
      canValid=True, vEgo=28.0,
      vehicleNaviControlledAccessRoad=True, naviMotorway=False, vehicleNaviCurveRoadAllowed=False,
      vehicleNaviCurrentLane=0, vehicleNaviLaneCount=0, vehicleNaviMappedLaneCount=3,
      leftBlindspot=False, rightBlindspot=False,
  )
  h._update_lane_position(cs_hwy, md, radar)
  assert h.lane_position.current_lane == 2
  assert h.lane_position.total_lanes == 3

  # Highway tunnel dusk 21 with clear adjacent left lane+edge must NOT force lane 1.
  h.left.update_lane_line_info(21)
  h._update_lane_position(cs_hwy, md, radar)
  assert h.lane_position.current_lane == 2

  # City road: raw=2 (undecided) on both sides with both edges open must NOT gain solid +0.15 confidence boost.
  h_city = DesireHelper(has_rear_bsm=True, fingerprint="GENESIS_GV80")
  h_city.left.lane_available = h_city.left.edge_available = True
  h_city.right.lane_available = h_city.right.edge_available = True
  h_city.left.update_lane_line_info(2)
  h_city.right.update_lane_line_info(2)
  cs_city = SimpleNamespace(
      canValid=True, vEgo=12.0,
      vehicleNaviControlledAccessRoad=False, naviMotorway=False, vehicleNaviCurveRoadAllowed=False,
      vehicleNaviCurrentLane=0, vehicleNaviLaneCount=0, vehicleNaviMappedLaneCount=0,
      leftBlindspot=False, rightBlindspot=False,
  )
  h_city._update_lane_position(cs_city, md, radar)
  assert h_city.lane_position.confidence == 0.65  # 0.35 + 0.30 (two edges), NO +0.15 solid bonus

  # City road: real yellow solid centerline (21) still anchors lane 1 even when oncoming lane looks open.
  h_city.left.update_lane_line_info(21)
  h_city._update_lane_position(cs_city, md, radar)
  assert h_city.lane_position.current_lane == 1
  assert h_city.lane_position.confidence >= 0.75

  # _process_sides (laneLineCheck == 0): non-EV4 highway 20/25 allowed on interior, city 20/25 blocked.
  def _make_full_md():
    return SimpleNamespace(
      laneLines=[SimpleNamespace(y=[-5.4] * 33), SimpleNamespace(y=[-1.8] * 33),
                 SimpleNamespace(y=[1.8] * 33), SimpleNamespace(y=[5.4] * 33)],
      laneLineProbs=[1.0, 1.0, 1.0, 1.0],
      roadEdges=[SimpleNamespace(y=[-8.0] * 33), SimpleNamespace(y=[8.0] * 33)],
    )

  def _make_full_cs(controlled: bool):
    return SimpleNamespace(
      canValid=True, vEgo=25.0,
      vehicleNaviControlledAccessRoad=controlled, naviMotorway=False, vehicleNaviCurveRoadAllowed=False,
      vehicleNaviCurrentLane=0, vehicleNaviLaneCount=0, vehicleNaviMappedLaneCount=3 if controlled else 0,
      leftLaneLine=20, rightLaneLine=20,
      leftBlindspot=False, rightBlindspot=False, leftBlindspotOnnx=False, rightBlindspotOnnx=False,
      leftLongDist=0.0, rightLongDist=0.0, leftRearLongDist=0.0, rightRearLongDist=0.0,
      leftRearLatDist=0.0, rightRearLatDist=0.0,
      leftBlinker=False, rightBlinker=False,
    )

  full_radar = SimpleNamespace(
    leadLeft=SimpleNamespace(status=False), leadRight=SimpleNamespace(status=False),
    leadsLeft=[], leadsLeft2=[], leadsRight=[], leadsRight2=[],
  )
  h_hwy_side = DesireHelper(has_rear_bsm=True, fingerprint="GENESIS_GV80")
  h_hwy_side.laneLineCheck = 0
  for _ in range(15):
    h_hwy_side._process_sides(_make_full_cs(True), _make_full_md(), full_radar)
  assert h_hwy_side.lane_change_available_left
  assert h_hwy_side.lane_change_available_right

  h_city_side = DesireHelper(has_rear_bsm=True, fingerprint="GENESIS_GV80")
  h_city_side.laneLineCheck = 0
  for _ in range(15):
    h_city_side._process_sides(_make_full_cs(False), _make_full_md(), full_radar)
  assert not h_city_side.lane_change_available_left
  assert not h_city_side.lane_change_available_right


def test_sensor_temporal_stabilization_dwell_stop_hold_veto_and_completion():
  from openpilot.selfdrive.controls.lib.desire_lib.lane_estimator import SENSOR_DWELL_FRAMES

  est = HybridLaneEstimator()
  common = dict(
      controlled=False, lane_width_m=3.45,
      left_lane_available=True, right_lane_available=True,
      left_line_dashed=True, right_line_dashed=True,
  )

  # 1. First sensor frame commits immediately (2/3).
  p0 = est.update(mapped_lane_count=3, left_road_edge_m=5.2, right_road_edge_m=5.2, v_ego=12.0, **common)
  assert (p0.current_lane, p0.total_lanes, p0.confidence) == (2, 3, 0.75)

  # 2. Short flicker toward 2/4 (SENSOR_DWELL_FRAMES - 1 consecutive raw frames) is rejected;
  # returning to raw 2/3 resets pending dwell counter completely.
  for _ in range(SENSOR_DWELL_FRAMES - 1):
    p = est.update(mapped_lane_count=4, left_road_edge_m=5.2, right_road_edge_m=8.8, v_ego=12.0, **common)
    assert (p.current_lane, p.total_lanes) == (2, 3)
  p_back = est.update(mapped_lane_count=3, left_road_edge_m=5.2, right_road_edge_m=5.2, v_ego=12.0, **common)
  assert (p_back.current_lane, p_back.total_lanes) == (2, 3)

  # 3. Sustained moving transition commits on exact frame SENSOR_DWELL_FRAMES.
  for _ in range(SENSOR_DWELL_FRAMES - 1):
    p = est.update(mapped_lane_count=4, left_road_edge_m=5.2, right_road_edge_m=8.8, v_ego=12.0, **common)
    assert (p.current_lane, p.total_lanes) == (2, 3)
  p_commit = est.update(mapped_lane_count=4, left_road_edge_m=5.2, right_road_edge_m=8.8, v_ego=12.0, **common)
  assert (p_commit.current_lane, p_commit.total_lanes) == (2, 4)

  # 4. Stopped/crawl hold (<1.5 m/s) holds committed lane/count and freezes EMA.
  ema_before_stop = (est._ema_left_m, est._ema_right_m)
  for _ in range(30):
    p_stop = est.update(
        controlled=False, lane_width_m=3.45,
        left_road_edge_m=1.8, right_road_edge_m=1.8,
        left_lane_available=False, right_lane_available=False,
        v_ego=0.5,
    )
    assert (p_stop.current_lane, p_stop.total_lanes) == (2, 4)
  assert (est._ema_left_m, est._ema_right_m) == ema_before_stop

  # 5. Confidence still drops fail-closed (<0.65) immediately when road edges disappear while holding.
  p_blind = est.update(
      controlled=False, lane_width_m=3.45,
      left_road_edge_m=0.0, right_road_edge_m=0.0,
      left_lane_available=False, right_lane_available=False,
      v_ego=12.0,
  )
  assert (p_blind.current_lane, p_blind.total_lanes) == (2, 4)
  assert p_blind.confidence <= 0.60

  # 6. Hard safety boundary anchor (yellow solid centerline -> lane 1) commits immediately (0 dwell),
  # even if the car is slow.
  p_yel = est.update(
      controlled=False, lane_width_m=3.45,
      left_road_edge_m=1.8, right_road_edge_m=8.8,
      left_lane_available=False, right_lane_available=True,
      left_line_yellow=True, left_line_solid=True, right_line_dashed=True,
      v_ego=0.5,
  )
  assert p_yel.current_lane == 1

  # 7. Highway right solid outer edge anchor snaps immediately to last lane (safety veto).
  est_hwy = HybridLaneEstimator()
  p_mid = est_hwy.update(
      controlled=True, mapped_lane_count=3, lane_width_m=3.45,
      left_road_edge_m=6.4, right_road_edge_m=8.0,
      left_lane_available=True, right_lane_available=True,
      left_line_dashed=True, right_line_dashed=True, v_ego=25.0,
  )
  assert (p_mid.current_lane, p_mid.total_lanes) == (2, 3)
  p_edge = est_hwy.update(
      controlled=True, mapped_lane_count=3, lane_width_m=3.45,
      left_road_edge_m=9.5, right_road_edge_m=4.6,
      left_lane_available=True, right_lane_available=True,
      left_line_dashed=True, right_line_solid=True, v_ego=25.0,
  )
  assert (p_edge.current_lane, p_edge.total_lanes) == (3, 3)

  # 8. Lane change completion resets dwell lock so post-crossing lane commits on the next frame.
  est_lc = HybridLaneEstimator()
  p1 = est_lc.update(
      controlled=False, mapped_lane_count=4, lane_width_m=3.45,
      left_road_edge_m=5.2, right_road_edge_m=8.8,
      left_lane_available=True, right_lane_available=True,
      left_line_dashed=True, right_line_dashed=True, v_ego=15.0,
  )
  assert (p1.current_lane, p1.total_lanes) == (2, 4)
  est_lc.notify_lane_change_completed("right", lane_w=3.45)
  p2 = est_lc.update(
      controlled=False, mapped_lane_count=4, lane_width_m=3.45,
      left_road_edge_m=8.7, right_road_edge_m=5.3,
      left_lane_available=True, right_lane_available=True,
      left_line_dashed=True, right_line_dashed=True, v_ego=15.0,
  )
  assert (p2.current_lane, p2.total_lanes) == (3, 4)
