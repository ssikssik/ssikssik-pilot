"""Display-only checks for screen 8. Use the normal route parser without opening a window."""
from dataclasses import replace
from pathlib import Path
import sys
from types import SimpleNamespace
from unittest.mock import MagicMock

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "cluster"))

import cluster_surround_hud as hud
from cluster_config import DARK_CLUSTER_THEME, LIGHT_CLUSTER_THEME
from cluster_live import standby_state
from cluster_models import DetectedVehicle, LaneMarking, ModelPathPoint
from cluster_surround_fork import ForkRoad
import cluster_scene as scene
from cluster_stock_guidance import StockLaneDisplay, StockLanes, StockTurn, stock_turn, turn_label
from cluster_renderer import ClusterUiRenderer
from cluster_route_replay import RouteLogParser, blend_frames, frame_to_state


def test_turn_edges_follow_flashes_and_clear_when_switching_sides():
  pulse = hud.TurnEdgePulse()
  off = (False, False)
  assert pulse.update(0., off) == (0., 0.)
  assert pulse.update(.15, (True, False)) == pytest.approx((.5, 0.))
  assert pulse.update(.30, (True, False)) == (1., 0.)
  assert pulse.update(.47, off) == pytest.approx((.5, 0.))
  assert pulse.update(.62, (False, True)) == pytest.approx((0., .5))
  assert pulse.update(.98, off) == (0., 0.)
  assert pulse.update(1.28, (True, True)) == pytest.approx((1., 1.))
  assert pulse.update(2., off) == (0., 0.)
  pulse.update(2.30, (False, True))
  pulse.reset()
  assert pulse.update(2.31, off) == (0., 0.)


def test_turn_edge_gradients_are_mirrored_and_fade_before_the_road(monkeypatch):
  monkeypatch.setattr(hud.rl, "Rectangle", lambda *args: args)
  build = hud._edge_gradients.__wrapped__
  left, right = build(False), build(True)
  assert left[0][0][0] == 0
  assert left[0][1] > left[0][4] > 0
  for (rect, tl, bl, br, tr), opposite in zip(left, right, strict=True):
    x, y, w, h = rect
    assert opposite == ((hud.DESIGN_WIDTH - x - w, y, w, h), tr, br, bl, tl)
    assert x + w < hud.DESIGN_WIDTH / 4
    if x + w == max(q[0][0] + q[0][2] for q in left):
      assert br == tr == 0


@pytest.mark.parametrize("lamps, expected", [
  ((True, False, False), (True, False)), ((False, False, True), (False, False)),
  ((True, True, False), (True, True)), (None, (False, True)),
])
def test_turn_edges_use_k8_lamp_phases_with_signal_fallback(readouts, monkeypatch, lamps, expected):
  calls = []
  monkeypatch.setattr(hud.TurnEdgePulse, "update", lambda self, now, lights: calls.append(lights) or (0., 0.))
  state = replace(standby_state(), onroad=True, gear_text="D", car_fingerprint="KIA_K8_HEV_PE", rear_lamps=lamps)
  readouts(state, drive_time=1., signals=(False, True))
  readouts(state, drive_time=None, signals=(False, True))
  assert calls == [expected]
  hud.rl.draw_rectangle_gradient_ex.assert_not_called()


def test_assistance_tracks_valid_controls_in_timestamp_order():
  parser = RouteLogParser(recompute_cutins=False)
  cs = SimpleNamespace(canValid=True)
  steering = SimpleNamespace(latActive=True, longActive=False)
  both = SimpleNamespace(latActive=True, longActive=True)
  parser._update_car_control(steering, 1.)
  parser._update_car_control(both, 1.1)
  assert parser._frame_from_car_state(cs, .99).assist_activity is None
  a = parser._frame_from_car_state(cs, 1.07)
  b = parser._frame_from_car_state(cs, 1.12)
  assert frame_to_state(a).assist_activity == (True, False)
  assert frame_to_state(b).assist_activity == (True, True)
  assert blend_frames(a, b, .95).assist_activity == (True, False)
  assert blend_frames(a, b, 1.).assist_activity == (True, True)
  assert parser._frame_from_car_state(cs, 1.12, car_state_valid=False).assist_activity is None
  assert parser._frame_from_car_state(cs, 1.12, display_time=1.5).assist_activity is None
  assert parser._frame_from_car_state(cs, 1.41).assist_activity is None
  parser._update_car_control(steering, 1.13, valid=False)
  assert parser._frame_from_car_state(cs, 1.14).assist_activity is None
  parser._update_car_control(both, 1.15)
  assert parser._frame_from_car_state(SimpleNamespace(canValid=False), 1.16).assist_activity is None


@pytest.fixture
def readouts(monkeypatch):
  monkeypatch.setattr(hud, "rl", MagicMock())

  def render(state, theme=DARK_CLUSTER_THEME, metric=True, drive_time=None, signals=(False, False), mode=8):
    renderer = ClusterUiRenderer(language="ko", screen_mode=mode, is_metric=metric)
    if mode == 9:
      renderer._surround_motion = object()
    renderer._surround_cue_frame_time = drive_time
    labels = {}
    bars = []
    renderer._draw_text = lambda text, x, y, *_args, **_kwargs: labels.update({text: (x, y)})
    renderer._measure_text = lambda *_: (50., 30.)
    renderer._rounded_rect = lambda _x, _y, w, h, _r, fill: bars.append(fill) if (w, h) == (29, 12) else None
    renderer._draw_clean_slowdown_badge = MagicMock(return_value=260.)
    renderer._draw_clean_safety_chip = MagicMock()
    hud.draw_surround_hud(renderer, state, theme, signals)
    renderer._draw_clean_safety_chip.assert_called_once_with(state, theme, 260.)
    return labels, bars
  return render


@pytest.mark.parametrize("theme", [DARK_CLUSTER_THEME, LIGHT_CLUSTER_THEME])
def test_background_stays_centered_with_or_without_guidance(monkeypatch, readouts, theme):
  monkeypatch.setattr(hud, "_draw_stock_turn", MagicMock())
  monkeypatch.setattr(hud, "_draw_stock_lanes", MagicMock())
  hud.rl.Color.side_effect = lambda *rgba: rgba
  gradient = hud.rl.draw_rectangle_gradient_h
  state = replace(standby_state(), gear_text="D", external_nav_active=False)
  original = None
  for turn in (None, StockTurn(1, 42.)):
    for lanes in (None, StockLanes(3, 2)):
      gradient.reset_mock()
      readouts(replace(state, stock_turn=turn, stock_lanes=lanes), theme)
      bands = sorted(call.args for call in gradient.call_args_list)
      if original is None:
        original = bands
      else:
        assert bands == original
      assert len(bands) == 4
      assert bands[0][0] == 0
      assert bands[0][2] == bands[1][0]
      assert bands[1][0] + bands[1][2] == 610
      assert bands[0][4][3] > bands[1][4][3] > bands[1][5][3] == 0
      for x, y, w, h, start, end in bands[:2]:
        assert (hud.DESIGN_WIDTH - x - w, y, w, h, end, start) in bands[2:]


@pytest.mark.parametrize("activity", (None, (True, False), (False, True), (True, True), (False, False)))
def test_cruise_setting_does_not_imply_activity(readouts, activity):
  state = replace(standby_state(), cruise_kph=95, cruise_display_state="engaged", lfa_active=True,
                  assist_activity=activity, ev_mode_active=True, ev_mode_valid=False, gear_text="6")
  labels, _ = readouts(state)
  assert "D6" in labels and "EV" not in labels and "95" in labels
  assert ("조향" in labels) == bool(activity and activity[0])
  assert ("가감속" in labels) == bool(activity and activity[1])


def test_fixed_assist_text_never_follows_icon_changes(monkeypatch):
  renderer = ClusterUiRenderer(language="ko", screen_mode=9)
  renderer._draw_text = MagicMock()
  renderer._measure_text = lambda *_: (75., 27.)
  renderer._rounded_rect = MagicMock()
  icons = MagicMock()
  monkeypatch.setattr(hud, "_assist_icon", icons)
  accent, muted, idle = (91, 222, 222), (189, 198, 205), (102, 117, 133)
  previous = None
  for activity in ((True, True), (True, False), (False, True), (False, False), None, (True, True)):
    renderer._draw_text.reset_mock()
    renderer._rounded_rect.reset_mock()
    icons.reset_mock()
    state = replace(standby_state(), assist_activity=activity, cruise_display_state="paused")
    hud._draw_assist(renderer, state, accent, muted, idle=idle)
    labels = renderer._draw_text.call_args_list
    assert [c.args[0] for c in labels] == ["가감속", "조향"]
    assert all(c.args[4] == muted for c in labels)
    if previous is not None:
      assert previous == labels
    previous = list(labels)
    if activity is None:
      icons.assert_not_called()
      assert renderer._rounded_rect.call_count == 2
    else:
      assert {c.args[2]: c.args[3] for c in icons.call_args_list} == {True: accent if activity[0] else idle,
                                                                    False: accent if activity[1] else idle}


def test_screen_9_road_position_does_not_require_a_turn_or_route(readouts, monkeypatch):
  monkeypatch.setattr(hud, "_draw_stock_arrow", MagicMock())
  state = replace(standby_state(), gear_text="D", external_nav_active=True,
                  stock_turn=StockTurn(2, 120.), stock_lanes=StockLanes(3, 2))
  labels, _ = readouts(state, drive_time=1., mode=9)
  assert "우회전" not in labels and {"2차로", "총 3차로"} <= labels.keys()
  labels, _ = readouts(replace(state, stock_lanes=StockLanes(3, 2, True)), drive_time=1., mode=9)
  assert "~2차로" in labels
  labels, _ = readouts(replace(state, stock_lanes=None), drive_time=1., mode=9)
  assert labels["차로   ---"] == (505., 317.)
  assert "총 3차로" not in labels
  assert hud.surround_lanes(state) is None
  for gear in ("P", "R", "N"):
    assert hud.surround_lanes(replace(state, gear_text=gear), enhanced=True) is None


@pytest.mark.parametrize("metric", (True, False))
def test_day_and_night_show_the_same_primary_lead_and_gap(readouts, metric):
  state = replace(standby_state(), cruise_kph=90, cruise_display_state="engaged", cruise_gap=2,
                  ev_mode_active=True, ev_mode_valid=True, right_blindspot=True,
                  detected_vehicles=(DetectedVehicle("RF", 5., 3.), DetectedVehicle("L1", 32., 0., primary=True)))
  light, bars = readouts(state, LIGHT_CLUSTER_THEME, metric)
  dark, _ = readouts(state, DARK_CLUSTER_THEME, metric)
  assert light == dark
  assert {"앞차 거리", "차간 단계", "EV", "우측 사각지대"}.issubset(light)
  assert ({"32", "m"} if metric else {"105", "ft"}).issubset(light)
  assert len(bars) == 4 and bars[0] == bars[1] != bars[2] == bars[3]
  inactive = replace(state, cruise_display_state="off", blindspot_data_valid=False, detected_vehicles=state.detected_vehicles[:1])
  labels, bars = readouts(inactive, metric=metric)
  assert not {"차간 단계", "우측 사각지대", "m", "ft"}.intersection(labels)
  assert not bars


def test_stock_turn_source_and_freshness():
  cs = SimpleNamespace(canValid=True, vehicleNaviTurnSource=2, vehicleNaviTurnInfo=2,
                       vehicleNaviTurnDistance=22., vehicleNaviCurveRouteActive=True, vehicleNaviCurveRouteState=1)

  def parse(valid=True, age=.03, **changes):
    sample = SimpleNamespace(**(vars(cs) | changes))
    return stock_turn(sample, valid=valid, age=age, path_fresh=True)

  assert parse() == StockTurn(2, 22., path_fresh=True)
  for distance in (0., -1., float("inf"), float("nan"), None):
    assert parse(vehicleNaviTurnDistance=distance) is None
  assert parse(age=-.1) is None and parse(age=.31) is None and parse(valid=False) is None
  assert parse(canTimeout=True) is None and parse(canValid=False) is None
  assert parse(vehicleNaviCurveRouteActive=False) is None and parse(vehicleNaviCurveRouteState=2) is None
  assert parse(vehicleNaviTurnSource=0, vehicleNaviJunctionLane=4) is None
  assert parse(vehicleNaviTurnSource=3) is None and parse(vehicleNaviTurnInfo=4) is None
  assert parse(vehicleNaviTurnSource=3, vehicleNaviTurnInfo=4).info == 4
  assert parse(vehicleNaviTurnSource=1, vehicleNaviCurveRouteActive=False).info == 2
  assert parse(vehicleNaviTurnSource=1, vehicleNaviTurnDistanceUnconfirmed=True) is None
  parser = RouteLogParser(recompute_cutins=False)
  assert frame_to_state(parser._frame_from_car_state(cs, 1.)).stock_turn == StockTurn(2, 22.)
  assert parser._frame_from_car_state(cs, 1., display_time=1.4).stock_turn is None


@pytest.mark.parametrize("info,kind,ko,en", [
  (1, 0x47, "좌측 방향", "Slight left"), (4, 0x2C, "우측 출구", "Right exit"),
  (4, 0xA1, "고속도로 진입", "Highway entry"), (7, 0, "유턴", "U-turn"),
  (9, 0, "직진", "Straight"), (10, 0x61, "회전교차로 진입", "Enter roundabout"),
  (10, 0x43, "회전교차로 출구", "Roundabout exit"),
])
def test_ssik_stock_labels_without_device_services(info, kind, ko, en):
  assert turn_label(info, kind, True) == ko
  assert turn_label(info, kind, False) == en


def test_ssik_lane_sources_do_not_mix_lane_number_and_count():
  reader = StockLaneDisplay()
  def sample(display_lane, display_count):
    cs = SimpleNamespace(canValid=True, stockDisplayCurrentLane=display_lane, stockDisplayLaneCount=display_count,
                         vehicleNaviCurrentLane=1, vehicleNaviLaneCount=3, vehicleNaviMappedLaneCount=3)
    return reader.read(cs, valid=True, event_t=1., hud_t=1.)

  assert sample(2, 3) == StockLanes(3, 2)
  assert sample(0, 0) == StockLanes(3, 1)
  assert sample(2, 0) == StockLanes(3)
  assert sample(0, 3) == StockLanes(3)


def test_stock_card_without_a_matching_bend_still_shows_direction(readouts, monkeypatch):
  monkeypatch.setattr(hud, "_draw_stock_arrow", MagicMock())
  state = replace(standby_state(), stock_turn=StockTurn(2, 22.))
  labels, _ = readouts(state)
  assert {"20", "m", "우회전"}.issubset(labels)
  assert state.stock_turn.distance_m == 22.
  assert "우회전" not in readouts(replace(state, external_nav_active=True))[0]
  assert "우회전" not in readouts(replace(state, stock_turn=None))[0]


@pytest.mark.parametrize("distance,number,unit", (
  (0.1, "5", "m"), (5, "5", "m"), (7.5, "10", "m"), (29.9, "30", "m"),
  (30, "50", "m"), (74.9, "50", "m"), (75, "100", "m"), (449, "450", "m"),
  (499.9, "500", "m"), (500, "500", "m"), (549, "500", "m"), (550, "600", "m"),
  (999, "1000", "m"), (1000, "1.0", "km"), (1100, "1.1", "km"), (1150, "1.2", "km"),
  (10250, "10.3", "km"),
))
def test_surround_turn_distance_steps(distance, number, unit):
  assert hud.turn_distance_parts(distance, True) == (number, unit)


def test_surround_turn_distance_keeps_imperial_units():
  assert hud.turn_distance_parts(22., False) == ("72", "ft")
  assert hud.turn_distance_parts(1609., False) == ("1.0", "mi")


@pytest.mark.parametrize("sign,info", ((1, 2), (-1, 1)))
def test_ground_markings_only_follow_visible_matching_model_path(sign, info):
  turn = StockTurn(info, 22., path_fresh=True)
  points = tuple(ModelPathPoint(x, sign * .025 * x * x) for x in range(19))
  state = replace(standby_state(), stock_turn=turn, model_path=points, lanes=(), lane_change_phase="idle")
  path = scene.surround_path_strips(state, 3.6, (), LIGHT_CLUSTER_THEME)
  assert hud.stock_route_markings(state, path, False)
  assert not hud.stock_route_markings(state, (), False)
  for other in (None, replace(turn, info=3-info), replace(turn, distance_m=46.), replace(turn, path_fresh=False)):
    assert not hud.stock_route_markings(replace(state, stock_turn=other), path, True)
  for change in (dict(external_nav_active=True), dict(lane_change_phase="starting"),
                 dict(left_signal=sign > 0, right_signal=sign < 0), dict(model_path=()),
                 dict(model_path=tuple(ModelPathPoint(x, 0.) for x in range(19))),
                 dict(right_road_edge_points=points) if sign == 1 else dict(left_road_edge_points=points)):
    assert not hud.stock_route_markings(replace(state, **change), path, False)


def _map_state(t, count=3, left=21, right=10, **overrides):
  ts = round(t * 1e9)
  geom = SimpleNamespace(receivedMonoTime=ts, leftValid=True, rightValid=True, leftPositionM=-1.6, rightPositionM=1.7)
  fields = {"canValid": True, "gearShifter": "drive", "stockMapLaneCount": count, "leftLaneLine": left, "rightLaneLine": right,
            "laneLineInfoMonoTime": ts, "stockLaneGeometry": geom, "vEgo": 15.0, "steeringAngleDeg": 0.}
  return SimpleNamespace(**{**fields, **overrides})


def test_verified_position_wins_and_never_interpolates():
  parser = RouteLogParser(recompute_cutins=False)
  def sample(t, current, count, **kwargs):
    cs = _map_state(t, vehicleNaviCurrentLane=current, vehicleNaviLaneCount=count, **kwargs)
    return parser._frame_from_car_state(cs, t)
  a, b = sample(1., 2, 3), sample(1.1, 3, 3)
  assert frame_to_state(a).stock_lanes == StockLanes(3, 2)
  assert blend_frames(a, b, .99).stock_lanes == a.stock_lanes
  assert blend_frames(a, b, 1.).stock_lanes == b.stock_lanes
  assert sample(1.2, 2, 4).stock_lanes == StockLanes(3)
  assert sample(1.3, 4, 3).stock_lanes == StockLanes(3)
  assert sample(1.4, 1, 3, canValid=False).stock_lanes is None
  assert sample(1.5, 1, 3, canTimeout=True).stock_lanes is None
  assert sample(1.6, 1, 3, gearShifter="reverse").stock_lanes is None
  assert sample(1.7, 1, 3, gearShifter="park").stock_lanes is None
  assert sample(1.8, 0, 0, stockMapLaneCount=15).stock_lanes is None
  legacy = SimpleNamespace(canValid=True, vehicleNaviCurrentLane=2, vehicleNaviLaneCount=4, gearShifter="drive")
  assert parser._frame_from_car_state(legacy, 1.9).stock_lanes == StockLanes(4, 2)


def test_uncertain_lane_is_marked_in_the_hud_only(readouts):
  state = replace(standby_state(), gear_text="D", onroad=True, stock_lanes=StockLanes(3),
                  left_road_edge_distance_m=3., right_road_edge_distance_m=3.)
  labels, _ = readouts(state, drive_time=1.)
  assert {"~2차로", "총 3차로"} <= labels.keys()
  assert state.stock_lanes == StockLanes(3)
  confirmed = replace(state, stock_lanes=StockLanes(3, 1))
  assert "1차로" in readouts(confirmed, drive_time=1.)[0]
  assert "~2차로" not in readouts(replace(state, external_nav_active=True), drive_time=1.)[0]


def test_extra_lane_is_labeled_as_a_lower_bound_only_for_estimated_lanes(readouts, monkeypatch):
  from cluster_surround_lines import LaneHint
  monkeypatch.setattr(LaneHint, "update", lambda *args: 3)
  state = replace(standby_state(), gear_text="D", onroad=True, stock_lanes=StockLanes(2, 2, estimated=True))
  assert {"~3차로", "3차로 이상"} <= readouts(state, drive_time=2.)[0].keys()
  confirmed = replace(state, stock_lanes=StockLanes(2, 2))
  assert {"2차로", "총 2차로"} <= readouts(confirmed, drive_time=2.)[0].keys()


@pytest.mark.parametrize("left,right,expected", [(24, 10, 1), (21, 10, 1), (10, 18, 3), (10, 13, 3), (10, 10, 0),
                                                (21, 11, 0), (24, 13, 0), (11, 10, 0), (10, 11, 0)])
def test_display_only_boundary_position(left, right, expected):
  parser = RouteLogParser(recompute_cutins=False)
  for i in range(10):
    t = 2. + i / 10
    cs = _map_state(t, left=left, right=right, vehicleNaviJunctionLane=2)
    result = parser._frame_from_car_state(cs, t).stock_lanes
    assert not hasattr(cs, "vehicleNaviCurrentLane")
    if i < 4:
      assert result == StockLanes(3)
  assert result == StockLanes(3, expected, bool(expected))


def _lane_model(outer=(.02, .7), road=(-2.6, 7.), markings=(-4.9, -1.6, 1.7, 5.)):
  def line(y):
    return SimpleNamespace(x=[0., 10.], y=[y, y])
  return SimpleNamespace(laneLines=[line(y) for y in markings], laneLineProbs=[outer[0], .95, .96, outer[1]],
                         roadEdges=[line(y) for y in road], roadEdgeStds=[.35, .4])


@pytest.mark.parametrize("count,left,right,model,expected", [
  (3, 11, 10, _lane_model(), 1),
  (3, 11, 11, _lane_model(), 1),
  (3, 10, 11, _lane_model((.8, .02), (-7., 2.6)), 3),
  (3, 10, 10, _lane_model((.8, .7), (-7., 7.)), 2),
  (4, 10, 10, _lane_model((.8, .7), (-7., 7.)), 0),
  (3, 11, 11, _lane_model((.02, .05)), 0),
  (3, 11, 10, _lane_model(road=(-7., 7.)), 0),
  (3, 11, 10, _lane_model(markings=(-4., -.85, 1.7, 5.)), 0),
  (1, 11, 11, _lane_model((.02, .02), (-2.6, 2.6)), 1),
])
def test_lane_strip_checks_edges_neighbors_and_stock_positions(count, left, right, model, expected):
  parser = RouteLogParser(recompute_cutins=False)
  for i in range(6):
    t = 1. + i / 10
    parser._update_model_v2(model, t)
    lanes = parser._frame_from_car_state(_map_state(t, count, left, right), t).stock_lanes
    if i < 4:
      assert lanes == StockLanes(count)
  assert lanes == StockLanes(count, expected, bool(expected))


def test_lane_strip_never_reuses_stale_invalid_or_overridden_vision():
  parser = RouteLogParser(recompute_cutins=False)
  def sample(t, **kwargs):
    return parser._frame_from_car_state(_map_state(t, left=11, **kwargs), t).stock_lanes
  for i in range(6):
    t = 1. + i / 10
    parser._update_model_v2(_lane_model(), t)
    lanes = sample(t)
  assert lanes == StockLanes(3, 1, True)
  assert sample(1.7) == lanes
  assert sample(1.8) == StockLanes(3)
  for i in range(6):
    t = 2. + i / 10
    parser._update_model_v2(_lane_model(), t)
    lanes = sample(t)
  assert lanes == StockLanes(3, 1, True)
  parser._update_model_v2(_lane_model(), 2.6, valid=False)
  assert sample(2.6) == StockLanes(3)
  parser._update_model_v2(_lane_model(), 2.7)
  assert sample(2.7, vehicleNaviCurrentLane=2, vehicleNaviLaneCount=3) == StockLanes(3, 2)
  assert sample(2.8, vehicleNaviCurrentLane=2, vehicleNaviLaneCount=4) == StockLanes(3)


def test_centerline_reclassification_alone_does_not_move_lane_strip():
  parser = RouteLogParser(recompute_cutins=False)
  def sample(t, left=10, **kwargs):
    parser._update_model_v2(_lane_model((.8, .7), (-7., 7.)), t)
    return parser._frame_from_car_state(_map_state(t, left=left, **kwargs), t).stock_lanes
  for i in range(6):
    lanes = sample(1. + i / 10, 24)
  assert lanes == StockLanes(3, 1, True)
  for i in range(9):
    assert sample(1.6 + i / 10) == StockLanes(3)
  assert sample(2.5, rightBlinker=True) == StockLanes(3)
  for i in range(6):
    lanes = sample(2.6 + i / 10)
  assert lanes == StockLanes(3, 2, True)


def test_map_lane_display_releases_on_signal_loss_and_restart():
  tracker = StockLaneDisplay()
  def sample(t, **kwargs):
    return tracker.read(_map_state(t, **kwargs), valid=True, event_t=t, hud_t=t)
  for i in range(10):
    current = sample(1. + i / 10)
  assert current == StockLanes(3, 1, True)
  assert sample(2., rightBlinker=True) == StockLanes(3)
  assert sample(2.1) == StockLanes(3)
  assert sample(2.2, count=4) == StockLanes(4)
  assert sample(2.3, count=0) is None
  assert sample(2.4, count=1) == StockLanes(1)
  assert sample(1.) == StockLanes(3)
  assert sample(4.) == StockLanes(3)
  assert tracker.read(_map_state(4.), valid=True, event_t=4., hud_t=4.35) is None
  for kw in ({"vEgo": 0.}, {"steeringAngleDeg": 48.}, {"stockLaneGeometry": None},
             {"laneLineInfoMonoTime": 1}, {"steeringAngleDeg": float("nan")}):
    for i in range(11):
      assert sample(5. + i / 10, **kw) == StockLanes(3)


def test_path_buffer_reuses_memory_without_stale_vertices_or_cache_eviction(monkeypatch):
  import cluster_renderer as renderer_module
  renderer = ClusterUiRenderer(screen_mode=8)
  draws = []

  def record(points, count, color):
    draws.append([(points[i].x, points[i].y, points[i].z) for i in range(count)])

  def strip(n, origin):
    left = tuple(scene.Vec3(origin, i, 1.) for i in range(n))
    right = tuple(scene.Vec3(origin + 2, i, 1.) for i in range(n))
    return scene.MeshStrip(left, right, (20, 180, 140, 255))

  monkeypatch.setattr(renderer_module.rl, "draw_triangle_strip_3d", record)
  road = strip(4, 0)
  renderer._draw_strip(road)
  renderer._draw_strip(strip(2, 1), transient=True)
  small = renderer._surround_path_points
  renderer._draw_strip(strip(3, 2), transient=True)
  assert renderer._surround_path_points is small
  assert draws[-1] == [(x, i, 1.) for i in range(3) for x in (2., 4.)]
  renderer._draw_strip(strip(100, 3), transient=True)
  assert len(draws[-1]) == 200
  renderer._draw_strip(strip(2, 5), transient=True)
  assert draws[-1] == [(x, i, 1.) for i in range(2) for x in (5., 7.)]
  renderer._draw_strip(road)
  assert draws[0] == draws[-1] and len(renderer._triangle_strip_point_cache) == 1


def _fork_message(side=4, **changes):
  fork = SimpleNamespace(distanceM=36., selectedDeg=3. if side == 4 else -10., otherDeg=-10. if side == 4 else 3.,
                         selectedCurve=[0] * 10, otherCurve=[0] * 10)
  fields = dict(canValid=True, gearShifter="drive", vehicleNaviTurnSource=2, vehicleNaviTurnInfo=-1,
                vehicleNaviCurveRouteActive=True, vehicleNaviCurveRouteState=1, stockDisplayFork=fork)
  return SimpleNamespace(**(fields | changes))


def _fork_state(cs):
  path = tuple(ModelPathPoint(i, 0.) for i in range(0, 101, 5))
  lanes = tuple(LaneMarking(side * .5, model_points=tuple(replace(p, lateral_m=side * 1.75) for p in path)) for side in (-1, 1))
  return replace(standby_state(), onroad=True, gear_text="D", lane_change_phase="idle", lanes=lanes, model_path=path,
                 stock_turn=stock_turn(cs, valid=True, age=0., path_fresh=True))


@pytest.mark.parametrize("side", (3, 4))
@pytest.mark.parametrize("theme", (DARK_CLUSTER_THEME, LIGHT_CLUSTER_THEME))
def test_mode_8_draws_selected_stock_branch_and_releases_it(monkeypatch, side, theme):
  import cluster_renderer as cr
  now, frames = [1.], []
  monkeypatch.setattr(cr, "time", SimpleNamespace(monotonic=lambda: now[0]))
  monkeypatch.setattr(cr.rl, "clear_background", lambda _: None)
  state = _fork_state(_fork_message(side))
  renderer = ClusterUiRenderer(screen_mode=8)
  renderer._current_theme = lambda: theme
  renderer._draw_scene = lambda scene, *_args, **_kw: frames.append(scene)
  for t in (1., 1.2, 1.4):
    now[0] = t
    renderer._render_world(state, (False, False))
  assert not frames[0].fork_path and frames[-1].fork_path
  primary = (10, 181, 156) if theme.is_dark else (0, 143, 124)
  for color, sign in ((primary, 1 if side == 4 else -1), ((118, 139, 160), -1 if side == 4 else 1)):
    ends = [s.left[-1] for s in frames[-1].planned_path if s.color[:3] == color]
    assert sign * max(ends, key=lambda p: p.y).x > 4.
  assert len(frames[-1].planned_path) < 160
  renderer._render_world(replace(state, stock_turn=None), (False, False))
  assert not frames[-1].fork_path
  renderer.screen_mode = 0
  renderer._render_world(state, (False, False))
  assert not frames[-1].fork_path


@pytest.mark.parametrize("sign, side, label", ((1, 4, "오른쪽 분기"), (-1, 3, "왼쪽 분기")))
def test_exit_keeps_the_other_arrow_and_road_straight(monkeypatch, sign, side, label):
  cs = _fork_message(vehicleNaviControlledAccessRoad=True)
  cs.stockDisplayFork.selectedDeg, cs.stockDisplayFork.otherDeg = sign * 18.28125, 0.
  state = _fork_state(cs)
  assert state.stock_turn.info == side
  renderer = ClusterUiRenderer(language="ko", screen_mode=8)
  lines, labels = [], []
  renderer._draw_navi_round_line = lambda p, q, width, color: lines.append((p.x, q.x, width))
  renderer._draw_text = lambda value, *_args, **_kw: labels.append(value)
  monkeypatch.setattr(hud.rl, "Vector2", lambda x, y: SimpleNamespace(x=x, y=y))
  hud._draw_stock_turn(renderer, state.stock_turn, True, (255, 255, 255))
  assert labels == ["50 m", label]
  # Exclude the two arrowhead strokes at the end of each shaft.
  main = [(x, y) for x, y, width in lines if width == 7][:-2]
  exit_leg = [(x, y) for x, y, width in lines if width == 12][:-2]
  assert main and all(x == y for x, y in main)
  assert sign * (exit_leg[-1][1] - exit_leg[0][0]) > 40
  road = ForkRoad()
  assert road.update(state, 1.) is None
  road.update(state, 1.2)
  shape = road.update(state, 1.4)
  assert shape is not None
  assert shape._leg(-sign, (0,) * 10)[0][-1] == pytest.approx(0.)
  assert sign * shape._leg(sign, (0,) * 10)[0][-1] > 5.


def test_no_exit_when_selected_route_is_straight_or_unknown():
  cs = _fork_message(vehicleNaviControlledAccessRoad=True)
  cs.stockDisplayFork.selectedDeg, cs.stockDisplayFork.otherDeg = 0., 18.28125
  assert _fork_state(cs).stock_turn is None
  cs.stockDisplayFork.selectedDeg, cs.stockDisplayFork.otherDeg = 18.28125, 0.
  for key, value in (("vehicleNaviControlledAccessRoad", False), ("vehicleNaviCurveRouteState", 3),
                     ("vehicleNaviCurveRouteActive", False), ("canValid", False)):
    assert _fork_state(SimpleNamespace(**(vars(cs) | {key: value}))).stock_turn is None
  cs.stockDisplayFork.distanceM = 2001.
  assert _fork_state(cs).stock_turn is None


def test_stock_fork_precedence_and_freshness():
  def read(cs, age=.01, fresh=True):
    return stock_turn(cs, valid=True, age=age, path_fresh=fresh)
  for route in (0, 2):
    assert read(_fork_message(vehicleNaviCurveRouteState=route)) is None
  assert read(_fork_message(vehicleNaviCurveRouteState=3, vehicleNaviCurveRouteActive=False)).fork
  assert read(_fork_message(), age=.31) is None
  assert read(_fork_message(canTimeout=True)) is None
  for source in (1, 2):
    regular = read(_fork_message(vehicleNaviTurnSource=source, vehicleNaviTurnInfo=1, vehicleNaviTurnDistance=123.))
    assert regular.info == 1 and regular.fork is None
  assert read(_fork_message(vehicleNaviTurnSource=3, vehicleNaviTurnInfo=3, vehicleNaviTurnDistance=36.)).fork is None
  assert read(_fork_message(vehicleNaviTurnSource=3, vehicleNaviTurnInfo=4, vehicleNaviTurnDistance=36.)).fork
  cs = _fork_message()
  cs.stockDisplayFork.selectedDeg = float("nan")
  assert read(cs) is None
  cs = _fork_message()
  cs.stockDisplayFork.otherCurve = []
  assert read(cs).fork.other_curve == ()
  assert not read(_fork_message(), fresh=False).path_fresh


def test_no_fork_paint_when_confidence_lost_or_changing_lanes():
  state = _fork_state(_fork_message())
  for changes in (dict(lanes=()), dict(model_path=()), dict(gear_text="R"), dict(gear_text="P"),
                  dict(external_nav_active=True), dict(left_signal=True), dict(lane_change_phase="changing"),
                  dict(stock_turn=replace(state.stock_turn, path_fresh=False)),
                  dict(stock_turn=replace(state.stock_turn, distance_m=130.)),
                  dict(lanes=(state.lanes[0], replace(state.lanes[1], visible=False)))):
    road = ForkRoad()
    assert road.update(state, 1.) is None
    assert road.update(state, 1.25) is not None
    assert road.update(replace(state, **changes), 1.30) is None
    assert road.update(state, 1.35) is None


def test_lane_strip_labels_and_turn_coexist(readouts, monkeypatch):
  monkeypatch.setattr(hud, "_draw_stock_arrow", MagicMock())
  state = replace(standby_state(), gear_text="D", stock_lanes=StockLanes(4, 2), stock_turn=StockTurn(2, 120.))
  for theme in (DARK_CLUSTER_THEME, LIGHT_CLUSTER_THEME):
    labels, _ = readouts(state, theme)
    assert {"우회전", "2차로", "총 4차로"} <= labels.keys()
    without_turn, _ = readouts(replace(state, stock_turn=None), theme)
    for label in ("2차로", "총 4차로"):
      assert without_turn[label] == labels[label]
      assert labels[label][1] == 317.
    assert "1차로" in readouts(replace(state, stock_lanes=StockLanes(4, 1, True)), theme)[0]
    unknown, _ = readouts(replace(state, stock_lanes=StockLanes(4)), theme)
    assert {"---", "총 4차로"} <= unknown.keys()
    assert "총 4차로" not in readouts(replace(state, external_nav_active=True), theme)[0]


def test_lane_snapshot_shared_only_until_display_changes():
  tracker = StockLaneDisplay()
  def sample(t, **kwargs):
    return tracker.read(_map_state(t, **kwargs), valid=True, event_t=t, hud_t=t)

  first = sample(1.)
  for i in range(1, 4):
    assert sample(1. + i / 10) is first
  estimated = sample(1.4)
  assert estimated == StockLanes(3, 1, True)
  assert sample(1.5) is estimated
  assert sample(1.7) is estimated
  assert sample(1.9) is estimated
  assert sample(2., count=4) == StockLanes(4)
  assert sample(2.1, vehicleNaviCurrentLane=1, vehicleNaviLaneCount=3) == StockLanes(3, 1)
  assert sample(2.2) == StockLanes(3)
  assert first == StockLanes(3)
  assert estimated == StockLanes(3, 1, True)


def test_lane_geometry_scratch_is_constant_and_labels_refresh(monkeypatch):
  renderer = ClusterUiRenderer(language="ko", screen_mode=8)
  renderer._measure_text = lambda *_: (50., 30.)
  renderer._draw_text = renderer._rounded_rect = lambda *args, **kwargs: None
  draws = MagicMock()
  draws.Vector2.side_effect = lambda x, y: SimpleNamespace(x=x, y=y)
  monkeypatch.setattr(hud, "rl", draws)
  def draw(lanes, dark=True):
    hud._draw_stock_lanes(renderer, lanes, dark, (0, 0, 0), (127, 127, 127))
    return renderer._lane_strip

  assert renderer._lane_strip is None
  lanes = StockLanes(4, 1, True)
  strip = draw(lanes)
  label = strip.position
  assert draw(lanes).position is label
  assert draw(StockLanes(14, 14)).position == "14차로"
  renderer.language = "en"
  assert draw(lanes).position == "Lane 1"
  assert draw(StockLanes(2)).position == "---"
  renderer.language = "ko"
  assert draw(lanes).position == "1차로"
  assert draws.Vector2.call_count == 4
  assert draws.Color.call_count == 5
  assert draw(lanes, dark=False) is not strip
  assert draw(StockLanes(2), dark=False).position == "---"
  assert draws.Vector2.call_count == 8
