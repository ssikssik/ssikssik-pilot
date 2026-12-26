from types import SimpleNamespace as NS
from unittest.mock import Mock

import pytest
import pyray as rl

from openpilot import jetlink_adapter
from openpilot.cereal import log, messaging
from openpilot.selfdrive.ui.mici.layouts.main import MiciMainLayout
from openpilot.selfdrive.ui.mici.onroad import blind_spot_indicators, hud_renderer, navigation, wayon_hud
from openpilot.selfdrive.ui.mici.onroad.navigation import current_instruction, distance_text


@pytest.mark.parametrize("phase,state", [
  ("off", None), ("connecting", "joining"), ("preparing", "joining"), ("prepared", "ready"),
  ("waiting", "ready"), ("active", "running"), ("reconnecting", "retrying"),
  ("failed", "unavailable"), ("unavailable", "unavailable"),
])
def test_jetson_uses_one_wordmark_in_the_bottom_corner(monkeypatch, phase, state):
  monkeypatch.setattr(jetlink_adapter, "hooks", lambda: NS(status=lambda: NS(phase=phase)))
  badge = jetlink_adapter.hud_badge()
  assert badge == (("jetSON", state) if state else None)
  ui = NS(started=True, noo_badge=None, jetlink_badge=badge, usbgpu_active=False, usbgpu_recovery_badge=None,
          sm={"carState": NS(rightBlindspot=False), "carrotMan": NS(vehicleNaviAvailable=False)})
  monkeypatch.setattr(hud_renderer, "ui_state", ui)
  draw = Mock(return_value=rl.Rectangle(478.1, 212.1, 64, 26))
  monkeypatch.setattr(hud_renderer, "draw_jetlink_badge", draw)
  hud = NS(_draw_egpu_badge=Mock(return_value=None), _jetson_wordmark=object(), _status_timer_visible=False, _wayon_hud=NS(corner_badge_opacity=lambda: 1.))
  rect = rl.Rectangle(12, 4, 536, 240)
  assert hud_renderer.HudRenderer.draw_corner_badges(hud, rect) == (34 if state else 0)
  if state:
    draw.assert_called_once_with(hud._jetson_wordmark, hud_renderer.JETLINK_COLORS[state], 542.1, 238.1, 1.)
  else:
    draw.assert_not_called()
  draw.reset_mock()
  assert not hud_renderer.HudRenderer.draw_corner_badges(hud, rect, alert=object())
  draw.assert_not_called()


@pytest.mark.parametrize("vehicle,remote,external,jetson,expected", [
  (True, "", False, True, ["vNAVI", "jetSON"]),
  (True, "", False, False, ["vNAVI"]),
  (False, "", False, True, ["jetSON"]),
  (False, "", False, False, []),
  (True, "phone", False, True, ["NAVI", "jetSON"]),
  (True, "", True, True, ["NAVI", "jetSON"]),
  (True, "", True, False, ["NAVI"]),
  (False, "", True, True, ["NAVI", "jetSON"]),
])
def test_navigation_anchors_the_corner_and_only_moves_jetson_when_visible(monkeypatch, vehicle, remote, external, jetson, expected):
  class Messages(dict):
    alive = valid = {"carrotMan": True, "carrotNavi": True}

  sm = Messages(carState=NS(rightBlindspot=False), carrotMan=NS(vehicleNaviAvailable=vehicle, remote=remote),
                carrotNavi=NS(connected=external))
  ui = NS(started=True, sm=sm, noo_badge=None, jetlink_badge=("jetSON", "running") if jetson else None,
          usbgpu_active=False, usbgpu_recovery_badge=None)
  monkeypatch.setattr(hud_renderer, "ui_state", ui)
  hud = NS(_draw_egpu_badge=Mock(return_value=None), _jetson_wordmark=NS(width=246, height=87, label="jetSON"),
           _wayon_hud=NS(corner_badge_opacity=Mock(return_value=1.)),
           _navi_wordmark=NS(width=246, height=87, label="NAVI"),
           _vnavi_wordmark=NS(width=246, height=87, label="vNAVI"), _status_timer_visible=False)
  rect = rl.Rectangle(12, 4, 536, 240)
  frames, thicks, labels = [], [], []
  monkeypatch.setattr(rl, "draw_rectangle_rounded", lambda *args: None)
  monkeypatch.setattr(rl, "draw_rectangle_rounded_lines_ex",
                      lambda bounds, roundness, segs, thick, color: (frames.append(bounds), thicks.append(thick)))
  monkeypatch.setattr(rl, "draw_texture_ex", lambda texture, pos, angle, scale, color: labels.append((texture.label, color, scale)))
  draw = hud_renderer.HudRenderer.draw_corner_badges
  assert draw(hud, rect) == (0, 34, 68)[len(expected)]
  assert [label for label, _, _ in labels] == expected
  for i, (label, color, scale) in enumerate(labels):
    assert scale == pytest.approx(0.2375)
    assert thicks[i] == 1.9
    assert frames[i].width == 64
    assert frames[i].height == 26
    outer_right = frames[i].x + frames[i].width + thicks[i]
    outer_bottom = frames[i].y + frames[i].height + thicks[i]
    assert rect.x + rect.width - outer_right == pytest.approx(4, abs=1e-4)
    if i == 0:
      assert rect.y + rect.height - outer_bottom == pytest.approx(4, abs=1e-4)
    rgba = {"vNAVI": (199, 125, 255, 230), "NAVI": (244, 172, 54, 230), "jetSON": (0, 255, 0, 230)}[label]
    assert (color.r, color.g, color.b, color.a) == rgba
  if len(frames) == 2:
    # DrawRectangleRoundedLinesEx expands outward by thick on each badge; keep clear separation.
    outer_gap = (frames[0].y - thicks[0]) - (frames[1].y + frames[1].height + thicks[1])
    assert outer_gap == pytest.approx(4, abs=1e-4)

  labels.clear()
  assert not draw(hud, rect, alert=object())
  hud._status_timer_visible = True
  assert not draw(hud, rect)
  hud._status_timer_visible = False
  hud._wayon_hud.corner_badge_opacity.return_value = 0.
  assert not draw(hud, rect)
  assert not labels


@pytest.mark.parametrize("navigation_visible", [False, True])
def test_egpu_replaces_jetson_at_the_same_corner_and_fades(monkeypatch, navigation_visible):
  ui = NS(started=True, sm={}, noo_badge=None, jetlink_badge=("jetSON", "running"), usbgpu_active=True, usbgpu_present=True,
          usbgpu_recovery_badge=None, usbgpu_compiled=True, usbgpu_loading=False, usbgpu_compile_pending=False,
          usbgpu_startup_failed=False)
  monkeypatch.setattr(hud_renderer, "ui_state", ui)
  monkeypatch.setattr(hud_renderer, "_navigation_status", lambda _: ("NAVI",) if navigation_visible else None)
  monkeypatch.setattr(hud_renderer, "measure_text_cached", lambda *_: NS(x=54, y=22))
  monkeypatch.setattr(rl, "draw_texture_ex", Mock())
  fill, border, text = Mock(), Mock(), Mock()
  monkeypatch.setattr(rl, "draw_rectangle_rounded", fill)
  monkeypatch.setattr(rl, "draw_rectangle_rounded_lines_ex", border)
  monkeypatch.setattr(rl, "draw_text_ex", text)
  hud = hud_renderer.HudRenderer.__new__(hud_renderer.HudRenderer)
  hud._wayon_hud = NS(corner_badge_opacity=lambda: .5)
  hud._font_semi_bold = object()
  hud._navi_wordmark = NS(width=246, height=87)
  hud._status_timer_visible = False
  rect = rl.Rectangle(12, 4, 536, 240)
  assert hud.draw_corner_badges(rect) == (68 if navigation_visible else 34)
  assert border.call_count == (2 if navigation_visible else 1)
  bounds = border.call_args.args[0]
  assert (bounds.width, bounds.height, border.call_args.args[3]) == pytest.approx((64, 26, 1.9))
  assert bounds.x + bounds.width == pytest.approx(542.1)
  assert bounds.y + bounds.height == pytest.approx(204.3 if navigation_visible else 238.1)
  assert text.call_args.args[1] == "eGPU"
  assert text.call_args.args[3] == pytest.approx(20.9)
  assert [draw.call_args.args[-1].a for draw in (fill, border, text)] == [75, 115, 115]
  assert hud.draw_corner_badges(rect, alert=object()) == 0
  hud._status_timer_visible = True
  assert hud.draw_corner_badges(rect) == 0
  text.assert_called_once()


@pytest.mark.parametrize("egpu", [True, False])
@pytest.mark.parametrize("state,fill,outline,text", [
  ("active", (0, 200, 70, 118), (0, 200, 70, 118), (0, 0, 0, 128)),
  ("waiting", (0, 0, 0, 75), (255, 255, 255, 105), (255, 255, 255, 105)),
  ("no_map", (0, 0, 0, 75), (255, 165, 0, 115), (255, 165, 0, 115)),
])
def test_noo_follows_the_model_and_reserves_room_above_navigation(monkeypatch, egpu, state, fill, outline, text):
  ui = NS(started=True, sm={}, noo_badge=state, jetlink_badge=("jetSON", "running"), usbgpu_active=egpu,
          usbgpu_recovery_badge=None, usbgpu_compiled=True, usbgpu_loading=False, usbgpu_compile_pending=False,
          usbgpu_startup_failed=False)
  monkeypatch.setattr(hud_renderer, "ui_state", ui)
  monkeypatch.setattr(hud_renderer, "_navigation_status", lambda _: ("NAVI",))
  monkeypatch.setattr(hud_renderer, "measure_text_cached", lambda *_: NS(x=54, y=22))
  for func in ("draw_texture_ex", "draw_rectangle_rounded", "draw_rectangle_rounded_lines_ex", "draw_text_ex"):
    monkeypatch.setattr(rl, func, Mock())
  hud = hud_renderer.HudRenderer.__new__(hud_renderer.HudRenderer)
  hud._wayon_hud = NS(corner_badge_opacity=lambda: .5)
  hud._font_semi_bold = object()
  hud._navi_wordmark = hud._jetson_wordmark = NS(width=246, height=87)
  hud._status_timer_visible = False
  rect = rl.Rectangle(12, 4, 536, 240)
  assert hud.draw_corner_badges(rect) == 102
  nav, model, noo = (call.args[0] for call in rl.draw_rectangle_rounded.call_args_list)
  assert all((b.x, b.width, b.height) == pytest.approx((478.1, 64, 26)) for b in (nav, model, noo))
  assert all(call.args[3] == 1.9 for call in rl.draw_rectangle_rounded_lines_ex.call_args_list)
  for painter in (rl.draw_rectangle_rounded, rl.draw_rectangle_rounded_lines_ex):
    assert all(call.args[1] == 0.70 for call in painter.call_args_list)
  assert noo.y + noo.height + 7.8 == pytest.approx(model.y)
  assert model.y + model.height + 7.8 == pytest.approx(nav.y)
  assert rl.draw_text_ex.call_args.args[1] == "NOO"
  for draw, expected in ((rl.draw_rectangle_rounded, fill), (rl.draw_rectangle_rounded_lines_ex, outline), (rl.draw_text_ex, text)):
    c = draw.call_args.args[-1]
    assert (c.r, c.g, c.b, c.a) == expected
  assert hud.draw_corner_badges(rect, alert=object()) == 0
  hud._status_timer_visible = True
  assert hud.draw_corner_badges(rect) == 0
  assert rl.draw_rectangle_rounded.call_count == 3


@pytest.mark.parametrize("text", ["eGPU", "NOO", "eGPU REBOOT", "eGPU ERROR", "eGPU RETRY", "eGPU 다운로드"])
def test_corner_labels_center_each_line_in_the_same_box(monkeypatch, text):
  hud = hud_renderer.HudRenderer.__new__(hud_renderer.HudRenderer)
  hud._font_semi_bold = hud._font_display = object()
  def measure(font, value, size):
    return NS(x=len(value) * size * .65, y=size)
  monkeypatch.setattr(hud_renderer, "measure_text_cached", measure)
  for func in ("draw_rectangle_rounded", "draw_rectangle_rounded_lines_ex", "draw_text_ex"):
    monkeypatch.setattr(rl, func, Mock())
  bounds = hud._draw_corner_label(text, 528, 232, rl.WHITE, rl.BLACK, rl.WHITE)
  assert (bounds.x, bounds.y, bounds.width, bounds.height) == pytest.approx((464, 206, 64, 26))
  calls = rl.draw_text_ex.call_args_list
  assert [call.args[1] for call in calls] == text.split(" ", 1)
  for i, call in enumerate(calls):
    font, line, pos, size = call.args[:4]
    measured = measure(font, line, size)
    assert size == pytest.approx(20.9 if len(calls) == 1 else 12.35)
    assert measured.x <= bounds.width - 4
    assert pos.x + measured.x / 2 == pytest.approx(496)
    assert pos.y + measured.y / 2 == pytest.approx(206 + (i + .5) * 26 / len(calls))


@pytest.mark.parametrize("fps,mode,external", [(60, "wayon", True), (20, "wayon", False), (60, "clock", False), (60, "robot", True)])
def test_corner_badges_follow_right_blindspot_fade(monkeypatch, fps, mode, external):
  class Messages(dict):
    alive = valid = dict.fromkeys(("carState", "carrotMan", "carrotNavi"), True)
    recv_frame = {"carState": 10}

  cs = NS(leftBlindspot=True, rightBlindspot=False)
  sm = Messages(carState=cs, carrotMan=NS(vehicleNaviAvailable=True, remote=""), carrotNavi=NS(connected=external))
  ui = NS(started=True, started_frame=10, sm=sm, clock_ui=mode == "clock", robot_ui=mode == "robot",
          noo_badge=None, jetlink_badge=("jetSON", "ready"), usbgpu_active=False, usbgpu_recovery_badge=None)
  for module in (blind_spot_indicators, wayon_hud, hud_renderer):
    monkeypatch.setattr(module, "ui_state", ui)
  monkeypatch.setattr(blind_spot_indicators, "gui_app", NS(texture=Mock(), target_fps=fps))
  wayon = wayon_hud.WayonHud.__new__(wayon_hud.WayonHud)
  wayon._blind_spots = blind_spot_indicators.BlindSpotIndicators()
  wordmark = NS(width=246, height=87)
  hud = NS(_wayon_hud=wayon, _status_timer_visible=False, _jetson_wordmark=wordmark,
           _navi_wordmark=wordmark, _vnavi_wordmark=wordmark)
  rect = rl.Rectangle(0, 0, 536, 240)
  alphas = []
  for func in ("draw_rectangle_rounded", "draw_rectangle_rounded_lines_ex", "draw_texture_ex"):
    monkeypatch.setattr(rl, func, lambda *args: alphas.append(args[-1].a))

  def frame():
    alphas.clear()
    if mode == "wayon":
      wayon._blind_spots.update()
    height = hud_renderer.HudRenderer.draw_corner_badges(hud, rect)
    assert height == (68 if alphas else 0)
    if not alphas:
      return 0
    # Background, border and text fade together without changing the ready colour's lower alpha.
    assert alphas == pytest.approx([a * alphas[1] / 230 for a in (150, 230, 230, 150, 210, 210)], abs=1)
    return alphas[1]

  assert frame() == 230  # Left-only warning leaves this corner free.
  cs.rightBlindspot = True
  first = frame()
  assert 0 < first < 230
  cs.rightBlindspot = False
  assert first < frame() < 230
  cs.rightBlindspot = True
  outgoing = [frame() for _ in range(fps)]
  assert outgoing == sorted(outgoing, reverse=True) and outgoing[-1] == 0
  cs.rightBlindspot = False
  incoming = [frame() for _ in range(fps)]
  assert incoming == sorted(incoming) and incoming[0] == 0 and incoming[-1] == 230
  assert any(0 < a < 230 for a in incoming)
  cs.rightBlindspot = True
  assert frame() == pytest.approx(first, abs=1)  # The filter still has a sub-pixel tail after one second.
  ui.started_frame += 1
  assert frame() == 230


@pytest.mark.parametrize("valid,alive,frame,age,kind,distance,shown", [
  (True, True, 10, 0.1, "fork", 350, True), (True, True, 11, 0.1, "arrive", 0, True),
  (False, True, 10, 0, "turn", 10, False), (True, False, 10, 0, "turn", 10, False),
  (True, True, 9, 0, "turn", 10, False), (True, True, 10, 2, "turn", 10, False),
  (True, True, 10, -1, "turn", 10, False), (True, True, 10, 0, "invalid", 10, False),
  (True, True, 10, 0, "turn", float("nan"), False), (True, True, 10, 0, "turn", -1, False),
])
def test_guidance_tracks_the_published_maneuver(valid, alive, frame, age, kind, distance, shown):
  name = "navInstructionCarrot"
  msg = messaging.new_message(name)
  msg.navInstructionCarrot.maneuverType = kind
  msg.navInstructionCarrot.maneuverPrimaryText = "강남대로·남부순환로"
  msg.navInstructionCarrot.maneuverDistance = distance
  class Messages(dict):
    pass
  sm = Messages(navInstructionCarrot=msg.as_reader().navInstructionCarrot)
  sm.valid, sm.alive = {name: valid}, {name: alive}
  sm.recv_frame, sm.logMonoTime = {name: frame}, {name: int((100-age) * 1e9)}
  result = current_instruction(sm, 10, 100.)
  assert (result is not None) == shown
  if shown:
    assert result.maneuverPrimaryText == "강남대로·남부순환로"


def lane_messages(model):
  class Messages(dict):
    pass
  sm = Messages(carState=NS(canValid=True, rightBlindspot=False), modelV2=model)
  sm.valid, sm.alive = dict.fromkeys(sm, True), dict.fromkeys(sm, True)
  sm.recv_frame, sm.logMonoTime = dict.fromkeys(sm, 10), dict.fromkeys(sm, 100_000_000_000)
  return sm


@pytest.mark.parametrize("lane,count,sensor,confidence,text", [
  (2, 4, False, 100, "Lane 2 / 4"), (2, 0, False, 0, "Lane 2 / ?"),
  (2, 4, True, 65, "Est. lane 2 / 4"), (2, 4, True, 64, "Lane unknown"),
  (1, 1, True, 80, "Lane unknown"), (0, 0, False, 0, "Lane unknown"),
  (4, 3, False, 100, "Lane unknown"), (2, 15, False, 100, "Lane unknown"),
])
def test_lane_debug_uses_published_estimate(monkeypatch, lane, count, sensor, confidence, text):
  monkeypatch.setattr(navigation, "tr", lambda value: value)
  model = log.ModelDataV2.new_message()
  pos = model.meta.lanePosition
  pos.currentLane, pos.laneCount = lane, count
  pos.sensorEstimate, pos.confidencePercent = sensor, confidence
  with log.ModelDataV2.from_bytes(model.to_bytes()) as reader:
    assert navigation.lane_position_text(lane_messages(reader), 10, 100.) == text


@pytest.mark.parametrize("name", ["carState", "modelV2"])
def test_lane_debug_rejects_stale_or_invalid_inputs(monkeypatch, name):
  monkeypatch.setattr(navigation, "tr", lambda value: value)
  model = log.ModelDataV2.new_message()
  model.meta.lanePosition.currentLane = 1
  model.meta.lanePosition.laneCount = 3
  for field, value in (("recv_frame", 9), ("logMonoTime", 99_500_000_000), ("alive", False), ("valid", False)):
    sm = lane_messages(model)
    getattr(sm, field)[name] = value
    assert navigation.lane_position_text(sm, 10, 100.) == "Lane unknown"
  sm = lane_messages(model)
  sm["carState"].canValid = False
  assert navigation.lane_position_text(sm, 10, 100.) == "Lane unknown"


@pytest.mark.parametrize("gpu", [False, True])
@pytest.mark.parametrize("b1", [False, True])
def test_lane_debug_stays_clear_of_compact_warning(monkeypatch, gpu, b1):
  sm = lane_messages(log.ModelDataV2.new_message())
  ui = NS(sm=sm, started_frame=10, is_metric=True, show_lane_position=False, obd_ble_dongle=False,
          noo_badge=None, jetlink_badge=("jetSON", "running"), usbgpu_active=gpu, usbgpu_recovery_badge=None,
          usbgpu_startup_failed=False, usbgpu_compile_pending=False)
  instruction, draw, label = Mock(), Mock(), Mock()
  monkeypatch.setattr(navigation, "current_instruction", lambda *_: True)
  monkeypatch.setattr(navigation, "_draw_instruction", instruction)
  monkeypatch.setattr(navigation, "b1_status", lambda: b1)
  monkeypatch.setattr(navigation, "gui_label", label)
  monkeypatch.setattr(rl, "draw_rectangle_rounded", draw)
  rect = rl.Rectangle(0, 0, 536, 240)
  navigation.draw_navigation(rect, ui)
  instruction.assert_called_once()
  origin = (208, 84) if b1 else (308, 4)
  assert instruction.call_args.args[:2] == origin
  label.assert_not_called()
  if b1 and gpu:
    ui.usbgpu_compile_pending = True
    navigation.draw_navigation(rect, ui)
    assert instruction.call_args.args[:2] == origin
    ui.usbgpu_compile_pending = False
  ui.show_lane_position = True
  navigation.draw_navigation(rect, ui)
  x, y = instruction.call_args.args[:2]
  assert (x, y) == origin
  bounds = label.call_args.args[0]
  assert (bounds.x, bounds.y) == (x, y + 96)
  assert bounds.y + bounds.height <= rect.height
  assert (bounds.width, bounds.height) == (224, 34)
  if b1:
    assert bounds.x + bounds.width <= 436 - 4
  else:
    assert bounds.y + bounds.height <= 142 - 4
  label.reset_mock()
  instruction.reset_mock()
  sm["carState"].rightBlindspot = True
  navigation.draw_navigation(rect, ui)
  instruction.assert_called_once()
  label.assert_called_once()
  assert (label.call_args.args[0].x, label.call_args.args[0].y) == (x, y + 96)
  monkeypatch.setattr(navigation, "current_instruction", lambda *_: None)
  navigation.draw_navigation(rect, ui)
  assert label.call_args.args[0].y == y


@pytest.mark.parametrize("opacity", [0., .5, .99, 1.])
def test_obd_readings_clear_the_compact_warning_throughout_fade(monkeypatch, opacity):
  obd = NS(profile="other", tires=[], tiresMonoTime=0)
  monkeypatch.setattr(hud_renderer, "ui_state", NS(sm={"obdData": obd}, started=True, obd_ble_dongle=True))
  monkeypatch.setattr(hud_renderer, "obd_side_rows", lambda *_: [("40", "psi", "", "psi", None)] * 6)
  monkeypatch.setattr(hud_renderer, "measure_text_cached", lambda _, text, size: NS(x=10, y=size))
  draw = Mock()
  monkeypatch.setattr(hud_renderer, "draw_text_ui_style", draw)
  hud = NS(lane_position_visible=True, _wayon_hud=NS(corner_badge_opacity=lambda: opacity),
           _font_display=None, _side_labels_until=0)
  hud_renderer.HudRenderer.draw_obd_tires_side(hud, rl.Rectangle(0, 0, 536, 240), 0)
  last = draw.call_args_list[-2].args
  bottom = last[2] + last[3]
  assert bottom <= 138 if opacity < 1 else bottom > 138


class _ObdSm(dict):
  def __init__(self, alive, obd):
    super().__init__(obdData=obd)
    self.alive = {"obdData": alive}


def test_guidance_leaves_room_for_the_obd_column_above_the_badges(monkeypatch):
  obd = NS(profile="ev", tires=[], tiresMonoTime=0, battTempMax=float("nan"), packVoltage=742.4,
           packPower=float("nan"), availDischargePower=float("nan"), availChargePower=float("nan"))
  ui = NS(sm=_ObdSm(True, obd), started_frame=0, is_metric=True, show_lane_position=False,
          obd_ble_dongle=True, noo_badge=None, jetlink_badge=("jetSON", "running"), usbgpu_active=False, usbgpu_recovery_badge=None)
  inst = NS(maneuverType="turn", maneuverModifier="right", maneuverPrimaryText="강남대로", maneuverDistance=350)
  monkeypatch.setattr(navigation, "current_instruction", lambda *_: inst)
  monkeypatch.setattr(navigation, "b1_status", lambda: False)
  monkeypatch.setattr(navigation, "_draw_arrow", Mock())
  monkeypatch.setattr(navigation, "gui_app", Mock())
  monkeypatch.setattr(navigation, "measure_text_cached", lambda *_: NS(x=100))
  monkeypatch.setattr(navigation, "gui_label", Mock())
  draw = Mock()
  monkeypatch.setattr(rl, "draw_rectangle_rounded", draw)
  navigation.draw_navigation(rl.Rectangle(0, 0, 536, 240), ui)
  panel = draw.call_args.args[0]
  assert panel.x + panel.width < 536 - 87
  assert panel.y == 4
  assert draw.call_args.args[1] * panel.height / 2 == pytest.approx(18.4)


def test_guidance_and_lane_stay_right_when_obd_alive_without_side_rows(monkeypatch):
  obd = NS(profile="", tires=[], tiresMonoTime=0, battTempMax=float("nan"), packVoltage=float("nan"),
           packPower=float("nan"), availDischargePower=float("nan"), availChargePower=float("nan"))
  ui = NS(sm=_ObdSm(True, obd), started_frame=0, is_metric=True, show_lane_position=True,
          obd_ble_dongle=True, noo_badge=None, jetlink_badge=("jetSON", "running"), usbgpu_active=False, usbgpu_recovery_badge=None)
  inst = NS(maneuverType="turn", maneuverModifier="right", maneuverPrimaryText="강남대로", maneuverDistance=350)
  monkeypatch.setattr(navigation, "current_instruction", lambda *_: inst)
  monkeypatch.setattr(navigation, "lane_position_text", lambda *_: "현재 2 / 4차로")
  monkeypatch.setattr(navigation, "b1_status", lambda: False)
  monkeypatch.setattr(navigation, "_draw_arrow", Mock())
  monkeypatch.setattr(navigation, "gui_app", Mock())
  monkeypatch.setattr(navigation, "measure_text_cached", lambda *_: NS(x=100))
  monkeypatch.setattr(navigation, "gui_label", Mock())
  draw = Mock()
  monkeypatch.setattr(rl, "draw_rectangle_rounded", draw)
  rect = rl.Rectangle(0, 0, 536, 240)
  for ui.noo_badge in (None, "active", "waiting", "no_map"):
    for ui.show_lane_position in (False, True):
      draw.reset_mock()
      navigation.draw_navigation(rect, ui)
      panels = [call.args[0] for call in draw.call_args_list]
      assert [p.y for p in panels] == ([4, 100] if ui.show_lane_position else [4])
      assert all(p.x + p.width == rect.width - 4 for p in panels)


@pytest.mark.parametrize("meters,metric,caption,expected", [
  (30, True, "좌회전", [("30", 54), ("m", 36), ("좌회전", 28)]),
  (350, True, "강남대로", [("350", 53), ("m", 35), ("강남대로", 28)]),
  (299.9, False, "가" * 30, [("1000", 36), ("ft", 24), ("가" * 30, 17)]),
])
def test_guidance_scales_distance_and_unit_together(monkeypatch, meters, metric, caption, expected):
  monkeypatch.setattr(navigation, "measure_text_cached", lambda _, text, size: NS(x=len(text) * 0.75 * size))
  labels = navigation._instruction_labels(308, 4, None, distance_text(meters, metric), caption)
  assert [(text, size) for _, text, size, _ in labels] == expected
  (number, digits, size, _), (unit, suffix, unit_size, _), (description, _, _, _) = labels
  assert unit.x == pytest.approx(number.x + len(digits) * 0.75 * size + 6)
  assert unit.y + 0.34 * unit_size == pytest.approx(number.y + 0.34 * size)
  assert unit.x + len(suffix) * 0.75 * unit_size <= 532 - 14
  assert number.x == 308 + 14 + 44 and number.y + number.height / 2 == 4 + 29
  assert description.x == 308 + 14 and description.x + description.width == 532 - 14
  assert description.y + description.height / 2 == 4 + 70


@pytest.mark.parametrize("kind,modifier", [("turn", "left"), ("turn", "right"), ("turn", "uturn"), ("turn", "straight"),
                                           ("notification", "sharp right"), ("turn", "sharp right"), ("fork", ""),
                                           ("notification", "slight left")])
def test_guidance_arrow_stays_inside_the_top_row(monkeypatch, kind, modifier):
  lines = Mock()
  monkeypatch.setattr(rl, "draw_line_ex", lines)
  monkeypatch.setattr(rl, "draw_poly", Mock())
  navigation._draw_arrow(32, 30, kind, modifier)
  assert lines.called
  if modifier == "sharp right":
    a, b = lines.call_args_list[3].args[:2]
    assert b.x > a.x and (b.y - a.y) / (b.x - a.x) == pytest.approx(0.58, abs=0.05)
  if modifier == "slight left":
    a, b = lines.call_args_list[2].args[:2]
    assert b.x < a.x and b.y < a.y and (b.y - a.y) / (b.x - a.x) == pytest.approx(0.58, abs=0.05)
  for call in lines.call_args_list:
    start, end, thickness, _ = call.args
    assert thickness == 7
    for point in (start, end):
      assert 10 + thickness / 2 <= point.x <= 50 - thickness / 2
      assert 7 + thickness / 2 <= point.y <= 52 - thickness / 2


@pytest.mark.parametrize("meters,metric,text", [(350, True, "350 m"), (1200, True, "1.2 km"),
                                              (100, False, "350 ft"), (1609, False, "1.0 mi")])
def test_distance_units(meters, metric, text):
  assert distance_text(meters, metric) == text


@pytest.mark.parametrize("alerts,trip,index", [(False, False, 1), (False, True, 2), (True, False, 0), (True, True, 0)])
def test_home_selection_preserves_alerts_and_trip_summary(alerts, trip, index):
  obj = object.__new__(MiciMainLayout)
  pages = [NS(is_visible=True, active_alerts=lambda: alerts), NS(is_visible=True, title="info"), NS(is_visible=True, title="trip")]
  obj._alerts_layout, obj._info_layout, obj._home_layout = pages
  obj._trip = NS(visible=lambda _: trip)
  obj._rect = rl.Rectangle(0, 0, 536, 240)
  obj._scroller = Mock(items=pages)
  obj._sync_offroad_scroll()
  obj._scroller.scroll_panel.set_offset.assert_called_once_with(-536 * index)
