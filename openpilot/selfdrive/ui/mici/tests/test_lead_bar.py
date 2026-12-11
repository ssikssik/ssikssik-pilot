import importlib
from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.selfdrive.ui.mici.tests.test_vision_renderer import mici_modules as mici_modules
from openpilot.selfdrive.ui.tests.test_carrot_model_renderer_lane_visibility import model_renderer_module as model_renderer_module


@pytest.fixture
def bar_module(monkeypatch):
  module = importlib.import_module('openpilot.selfdrive.ui.mici.onroad.lead_bar')
  calls = []
  raylib = SimpleNamespace(Rectangle=lambda x, y, w, h: (x, y, w, h), Color=lambda *rgba: rgba,
                          draw_rectangle_rounded=lambda *args: calls.append(args))
  monkeypatch.setattr(module, 'rl', raylib)
  return module, calls


@pytest.mark.parametrize('radar,color', [(True, (32, 216, 106)), (False, (80, 190, 255))])
@pytest.mark.parametrize('width,expected_width', [(2, 24), (64, 64), (400, 140)])
def test_colors_geometry_and_bounded_width(bar_module, radar, color, width, expected_width):
  module, calls = bar_module
  bar = module.LeadBar()
  target = module.LeadBarTarget(268, 140, width, radar)
  bar.draw(target, 0.0)
  assert not calls
  bar.draw(target, 0.18)
  assert calls == [((267 - expected_width / 2, 139, expected_width + 2, 5), 1.0, 6, (0, 0, 0, 160)),
                   ((268 - expected_width / 2, 140, expected_width, 3), 1.0, 6, (*color, 255))]


@pytest.mark.parametrize('fps', [20, 30, 60])
def test_fade_uses_elapsed_time_not_frame_count(bar_module, fps):
  module, calls = bar_module
  bar = module.LeadBar()
  target = module.LeadBarTarget(268, 140, 64, True)
  for frame in range(fps + 1):
    bar.draw(target, frame / fps)
    assert bar.alpha == pytest.approx(min(1, frame / fps / 0.18))
  for frame in range(1, fps + 1):
    bar.draw(None, 1 + frame / fps)
    assert bar.alpha == pytest.approx(max(0, 1 - frame / fps / 0.2))
  assert bar._target is None and bar._geometry is None
  count = len(calls)
  bar.draw(None, 2.05)
  assert len(calls) == count


def test_dropout_reappearance_reverses_fade_and_source_changes_color(bar_module):
  module, calls = bar_module
  bar = module.LeadBar()
  radar = module.LeadBarTarget(200, 120, 60, True, 2)
  vision = module.LeadBarTarget(200, 120, 60, False)
  bar.draw(radar, 0)
  bar.draw(radar, 0.18)
  bar.draw(None, 0.28)
  assert bar.alpha == pytest.approx(0.5)
  bar.draw(vision, 0.37)
  assert bar.alpha == pytest.approx(1)
  assert calls[-1][-1] == (*bar.VISION_COLOR, 255)
  bar.draw(None, 0.47)
  assert calls[-1][-1][:3] == bar.VISION_COLOR
  assert calls[-1][-1][3] == pytest.approx(127.5, abs=0.5)
  bar.draw(None, 0.57)
  assert bar.alpha == 0 and bar._target is None


def test_new_radar_track_never_slides_old_marker_to_new_car(bar_module):
  module, _ = bar_module
  bar = module.LeadBar()
  old = module.LeadBarTarget(160, 120, 60, True, 2)
  new = module.LeadBarTarget(360, 160, 100, True, 3)
  bar.draw(old, 0)
  bar.draw(old, 0.18)
  bar.draw(new, 0.23)
  assert bar.alpha == 0
  assert bar._geometry == (360, 160, 100)
  bar.draw(new, 0.32)
  assert bar.alpha == pytest.approx(0.5)


def test_same_target_position_is_smoothed_only_in_display(bar_module):
  module, _ = bar_module
  bar = module.LeadBar()
  old = module.LeadBarTarget(160, 120, 60, True, 2)
  new = module.LeadBarTarget(180, 130, 80, True, 2)
  bar.draw(old, 0)
  bar.draw(old, 0.18)
  bar.draw(new, 0.23)
  x, y, width = bar._geometry
  assert 160 < x < 180 and 120 < y < 130 and 60 < width < 80
  assert (new.x, new.y, new.width) == (180, 130, 80)


@pytest.mark.parametrize('now', [-1, 1, float('nan'), float('inf')])
def test_clock_discontinuity_clears_display_memory(bar_module, now):
  module, calls = bar_module
  bar = module.LeadBar()
  target = module.LeadBarTarget(268, 140, 64, True)
  bar.draw(target, 0)
  bar.draw(target, 0.18)
  calls.clear()
  bar.draw(None, now)
  assert bar.alpha == 0 and not calls
  assert bar._geometry is None


@pytest.mark.parametrize('x,y,width', [(float('nan'), 1, 60), (1, float('inf'), 60), (1, 1, float('nan')), (1, 1, 0), (1, 1, -2)])
def test_invalid_geometry_fades_out_instead_of_inventing_a_position(bar_module, x, y, width):
  module, _ = bar_module
  bar = module.LeadBar()
  target = module.LeadBarTarget(268, 140, 64, True)
  bar.draw(target, 0)
  bar.draw(target, 0.18)
  bar.draw(module.LeadBarTarget(x, y, width, False), 0.28)
  assert bar.alpha == pytest.approx(0.5)
  assert bar._geometry == (268, 140, 64)
  bar.draw(None, 0.38)
  assert bar.alpha == 0


@pytest.fixture
def lead_renderer(mici_modules, monkeypatch):
  module, _ = mici_modules
  renderer = object.__new__(module.ModelRenderer)
  calls = []
  bar = SimpleNamespace(draw=lambda *args: calls.append(args), reset=lambda: None)
  renderer._lead_bar = bar
  renderer._lead_bar_context = None
  renderer._longitudinal_control = True
  renderer._model_frame = 20
  renderer._path = module.ModelPoints(raw_points=np.array([[0, 0, 0], [20, 0, 0], [50, 0, 0]], dtype=np.float32))
  renderer._path_offset_z = 1.22
  renderer._clip_region = module.rl.Rectangle(0, 0, 536, 240)
  renderer._map_to_screen = lambda _x, y, _z: (268 - y * 20, 140)
  renderer._get_path_length_idx = lambda *_args: 1
  lead = SimpleNamespace(status=True, dRel=20, yRel=0, radar=True, radarTrackId=2)

  class SM(dict):
    pass

  sm = SM(radarState=SimpleNamespace(leadOne=lead), modelV2=None, liveCalibration=None)
  sm.valid = dict.fromkeys(sm, True)
  sm.alive = dict.fromkeys(sm, True)
  sm.recv_frame = dict.fromkeys(sm, 20)
  sm.recv_time = dict.fromkeys(sm, 99.95)
  state = SimpleNamespace(started_frame=10, started=True, new_ui=True, show_radar_info=0, lat_active=False, sm=sm)
  monkeypatch.setattr(module, 'ui_state', state)
  monkeypatch.setattr(module.time, 'monotonic', lambda: 100.0)
  return module, renderer, state, lead, calls


@pytest.mark.parametrize('show_radar_info', [0, 1, 2, 3])
@pytest.mark.parametrize('radar,track_id', [(False, 0), (True, 0), (True, 1), (True, 25)])
def test_lead_bar_projects_at_vehicle_base_independent_of_debug_info(lead_renderer, show_radar_info, radar, track_id):
  module, renderer, state, lead, calls = lead_renderer
  state.show_radar_info = show_radar_info
  lead.radar, lead.radarTrackId = radar, track_id
  renderer._draw_lead_bar(module.rl.Rectangle(0, 0, 536, 240))
  assert len(calls) == 1
  target, now = calls[0]
  assert (target.x, target.y, target.radar, target.track_id, now) == (268, 140, radar, track_id, 100)
  assert target.width == pytest.approx(38.4)


@pytest.mark.parametrize('service', ['radarState', 'modelV2', 'liveCalibration'])
@pytest.mark.parametrize('field,value', [('valid', False), ('alive', False), ('recv_frame', 0), ('recv_frame', 9)])
def test_invalid_or_previous_session_input_has_no_target(lead_renderer, service, field, value):
  module, renderer, state, _, calls = lead_renderer
  getattr(state.sm, field)[service] = value
  renderer._draw_lead_bar(module.rl.Rectangle(0, 0, 536, 240))
  assert calls == [(None, 100.0)]


@pytest.mark.parametrize('service', ['radarState', 'modelV2'])
@pytest.mark.parametrize('timestamp', [99.64, 100.01, float('nan')])
def test_stale_or_future_input_fades_out(lead_renderer, service, timestamp):
  module, renderer, state, _, calls = lead_renderer
  state.sm.recv_time[service] = timestamp
  renderer._draw_lead_bar(module.rl.Rectangle(0, 0, 536, 240))
  assert calls == [(None, 100.0)]


@pytest.mark.parametrize('field,value', [('status', False), ('dRel', 0), ('dRel', -1), ('dRel', float('nan')), ('yRel', float('nan'))])
def test_missing_or_invalid_lead_has_no_target(lead_renderer, field, value):
  module, renderer, _, lead, calls = lead_renderer
  setattr(lead, field, value)
  renderer._draw_lead_bar(module.rl.Rectangle(0, 0, 536, 240))
  assert calls == [(None, 100.0)]


@pytest.mark.parametrize('point', [None, (-1, 100), (537, 100), (268, -1), (268, 238)])
def test_offscreen_target_is_not_clamped_to_edge(lead_renderer, point):
  module, renderer, _, _, calls = lead_renderer
  renderer._map_to_screen = lambda *_args: point
  renderer._draw_lead_bar(module.rl.Rectangle(0, 0, 536, 240))
  assert calls == [(None, 100.0)]


@pytest.mark.parametrize('change', ['offroad', 'session', 'legacy', 'viewport', 'no_longitudinal'])
def test_context_change_clears_old_bar(lead_renderer, change):
  module, renderer, state, _, calls = lead_renderer
  rect = module.rl.Rectangle(0, 0, 536, 240)
  renderer._draw_lead_bar(rect)
  resets = []
  renderer._lead_bar.reset = lambda: resets.append(True)
  if change == 'offroad':
    state.started = False
  elif change == 'session':
    state.started_frame = 30
  elif change == 'legacy':
    state.new_ui = False
  elif change == 'viewport':
    rect = module.rl.Rectangle(0, 0, 476, 240)
  else:
    renderer._longitudinal_control = False
  calls.clear()
  renderer._draw_lead_bar(rect)
  assert resets
  if change in ('offroad', 'legacy', 'no_longitudinal'):
    assert not calls
  elif change == 'session':
    assert calls == [(None, 100.0)]


def test_bar_is_drawn_each_frame_outside_cached_road_layer(lead_renderer):
  module, renderer, _, _, calls = lead_renderer
  overlay_calls = []
  renderer._overlay_state = None
  renderer._overlay = SimpleNamespace(draw=lambda *args, **kwargs: overlay_calls.append(args))
  rect = module.rl.Rectangle(0, 0, 536, 240)
  for _ in range(4):
    renderer._render(rect)
  assert len(overlay_calls) == len(calls) == 4


@pytest.mark.parametrize('new_ui', [False, True])
def test_rectangle_remains_only_in_legacy_layout(lead_renderer, new_ui):
  module, renderer, state, _, _ = lead_renderer
  state.new_ui = new_ui
  state.status = module.UIStatus.DISENGAGED
  state.sm.recv_frame['carParams'] = 20
  state.sm['carOutput'] = SimpleNamespace(actuatorsOutput=SimpleNamespace(torque=0))
  state.sm['selfdriveState'] = SimpleNamespace(experimentalMode=False)
  state.sm['liveCalibration'] = SimpleNamespace(height=[1.22])
  state.sm['carState'] = None
  state.sm.valid['carState'] = False
  renderer._params_frame = 20
  renderer._radar_frame = 19
  renderer._transform_dirty = False
  renderer._torque_filter = None
  renderer._display_clock = SimpleNamespace(tick=lambda: None, update_filter=lambda *_args: None)
  updates, draws = [], []
  renderer._update_model = lambda *_args: None
  renderer._update_leads_carrot = lambda *_args: updates.append(True)
  renderer._draw_lead_indicator = lambda: draws.append(True)
  renderer._draw_blindspots = lambda *_args: None
  renderer._draw_lane_lines = lambda: None
  renderer._paint(module.rl.Rectangle(0, 0, 536, 240))
  assert len(updates) == len(draws) == (0 if new_ui else 1)


def test_toggling_legacy_requests_lead_reprojection(lead_renderer):
  module, renderer, state, _, _ = lead_renderer
  rect = module.rl.Rectangle(0, 0, 536, 240)
  renderer._draw_lead_bar(rect)
  state.new_ui = False
  renderer._transform_dirty = False
  renderer._overlay_state = None
  renderer._overlay = SimpleNamespace(draw=lambda *_args, **_kwargs: None)
  renderer._render(rect)
  assert renderer._transform_dirty


@pytest.mark.parametrize('distance,lateral', [(10, 0), (20, -1), (20, 1), (50, 0), (90, 0)])
def test_actual_projection_anchors_bar_to_original_rectangle_bottom(lead_renderer, distance, lateral):
  module, renderer, state, lead, calls = lead_renderer
  lead.dRel, lead.yRel = distance, lateral
  renderer._car_space_transform = np.array([[268, -400, 0], [100, 0, 400], [1, 0, 0]], dtype=np.float32)
  renderer._map_to_screen = module.ModelRenderer._map_to_screen.__get__(renderer)
  renderer._get_path_length_idx = module.ModelRenderer._get_path_length_idx
  renderer._rect = module.rl.Rectangle(0, 0, 536, 240)
  renderer._lead_pt_filt = [None, None]
  renderer._update_leads_carrot(state.sm['radarState'], renderer._path.raw_points[:, 0])
  old_rect = renderer._lead_vehicles[0].rect
  renderer._draw_lead_bar(renderer._rect)
  target, _ = calls[-1]
  assert target is not None
  assert target.x == pytest.approx((old_rect[2][0] + old_rect[3][0]) / 2)
  assert target.y == pytest.approx(old_rect[2][1])
  assert target.width == pytest.approx(400 * 2.4 / distance * 0.8)


@pytest.mark.parametrize('fingerprint,radar,shifted', [
  ('CHEVROLET_TRAVERSE', True, True), ('CHEVROLET_TRAVERSE', False, False),
  ('CHEVROLET_TRAILBLAZER', True, False), (None, True, False),
])
def test_traverse_radar_lead_bar_is_drawn_in_the_camera_frame(lead_renderer, fingerprint, radar, shifted):
  """Display only: the Traverse radar lead's yRel gets 0.29 + 0.0064 * dRel to the left; radarState is untouched."""
  module, renderer, state, lead, calls = lead_renderer
  if fingerprint is not None:
    state.CP = SimpleNamespace(carFingerprint=fingerprint)
  lead.radar = radar
  renderer._draw_lead_bar(module.rl.Rectangle(0, 0, 536, 240))
  target, _ = calls[0]
  shift = 0.29 + 0.0064 * 20 if shifted else 0.0
  # Fixture projection: x = 268 - y * 20 with y = -yRel, so a left move of `shift` adds shift * 20.
  assert target.x == pytest.approx(268 + shift * 20)
  assert target.radar == radar and lead.yRel == 0
  assert target.width == pytest.approx(38.4)


def test_lead_bar_alignment_follows_a_car_params_change(lead_renderer):
  module, renderer, state, lead, calls = lead_renderer
  rect = module.rl.Rectangle(0, 0, 536, 240)
  state.CP = SimpleNamespace(carFingerprint='CHEVROLET_TRAILBLAZER')
  renderer._draw_lead_bar(rect)
  state.CP = SimpleNamespace(carFingerprint='CHEVROLET_TRAVERSE')
  renderer._draw_lead_bar(rect)
  assert calls[0][0].x == pytest.approx(268)
  assert calls[1][0].x == pytest.approx(268 + (0.29 + 0.0064 * 20) * 20)


# NewUiLeadInfo: relative speed and distance at the lead's top-right

@pytest.fixture
def info_bar(monkeypatch):
  module = importlib.import_module('openpilot.selfdrive.ui.mici.onroad.lead_bar')
  calls, texts = [], []
  raylib = SimpleNamespace(Rectangle=lambda x, y, w, h: (x, y, w, h), Color=lambda *rgba: rgba,
                           Vector2=lambda x, y: (x, y),
                           draw_rectangle_rounded=lambda *args: calls.append(args),
                           draw_text_ex=lambda _font, text, pos, size, _spacing, color: texts.append((text, pos, size, color)))
  monkeypatch.setattr(module, 'rl', raylib)
  monkeypatch.setattr(module, 'measure_text_cached', lambda _font, text, size: SimpleNamespace(x=len(text) * size * 0.5, y=size))
  monkeypatch.setattr(module, '_label_font', lambda: 'font')
  return module, calls, texts


@pytest.mark.parametrize('kph,expected', [(0, (235, 238, 240)), (1, (235, 238, 240)), (-1, (235, 238, 240)),
                                          (20, (40, 255, 110)), (40, (40, 255, 110)),
                                          (-10.5, (255, 175, 60)), (-20, (255, 55, 55)), (-60, (255, 55, 55)),
                                          (float('nan'), (235, 238, 240))])
def test_info_color_scale(kph, expected):
  module = importlib.import_module('openpilot.selfdrive.ui.mici.onroad.lead_bar')
  assert module.lead_info_color(kph) == expected


def test_info_green_brightens_and_red_deepens_with_the_gap():
  module = importlib.import_module('openpilot.selfdrive.ui.mici.onroad.lead_bar')
  greens = [module.lead_info_color(k)[1] - module.lead_info_color(k)[0] for k in (2, 6, 10, 15, 20)]
  reds = [module.lead_info_color(k)[0] - module.lead_info_color(k)[1] for k in (-2, -6, -10, -15, -20)]
  assert greens == sorted(greens) and greens[0] < greens[-1]
  assert reds == sorted(reds) and reds[0] < reds[-1]


@pytest.mark.parametrize('d_rel,v_rel,metric,expected', [
  (35.4, 12 / 3.6, True, ('+12 km/h', '35 m')),
  (8.44, -5 / 3.6, True, ('-5 km/h', '8.4 m')),
  (20.0, 0.1, True, ('0 km/h', '20 m')),
  (30.0, 10 / 2.2369363, False, ('+10 mph', '98 ft')),
])
def test_info_text(d_rel, v_rel, metric, expected):
  module = importlib.import_module('openpilot.selfdrive.ui.mici.onroad.lead_bar')
  info = module.LeadInfo(d_rel, v_rel, metric)
  assert module.lead_info_text(info, v_rel) == expected


def test_info_is_drawn_at_the_top_right_and_fades_with_the_bar(info_bar):
  module, calls, texts = info_bar
  bar = module.LeadBar()
  target = module.LeadBarTarget(268, 140, 64, True, 2, module.LeadInfo(35.0, -20 / 3.6), (0, 0, 536, 240))
  bar.draw(target, 0.0)
  bar.draw(target, 0.18)
  speed, distance = texts[-2:]
  assert (speed[0], distance[0]) == ('-20 km/h', '35 m')
  assert speed[3] == (255, 55, 55, 255)
  assert distance[3] == (235, 238, 240, 235)
  car_width = 64 / 0.8
  assert speed[1][0] > 268 + car_width / 2  # right of the car
  assert speed[1][1] < 140 - car_width * 0.3  # above the bar, near the roof
  texts.clear()
  bar.draw(None, 0.28)  # half faded: the label fades with the bar, keeping its last values
  assert texts[0][0] == '-20 km/h' and texts[0][3][3] == pytest.approx(127.5, abs=0.5)


def test_info_stays_inside_the_screen(info_bar):
  module, calls, texts = info_bar
  bar = module.LeadBar()
  target = module.LeadBarTarget(520, 30, 120, True, 2, module.LeadInfo(5.0, 1.0), (0, 0, 536, 240))
  bar.draw(target, 0.0)
  bar.draw(target, 0.18)
  box = calls[-1][0]
  assert box[0] >= 0 and box[0] + box[2] <= 536 and box[1] >= 0 and box[1] + box[3] <= 240


def test_info_moves_to_the_top_left_at_the_right_edge(info_bar):
  module, calls, _ = info_bar
  bar = module.LeadBar()
  target = module.LeadBarTarget(500, 130, 56, True, 2, module.LeadInfo(14.0, -1.0), (0, 0, 536, 240))
  bar.draw(target, 0.0)
  bar.draw(target, 0.18)
  box = calls[-1][0]
  assert box[0] + box[2] <= 500 - 56 / 0.8 / 2  # left of the car, not over it


def test_info_speed_is_smoothed_and_reset_for_a_new_car(info_bar):
  module, _, texts = info_bar
  bar = module.LeadBar()
  first = module.LeadBarTarget(268, 140, 64, True, 2, module.LeadInfo(30.0, 0.0))
  bar.draw(first, 0.0)
  bar.draw(first, 0.05)
  jump = module.LeadBarTarget(268, 140, 64, True, 2, module.LeadInfo(30.0, 20 / 3.6))
  bar.draw(jump, 0.10)
  assert 0 < bar._v_rel_shown < 20 / 3.6 * 0.3  # one 50 ms frame of a 0.3 s filter
  other = module.LeadBarTarget(300, 150, 64, True, 3, module.LeadInfo(25.0, 20 / 3.6))
  bar.draw(other, 0.15)  # a different radar car starts from its own value, not the old car's
  bar.draw(other, 0.20)
  assert bar._v_rel_shown == pytest.approx(20 / 3.6)


def test_no_info_draws_the_bar_only(info_bar):
  module, calls, texts = info_bar
  bar = module.LeadBar()
  target = module.LeadBarTarget(268, 140, 64, True, 2)
  bar.draw(target, 0.0)
  bar.draw(target, 0.18)
  assert len(calls) == 2 and texts == []


@pytest.mark.parametrize('enabled', [True, False])
def test_renderer_passes_the_lead_info_only_with_the_toggle(lead_renderer, enabled):
  module, renderer, state, lead, calls = lead_renderer
  state.lead_info, state.is_metric = enabled, True
  lead.vRel = -3.0
  renderer._draw_lead_bar(module.rl.Rectangle(0, 0, 536, 240))
  target, _ = calls[0]
  if enabled:
    assert (target.info.d_rel, target.info.v_rel, target.info.metric) == (20, -3.0, True)
    assert target.bounds == (0, 0, 536, 240)
  else:
    assert target.info is None


def test_shared_speed_filter_smooths_and_restarts():
  module = importlib.import_module('openpilot.selfdrive.ui.lead_info')
  f = module.RelSpeedFilter()
  assert f.update(0.0, 2, 0.0) == 0.0
  assert 0 < f.update(5.0, 2, 0.05) < 5.0 * 0.3
  assert f.update(5.0, 3, 0.10) == 5.0  # a different radar car
  assert f.update(-4.0, 3, 0.70) == -4.0  # a gap longer than 0.5 s
  assert f.update(float('nan'), 3, 0.75) is None and f.value is None
