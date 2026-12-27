import pytest

from openpilot.cereal import log
from openpilot.selfdrive.ssikssik.ssikssik_functions import (
  SsikssikPlanner,
  DrivingMode,
  DrivingModeDetector,
  get_driving_mode_comfort_brake_factor,
  get_mode_lead_response,
)
from openpilot.selfdrive.ssikssik.t_follow import (
  get_t_follow_mode_factor, get_t_follow_mode_max, get_speed_t_follow_factor, ramp_t_follow,
)


DT_MDL = 0.05


def _apply_for_seconds(current: float, target: float, seconds: float, decel_extra: float = 0.0) -> float:
  for _ in range(round(seconds / DT_MDL)):
    current = ramp_t_follow(target, current, decel_extra, DT_MDL)
  return current


@pytest.mark.parametrize("preset, step, expected", [
  (0, 10, (110, 121, 132, 143)),
  (1, 15, (132, 152, 172, 191)),
  (-2, 50, (55, 83, 110, 138)),
  (-1, 10, (77, 85, 92, 100)),
  (-2, 10, (55, 61, 66, 72)),
  (0, True, (110, 120, 140, 160)),
  (0, 51, (110, 120, 140, 160)),
  (0, 0, (110, 120, 140, 160)),
])
def test_single_gap_step(monkeypatch, preset, step, expected):
  from openpilot.selfdrive.ssikssik import ssikssik_functions
  values = {"TFollowPreset": preset, "TFollowStep": step, "MyDrivingMode": DrivingMode.Normal.value}

  class Params:
    def get(self, key, return_default=False):
      return values.get(key)

    def get_int(self, key):
      return values.get(key, 0)

  monkeypatch.setattr(ssikssik_functions, "Params", Params)
  planner = SsikssikPlanner(object(), object(), object())
  values.clear()
  assert planner.gap_times_cs == expected
  for level, cs in enumerate(expected):
    assert planner._get_base_t_follow(level, 20.) == pytest.approx(cs / 100)
    planner._tf_base_last = 4.
    assert planner.get_T_FOLLOW(level, v_ego=20.) == pytest.approx(cs / 100)


def test_gap_one_to_four_is_felt_within_two_seconds():
  assert _apply_for_seconds(1.1, 1.6, 1.7) == pytest.approx(1.6)


def test_gap_increase_is_faster_while_already_decelerating():
  assert _apply_for_seconds(1.1, 1.6, 0.85, decel_extra=0.03) == pytest.approx(1.6)


def test_gap_reduction_remains_immediate():
  assert ramp_t_follow(1.1, 1.6, 0.0, DT_MDL) == pytest.approx(1.1)


@pytest.mark.parametrize("lane_change", [True, False])
def test_gap_stays_at_baseline_without_dynamic_jerk_adjustment(lane_change):
  planner = _speed_tf_planner(0, 1.2)
  planner.speedTFFactor = 10
  planner.myTFollowFactor = 1.0
  planner.lane_change_active = lane_change
  for _ in range(100):
    assert planner.get_T_FOLLOW(v_ego=15., a_ego=0.) == pytest.approx(1.2)
    assert planner.t_follow_last == pytest.approx(1.2)


@pytest.mark.parametrize("boost", [5, 20, 50, 100])
def test_decel_boost_is_added_once_even_in_sustained_braking(boost):
  planner = _speed_tf_planner(0, 1.2)
  planner.speedTFFactor = 10
  planner.myTFollowFactor = 1.
  planner.tFollowDecelBoost = boost / 100.
  values = [planner.get_T_FOLLOW(v_ego=15., a_ego=-1.) for _ in range(200)]
  assert max(values) == pytest.approx(1.2 + .25 * boost / 100.)
  assert planner._tf_decel_base == pytest.approx(1.2)


def test_boost_release_does_not_drop_target_gap_in_one_cycle():
  planner = _speed_tf_planner(0, 1.2)
  planner.speedTFFactor = 10
  planner.myTFollowFactor = 1.
  planner.tFollowDecelBoost = 1.
  for _ in range(100):
    before = planner.get_T_FOLLOW(v_ego=15., a_ego=-1.)
  assert before == pytest.approx(1.45)
  after = planner.get_T_FOLLOW(v_ego=15., a_ego=0.)
  assert after == pytest.approx(before - .005)
  for _ in range(100):
    after = planner.get_T_FOLLOW(v_ego=15., a_ego=0.)
  assert after == pytest.approx(1.2)


def test_increased_braking_margin_is_not_delayed_by_release_filter():
  planner = _speed_tf_planner(0, 1.2)
  planner.tFollowDecelBoost = 1.
  planner._apply_decel_hold_and_boost_t_follow(1.2, -0.3)
  assert planner._apply_decel_hold_and_boost_t_follow(1.2, -2.5) == pytest.approx(1.7)


@pytest.mark.parametrize(
  ("comfort_factor", "t_follow_factor"),
  (
    (0.9, 1.1),
    (0.8, 1.2),
    (1.0, 1.0),
  ),
)
def test_comfort_mode_reduction_increases_t_follow(comfort_factor, t_follow_factor):
  assert get_t_follow_mode_factor(comfort_factor) == pytest.approx(t_follow_factor)


def test_safe_mode_increase_is_not_clipped_at_the_configured_normal_max():
  assert get_t_follow_mode_max(1.6, 1.2, 0.0) == pytest.approx(1.92)


def test_mode_and_deceleration_margin_do_not_clip_the_speed_scaled_target():
  assert get_t_follow_mode_max(1.8, 1.2, 0.1) == pytest.approx(2.26)


def test_safe_comfort_brake_uses_a_modest_reduction_only():
  assert get_driving_mode_comfort_brake_factor(DrivingMode.Safe) == pytest.approx(0.9)
  assert get_driving_mode_comfort_brake_factor(DrivingMode.Eco) == pytest.approx(1.0)
  assert get_driving_mode_comfort_brake_factor(DrivingMode.Normal) == pytest.approx(1.0)
  assert get_driving_mode_comfort_brake_factor(DrivingMode.High) == pytest.approx(1.0)


@pytest.mark.parametrize(
  ("auto_mode", "congested", "expected"),
  (
    (1, False, DrivingMode.Normal),
    (1, True, DrivingMode.Safe),
    (2, False, DrivingMode.Eco),
    (2, True, DrivingMode.Safe),
  ),
)
def test_automatic_driving_mode_mapping(auto_mode, congested, expected):
  detector = DrivingModeDetector()
  detector.congested = congested
  assert detector.get_mode(auto_mode) == expected


def test_safe_t_follow_does_not_compound_during_repeated_deceleration():
  planner = SsikssikPlanner.__new__(SsikssikPlanner)
  planner.speedTFFactor = 10
  planner.tFollowDecelBoost = 0.0
  planner.leadAccelResponse = 0
  planner.myDrivingMode = DrivingMode.Safe
  planner.myTFollowFactor = 1.2
  planner._tf_decel_extra = 0.0
  planner._tf_applied = 1.44
  planner._tf_decel_base = 1.44
  planner._tf_mode_factor = None
  planner._tf_base_last = 1.44
  planner.t_follow_last = 1.44

  values = [
    planner.get_T_FOLLOW(log.LongitudinalPersonality.standard, v_ego=10.0, a_ego=-1.0)
    for _ in range(100)
  ]
  assert values == pytest.approx([1.44] * 100)


def _speed_tf_planner(lead_accel_response: int, applied_t_follow: float) -> SsikssikPlanner:
  planner = SsikssikPlanner.__new__(SsikssikPlanner)
  planner.speedTFFactor = 10
  planner.tFollowDecelBoost = 0.0
  planner.leadAccelResponse = lead_accel_response
  planner.myDrivingMode = DrivingMode.Safe
  planner.myTFollowFactor = 1.2
  planner._tf_decel_extra = 0.0
  planner._tf_applied = applied_t_follow
  planner._tf_decel_base = applied_t_follow
  planner._tf_mode_factor = None
  planner._tf_base_last = applied_t_follow
  planner.t_follow_last = applied_t_follow
  return planner


@pytest.mark.parametrize("preset, expected", [
  (-2, (0.55, 0.60, 0.70, 0.80)),
  (-1, (0.77, 0.84, 0.98, 1.12)),
  (0, (1.10, 1.20, 1.40, 1.60)),
  (1, (1.32, 1.44, 1.68, 1.92)),
])
def test_gap_preset_applies_once_at_planner_start(monkeypatch, preset, expected):
  from openpilot.selfdrive.ssikssik import ssikssik_functions

  values = {"TFollowPreset": preset, "MyDrivingMode": DrivingMode.Normal.value, "TFollowGap1": 42}

  class Params:
    def get(self, key, return_default=False):
      return values.get(key)

    def get_int(self, key):
      return values.get(key, 0)

  monkeypatch.setattr(ssikssik_functions, "Params", Params)
  planner = SsikssikPlanner(signal_assist=object(), start_guard=object(), stop_prepare=object())
  values["TFollowPreset"] = -2 if preset != -2 else 1
  for level, seconds in enumerate(expected):
    state = log.Event.new_message().init("selfdriveState")
    state.personality = level
    assert planner._get_base_t_follow(state.personality, 20.) == pytest.approx(seconds)
    assert planner.jerk_factor == (0.5, 0.7, 1., 1.)[level]
    planner._tf_base_last = 4.0
    planner.speedTFFactor = 15
    assert planner.get_T_FOLLOW(state.personality, v_ego=100 / 3.6) == pytest.approx(seconds * 1.5)


@pytest.mark.parametrize("preset", [None, -3, 2, 50, True, "invalid"])
def test_invalid_gap_preset_keeps_original_times(preset):
  from openpilot.selfdrive.ssikssik.t_follow import read_gap_times_cs
  from types import SimpleNamespace
  params = SimpleNamespace(get=lambda *args, **kwargs: preset)
  assert read_gap_times_cs(params) == (110, 120, 140, 160)


@pytest.mark.parametrize("preset, expected", [
  (-2, (0.55, 0.60, 0.70, 0.80)),
  (-1, (0.77, 0.84, 0.98, 1.12)),
  (0, (1.10, 1.20, 1.40, 1.60)),
  (1, (1.32, 1.44, 1.68, 1.92)),
])
def test_decel_margin_refreshes_without_changing_gap_snapshot(monkeypatch, preset, expected):
  from openpilot.selfdrive.ssikssik import ssikssik_functions

  values = {"TFollowPreset": preset, "MyDrivingMode": DrivingMode.Normal.value, "TFollowDecelBoost": 0, "SpeedTFFactor": 10}

  class Params:
    def get(self, key, return_default=False):
      return values.get(key)

    def get_int(self, key):
      return values.get(key, 0)

    get_float = get_bool = get_int

  monkeypatch.setattr(ssikssik_functions, "Params", Params)
  planner = SsikssikPlanner(object(), object(), object())
  assert planner.tFollowDecelBoost == 0.
  values["TFollowPreset"] = 1 if preset != 1 else -2

  def refresh(boost):
    values["TFollowDecelBoost"] = boost
    planner.params_count = 19
    planner._params_update()

  for boost in (0, 10, 19, 20, 50, 100):
    refresh(boost)
    assert planner.tFollowDecelBoost == pytest.approx(boost / 100.)
    assert values["TFollowDecelBoost"] == boost
    for _ in range(100):
      gap = planner.get_T_FOLLOW(v_ego=20., a_ego=-1.)
    assert gap == pytest.approx(expected[1] + .25 * boost / 100.)

  for invalid in (-1, float("nan"), float("inf")):
    refresh(invalid)
    assert planner.tFollowDecelBoost == 1.

  # A live change to zero releases the existing margin even if braking continues.
  refresh(0)
  assert planner.tFollowDecelBoost == 0.
  assert planner.get_T_FOLLOW(v_ego=20., a_ego=-1.) == pytest.approx(gap - .005)
  for _ in range(100):
    gap = planner.get_T_FOLLOW(v_ego=20., a_ego=-1.)
  assert gap == pytest.approx(expected[1])
  for level, seconds in enumerate(expected):
    assert planner._get_base_t_follow(level, 20.) == pytest.approx(seconds)


@pytest.mark.parametrize("setting,speed,expected", [
  (10, 0., 1.), (10, 200., 1.), (20, 0., 1.), (20, 50., 1.5),
  (20, 100., 2.), (20, 150., 2.5), (20, 200., 3.), (15, 100., 1.5),
  (0, 100., 1.), (50, 100., 3.), (20, -10., 1.),
])
def test_speed_factor_is_linear_and_normalized_at_zero(setting, speed, expected):
  assert get_speed_t_follow_factor(setting, speed) == pytest.approx(expected)


@pytest.mark.parametrize("personality,base", [
  (log.LongitudinalPersonality.aggressive, 1.1), (log.LongitudinalPersonality.standard, 1.2),
  (log.LongitudinalPersonality.relaxed, 1.4), (log.LongitudinalPersonality.moreRelaxed, 1.6),
])
@pytest.mark.parametrize("level", range(6))
@pytest.mark.parametrize("setting,speed", [(10, 100.), (20, 50.), (20, 100.), (20, 200.)])
def test_every_response_keeps_selected_tf_speed_factor_and_mode(personality, base, level, setting, speed):
  expected = base * get_speed_t_follow_factor(setting, speed) * 1.2
  planner = _speed_tf_planner(level, expected)
  planner.speedTFFactor = setting
  assert planner.get_T_FOLLOW(personality, v_ego=speed / 3.6) == pytest.approx(expected)


def test_speed_multiplier_survives_old_two_second_cap():
  planner = _speed_tf_planner(5, 2.4)
  planner.myTFollowFactor = 1.
  planner.speedTFFactor = 20
  assert planner.get_T_FOLLOW(v_ego=100 / 3.6) == pytest.approx(2.4)


def test_deceleration_holds_speed_scaled_gap_without_compounding():
  planner = _speed_tf_planner(5, 2.88)
  planner.speedTFFactor = 20
  planner.get_T_FOLLOW(v_ego=100 / 3.6)
  for _ in range(100):
    assert planner.get_T_FOLLOW(v_ego=50 / 3.6, a_ego=-1.) == pytest.approx(2.88)
  assert planner.get_T_FOLLOW(v_ego=50 / 3.6) == pytest.approx(2.16)


@pytest.mark.parametrize("common", range(6))
@pytest.mark.parametrize('mode,ceiling', [(DrivingMode.Eco, 2), (DrivingMode.Safe, 5),
                                        (DrivingMode.Normal, 5), (DrivingMode.High, 5)])
def test_actual_update_resolves_response_after_refresh_on_every_gap_change(mode, ceiling, common):
  import ast
  from pathlib import Path
  from types import SimpleNamespace
  source = Path(__file__).resolve().parents[1] / 'ssikssik_functions.py'
  tree = ast.parse(source.read_text(encoding='utf-8'))
  planner_class = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'SsikssikPlanner')
  update = next(n for n in planner_class.body if isinstance(n, ast.FunctionDef) and n.name == 'update')
  # Select the actual refresh/selection statements even when earlier signal
  # admission logic is added to the production method.
  start = next(i for i, node in enumerate(update.body)
               if isinstance(node, ast.Expr) and isinstance(node.value, ast.Call)
               and ast.unparse(node.value.func) == 'self._params_update')
  end = next(i for i, node in enumerate(update.body)
             if isinstance(node, ast.Assign) and any(ast.unparse(target) == 'self.leadAccelResponse' for target in node.targets))
  update.body = update.body[start:end + 1]
  namespace = {'get_mode_lead_response': get_mode_lead_response}
  exec(compile(ast.Module(body=[update], type_ignores=[]), str(source), 'exec'), namespace)
  planner = SimpleNamespace(leadAccelResponseBase=0, leadAccelResponseTF=[5, 3, 0, -1], myDrivingMode=mode)
  planner._update_driving_mode = lambda sm: None
  planner._params_update = lambda: setattr(planner, 'leadAccelResponseBase', common)
  event = log.Event.new_message()
  state = event.init('selfdriveState')
  for gap in ('aggressive', 'standard', 'relaxed', 'moreRelaxed', 'aggressive'):
    state.personality = gap
    namespace['update'](planner, {'selfdriveState': state}, 100., 'acc')
    assert planner.leadAccelResponse == min(common, ceiling)
    assert planner.leadAccelResponseTF == [5, 3, 0, -1]
    assert planner.leadAccelResponseBase == common


@pytest.mark.parametrize("personality", list(log.LongitudinalPersonality.schema.enumerants.values()))
def test_modes_share_the_same_baseline_jerk_cost(personality):
  planner = _speed_tf_planner(3, 1.2)
  factors = []
  for mode in DrivingMode:
    planner.myDrivingMode = mode
    planner._get_base_t_follow(personality, 10.)
    factors.append(planner.jerk_factor)
  assert factors == [factors[0]] * len(factors)


def test_mode_margin_releases_slowly_without_delaying_manual_gap_reduction():
  planner = _speed_tf_planner(3, 1.44)
  assert planner.get_T_FOLLOW(v_ego=10.) == pytest.approx(1.44)
  planner.myTFollowFactor = 1.
  first = planner.get_T_FOLLOW(v_ego=10.)
  assert first == pytest.approx(1.2 * 1.1975)
  # User requests a smaller gap: only the mode multiplier retains its tail.
  assert planner.get_T_FOLLOW(log.LongitudinalPersonality.aggressive, v_ego=10.) == pytest.approx(1.1 * 1.195)
  for _ in range(80):
    final = planner.get_T_FOLLOW(log.LongitudinalPersonality.aggressive, v_ego=10.)
  assert final == pytest.approx(1.1)


def test_safe_reentry_during_mode_release_does_not_compound_margin():
  planner = _speed_tf_planner(3, 1.44)
  planner.get_T_FOLLOW(v_ego=10.)
  for _ in range(5):
    planner.myTFollowFactor = 1.
    for _ in range(20):
      planner.get_T_FOLLOW(v_ego=10.)
    planner.myTFollowFactor = 1.2
    for _ in range(20):
      value = planner.get_T_FOLLOW(v_ego=10.)
      assert value <= 1.44 + 1e-9
    assert value == pytest.approx(1.44)


@pytest.mark.parametrize('automatic,base_mode', [(1, DrivingMode.Normal), (2, DrivingMode.Eco)])
def test_live_auto_selection_releases_accelerating_lead_and_preserves_manual_override(automatic, base_mode):
  from types import SimpleNamespace as NS

  class State(dict):
    def all_checks(self, services):
      assert services == ['carState', 'radarState']
      return self.valid

  sm = State(carState=NS(vEgo=0.), radarState=NS(leadOne=NS(
    status=True, dRel=8., vLead=0., vRel=0., aLeadK=0., radar=True, radarTrackId=42)))
  sm.valid = True
  planner = SsikssikPlanner.__new__(SsikssikPlanner)
  planner.myDrivingMode = base_mode
  planner.myDrivingModeAuto = automatic
  planner.myDrivingMode_disable_auto = False
  planner.drivingModeDetector = DrivingModeDetector()
  for _ in range(8):
    planner._update_driving_mode(sm)
  assert planner.myDrivingMode == DrivingMode.Safe
  sm['carState'].vEgo = 20 / 3.6
  lead = sm['radarState'].leadOne
  lead.dRel, lead.vLead, lead.vRel, lead.aLeadK = 35., 30 / 3.6, 10 / 3.6, 2.
  for _ in range(8):
    planner._update_driving_mode(sm)
  assert planner.myDrivingMode == DrivingMode.Safe
  for _ in range(4):
    planner._update_driving_mode(sm)
  assert planner.myDrivingMode == base_mode
  planner.myDrivingMode_disable_auto = True
  planner.myDrivingMode = DrivingMode.High
  sm['carState'].vEgo = 0.
  lead.dRel, lead.vLead, lead.vRel, lead.aLeadK = 8., 0., 0., 0.
  for _ in range(20):
    planner._update_driving_mode(sm)
  assert planner.myDrivingMode == DrivingMode.High


def test_stored_mode_change_still_disables_automatic_selection():
  from types import SimpleNamespace as NS
  values = {'MyDrivingMode': DrivingMode.Eco.value, 'MyDrivingModeAuto': 1, 'TrafficLightDetectMode': 1}
  planner = SsikssikPlanner.__new__(SsikssikPlanner)
  planner.params = NS(get_int=values.__getitem__)
  planner.frame = planner.params_count = 9
  planner.myDrivingMode_last = planner.myDrivingMode = DrivingMode.Normal
  planner.myDrivingMode_disable_auto = False
  planner.drivingModeDetector = DrivingModeDetector()
  planner.drivingModeDetector.congested = True
  planner._params_update()
  assert planner.myDrivingMode_disable_auto
  assert planner.myDrivingMode == DrivingMode.Eco
