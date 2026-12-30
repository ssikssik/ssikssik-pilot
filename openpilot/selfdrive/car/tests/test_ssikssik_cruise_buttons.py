import time
from types import SimpleNamespace

import pytest

from openpilot.cereal import car
from openpilot.selfdrive.car.cruise import ButtonType, VCruiseSsikssik, is_hold_interlock_active
from openpilot.selfdrive.ssikssik.cruise_gap import supported_gap_levels
from openpilot.selfdrive.ssikssik.bluetooth.model import BLUETOOTH_CANCEL
from openpilot.common.constants import CV


@pytest.mark.parametrize('metric', [True, False])
@pytest.mark.parametrize('speed,button,target', [
  (63, ButtonType.accelCruise, 70), (63, ButtonType.decelCruise, 60),
  (60, ButtonType.accelCruise, 70), (60, ButtonType.decelCruise, 50),
])
def test_long_press_snaps_in_selected_unit_without_conversion_drift(metric, speed, button, target):
  helper = VCruiseSsikssik.__new__(VCruiseSsikssik)
  helper.is_metric = metric
  factor = 1 if metric else CV.MPH_TO_KPH
  assert helper._long_button_speed(speed * factor, button) == pytest.approx(target * factor)


def make_cruise_helper(button_kph, ssikssik_cruise_active, cruise_enabled,
                       cruise_speed_initialized=True, cruise_speed_at_brake=0):
  helper = VCruiseSsikssik.__new__(VCruiseSsikssik)
  helper.bluetooth_commands = SimpleNamespace(read=lambda **kwargs: None)
  helper._prepare_buttons = lambda CS, v_cruise_kph, remote=None: (button_kph, ButtonType.accelCruise, False)
  helper._ssikssik_command = lambda v_cruise_kph, button_type, long_pressed: (v_cruise_kph, button_type, long_pressed)
  helper._update_cruise_state = lambda CS, CC, v_cruise_kph: v_cruise_kph
  helper._add_log = lambda log: None

  helper._paddle_decel_active = False
  helper._activate_cruise = 0
  helper._cancel_timer = 0
  helper.autoCruiseControl = 1
  helper.button_cnt = 0
  helper.autoCruiseControl_cancel_timer = 0
  helper._cruise_cancel_state = False
  helper._lat_enabled = False
  helper._pause_auto_speed_up = True
  helper._soft_hold_active = 0
  helper._cruise_available = True
  helper._hold_interlock_active = False
  helper._steering_interlock_active = False
  helper._cruise_ready = False
  helper._v_cruise_kph_at_brake = cruise_speed_at_brake
  helper._cruise_speed_initialized = cruise_speed_initialized
  helper._gas_tap_unit = 10
  helper._carrot_cruise_mode = 0
  helper._cruise_speed_min = 5
  helper._paddle_mode = 0
  helper.v_ego_kph_set = 70
  helper.ssikssik_cruise_active = ssikssik_cruise_active
  helper.autoRoadSpeedOnEngage = False
  helper.nRoadLimitSpeed = 0
  helper._road_limit_live = True
  helper._last_engaged_kph = 0
  helper._paddle_highway = False

  CS = car.CarState(cruiseState={"standstill": False})
  CC = car.CarControl(enabled=cruise_enabled)
  return helper, CS, CC


@pytest.mark.parametrize("metric", [True, False])
def test_gas_tap_ignores_old_threshold_and_keeps_selected_step(metric):
  helper, CS, CC = make_cruise_helper(42, False, True)
  del helper._update_cruise_state
  values = {"AutoGasTokSpeed": 80, "CruiseSpeedUnit": 5}
  helper.params = SimpleNamespace(get_int=lambda k: values.get(k, 0), get_float=lambda k: 0., get_bool=lambda k: False)
  helper.frame = 0
  helper.update_params(metric)
  helper._gas_tok, helper._gas_tok_timer = True, 40
  helper._gas_pressed_count, helper._brake_pressed_count = -1, -2
  helper._auto_speed_up = lambda speed: speed
  helper.v_ego_kph_set, helper.d_rel, helper.xState = 0, 0., 0
  assert helper._update_cruise_state(CS, CC, 42) == 45


@pytest.mark.parametrize("unit", [0, -1, 101, 2**31 - 1])
@pytest.mark.parametrize("speed,valid_target", [(29, 30), (30, 40), (55.5, 60)])
def test_invalid_gas_tap_step_keeps_cruise_speed(unit, speed, valid_target):
  helper, _, _ = make_cruise_helper(speed, False, True)
  helper._gas_tap_unit = unit
  assert helper._gas_tap_speed(speed) == speed
  helper._gas_tap_unit = 10
  assert helper._gas_tap_speed(speed) == valid_target


def test_accel_exits_ssikssik_cruise_without_increasing_speed():
  helper, CS, CC = make_cruise_helper(
    81,
    ssikssik_cruise_active=True,
    cruise_enabled=True,
    cruise_speed_initialized=False,
    cruise_speed_at_brake=90,
  )

  assert helper._update_cruise_buttons(CS, CC, 80) == 80
  assert not helper.ssikssik_cruise_active
  assert helper._v_cruise_kph_at_brake == 0


@pytest.mark.parametrize("helper_state", ["resume_speed", "uninitialized"])
def test_accel_always_increases_speed_while_cruise_is_on(helper_state):
  helper, CS, CC = make_cruise_helper(
    81,
    ssikssik_cruise_active=False,
    cruise_enabled=True,
    cruise_speed_initialized=helper_state != "uninitialized",
    cruise_speed_at_brake=95 if helper_state == "resume_speed" else 0,
  )

  assert helper._update_cruise_buttons(CS, CC, 80) == 81
  assert helper._cruise_speed_initialized
  assert helper._v_cruise_kph_at_brake == 0


@pytest.mark.parametrize("cruise_speed_at_brake, expected_speed", [(75, 80), (90, 90)])
def test_accel_restores_at_least_brake_speed_while_cruise_is_off(cruise_speed_at_brake, expected_speed):
  helper, CS, CC = make_cruise_helper(
    81,
    ssikssik_cruise_active=False,
    cruise_enabled=False,
    cruise_speed_at_brake=cruise_speed_at_brake,
  )

  assert helper._update_cruise_buttons(CS, CC, 80) == expected_speed
  assert helper._v_cruise_kph_at_brake == 0


@pytest.mark.parametrize("enabled_option, road_limit, initialized, expected", [
  (True, 50, False, 50),    # first engage from a stop: current speed 5 -> road limit
  (True, 50, True, 80),     # resuming a higher set speed is kept
  (True, 0, False, 5),      # unknown limit: current speed as before
  (False, 50, False, 5),    # option off
])
def test_resume_engage_starts_at_the_road_limit(enabled_option, road_limit, initialized, expected):
  helper, CS, CC = make_cruise_helper(81, ssikssik_cruise_active=False, cruise_enabled=False, cruise_speed_initialized=initialized)
  helper.v_ego_kph_set = 0
  helper.autoRoadSpeedOnEngage, helper.nRoadLimitSpeed = enabled_option, road_limit
  assert helper._update_cruise_buttons(CS, CC, 80) == expected


def test_accel_keeps_initialized_speed_without_brake_snapshot_while_cruise_is_off():
  helper, CS, CC = make_cruise_helper(81, ssikssik_cruise_active=False, cruise_enabled=False)

  assert helper._update_cruise_buttons(CS, CC, 80) == 80


@pytest.mark.parametrize(('action', 'expected'), [('accelCruise', 81), ('decelCruise', 79)])
def test_bluetooth_uses_cruise_button_steps(action, expected):
  helper, CS, CC = make_cruise_helper(81, False, True)
  helper._prepare_buttons = VCruiseSsikssik._prepare_buttons.__get__(helper)
  helper.button_cnt = 0
  helper.button_long_time = 50
  helper.long_pressed = False
  helper._cruise_speed_unit_basic = 1
  helper._cruise_button_long_delay = 50
  helper.is_metric = True
  helper.bluetooth_commands = SimpleNamespace(read=lambda allowed: action if allowed else None)
  CS.canValid = True
  CS.cruiseState.available = True
  CS.gearShifter = 'drive'
  CS.cruiseSpeedBigStep = True  # A physical stalk's big-step bit must not affect HID.
  assert helper._update_cruise_buttons(CS, CC, 80) == expected
  assert helper.button_cnt == 0
  assert len(CS.buttonEvents) == 0  # No fake CAN/CarState events.


@pytest.mark.parametrize('block', ['can', 'available', 'gear', 'button', 'held'])
def test_bluetooth_does_not_override_vehicle_button_or_gate(block):
  helper, CS, CC = make_cruise_helper(81, False, True)
  helper.button_cnt = int(block == 'held')
  CS.canValid = block != 'can'
  CS.cruiseState.available = block != 'available'
  CS.gearShifter = 'park' if block == 'gear' else 'drive'
  if block == 'button':
    CS.buttonEvents = [{'type': 'cancel', 'pressed': True}]
  allowed_values = []
  helper.bluetooth_commands = SimpleNamespace(read=lambda allowed: allowed_values.append(allowed))
  helper._update_cruise_buttons(CS, CC, 80)
  assert allowed_values == [False]


def test_bluetooth_paddle_decel_uses_ready_path_independent_of_physical_paddle_mode():
  helper, CS, CC = make_cruise_helper(80, False, True)
  helper.button_cnt = 0
  helper._prepare_buttons = lambda *args: (80, 0, False)
  helper.bluetooth_commands = SimpleNamespace(read=lambda allowed: 'paddleDecel' if allowed else None)
  CS.canValid = CS.cruiseState.available = True
  CS.gearShifter = 'drive'
  calls = []
  helper._cruise_control = lambda *args: calls.append(args[:2])
  helper._update_cruise_buttons(CS, CC, 80)
  assert calls == [(-2, -1)]
  assert helper._paddle_decel_active
  assert helper._paddle_mode == 0


def test_bluetooth_gap_cycles_even_with_pcm_gap():
  helper, CS, CC = make_cruise_helper(80, False, True)
  helper.button_cnt = 0
  helper._prepare_buttons = lambda *args: (80, ButtonType.gapAdjustCruise, False)
  helper.bluetooth_commands = SimpleNamespace(read=lambda allowed: 'gapAdjustCruise' if allowed else None)
  CS.canValid = CS.cruiseState.available = True
  CS.gearShifter = 'drive'
  CS.pcmCruiseGap = 4
  helper.CP = SimpleNamespace(openpilotLongitudinalControl=True)
  values = {'LongitudinalPersonalityMax': 4, 'CruiseGapLevels': 4, 'LongitudinalPersonality': 3}
  helper.params = SimpleNamespace(get_int=values.__getitem__, put_int_nonblocking=values.__setitem__)
  helper._update_cruise_buttons(CS, CC, 80)
  assert values['LongitudinalPersonality'] != 3


@pytest.mark.parametrize('initial', [False, True])
def test_bluetooth_ssikssik_cruise_enters_existing_mode_without_toggling_or_speed_change(initial):
  helper, CS, CC = make_cruise_helper(80, initial, True)
  helper.button_cnt = 0
  helper._prepare_buttons = lambda *args: (80, 0, False)
  helper.bluetooth_commands = SimpleNamespace(read=lambda allowed: 'carrotCruise' if allowed else None)
  CS.canValid = CS.cruiseState.available = True
  CS.gearShifter = 'drive'
  calls = []
  helper._cruise_control = lambda *args: calls.append(args)
  assert helper._update_cruise_buttons(CS, CC, 80) == 80
  assert helper.ssikssik_cruise_active
  assert not helper._paddle_decel_active
  assert calls == []


def make_remote_helper(action, enabled=False):
  helper, CS, CC = make_cruise_helper(80, False, enabled)
  helper._prepare_buttons = VCruiseSsikssik._prepare_buttons.__get__(helper)
  helper.button_long_time = helper._cruise_button_long_delay = 50
  helper.long_pressed = False
  helper._cruise_speed_unit_basic = 1
  helper.is_metric = True
  helper._cancel_button_mode = 0
  helper._lfa_button_mode = 0
  helper.bluetooth_commands = SimpleNamespace(read=lambda allowed: action if allowed else None)
  CS.canValid = CS.cruiseState.available = True
  CS.gearShifter = 'drive'
  return helper, CS, CC


@pytest.mark.parametrize("old_mode", [0, 1, 2, 3])
@pytest.mark.parametrize("action,expected", [("accelCruise", 84), ("decelCruise", 82)])
def test_short_press_always_uses_basic_step_and_ignores_legacy_modes(old_mode, action, expected):
  helper, CS, CC = make_remote_helper(action, enabled=True)
  helper.frame = 0
  values = {"CruiseButtonMode": old_mode, "CruiseSpeedUnit": 10, "CruiseSpeedUnitBasic": 1, "CruiseSpeed1": 110,
            "CruiseButtonLongDelay": 40}
  helper.params = SimpleNamespace(get_int=lambda name: values.get(name, 0), get_float=lambda name: values.get(name, 0),
                                  get_bool=lambda name: False)
  helper.update_params(True)
  assert helper._update_cruise_buttons(CS, CC, 83) == expected
  assert helper._gas_tap_speed(83) == 90
  assert not helper.ssikssik_cruise_active


@pytest.mark.parametrize('physical', ['setCruise', 'resumeCruise', 'accelCruise', 'decelCruise'])
@pytest.mark.parametrize('enabled', [False, True])
@pytest.mark.parametrize('long_press', [False, True])
def test_vw_set_resume_are_distinct_from_speed_adjustment(physical, enabled, long_press):
  from opendbc.car.volkswagen.carstate import CarState
  from opendbc.car.volkswagen.values import CAR

  candidate = CAR.VOLKSWAGEN_ID4_MK1
  vw = CarState(car.CarParams(carFingerprint=candidate, flags=int(candidate.config.flags), transmissionType='direct'))
  buttons = vw.CCP.BUTTONS
  cp = SimpleNamespace(vl={})
  for button in buttons:
    cp.vl.setdefault(button.can_addr, {})[button.can_msg] = 0
  source = next(button for button in buttons if button.event_type == getattr(ButtonType, physical))
  helper, CS, CC = make_remote_helper(None, enabled=enabled)
  helper._v_cruise_kph_at_brake = 95
  helper._cruise_speed_initialized = False
  helper._cruise_cancel_state = True
  helper.autoCruiseControl_cancel_timer = 100
  speed = 80

  for pressed in [True] * (52 if long_press else 3) + [False]:
    cp.vl[source.can_addr][source.can_msg] = source.values[0] if pressed else 0
    CS.buttonEvents = vw.create_button_events(cp, buttons)
    speed = helper._update_cruise_buttons(CS, CC, speed)

  increase = physical in ('resumeCruise', 'accelCruise')
  if physical == 'setCruise':
    expected = 70
  elif physical == 'resumeCruise':
    expected = 95
  elif long_press:
    expected = 90 if increase else 70
  elif not enabled:
    expected = 95 if increase else 70
  else:
    expected = 81 if increase else 79
  assert speed == expected
  assert helper._v_cruise_kph_at_brake == 0
  assert not helper._cruise_cancel_state
  assert helper.autoCruiseControl_cancel_timer == 0
  assert helper.button_cnt == 0
  if not long_press or physical in ('setCruise', 'resumeCruise'):
    assert helper._lat_enabled
    assert helper._cruise_speed_initialized
  assert vw.update_button_enable(CS.buttonEvents) is (physical in ('setCruise', 'resumeCruise'))

  # The real release must not add another short-press speed step after a hold.
  CS.buttonEvents = vw.create_button_events(cp, buttons)
  assert helper._update_cruise_buttons(CS, CC, speed) == speed
  assert not vw.update_button_enable(CS.buttonEvents)


@pytest.mark.parametrize('enabled', [False, True])
@pytest.mark.parametrize('initialized,saved,expected', [(True, 0, 80), (True, 60, 60), (True, 95, 95), (False, 0, 70)])
def test_dedicated_resume_restores_saved_speed_without_increment(enabled, initialized, saved, expected):
  helper, CS, CC = make_remote_helper(None, enabled=enabled)
  helper._cruise_speed_initialized = initialized
  helper._v_cruise_kph_at_brake = saved
  CS.buttonEvents = [{'type': 'resumeCruise', 'pressed': False}]
  assert helper._update_cruise_buttons(CS, CC, 80) == expected
  assert helper._cruise_speed_initialized
  assert helper._v_cruise_kph_at_brake == 0


@pytest.mark.parametrize("old_mode", [0, 1, 2, 3])
@pytest.mark.parametrize("action,expected", [("accelCruise", 84), ("decelCruise", 82)])
def test_short_press_always_uses_basic_step_and_ignores_legacy_modes(old_mode, action, expected):
  helper, CS, CC = make_remote_helper(action, enabled=True)
  helper.frame = 0
  values = {"CruiseButtonMode": old_mode, "CruiseSpeedUnit": 10, "CruiseSpeedUnitBasic": 1, "CruiseSpeed1": 110,
            "CruiseButtonLongDelay": 40}
  helper.params = SimpleNamespace(get_int=lambda name: values.get(name, 0), get_float=lambda name: values.get(name, 0),
                                  get_bool=lambda name: False)
  helper.update_params(True)
  assert helper._update_cruise_buttons(CS, CC, 83) == expected
  assert helper._gas_tap_speed(83) == 90
  assert not helper.ssikssik_cruise_active


@pytest.mark.parametrize('physical', ['setCruise', 'resumeCruise'])
def test_dedicated_set_resume_hold_is_one_action_on_release(physical):
  helper, CS, CC = make_remote_helper(None, enabled=True)
  helper._v_cruise_kph_at_brake = 95
  CS.cruiseSpeedBigStep = True
  CS.buttonEvents = [{'type': physical, 'pressed': True}]
  speed = helper._update_cruise_buttons(CS, CC, 80)
  assert speed == 80
  CS.buttonEvents = []
  for _ in range(200):
    assert helper._update_cruise_buttons(CS, CC, speed) == 80
  CS.buttonEvents = [{'type': physical, 'pressed': False}]
  assert helper._update_cruise_buttons(CS, CC, speed) == (70 if physical == 'setCruise' else 95)
  assert helper.button_cnt == 0


@pytest.mark.parametrize("old_mode", [0, 1, 2, 3])
@pytest.mark.parametrize("action,expected", [("accelCruise", 84), ("decelCruise", 82)])
def test_short_press_always_uses_basic_step_and_ignores_legacy_modes(old_mode, action, expected):
  helper, CS, CC = make_remote_helper(action, enabled=True)
  helper.frame = 0
  values = {"CruiseButtonMode": old_mode, "CruiseSpeedUnit": 10, "CruiseSpeedUnitBasic": 1, "CruiseSpeed1": 110,
            "CruiseButtonLongDelay": 40}
  helper.params = SimpleNamespace(get_int=lambda name: values.get(name, 0), get_float=lambda name: values.get(name, 0),
                                  get_bool=lambda name: False)
  helper.update_params(True)
  assert helper._update_cruise_buttons(CS, CC, 83) == expected
  assert helper._gas_tap_speed(83) == 90
  assert not helper.ssikssik_cruise_active


@pytest.mark.parametrize('physical', ['setCruise', 'resumeCruise'])
def test_dedicated_buttons_leave_hold_ready_and_ssikssik_modes(physical):
  helper, CS, CC = make_remote_helper(None, enabled=True)
  helper._soft_hold_active = 2
  helper._cruise_ready = helper._paddle_decel_active = helper.ssikssik_cruise_active = True
  CS.buttonEvents = [{'type': physical, 'pressed': False}]
  assert helper._update_cruise_buttons(CS, CC, 80) == (70 if physical == 'setCruise' else 80)
  assert helper._soft_hold_active == 0
  assert not helper._cruise_ready
  assert not helper._paddle_decel_active
  assert not helper.ssikssik_cruise_active
  assert helper._lat_enabled


@pytest.mark.parametrize('physical,expected', [('setCruise', 70), ('resumeCruise', 95)])
def test_explicit_set_resume_speed_wins_over_same_frame_automatic_speed(physical, expected):
  helper, CS, CC = make_remote_helper(None, enabled=False)
  helper._v_cruise_kph_at_brake = 95
  CS.buttonEvents = [{'type': physical, 'pressed': False}]

  def automatic_update(CS, CC, speed):
    helper._activate_cruise = -1
    return 40

  helper._update_cruise_state = automatic_update
  assert helper._update_cruise_buttons(CS, CC, 80) == expected
  assert helper._activate_cruise == -1


@pytest.mark.parametrize('action', ['accelCruise', 'decelCruise', 'accelCruiseLong', 'decelCruiseLong'])
@pytest.mark.parametrize('auto_cruise', [0, 1])
def test_remote_cruise_buttons_request_engagement_independently_of_auto_cruise(action, auto_cruise):
  helper, CS, CC = make_remote_helper(action)
  helper.autoCruiseControl = auto_cruise
  helper._update_cruise_buttons(CS, CC, 80)
  assert helper._activate_cruise == 1
  assert helper._lat_enabled
  assert helper.button_cnt == 0
  assert not CS.buttonEvents


@pytest.mark.parametrize('block', ['brake', 'gas', 'hold', 'steering', 'gear', 'can', 'unavailable', 'physical_cancel', 'negative_request'])
@pytest.mark.parametrize('action', ['accelCruise', 'decelCruiseLong'])
def test_remote_engagement_preserves_interlocks_and_physical_priority(block, action):
  helper, CS, CC = make_remote_helper(action)
  CS.brakePressed = block == 'brake'
  CS.gasPressed = block == 'gas'
  helper._hold_interlock_active = block == 'hold'
  helper._steering_interlock_active = block == 'steering'
  if block == 'gear':
    CS.gearShifter = 'park'
  if block == 'can':
    CS.canValid = False
  if block == 'unavailable':
    CS.cruiseState.available = helper._cruise_available = False
  if block == 'physical_cancel':
    CS.buttonEvents = [{'type': 'cancel', 'pressed': True}]
  if block == 'negative_request':
    helper._activate_cruise = -1
  helper._update_cruise_buttons(CS, CC, 80)
  assert helper._activate_cruise <= 0


@pytest.mark.parametrize('block', [None, 'doorOpen', 'seatbeltUnlatched', 'accFaulted'])
def test_remote_engagement_reaches_existing_state_machine_without_bypassing_no_entry(block):
  from openpilot.selfdrive.car.car_specific import CarSpecificEvents
  from openpilot.selfdrive.selfdrived.state import StateMachine
  helper, CS, CC = make_remote_helper('accelCruise')
  helper.autoCruiseControl = 0
  if block:
    setattr(CS, block, True)
  helper._update_cruise_buttons(CS, CC, 80)
  CS.activateCruise = helper._activate_cruise  # card.py publishes this existing field.
  car_events = CarSpecificEvents(SimpleNamespace(pcmCruise=False, openpilotLongitudinalControl=True))
  events = car_events.create_common_events(CS, car.CarState(), pcm_enable=False)
  enabled, _ = StateMachine().update(events)
  assert enabled is (block is None)


@pytest.mark.parametrize('action,expected', [('accelCruiseLong', 90), ('decelCruiseLong', 80)])
def test_remote_long_speed_action_is_one_native_step_without_held_state(action, expected):
  helper, CS, CC = make_remote_helper(action, enabled=True)
  assert helper._update_cruise_buttons(CS, CC, 83) == expected
  assert helper.button_cnt == 0
  assert not helper.long_pressed
  assert helper._activate_cruise == 0
  helper.bluetooth_commands = SimpleNamespace(read=lambda **_: None)
  assert helper._update_cruise_buttons(CS, CC, expected) == expected


@pytest.mark.parametrize('action', ['accelCruise', 'decelCruise', 'accelCruiseLong', 'decelCruiseLong'])
def test_remote_repeat_cannot_reengage_disabled_cruise(action):
  helper, CS, CC = make_remote_helper(action, enabled=False)
  helper.bluetooth_commands.is_repeat = True
  assert helper._update_cruise_buttons(CS, CC, 80) == 80
  assert helper._activate_cruise == 0
  assert not helper._lat_enabled


def test_remote_gap_long_cycles_driving_mode_without_changing_gap():
  helper, CS, CC = make_remote_helper('gapAdjustCruiseLong', enabled=True)
  values = {'MyDrivingMode': 4, 'LongitudinalPersonality': 2}
  helper.params = SimpleNamespace(get_int=values.__getitem__, put_int_nonblocking=values.__setitem__)
  assert helper._update_cruise_buttons(CS, CC, 80) == 80
  assert values == {'MyDrivingMode': 1, 'LongitudinalPersonality': 2}


@pytest.mark.parametrize('mode', [0, 1, 2])
@pytest.mark.parametrize('enabled', [False, True])
def test_lfa_carrot_short_press_toggles_only_in_parallax_modes(mode, enabled):
  helper, CS, CC = make_remote_helper(None, enabled=enabled)
  helper._lfa_button_mode = 2
  helper._carrot_cruise_mode = mode
  for expected in (True, mode == 0, True):
    before = helper.ssikssik_cruise_active
    for pressed in (True, None, False, False):
      CS.buttonEvents = [] if pressed is None else [{'type': 'lfaButton', 'pressed': pressed}]
      assert helper._update_cruise_buttons(CS, CC, 80) == 80
      assert helper.ssikssik_cruise_active == (expected if pressed is False else before)
      assert helper._activate_cruise == 0
      assert not helper._lat_enabled


@pytest.mark.parametrize('mode', [1, 2])
def test_parallax_lfa_toggle_around_speed_adjustments(mode):
  helper, CS, CC = make_remote_helper(None, enabled=True)
  helper._lfa_button_mode = 2
  helper._carrot_cruise_mode = mode
  speed = 80
  for button, target, active in [
    ('lfaButton', 80, True), ('accelCruise', 81, True), ('decelCruise', 80, True),
    ('lfaButton', 80, False), ('accelCruise', 81, False), ('decelCruise', 80, False),
  ]:
    for pressed in (True, False):
      CS.buttonEvents = [{'type': button, 'pressed': pressed}]
      speed = helper._update_cruise_buttons(CS, CC, speed)
    assert (speed, helper.ssikssik_cruise_active) == (target, active)
    assert helper._activate_cruise == 0


@pytest.mark.parametrize('mode', [1, 2])
def test_lfa_long_release_keeps_parallax_selection(mode):
  helper, CS, CC = make_remote_helper(None, enabled=True)
  helper._lfa_button_mode = 2
  helper._carrot_cruise_mode = mode
  helper.ssikssik_cruise_active = True
  for pressed in [True] + [None] * 85 + [False]:
    CS.buttonEvents = [] if pressed is None else [{'type': 'lfaButton', 'pressed': pressed}]
    assert helper._update_cruise_buttons(CS, CC, 80) == 80
    assert helper.ssikssik_cruise_active
  assert not helper._lat_enabled and not helper._activate_cruise


def test_lfa_auto_mode_pauses_and_resumes_without_engagement_or_fixed_deceleration():
  from openpilot.selfdrive.car.parallax_auto import ParallaxAuto
  helper, CS, CC = make_remote_helper(None, enabled=True)
  helper.parallax_auto = ParallaxAuto()
  helper._lfa_button_mode = 2
  helper._carrot_cruise_mode = 3
  speed = 70
  assert helper.parallax_auto.paused
  for button, target, paused in [('lfaButton', 70, False), ('decelCruise', 69, False),
                                 ('accelCruise', 70, False), ('lfaButton', 70, True)]:
    for pressed in (True, False):
      CS.buttonEvents = [{'type': button, 'pressed': pressed}]
      speed = helper._update_cruise_buttons(CS, CC, speed)
    assert (speed, helper.parallax_auto.paused) == (target, paused)
    assert not helper.ssikssik_cruise_active and not helper._activate_cruise


def test_remote_lfa_short_remains_available_and_long_keeps_lateral_state():
  helper, CS, CC = make_remote_helper('lfaButton', enabled=True)
  helper._update_cruise_buttons(CS, CC, 80)
  assert helper._lat_enabled
  helper.bluetooth_commands = SimpleNamespace(read=lambda **_: 'lfaButtonLong')
  helper._update_cruise_buttons(CS, CC, 80)
  assert helper._lat_enabled


@pytest.mark.parametrize('action,lat_enabled', [('cancel', True), ('cancelLong', False)])
def test_remote_cancel_actions_disengage_even_with_auto_cruise_disabled(action, lat_enabled):
  helper, CS, CC = make_remote_helper(action, enabled=True)
  helper._lat_enabled = True
  helper.autoCruiseControl = 0
  helper.autoCruiseControl_cancel_timer = 2000
  helper._update_cruise_buttons(CS, CC, 80)
  assert helper._activate_cruise == BLUETOOTH_CANCEL
  assert helper._lat_enabled is lat_enabled
  assert helper._cruise_cancel_state


def test_remote_set_keeps_soft_hold_cancel_behavior():
  helper, CS, CC = make_remote_helper('decelCruise')
  helper._soft_hold_active = 2
  helper._update_cruise_buttons(CS, CC, 80)
  assert helper._activate_cruise == -1


@pytest.mark.parametrize('pcm', [False, True])
def test_remote_cancel_reaches_existing_disengagement_state_machine(pcm):
  from openpilot.cereal import log
  from openpilot.selfdrive.car.car_specific import CarSpecificEvents
  from openpilot.selfdrive.selfdrived.state import StateMachine
  helper, CS, CC = make_remote_helper('cancelLong', enabled=True)
  helper._update_cruise_buttons(CS, CC, 80)
  CS.activateCruise = helper._activate_cruise
  CS.cruiseState.enabled = pcm
  previous = car.CarState(cruiseState={'enabled': pcm})
  car_events = CarSpecificEvents(SimpleNamespace(pcmCruise=pcm, openpilotLongitudinalControl=not pcm))
  events = car_events.create_common_events(CS, previous, pcm_enable=pcm)
  state = StateMachine()
  state.state = log.SelfdriveState.OpenpilotState.enabled
  enabled, _ = state.update(events)
  assert not enabled


def test_auto_hold_blocks_automatic_cruise_activation():
  helper = VCruiseSsikssik.__new__(VCruiseSsikssik)
  helper._cruise_available = True
  helper._hold_interlock_active = True
  helper._steering_interlock_active = False
  helper._activate_cruise = 0
  helper._add_log = lambda log: None

  helper._cruise_control(1, -1, "Cruise on (test)")

  assert helper._activate_cruise == 0


def test_large_steering_angle_blocks_automatic_cruise_activation():
  helper = VCruiseSsikssik.__new__(VCruiseSsikssik)
  helper._cruise_available = True
  helper._hold_interlock_active = False
  helper._steering_interlock_active = True
  helper._activate_cruise = 0
  helper._add_log = lambda log: None

  helper._cruise_control(1, -1, "Cruise on (speed)")

  assert helper._activate_cruise == 0


@pytest.mark.parametrize(("cruise_available", "expected_activate"), [(False, 0), (True, 1)])
def test_cruise_availability_gates_automatic_activation(cruise_available, expected_activate):
  helper = VCruiseSsikssik.__new__(VCruiseSsikssik)
  helper._cruise_available = cruise_available
  helper._hold_interlock_active = False
  helper._steering_interlock_active = False
  helper._cruise_cancel_state = False
  helper._cancel_timer = 0
  helper._activate_cruise = 0
  helper._soft_hold_active = 0
  helper.autoCruiseControl = 1
  helper.autoCruiseControl_cancel_timer = 0
  helper._add_log = lambda log: None

  helper._cruise_control(1, -1, "Cruise on (test)")

  assert helper._activate_cruise == expected_activate


def test_soft_hold_does_not_arm_when_cruise_is_unavailable():
  helper = VCruiseSsikssik.__new__(VCruiseSsikssik)
  helper.CP = SimpleNamespace(pcmCruise=False)
  helper.autoCruiseControl = 1
  helper.enabled_last = False
  helper._cruise_ready = False
  helper._paddle_decel_active = False
  helper._gas_pressed_count = -1
  helper._gas_pressed_count_last = 0
  helper._gas_pressed_value = 0
  helper._gas_tok_timer = 40
  helper._gas_tok = False
  helper._brake_pressed_count = 60
  helper._soft_hold_count = 60
  helper._soft_hold_active = 0
  helper.soft_hold_on_cancel = False
  helper._cruise_cancel_state = False
  helper.autoCruiseControl_cancel_timer = 0

  CS = SimpleNamespace(
    gasPressed=False,
    brakePressed=True,
    vEgo=0.0,
    gearShifter=car.CarState.GearShifter.drive,
    cruiseState=SimpleNamespace(available=False),
  )
  helper._prepare_brake_gas(CS, car.CarControl(enabled=False))

  assert helper._soft_hold_count == 0
  assert helper._soft_hold_active == 0


@pytest.mark.parametrize(("cancel_timer", "expected_count", "expected_active"), [
  (1, 0, 0),
  (0, 61, 1),
])
def test_post_shift_cancel_timer_gates_soft_hold(cancel_timer, expected_count, expected_active):
  helper = VCruiseSsikssik.__new__(VCruiseSsikssik)
  helper.CP = SimpleNamespace(pcmCruise=False)
  helper.autoCruiseControl = 1
  helper.enabled_last = False
  helper._cruise_ready = False
  helper._paddle_decel_active = False
  helper._gas_pressed_count = -1
  helper._gas_pressed_count_last = 0
  helper._gas_pressed_value = 0
  helper._gas_tok_timer = 40
  helper._gas_tok = False
  helper._brake_pressed_count = 60
  helper._soft_hold_count = 60
  helper._soft_hold_active = 0
  helper.soft_hold_on_cancel = False
  helper._cruise_cancel_state = False
  helper.autoCruiseControl_cancel_timer = cancel_timer

  CS = SimpleNamespace(
    gasPressed=False,
    brakePressed=True,
    vEgo=0.0,
    gearShifter=car.CarState.GearShifter.drive,
    cruiseState=SimpleNamespace(available=True),
  )
  helper._prepare_brake_gas(CS, car.CarControl(enabled=False))

  assert helper._soft_hold_count == expected_count
  assert helper._soft_hold_active == expected_active


@pytest.mark.parametrize(("soft_hold_on_cancel", "expected_count", "expected_active"), [
  (False, 0, 0),
  (True, 61, 1),
])
def test_cancel_state_soft_hold_policy(soft_hold_on_cancel, expected_count, expected_active):
  helper = VCruiseSsikssik.__new__(VCruiseSsikssik)
  helper.CP = SimpleNamespace(pcmCruise=False)
  helper.autoCruiseControl = 1
  helper.enabled_last = False
  helper._cruise_ready = False
  helper._paddle_decel_active = False
  helper._gas_pressed_count = -1
  helper._gas_pressed_count_last = 0
  helper._gas_pressed_value = 0
  helper._gas_tok_timer = 40
  helper._gas_tok = False
  helper._brake_pressed_count = 60
  helper._soft_hold_count = 60
  helper._soft_hold_active = 0
  helper.soft_hold_on_cancel = soft_hold_on_cancel
  helper._cruise_cancel_state = True
  helper.autoCruiseControl_cancel_timer = 0

  CS = SimpleNamespace(
    gasPressed=False,
    brakePressed=True,
    vEgo=0.0,
    gearShifter=car.CarState.GearShifter.drive,
    cruiseState=SimpleNamespace(available=True),
  )
  helper._prepare_brake_gas(CS, car.CarControl(enabled=False))

  assert helper._soft_hold_count == expected_count
  assert helper._soft_hold_active == expected_active


def test_soft_hold_on_cancel_keeps_cancel_state_while_engaging():
  helper = VCruiseSsikssik.__new__(VCruiseSsikssik)
  helper._cruise_available = True
  helper._hold_interlock_active = False
  helper._steering_interlock_active = False
  helper._cruise_cancel_state = True
  helper._cancel_timer = 0
  helper._activate_cruise = 0
  helper._soft_hold_active = 1
  helper.soft_hold_on_cancel = True
  helper.autoCruiseControl = 1
  helper.autoCruiseControl_cancel_timer = 0
  helper._add_log = lambda log: None

  helper._engage_soft_hold()

  assert helper._soft_hold_active == 2
  assert helper._cruise_cancel_state
  assert helper._activate_cruise == 1


@pytest.mark.parametrize(("cancel_state", "expected_activate"), [
  (False, 0),
  (True, -1),
])
def test_gas_releases_cancel_soft_hold_to_cruise_off(cancel_state, expected_activate):
  helper = VCruiseSsikssik.__new__(VCruiseSsikssik)
  helper._cruise_available = True
  helper._hold_interlock_active = False
  helper._steering_interlock_active = False
  helper._cruise_cancel_state = cancel_state
  helper._cancel_timer = 0
  helper._activate_cruise = 0
  helper._soft_hold_count = 0
  helper._soft_hold_active = 2
  helper.autoCruiseControl = 1
  helper.autoCruiseControl_cancel_timer = 0
  helper.disengage_on_accelerator = False
  helper._cruise_ready = False
  helper._paddle_decel_active = False
  helper.ssikssik_cruise_active = False
  helper._gas_pressed_count = -1
  helper._gas_pressed_count_last = 0
  helper._gas_pressed_value = 0
  helper._gas_tok_timer = 40
  helper._gas_tok = False
  helper._brake_pressed_count = -1
  helper._add_log = lambda log: None

  CS = SimpleNamespace(gasPressed=True, gas=0.2, brakePressed=False)
  helper._prepare_brake_gas(CS, car.CarControl(enabled=True))

  assert helper._soft_hold_active == 0
  assert helper._cruise_cancel_state is cancel_state
  assert helper._activate_cruise == expected_activate


@pytest.mark.parametrize(("brake_hold_active", "parking_brake", "active"), [
  (False, False, False),
  (True, False, True),
  (False, True, True),
  (True, True, True),
])
def test_cruise_hold_interlock_sources(brake_hold_active, parking_brake, active):
  CS = car.CarState(brakeHoldActive=brake_hold_active, parkingBrake=parking_brake)

  assert is_hold_interlock_active(CS) is active


@pytest.mark.parametrize("maximum,expected", [(3, 3), (4, 4), (0, 3), (5, 3)])
def test_gap_cycle_limits(maximum, expected):
  assert supported_gap_levels(maximum) == expected


@pytest.mark.parametrize("maximum,expected", [(4, [3, 2, 1, 0]), (3, [2, 1, 0, 2])])
def test_gap_button_cycles_all_vehicle_levels(maximum, expected):
  helper, CS, CC = make_cruise_helper(80, False, True)
  helper._prepare_buttons = lambda CS, speed, remote=None: (speed, ButtonType.gapAdjustCruise, False)
  values = {"LongitudinalPersonalityMax": maximum, "CruiseGapLevels": 2, "LongitudinalPersonality": 0}
  helper.params = SimpleNamespace(get_int=values.__getitem__, put_int_nonblocking=values.__setitem__)
  CS.pcmCruiseGap = 0
  for personality in expected:
    assert helper._update_cruise_buttons(CS, CC, 80) == 80
    assert values["LongitudinalPersonality"] == personality


@pytest.mark.parametrize("openpilot_long,maximum,pcm_gap,current,expected", [
  (True, 4, 4, 0, 3), (True, 4, 3, 0, 3), (True, 4, 4, 3, 2), (True, 3, 4, 0, 2),
  (False, 4, 4, 0, 3), (False, 4, 3, 0, 2), (False, 4, 0, 0, 3), (True, 4, 9, 0, 3),
])
def test_gap_button_cycles_op_long_and_preserves_stock_gap(openpilot_long, maximum, pcm_gap, current, expected):
  helper, CS, CC = make_cruise_helper(80, False, True)
  helper._prepare_buttons = lambda CS, speed, remote=None: (speed, ButtonType.gapAdjustCruise, False)
  helper.CP = SimpleNamespace(openpilotLongitudinalControl=openpilot_long)
  values = {"LongitudinalPersonalityMax": maximum, "LongitudinalPersonality": current}
  helper.params = SimpleNamespace(get_int=values.__getitem__, put_int_nonblocking=values.__setitem__)
  CS.pcmCruiseGap = pcm_gap
  helper._update_cruise_buttons(CS, CC, 80)
  assert values["LongitudinalPersonality"] == expected


def test_gap_long_press_still_changes_driving_mode():
  helper, CS, CC = make_cruise_helper(80, False, True)
  helper._prepare_buttons = lambda CS, speed, remote=None: (speed, ButtonType.gapAdjustCruise, True)
  values = {"MyDrivingMode": 4, "LongitudinalPersonality": 1}
  helper.params = SimpleNamespace(get_int=values.__getitem__, put_int_nonblocking=values.__setitem__)
  helper._update_cruise_buttons(CS, CC, 80)
  assert values == {"MyDrivingMode": 1, "LongitudinalPersonality": 1}


def make_paddle_stop_helper(v_ego, x_state=2, d_rel=0., v_rel=0., resume=0):
  helper, CS, CC = make_cruise_helper(30, False, True)
  del helper._update_cruise_state  # the real one, not the button-test stub
  helper._paddle_decel_active = resume == 0
  helper._paddle_resume_kph, helper._paddle_resume_cnt = resume, 0
  helper._brake_pressed_count = helper._gas_pressed_count = -2
  helper._gas_tok, helper._gas_tok_timer, helper.disengage_on_accelerator = False, 100, False
  helper.xState, helper.d_rel, helper.v_rel = x_state, d_rel, v_rel
  helper.v_ego_kph_set = round(v_ego * 3.6)
  helper._auto_speed_up = lambda v_cruise_kph: v_cruise_kph
  CS.vEgo = v_ego
  return helper, CS, CC


@pytest.mark.parametrize("v_ego, x_state, d_rel, v_rel, active, speed, resume", [
  (0.3, 5, 0., 0., False, 30, 0),       # stopped at the light: keep the set speed (11-02 19:22 went to 5 km/h)
  (0.3, 2, 8., -0.3, False, 30, 0),     # stopped behind a stopped lead
  (0.3, 2, 0., 0., True, 30, 0),        # nothing to hand off to: stay stopped by the paddle
  (8.0, 3, 0., 0., False, 29, 30),      # slowing for the light: hold current speed, restore once stopped
  (8.0, 2, 30., 0., True, 30, 0),       # a moving lead does not cancel the stop request
])
def test_paddle_stop_hands_off_and_keeps_set_speed(v_ego, x_state, d_rel, v_rel, active, speed, resume):
  helper, CS, CC = make_paddle_stop_helper(v_ego, x_state, d_rel, v_rel)
  assert helper._update_cruise_state(CS, CC, 30) == speed
  assert (helper._paddle_decel_active, helper._paddle_resume_kph) == (active, resume)


def test_paddle_stop_hand_off_keeps_plain_python_types_for_carstate():
  # IONIQ 9 11-16: a numpy set speed (np.clip) made paddleStopActive a numpy.bool and capnp killed card
  import numpy as np
  helper, CS, CC = make_paddle_stop_helper(8.0, x_state=3)
  helper._update_cruise_state(CS, CC, np.float64(30.))
  assert type(helper._paddle_resume_kph) is float and helper._paddle_resume_kph == 30.
  car.CarState.new_message().paddleStopActive = bool(helper._paddle_decel_active or helper._paddle_resume_kph > 0)


def test_paddle_stop_restores_set_speed_once_stopped():
  helper, CS, CC = make_paddle_stop_helper(0.0, x_state=5, resume=30)
  assert helper._update_cruise_state(CS, CC, 5) == 30
  assert helper._paddle_resume_kph == 0


def test_paddle_stop_restores_set_speed_when_the_light_turns_green_before_stopping():
  helper, CS, CC = make_paddle_stop_helper(8.0, x_state=3, resume=60)
  assert helper._update_cruise_state(CS, CC, 29) == 29  # still asked to stop: hold
  helper.xState = 2
  speeds = [helper._update_cruise_state(CS, CC, 29) for _ in range(101)]
  assert speeds[:100] == [29] * 100 and speeds[100] == 60 and helper._paddle_resume_kph == 0


@pytest.mark.parametrize("last, road_limit, expected", [
  (64, 60, 64),   # RES+ returns to the set speed last used while engaged (11-05: a SET- at a stop had left 5)
  (40, 60, 40),   # even below the road limit
  (0, 50, 50),    # nothing used yet this drive: the road limit as before
])
def test_resume_engage_returns_to_last_engaged_speed(last, road_limit, expected):
  helper, CS, CC = make_cruise_helper(81, ssikssik_cruise_active=False, cruise_enabled=False, cruise_speed_initialized=False)
  helper.v_ego_kph_set = 0
  helper.autoRoadSpeedOnEngage, helper.nRoadLimitSpeed, helper._last_engaged_kph = True, road_limit, last
  assert helper._update_cruise_buttons(CS, CC, 5) == expected


@pytest.mark.parametrize("v_ego, road_limit, expected", [
  (0, 60, 60),    # at a stop SET- used to give 5 km/h
  (80, 60, 60),   # SET- takes the road limit, not the current speed
  (0, 0, 5),      # unknown limit: current speed as before
  (45, 0, 45),
])
def test_set_engage_starts_at_the_road_limit(v_ego, road_limit, expected):
  helper, CS, CC = make_cruise_helper(81, ssikssik_cruise_active=False, cruise_enabled=False)
  helper._prepare_buttons = lambda CS, v_cruise_kph, remote=None: (v_cruise_kph, ButtonType.decelCruise, False)
  helper.v_ego_kph_set, helper.nRoadLimitSpeed, helper._last_engaged_kph = v_ego, road_limit, 64
  helper.autoRoadSpeedOnEngage = True
  assert helper._update_cruise_buttons(CS, CC, 64) == expected


@pytest.mark.parametrize("v_ego, expected", [(80, 80), (0, 5)])
def test_set_engage_without_the_option_starts_at_the_current_speed(v_ego, expected):
  # AutoRoadSpeedOnEngage off (default): SET- engages at the current speed like carrot-wip, a known limit or not
  helper, CS, CC = make_cruise_helper(81, ssikssik_cruise_active=False, cruise_enabled=False)
  helper._prepare_buttons = lambda CS, v_cruise_kph, remote=None: (v_cruise_kph, ButtonType.decelCruise, False)
  helper.v_ego_kph_set, helper.nRoadLimitSpeed, helper._last_engaged_kph = v_ego, 60, 64
  assert helper._update_cruise_buttons(CS, CC, 64) == expected


@pytest.mark.parametrize("frame, cancel_latched, requested", [(50, False, True), (51, False, False), (50, True, False)])
def test_stock_cruise_adopt_engages_at_the_stock_set_speed(frame, cancel_latched, requested):
  helper, CS, CC = make_cruise_helper(70, ssikssik_cruise_active=False, cruise_enabled=False)
  helper.autoCruiseControl = 0  # restart hand-over does not depend on automatic engage settings
  helper._cruise_cancel_state = cancel_latched  # a cancel given since the restart blocks the hand-over
  helper.frame, helper.stock_adopt_kph = frame, 87.
  assert helper._adopt_stock_cruise(CC, 70) == 87.
  assert helper._activate_cruise == (1 if requested else 0)


def test_stock_cruise_adopt_respects_interlocks_and_stops_once_engaged():
  helper, CS, CC = make_cruise_helper(70, ssikssik_cruise_active=False, cruise_enabled=False)
  helper.frame, helper.stock_adopt_kph = 50, 87.
  helper._steering_interlock_active = True
  helper._adopt_stock_cruise(CC, 70)
  assert helper._activate_cruise == 0
  CC = car.CarControl(enabled=True)
  helper._steering_interlock_active = False
  assert helper._adopt_stock_cruise(CC, 70) == 70 and helper._activate_cruise == 0


def paddle_helper(cruise_enabled=True, highway=False):
  helper, CS, CC = make_cruise_helper(70, ssikssik_cruise_active=False, cruise_enabled=cruise_enabled)
  helper._paddle_mode, helper._paddle_highway, helper._paddle_resume_kph = 2, highway, 0
  return helper, CS, CC


def press(helper, CS, CC, button):
  helper._prepare_buttons = lambda CS, v_cruise_kph, remote=None: (v_cruise_kph, button, False)
  helper._activate_cruise = 0
  return helper._update_cruise_buttons(CS, CC, 70)


def test_minus_paddle_requests_a_stop_and_plus_cancels_it():
  helper, CS, CC = paddle_helper()
  press(helper, CS, CC, ButtonType.paddleLeft)
  assert helper._paddle_decel_active and helper._activate_cruise == -2
  press(helper, CS, CC, ButtonType.paddleRight)
  assert not helper._paddle_decel_active and helper._paddle_resume_kph == 0


def test_plus_paddle_after_hand_off_restores_the_set_speed_and_reengages():
  helper, CS, CC = paddle_helper(cruise_enabled=False)
  helper._paddle_resume_kph = 80
  assert press(helper, CS, CC, ButtonType.paddleRight) == 80
  assert helper._paddle_resume_kph == 0 and helper._activate_cruise == 1


def test_plus_paddle_without_a_stop_does_nothing():
  helper, CS, CC = paddle_helper()
  assert press(helper, CS, CC, ButtonType.paddleRight) == 70
  assert not helper._paddle_decel_active and helper._activate_cruise == 0


def test_paddle_stop_is_ignored_on_a_motorway():
  helper, CS, CC = paddle_helper(highway=True)
  press(helper, CS, CC, ButtonType.paddleLeft)
  assert not helper._paddle_decel_active and helper._activate_cruise == 0


class CardSM(dict):  # card's SubMaster: carrotNavi but no carState (card publishes it)
  def __init__(self, category):
    now, known = time.monotonic(), category is not None
    lane = SimpleNamespace(meta=SimpleNamespace(present=known, receivedMonoTimeNanos=int(now * 1e9)),
                           roadCategory=category or 0, roadCategoryValid=known)
    super().__init__(carControl=car.CarControl(), carrotNavi=SimpleNamespace(
      schemaVersion=1, connected=True, sessionId='test', navigationStatus=SimpleNamespace(meta=SimpleNamespace(present=False)),
      laneCurrent=lane))
    self.seen = self.valid = self.alive = {'carrotNavi': known, 'carControl': False}
    self.recv_time = {'carrotNavi': now}


@pytest.mark.parametrize('category,hda,valid,ignored', [
  (None, True, True, True), (None, True, False, False), (None, False, True, False), (8, True, True, False),
])
def test_paddle_motorway_falls_back_to_hda_only_when_ssikssik_navi_cannot_say(category, hda, valid, ignored):
  helper, _, CC = paddle_helper()
  CS = car.CarState(cruiseState={"standstill": False}, gearShifter="drive", canValid=valid, naviMotorway=hda)
  helper.v_cruise_kph, helper.frame = 70, 0
  helper.update_params = lambda is_metric: None
  helper._update_ssikssik_man = lambda sm: None
  with pytest.raises(KeyError, match='longitudinalPlan'):  # stop right after the motorway test in update_v_cruise
    helper.update_v_cruise(CS, CardSM(category), True)
  assert helper._paddle_highway is ignored
  press(helper, CS, CC, ButtonType.paddleLeft)
  assert helper._paddle_decel_active is (not ignored)
  assert helper._activate_cruise == (0 if ignored else -2)


def make_auto_speed_helper(upto, adjust, last, limit, *, enabled=True, offset=-1, safety_factor=1.):
  helper = VCruiseSsikssik.__new__(VCruiseSsikssik)
  helper._add_log = lambda log: None
  helper._pause_auto_speed_up, helper.applyModelSpeed = False, 0.
  helper.autoSpeedUptoRoadSpeedLimit, helper.autoRoadSpeedAdjust = upto, adjust
  helper.autoRoadSpeedLimitOffset, helper.autoNaviSpeedSafetyFactor = offset, safety_factor
  helper.v_lead_kph, helper.d_rel = 0, 0
  helper.nRoadLimitSpeed_last, helper.nRoadLimitSpeed = last, limit
  helper.enabled_last = enabled
  helper._road_speed_drop_target = 0.0
  helper._road_speed_drop_count = 0
  helper._road_limit_ease_target = helper._road_limit_ease_speed = helper._road_limit_ease_frames = 0
  helper._road_limit_ease_button = False
  helper._gas_pressed_count, helper.button_cnt = -1, 0
  helper._v_cruise_kph_at_brake = helper._last_engaged_kph = helper._paddle_resume_kph = 0
  helper.v_ego_kph_set = 0
  return helper


def test_a_lower_road_limit_eases_the_set_speed_down_from_the_current_speed():
  # Replays 000004d8--10: 80 -> 60 at 92 km/h dropped 93 to 70 at once and braked at -1.26 m/s^2.
  helper = make_auto_speed_helper(1.1, -.01, 80, 60, offset=10)
  helper.v_ego_kph_set = 92
  speed, seen = 93, []
  for _ in range(22 * 40 + 1):
    speed = helper._auto_speed_up(speed)
    seen.append(speed)
  assert seen[0] == seen[39] == 92 and seen[40] == 91 and seen[80] == 90
  assert seen[-2] == 71 and seen[-1] == 70
  assert all(helper._auto_speed_up(70) == 70 for _ in range(200))
  assert helper._auto_speed_up(85) == 85


@pytest.mark.parametrize('ego, speed, expected', [(60, 93, 70), (70, 93, 70), (92, 65, 70), (92, 72, 72)])
def test_road_limit_ease_never_starts_below_the_limit_or_above_the_set_speed(ego, speed, expected):
  helper = make_auto_speed_helper(1.1, -.01, 80, 60, offset=10)
  helper.v_ego_kph_set = ego
  assert helper._auto_speed_up(speed) == expected


@pytest.mark.parametrize('driver, expected', [(95, 95), (88, 70), (65, 65)])
def test_the_driver_overrides_a_road_limit_ease(driver, expected):
  helper = make_auto_speed_helper(1.1, -.01, 80, 60, offset=10)
  helper.v_ego_kph_set = 92
  assert helper._auto_speed_up(93) == 92
  assert [helper._auto_speed_up(driver)] + [helper._auto_speed_up(expected) for _ in range(200)] == [expected] * 201


def test_road_limit_ease_finishes_on_disengage_and_follows_a_new_limit():
  helper = make_auto_speed_helper(1.1, -.01, 80, 60, offset=10)
  helper.v_ego_kph_set = 92
  helper._auto_speed_up(93)
  helper.nRoadLimitSpeed = 0  # a lost limit does not leave the set speed halfway
  assert [helper._auto_speed_up(92) for _ in range(40)][-1] == 91
  helper.nRoadLimitSpeed = 80
  assert helper._auto_speed_up(91) == 91  # 80 + 10, eased the same way
  assert helper._road_limit_ease_target == 90
  helper.enabled_last = False
  assert helper._auto_speed_up(91) == 90


def easing_helper():
  helper = make_auto_speed_helper(1.1, -.01, 80, 60, offset=0)
  helper.v_ego_kph_set = 92
  assert helper._auto_speed_up(93) == 92
  return helper


@pytest.mark.parametrize('lowered', [False, True])
def test_resuming_after_a_road_limit_ease_never_returns_to_a_halfway_speed(lowered):
  helper = easing_helper()
  helper._v_cruise_kph_at_brake = helper._last_engaged_kph = helper._paddle_resume_kph = 92
  helper.enabled_last = lowered
  assert helper._auto_speed_up(80 if lowered else 92) == 60
  assert [helper._v_cruise_kph_at_brake, helper._last_engaged_kph, helper._paddle_resume_kph] == [60, 60, 60]


@pytest.mark.parametrize('name, value', [('_road_limit_ease_button', True), ('autoRoadSpeedAdjust', 0.), ('autoSpeedUptoRoadSpeedLimit', 0.)])
def test_a_confirming_button_or_a_setting_turned_off_ends_a_road_limit_ease(name, value):
  helper = easing_helper()
  setattr(helper, name, value)
  assert all(helper._auto_speed_up(92) == 92 for _ in range(100))
  assert helper._road_limit_ease_target == 0


def test_the_end_of_a_road_limit_ease_keeps_a_new_limit_and_model_raises_are_not_the_driver():
  helper = make_auto_speed_helper(1., -.01, 80, 60, offset=0)
  helper.v_ego_kph_set = 61
  assert helper._auto_speed_up(61) == 61
  for _ in range(39):
    assert helper._auto_speed_up(61) == 61
  helper.nRoadLimitSpeed, helper.v_lead_kph, helper.d_rel = 80, 60, 35
  assert helper._auto_speed_up(61) == 80

  helper = make_auto_speed_helper(0.5, -.01, 80, 60, offset=0)
  helper.v_ego_kph_set, helper.applyModelSpeed, helper.model_v_kph, helper._speed_up_limit = 68, 1., 70, 60
  speed = 68
  for _ in range(400):
    speed = helper._auto_speed_up(speed)
  assert speed == pytest.approx(66) and helper._road_limit_ease_target == 60
  helper.model_v_kph = 40
  for _ in range(400):
    speed = helper._auto_speed_up(speed)
  assert speed == 60


def test_a_road_limit_ease_waits_for_the_gas_pedal_and_ignores_the_lead_raise():
  helper = easing_helper()
  helper._gas_pressed_count = 1
  assert all(helper._auto_speed_up(92) == 92 for _ in range(100))
  helper._gas_pressed_count, helper.button_cnt = -1, 5
  assert all(helper._auto_speed_up(92) == 92 for _ in range(100))
  helper.button_cnt = 0
  assert [helper._auto_speed_up(92) for _ in range(40)][-1] == 91
  helper = make_auto_speed_helper(1., -.01, 70, 60, offset=0)
  helper.v_ego_kph_set = 65
  assert helper._auto_speed_up(70) == 65
  helper.v_lead_kph, helper.d_rel = 70, 35
  helper.nRoadLimitSpeed = 80  # restored while a car ahead would raise it by 5 only
  assert helper._auto_speed_up(65) == 80


@pytest.mark.parametrize('upto', [0., 1.])
def test_road_speed_adjust_lowers_cruise_without_auto_speed_up(upto):
  helper = make_auto_speed_helper(upto, .39, 100, 60)
  for _ in range(149):
    assert helper._auto_speed_up(110) == 110
    assert helper.nRoadLimitSpeed_last == 100
  assert helper._auto_speed_up(110) == pytest.approx(90.5)  # 60*.39 + 110*.61
  assert helper.nRoadLimitSpeed_last == 60


def test_road_speed_adjust_debounces_uses_safety_factor_and_ignores_disengaged():
  # Replays 0000049b--9: disengaged 100->50 must never drop vCruise.
  helper = make_auto_speed_helper(1.1, 1.0, 100, 50, enabled=False, offset=-1, safety_factor=1.1)
  for _ in range(200):
    assert helper._auto_speed_up(110) == 110

  # Replays 0000049c--18: engaged 100->80 waits 1.5 s (150 frames), then targets 80*1.1=88.
  helper.enabled_last = True
  for _ in range(149):
    assert helper._auto_speed_up(110) == 110
  assert helper._auto_speed_up(110) == pytest.approx(55.0)
  # Reset to 100 -> 80 exact case
  helper = make_auto_speed_helper(1.1, 1.0, 100, 80, enabled=True, offset=-1, safety_factor=1.1)
  for _ in range(149):
    assert helper._auto_speed_up(110) == 110
  assert helper._auto_speed_up(110) == pytest.approx(88.0)

  # Transient glitch (<1.5 s) cancels cleanly.
  helper.nRoadLimitSpeed = 60
  for _ in range(50):
    assert helper._auto_speed_up(88) == 88
  helper.nRoadLimitSpeed = 80
  assert helper._auto_speed_up(88) == 88
  assert helper._road_speed_drop_count == 0

  # Non-negative offset wins over safety factor, even with AutoSpeedUptoRoadSpeedLimit=0.
  helper = make_auto_speed_helper(0., 1.0, 80, 60, enabled=True, offset=5, safety_factor=1.1)
  for _ in range(149):
    assert helper._auto_speed_up(88) == 88
  assert helper._auto_speed_up(88) == pytest.approx(65.0)


@pytest.mark.parametrize('following', [100, 60, 50])
def test_ramp_limit_leaves_the_set_speed_and_the_next_road_applies_its_own(following):
  # Replays 000004d1--41: 100 -> 60 on a JC ramp dropped 110 to 70 at 105 km/h.
  helper = make_auto_speed_helper(1.1, -.01, 100, 60, offset=10)
  helper._on_curve_controlled_ramp = True
  helper._v_cruise_kph_at_brake = 110
  for limit in (60, 40, 50):
    helper.nRoadLimitSpeed = limit
    for _ in range(300):
      assert helper._auto_speed_up(110) == 110
  assert helper._v_cruise_kph_at_brake == 110
  helper._on_curve_controlled_ramp = False  # the link class may drop out for a moment on the ramp
  for _ in range(99):
    assert helper._auto_speed_up(110) == 110
  helper._on_curve_controlled_ramp = True
  helper._auto_speed_up(110)
  helper._on_curve_controlled_ramp = False
  helper.nRoadLimitSpeed = following
  for _ in range(99):
    assert helper._auto_speed_up(80) == 80
  assert helper._auto_speed_up(80) == following + 10
  assert helper._auto_speed_up(95) == 95


def test_ramp_limit_only_blocks_lowering_and_is_judged_once():
  def on_ramp(last=100):
    helper = make_auto_speed_helper(1.1, -.01, last, 60, offset=10)
    helper._on_curve_controlled_ramp = True
    return helper
  assert on_ramp(50)._auto_speed_up(110) == 110  # a raised ramp limit does not lower a higher set speed
  assert on_ramp()._auto_speed_up(55) == 70  # a lower set speed still rises
  helper = on_ramp()
  assert helper._auto_speed_up(110) == 110
  assert helper._auto_speed_up(55) == 55  # the driver's own lower speed is kept
  helper = on_ramp()
  helper._auto_speed_up(110)
  helper._on_curve_controlled_ramp, helper._road_limit_live, helper.nRoadLimitSpeed = False, True, 50
  assert helper._auto_speed_up(110) == 60  # a navigation app takes over
  helper = on_ramp()
  helper.nRoadLimitSpeed = 100
  helper._auto_speed_up(110)
  helper.nRoadLimitSpeed, helper._on_curve_controlled_ramp = 60, False  # the class drops out as the limit arrives
  assert helper._auto_speed_up(110) == 110


def test_ramp_limit_keeps_the_speed_for_after_the_brake_while_disengaged():
  helper = make_auto_speed_helper(1.1, -.01, 100, 60, offset=10)
  helper._on_curve_controlled_ramp, helper._v_cruise_kph_at_brake = True, 110
  for helper.enabled_last in (True, False, True):
    assert helper._auto_speed_up(110) == 110
    assert helper._v_cruise_kph_at_brake == 110


def test_ramp_limit_waits_with_a_gradual_adjustment():
  helper = make_auto_speed_helper(1.1, 1., 100, 60, offset=10)
  helper._on_curve_controlled_ramp = True
  for _ in range(300):
    assert helper._auto_speed_up(110) == 110
  helper._on_curve_controlled_ramp = False
  for _ in range(248):
    assert helper._auto_speed_up(110) == 110
  assert helper._auto_speed_up(110) == 70


def test_road_speed_follow_mode_stays_off_without_auto_speed_up():
  helper = make_auto_speed_helper(0., -1, 60, 100)
  assert helper._auto_speed_up(60) == 60


@pytest.mark.parametrize("live, car_limit, expected", [
  (True, 0, 60),    # navigation app / KISA live: its limit
  (False, 60, 60),  # the car reports a limit this cycle
  (False, 0, 100),  # every source quiet: the kept 60 is stale, so the current speed (was 60 from 100 km/h)
])
def test_set_engage_ignores_a_stale_road_limit(live, car_limit, expected):
  helper, CS, CC = make_cruise_helper(81, ssikssik_cruise_active=False, cruise_enabled=False)
  helper._prepare_buttons = lambda CS, v_cruise_kph, remote=None: (v_cruise_kph, ButtonType.decelCruise, False)
  helper.v_ego_kph_set, helper.nRoadLimitSpeed, helper._road_limit_live = 100, 60, live
  helper.autoRoadSpeedOnEngage = True
  CS.speedLimit = car_limit
  assert helper._update_cruise_buttons(CS, CC, 64) == expected


@pytest.mark.parametrize("live, expected", [(True, 50), (False, 5)])
def test_resume_engage_ignores_a_stale_road_limit(live, expected):
  helper, CS, CC = make_cruise_helper(81, ssikssik_cruise_active=False, cruise_enabled=False, cruise_speed_initialized=False)
  helper.v_ego_kph_set = 0
  helper.autoRoadSpeedOnEngage, helper.nRoadLimitSpeed, helper._road_limit_live = True, 50, live
  assert helper._update_cruise_buttons(CS, CC, 80) == expected


@pytest.mark.parametrize("ev4", [False, True])
@pytest.mark.parametrize("hold", [False, True])
def test_brake_release_engages_the_same_on_ev4(ev4, hold):
  helper, cs, cc = make_paddle_stop_helper(0. if hold else 10.)
  cc.enabled = False
  helper.ev4_alt2 = ev4
  cs.canValid, cs.standstill = True, hold
  helper._brake_pressed_count = -1
  helper._soft_hold_active = int(hold)
  helper.soft_hold_on_cancel = False
  helper.params = SimpleNamespace(get_bool=lambda _: False)
  helper.v_cruise_kph = 60.
  helper.aTarget = 0.
  helper.desiredSpeed = 80.
  helper._update_cruise_state(cs, cc, 60.)
  assert helper._activate_cruise == 1
  assert helper._soft_hold_active == (2 if hold else 0)
  helper._activate_cruise = 0
  helper.autoCruiseControl = 0
  helper._update_cruise_state(cs, cc, 60.)
  assert not helper._activate_cruise


def ev4_soft_hold_case():
  helper, cs, cc = make_paddle_stop_helper(0., x_state=3, d_rel=5.)
  helper.ev4_alt2 = True
  helper.CP = SimpleNamespace(pcmCruise=False)
  helper.params = SimpleNamespace(get_bool=lambda _: False)
  helper._soft_hold_count, helper.soft_hold_on_cancel = 0, False
  helper.enabled_last, helper.v_cruise_kph = False, 60.
  helper.aTarget, helper.desiredSpeed = 0., 80.
  cs.gearShifter, cs.cruiseState.available = car.CarState.GearShifter.drive, True
  cs.standstill, cs.canValid, cs.brakePressed, cc.enabled = True, True, True, False
  cs.wheelSpeeds.fl = .05
  for _ in range(61):
    helper._prepare_brake_gas(cs, cc)
  assert helper._soft_hold_active == 1
  return helper, cs, cc


@pytest.mark.parametrize("field,value", [
  ("fl", .086806), ("fr", .060764), ("rl", -.052083), ("rr", float("nan")),
  ("vEgoRaw", .052083), ("vEgo", float("inf")), ("canTimeout", True), ("canValid", False),
  ("standstill", False), ("gasPressed", True), ("parkingBrake", True), ("brakeHoldActive", True),
  ("gearShifter", car.CarState.GearShifter.reverse),
])
@pytest.mark.parametrize("on_release", [False, True])
def test_ev4_soft_hold_requires_continuous_stop_through_release(field, value, on_release):
  helper, cs, cc = ev4_soft_hold_case()
  setattr(cs.wheelSpeeds if field in ("fl", "fr", "rl", "rr") else cs, field, value)
  cs.brakePressed = not on_release
  helper._prepare_brake_gas(cs, cc)
  assert (helper._soft_hold_active, helper._soft_hold_count) == (0, 0)


def test_ev4_soft_hold_restarts_confirmation_after_creep_and_keeps_engaged_hold():
  helper, cs, cc = ev4_soft_hold_case()
  cs.wheelSpeeds.fr = .060764
  helper._prepare_brake_gas(cs, cc)
  cs.wheelSpeeds.fr = 0.
  for _ in range(60):
    helper._prepare_brake_gas(cs, cc)
    assert helper._soft_hold_active == 0
  helper._prepare_brake_gas(cs, cc)
  assert helper._soft_hold_active == 1
  cs.brakePressed = False
  helper._prepare_brake_gas(cs, cc)
  helper._update_cruise_state(cs, cc, 60.)
  assert (helper._activate_cruise, helper._soft_hold_active) == (1, 2)
  cs.wheelSpeeds.rr = .08
  helper._prepare_brake_gas(cs, cc)
  assert helper._soft_hold_active == 2


def test_ev4_missing_wheels_do_not_confirm_standstill():
  helper, _, cc = ev4_soft_hold_case()
  cs = car.CarState(gearShifter="drive", canValid=True, standstill=True, brakePressed=True, cruiseState={"available": True})
  helper._prepare_brake_gas(cs, cc)
  assert (helper._soft_hold_active, helper._soft_hold_count) == (0, 0)


@pytest.mark.parametrize("ticks,v_ego,expected", [
  (10, 0., 1), (39, 0., 1), (10, 5., 1), (10, 15., 1),  # a short tap engages, also from a stop
  (60, 15., 1), (60, 5., -1), (60, 0., -1),              # a longer press engages from AutoGasCancelSpeed only
])
def test_gas_pedal_engages_the_same_on_ev4(ticks, v_ego, expected):
  results = []
  for ev4 in (False, True):
    helper, cs, cc = make_paddle_stop_helper(v_ego)
    cc.enabled = False
    helper.ev4_alt2 = ev4
    helper.CP = SimpleNamespace(pcmCruise=False)
    helper.params = SimpleNamespace(get_bool=lambda _: False)
    helper.v_ego_kph_set = round(v_ego * 3.6)
    helper.v_cruise_kph, helper.aTarget, helper.desiredSpeed = 50., 0., 250.
    helper.disengage_on_accelerator, helper.autoGasCancelSpeed, helper.autoGasSyncSpeed = False, 30, False
    helper.speedcam_gas_tok_consumed, helper._gas_tok_timer = False, 40
    helper._gas_pressed_count, helper._gas_pressed_count_last, helper._gas_pressed_value = -2, 0, 0.
    helper._soft_hold_count, helper.soft_hold_on_cancel, helper.enabled_last = 0, False, False
    cs.gearShifter, cs.standstill, cs.canValid, cs.gasPressed = car.CarState.GearShifter.drive, v_ego == 0., True, True
    for _ in range(ticks):
      helper._activate_cruise = 0
      helper._prepare_brake_gas(cs, cc)
      helper._update_cruise_state(cs, cc, 50.)
    cs.gasPressed = False
    helper._activate_cruise = 0
    helper._prepare_brake_gas(cs, cc)
    helper._update_cruise_state(cs, cc, 50.)
    results.append(helper._activate_cruise)
  assert results == [expected, expected]


@pytest.mark.parametrize("mode", [1, 2])
@pytest.mark.parametrize("button,step,target", [
  (ButtonType.accelCruise, 81, 81), (ButtonType.decelCruise, 79, 79),
  (ButtonType.resumeCruise, 80, 95), (ButtonType.setCruise, 80, 70),
])
def test_parallax_speed_adjustment_keeps_ssikssik_cruise(mode, button, step, target):
  helper, CS, CC = make_cruise_helper(step, True, True, cruise_speed_at_brake=95)
  helper._carrot_cruise_mode = mode
  helper._prepare_buttons = lambda *args: (step, button, False)
  helper.is_metric = True
  assert helper._update_cruise_buttons(CS, CC, 80) == target
  assert helper.ssikssik_cruise_active
  assert helper._v_cruise_kph_at_brake == 0


@pytest.mark.parametrize("mode", [1, 2])
@pytest.mark.parametrize("enabled,active,standstill,ready,expected", [
  (False, True, False, False, 80), (True, False, False, False, 81), (True, True, True, False, 80), (True, True, False, True, 80),
])
def test_parallax_plus_does_not_engage_or_skip_standstill(mode, enabled, active, standstill, ready, expected):
  helper, CS, CC = make_cruise_helper(81, active, enabled)
  helper._carrot_cruise_mode = mode
  helper._cruise_ready = ready
  CS.cruiseState.standstill = standstill
  assert helper._update_cruise_buttons(CS, CC, 80) == expected
  assert helper.ssikssik_cruise_active == (active and enabled)


@pytest.mark.parametrize("mode,active,expected", [(0, False, 83), (1, True, 84), (2, True, 84)])
def test_parallax_button_uses_current_mode_and_basic_step(mode, active, expected):
  helper, CS, CC = make_remote_helper("accelCruise", enabled=True)
  helper.ssikssik_cruise_active = True
  helper.frame = 0
  values = {"SsikssikCruiseMode": mode, "CruiseSpeedUnitBasic": 1, "CruiseButtonLongDelay": 40}
  helper.params = SimpleNamespace(get_int=lambda name: values.get(name, 0), get_float=lambda name: 0., get_bool=lambda name: False)
  helper.update_params(True)
  assert helper._update_cruise_buttons(CS, CC, 83) == expected
  assert helper.ssikssik_cruise_active == active


@pytest.mark.parametrize("active, external, live", [
  (0, False, False), (1, False, True), (2, False, True),  # navigation app (1, 2 with SDI) / KISA (2)
  (3, False, False), (4, False, False), (5, False, False), (6, False, False),  # stock-navi events keep an old value
  (5, True, True),  # an external route owns the limit even while a bump event is shown
])
def test_only_navigation_or_kisa_make_carrot_road_limit_live(monkeypatch, active, external, live):
  import openpilot.selfdrive.car.cruise as cruise
  helper = VCruiseSsikssik.__new__(VCruiseSsikssik)
  monkeypatch.setattr(cruise, "get_ssikssik_man", lambda sm: SimpleNamespace(
    nRoadLimitSpeed=30, activeCarrot=active, externalRouteActive=external, desiredSpeed=250,
    carrotCmdIndex=0, carrotCmd="", carrotArg=""))
  helper._update_ssikssik_man(None)
  assert helper._road_limit_live is live


@pytest.mark.parametrize("road, live, car_limit, model_speed, expected", [
  (30, False, 0, 1.1, 20),   # 505 seg 2: a stale boot 30 no longer raises the cruise (was 33)
  (60, False, 0, 1.1, 20),   # 505 seg 25: a stale 60 on a 30 road no longer raises to 66
  (60, False, 30, 1.1, 33),  # stock limit fell before carrotMan refreshed
  (30, False, 60, 1.1, 33),  # no premature increase while waiting for confirmation
  (40, True, 0, 1.1, 44),    # live navigation / KISA limit: unchanged
  (40, False, 40, 1.1, 44),  # the car reports a limit this cycle: unchanged
  (60, False, 0, -1.1, 66),  # model-lowers mode keeps ssikssik_serv's value as before
])
def test_model_speed_up_raises_only_to_a_live_limit(road, live, car_limit, model_speed, expected):
  helper = make_auto_speed_helper(0., 0., road, road)
  helper.applyModelSpeed, helper.model_v_kph = model_speed, 100.
  helper._road_limit_live = live
  helper._speed_up_limit = helper._live_road_limit(car.CarState(speedLimit=car_limit))
  assert helper._auto_speed_up(20) == pytest.approx(expected)


@pytest.mark.parametrize("off", [ButtonType.cancel, ButtonType.mainCruise])
@pytest.mark.parametrize("ev4,cancel_mode", [(True, 0), (True, 1), (False, 0)])
def test_lfa_interrupted_by_cruise_off_does_not_become_a_tap(off, ev4, cancel_mode):
  helper, CS, CC = make_remote_helper(None, enabled=True)
  helper.ev4_alt2 = ev4
  helper._cancel_button_mode = cancel_mode
  helper._lat_enabled = True

  def tick(*edges):
    CS.buttonEvents = [car.CarState.ButtonEvent(type=kind, pressed=pressed) for kind, pressed in edges]
    helper._update_cruise_buttons(CS, CC, 80)

  tick((ButtonType.lfaButton, True))
  tick((ButtonType.lfaButton, False), (off, True))
  assert helper._lat_enabled == ev4
  tick((off, False))
  assert helper._cruise_cancel_state == (off == ButtonType.cancel)
  assert helper._lat_enabled == (ev4 and not (cancel_mode and off == ButtonType.cancel))
  lat = helper._lat_enabled
  tick((ButtonType.lfaButton, True))
  tick((ButtonType.lfaButton, False))
  assert helper._lat_enabled != lat
  assert helper._cruise_cancel_state == (off == ButtonType.cancel)
