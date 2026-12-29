"""Unit tests for EV4 Panda safetyTxBlocked boundary hardening (0x1A0, 0x165, 0xCB)."""
from types import SimpleNamespace as NS

import pytest

from opendbc.can import CANParser
from opendbc.car import Bus, structs
from opendbc.car.hyundai import carcontroller, hyundaicanfd
from opendbc.car.hyundai.values import CAR, HyundaiFlags, HyundaiSafetyFlags

EV4_FLAGS = int(
  HyundaiFlags.CANFD | HyundaiFlags.CANFD_HDA2 | HyundaiFlags.CAMERA_SCC |
  HyundaiFlags.ANGLE_CONTROL | HyundaiFlags.CANFD_ALT_BUTTONS | HyundaiFlags.EV
)
EV4_SAFETY_PARAM = int(189 | HyundaiSafetyFlags.CANFD_EV4_ALT2 | HyundaiSafetyFlags.CANFD_EV4_ALWAYS_LATERAL)


def make_ev4_controller(monkeypatch, *, safety_param=EV4_SAFETY_PARAM, alternative_experience=1, spas_assist_kph=10):
  settings = {"MaxAngleFrames": 89, "SpasSteerAssist": spas_assist_kph, "HyundaiCameraSCC": 1}
  params = NS(
    get_int=lambda key: int(settings.get(key, 0)),
    get_bool=lambda key: bool(settings.get(key, False)),
    get_float=lambda key: float(settings.get(key, 0.0)),
  )
  monkeypatch.setattr(carcontroller, "Params", lambda: params)
  monkeypatch.setattr(hyundaicanfd, "Params", lambda: params)
  monkeypatch.setattr(hyundaicanfd, "create_ccnc_messages", lambda *a, **kw: [])
  monkeypatch.setattr(hyundaicanfd, "create_adrv_messages", lambda *a, **kw: [])
  monkeypatch.setattr(hyundaicanfd, "create_lfahda_cluster", lambda *a, **kw: [])
  monkeypatch.setattr(hyundaicanfd, "create_tcs_messages", lambda *a, **kw: [])

  cp = structs.CarParams(
    carFingerprint=CAR.KIA_EV4,
    flags=EV4_FLAGS,
    wheelbase=2.82,
    steerRatio=14.3,
    openpilotLongitudinalControl=True,
    alternativeExperience=alternative_experience,
    safetyConfigs=[structs.CarParams.SafetyConfig(
      safetyModel=structs.CarParams.SafetyModel.hyundaiCanfd,
      safetyParam=safety_param,
    )],
  )
  ctrl = carcontroller.CarController({Bus.pt: "hyundai_canfd_generated"}, cp)
  cs = NS(
    out=structs.CarState(
      canValid=True,
      canTimeout=False,
      gearShifter=structs.CarState.GearShifter.drive,
      vEgo=10.0,
      vEgoRaw=10.0,
      standstill=False,
      wheelSpeeds=structs.CarState.WheelSpeeds(fl=10.0, fr=10.0, rl=10.0, rr=10.0),
      cruiseState=structs.CarState.CruiseState(available=True, enabled=True, standstill=False),
      steeringAngleDeg=0.0,
      steeringTorque=0.0,
      steeringPressed=False,
      gasPressed=False,
      brakePressed=False,
      regenBraking=False,
    ),
    modelV2=NS(frameId=1, position=NS(yStd=[0.1] * 33), meta=None, laneLines=(), laneLineProbs=()),
    radarState=None,
    is_metric=True,
    softHoldActive=0,
    paddle_button_prev=0,
    paddle_hold_frames=0,
    canfdSccHoldActive=False,
    scc_control={"ACC_ObjRelSpd": 0.0, "InfoDisplay": 0, "ZEROS_7": 0, "AccelLimitBandLower": 0.0},
    lfa_alt={"LKAS_ANGLE_ACTIVE": 1, "LKAS_ANGLE_CMD": 0.0, "LKAS_ANGLE_MAX_TORQUE": 0},
    lfa={},
    mdps=None,
    steer_touch_2af=None,
    adrv_0x161=None,
    blinker_stalks=None,
    panda_controls_allowed=True,
    can_nanos=0,
    aprk_stock_nanos=0,
    aprk_ack_nanos=0,
  )
  cc = structs.CarControl(enabled=True, latActive=True, longActive=True)
  cc.actuators.accel = 0.4
  cc.actuators.steeringAngleDeg = 5.0
  return ctrl, cs, cc


def decode_scc(msgs):
  scc_msgs = [m for m in msgs if m[0] == 0x1A0]
  assert len(scc_msgs) == 1
  parser = CANParser("hyundai_canfd_generated", [("SCC_CONTROL", 50)], 0)
  parser.update([1_000_000_000, scc_msgs])
  return parser.vl["SCC_CONTROL"]


def decode_lfa_alt(msgs):
  cb_msgs = [m for m in msgs if m[0] == 0xCB]
  assert len(cb_msgs) == 1
  dat = cb_msgs[0][1]
  active = (dat[3] >> 4) & 3
  limit = dat[6]
  return active, limit


# --- Case A: 0x1A0 (SCC_CONTROL) ---

@pytest.mark.parametrize("button", [4, 8])
@pytest.mark.parametrize("hold,gas", [(False, False), (True, False), (False, True)])
def test_physical_alt2_cancel_or_main_preempts_even_stale_control_and_hold(monkeypatch, button, hold, gas):
  ctrl, cs, cc = make_ev4_controller(monkeypatch)
  cs.out.gasPressed = gas
  if hold:
    cs.softHoldActive = 1
    cc.enabled = False
    cs.out.standstill = True
  cs.cruise_buttons_alt2 = {"CRUISE_BUTTONS": button, "LFA_BTN": 1}
  for f in (0, 2):
    ctrl.frame = f
    _, messages = ctrl.update(cc.as_reader(), cs, (f + 1) * 10_000_000)
    scc = decode_scc(messages)
    for key in ("ACCMode", "StopReq", "aReqRaw", "aReqValue"):
      assert scc[key] == pytest.approx(0.)


def test_case_a_scc_gas_pressed_emits_idle_mode2_immediately_even_before_cc_override(monkeypatch):
  ctrl, cs, cc = make_ev4_controller(monkeypatch, alternative_experience=1)
  # Engaged, normal frame 0 emits active ACCMode=1 with accel.
  _, msgs0 = ctrl.update(cc.as_reader(), cs, 10_000_000)
  scc0 = decode_scc(msgs0)
  assert scc0["ACCMode"] == 1
  assert scc0["aReqRaw"] == pytest.approx(0.4, abs=0.01)

  # Driver presses gas; CC.cruiseControl.override is STILL False (1-frame lag from controlsd).
  cs.out.gasPressed = True
  cc.cruiseControl.override = False
  ctrl.frame = 2
  _, msgs2 = ctrl.update(cc.as_reader(), cs, 30_000_000)
  scc2 = decode_scc(msgs2)
  # Panda hyundai_canfd_scc_allowed requires (idle && mode == 2) when gas_pressed and controls_allowed.
  assert scc2["ACCMode"] == 2
  assert scc2["aReqRaw"] == pytest.approx(0.0)
  assert scc2["aReqValue"] == pytest.approx(0.0)
  assert scc2["StopReq"] == 0


def test_case_a_scc_gas_pressed_disengage_on_gas_emits_idle_mode0(monkeypatch):
  # DisengageOnAccelerator ON (alternativeExperience without DISABLE_DISENGAGE_ON_GAS).
  ctrl, cs, cc = make_ev4_controller(monkeypatch, alternative_experience=0)
  cs.out.gasPressed = True
  _, msgs = ctrl.update(cc.as_reader(), cs, 10_000_000)
  scc = decode_scc(msgs)
  assert scc["ACCMode"] == 0
  assert scc["aReqRaw"] == pytest.approx(0.0)
  assert scc["aReqValue"] == pytest.approx(0.0)
  assert scc["StopReq"] == 0


@pytest.mark.parametrize("panda_allowed", [None, False, True])
def test_case_a_scc_engages_without_waiting_for_panda_like_other_cars(monkeypatch, panda_allowed):
  # Panda grants cruise from this command, so waiting for its status would never engage.
  ctrl, cs, cc = make_ev4_controller(monkeypatch)
  cs.panda_controls_allowed = panda_allowed
  _, msgs = ctrl.update(cc.as_reader(), cs, 10_000_000)
  scc = decode_scc(msgs)
  assert scc["ACCMode"] == 1
  assert scc["aReqRaw"] == pytest.approx(0.4, abs=0.01)


def test_ev4_cancel_release_cannot_restore_stale_scc_before_explicit_rearm(monkeypatch):
  ctrl, cs, cc = make_ev4_controller(monkeypatch)
  for f, (button, cancelled) in enumerate(((4, False), (0, True), (0, True), (0, False))):
    ctrl.frame = f * 2
    cs.cruise_buttons_alt2 = {"CRUISE_BUTTONS": button, "LFA_BTN": int(f < 2)}
    cs.out.cruiseCancelState = cancelled
    _, messages = ctrl.update(cc.as_reader(), cs, (ctrl.frame + 1) * 10_000_000)
    scc = decode_scc(messages)
    if button or cancelled:
      for key in ("ACCMode", "StopReq", "aReqRaw", "aReqValue"):
        assert scc[key] == pytest.approx(0.)
    else:
      assert scc["ACCMode"] == 1 and scc["aReqRaw"] == pytest.approx(.4)


@pytest.mark.parametrize("cancelled", [False, True])
def test_case_a_scc_preserves_ev4_soft_hold_and_clears_on_brake_or_gas(monkeypatch, cancelled):
  ctrl, cs, cc = make_ev4_controller(monkeypatch)
  cc.enabled = False
  cc.longActive = False
  cs.softHoldActive = 2
  cs.out.cruiseCancelState = cancelled
  cs.out.vEgo = cs.out.vEgoRaw = 0.0
  cs.out.standstill = True
  cs.out.wheelSpeeds = structs.CarState.WheelSpeeds(fl=0.0, fr=0.0, rl=0.0, rr=0.0)

  # EV4 soft hold after brake release with Panda controlsAllowed=True -> StopReq=1, zero demand.
  cs.panda_controls_allowed = True
  _, msgs = ctrl.update(cc.as_reader(), cs, 10_000_000)
  scc = decode_scc(msgs)
  assert scc["ACCMode"] == 1
  assert scc["StopReq"] == 1
  assert scc["aReqRaw"] == pytest.approx(0.0)
  assert scc["aReqValue"] == pytest.approx(0.0)

  # Gas tap during soft hold must immediately release to idle mode 0.
  cs.out.gasPressed = True
  ctrl.frame = 2
  _, msgs_gas = ctrl.update(cc.as_reader(), cs, 30_000_000)
  scc_gas = decode_scc(msgs_gas)
  assert scc_gas["ACCMode"] == 0
  assert scc_gas["StopReq"] == 0

  # Brake press on EV4 drops controls_allowed on Panda -> idle mode 0.
  cs.out.gasPressed = False
  cs.out.brakePressed = True
  ctrl.frame = 4
  _, msgs_brk = ctrl.update(cc.as_reader(), cs, 50_000_000)
  scc_brk = decode_scc(msgs_brk)
  assert scc_brk["ACCMode"] == 0
  assert scc_brk["StopReq"] == 0


# --- Case B: 0x165 (SPAS1 / SpasSteerAssist) ---

def test_case_b_spas_assist_blocked_when_braking_or_disengaged_and_exits_neutral(monkeypatch):
  ctrl, cs, cc = make_ev4_controller(monkeypatch, spas_assist_kph=10)
  # Observed drive scenario 1: v=9.7 kph, brk=1, en=0, lat=1 (AlwaysLateral) -> must NOT enter SPAS assist.
  cs.out.vEgo = cs.out.vEgoRaw = 9.7 / 3.6
  cs.out.wheelSpeeds = structs.CarState.WheelSpeeds(fl=9.7 / 3.6, fr=9.7 / 3.6, rl=9.7 / 3.6, rr=9.7 / 3.6)
  cs.out.steeringAngleDeg = 160.0
  cc.actuators.steeringAngleDeg = 175.0
  cs.out.brakePressed = True
  cc.enabled = False
  cc.latActive = True
  cs.panda_controls_allowed = False
  _, msgs = ctrl.update(cc.as_reader(), cs, 10_000_000)
  assert not ctrl.spas_assist_active
  assert not any(m[0] == 0x165 for m in msgs)

  # Now enter SPAS assist properly while engaged, not braking, controlsAllowed=True.
  cs.out.brakePressed = False
  cc.enabled = True
  cs.panda_controls_allowed = True
  for i in range(60):
    _, msgs = ctrl.update(cc.as_reader(), cs, (i + 2) * 10_000_000)
  assert ctrl.spas_assist_active
  assert ctrl.spas_assist_sending
  spas_active = [m for m in msgs if m[0] == 0x165]
  assert len(spas_active) == 1
  assert spas_active[0][1][3] == 0x4B

  # Observed drive scenario 2: v=0.8 kph, brk=1, en=0, lat=0 -> must exit with neutral zeroed 0x165 (NOT byte3=0x4B/0x0C).
  cs.out.vEgo = cs.out.vEgoRaw = 0.8 / 3.6
  cs.out.wheelSpeeds = structs.CarState.WheelSpeeds(fl=0.8 / 3.6, fr=0.8 / 3.6, rl=0.8 / 3.6, rr=0.8 / 3.6)
  cs.out.brakePressed = True
  cc.enabled = False
  cc.latActive = False
  cs.panda_controls_allowed = False
  _, exit_msgs = ctrl.update(cc.as_reader(), cs, 500_000_000)
  assert not ctrl.spas_assist_active
  assert not ctrl.spas_assist_sending
  spas_exit = [m for m in exit_msgs if m[0] == 0x165]
  assert len(spas_exit) == 1
  # Bytes 3..23 must all be 0x00 (unconditionally accepted by Panda safety_hyundai_canfd.h).
  assert all(b == 0 for b in spas_exit[0][1][3:])


# --- Case C: 0xCB (LFA_ALT) ---

def test_case_c_ev4_lfa_alt_brake_continuation_and_synchronous_drop(monkeypatch):
  ctrl, cs, cc = make_ev4_controller(monkeypatch)
  # Observed drive scenario: v=2.8 kph, brk=1, en=0, lat=1, ctrlAllow=False with NO prior active 0xCB.
  cs.out.vEgo = cs.out.vEgoRaw = 2.8 / 3.6
  cs.out.wheelSpeeds = structs.CarState.WheelSpeeds(fl=2.8 / 3.6, fr=2.8 / 3.6, rl=2.8 / 3.6, rr=2.8 / 3.6)
  cs.out.brakePressed = True
  cc.enabled = False
  cc.latActive = True
  cs.panda_controls_allowed = False
  _, msgs = ctrl.update(cc.as_reader(), cs, 10_000_000)
  assert decode_lfa_alt(msgs) == (1, 0)

  # Release brake while moving under AlwaysLateral -> 0xCB activates (active=2).
  cs.out.brakePressed = False
  _, msgs_on = ctrl.update(cc.as_reader(), cs, 20_000_000)
  active, limit = decode_lfa_alt(msgs_on)
  assert active == 2 and limit > 0

  # Press brake while active stream is fresh (<100ms) -> brake continuation keeps 0xCB active=2!
  cs.out.brakePressed = True
  _, msgs_cont = ctrl.update(cc.as_reader(), cs, 30_000_000)
  active_cont, limit_cont = decode_lfa_alt(msgs_cont)
  assert active_cont == 2 and limit_cont > 0

  # Host gap >= 100ms while braking -> drops synchronously to active=1, limit=0 (before Panda's 120ms timeout).
  _, msgs_timeout = ctrl.update(cc.as_reader(), cs, 140_000_000)
  assert decode_lfa_alt(msgs_timeout) == (1, 0)

  # Still braking at v=2.2 kph on next frame -> cannot resurrect 0xCB active=2!
  cs.out.vEgo = cs.out.vEgoRaw = 2.2 / 3.6
  cs.out.wheelSpeeds = structs.CarState.WheelSpeeds(fl=2.2 / 3.6, fr=2.2 / 3.6, rl=2.2 / 3.6, rr=2.2 / 3.6)
  _, msgs_stay_off = ctrl.update(cc.as_reader(), cs, 150_000_000)
  assert decode_lfa_alt(msgs_stay_off) == (1, 0)


@pytest.mark.parametrize("reason", ["standstill", "non_drive", "can_invalid", "regen_braking"])
def test_case_c_ev4_lfa_alt_drops_synchronously_on_revocation(monkeypatch, reason):
  ctrl, cs, cc = make_ev4_controller(monkeypatch)
  cc.enabled = False
  cc.latActive = True
  cs.panda_controls_allowed = False
  # Establish active AlwaysLateral 0xCB stream.
  _, msgs_on = ctrl.update(cc.as_reader(), cs, 10_000_000)
  assert decode_lfa_alt(msgs_on)[0] == 2

  if reason == "standstill":
    cs.out.standstill = True
    cs.out.vEgo = cs.out.vEgoRaw = 0.0
    cs.out.wheelSpeeds = structs.CarState.WheelSpeeds(fl=0.0, fr=0.0, rl=0.0, rr=0.0)
  elif reason == "non_drive":
    cs.out.gearShifter = structs.CarState.GearShifter.neutral
  elif reason == "can_invalid":
    cs.out.canValid = False
  elif reason == "regen_braking":
    cs.out.regenBraking = True

  # Even while CC.latActive is still True (1-frame lag), 0xCB drops immediately to active=1, limit=0.
  _, msgs_off = ctrl.update(cc.as_reader(), cs, 20_000_000)
  assert decode_lfa_alt(msgs_off) == (1, 0)


@pytest.mark.parametrize("button", ["cancel", "mainCruise"])
def test_ev4_cruise_off_buttons_keep_always_lateral_stream(monkeypatch, button):
  # Like other Hyundai/Kia cars, CANCEL and MAIN end cruise only; the 0xCB stream stays active.
  ctrl, cs, cc = make_ev4_controller(monkeypatch)
  cc.enabled = False
  cc.latActive = True
  cs.panda_controls_allowed = False
  _, msgs_on = ctrl.update(cc.as_reader(), cs, 10_000_000)
  assert decode_lfa_alt(msgs_on)[0] == 2
  kind = getattr(structs.CarState.ButtonEvent.Type, button)
  for i, pressed in enumerate([True, False]):
    cs.out.buttonEvents = [structs.CarState.ButtonEvent(type=kind, pressed=pressed)]
    _, msgs = ctrl.update(cc.as_reader(), cs, (i + 2) * 10_000_000)
    assert decode_lfa_alt(msgs)[0] == 2


def test_spas_assist_fails_closed_without_fresh_mdps_and_keeps_angle_on_cancel(monkeypatch):
  ctrl, cs, cc = make_ev4_controller(monkeypatch, spas_assist_kph=10)
  cs.out.vEgo = cs.out.vEgoRaw = 8.0 / 3.6
  cs.out.wheelSpeeds = structs.CarState.WheelSpeeds(fl=8.0 / 3.6, fr=8.0 / 3.6, rl=8.0 / 3.6, rr=8.0 / 3.6)
  cs.out.steeringAngleDeg = 160.0
  cc.actuators.steeringAngleDeg = 175.0
  cs.panda_controls_allowed = True
  # Enter SPAS assist with missing cp/0xEA: after the echo window, LKAS 0xCB must stay active (fail-closed).
  for i in range(60):
    _, msgs = ctrl.update(cc.as_reader(), cs, (i + 1) * 10_000_000)
  assert ctrl.spas_assist_active and ctrl.spas_assist_sending
  assert decode_lfa_alt(msgs)[0] == 2

  # Exit while TX is still allowed -> mode=3 cancel keeps current rate-limited angle (not 0.0 deg).
  cs.out.steeringAngleDeg = 120.0
  cc.actuators.steeringAngleDeg = 5.0
  _, exit_msgs = ctrl.update(cc.as_reader(), cs, 500_000_000)
  spas_exit = [m for m in exit_msgs if m[0] == 0x165]
  assert len(spas_exit) == 1
  angle_raw = int.from_bytes(spas_exit[0][1][12:14], "little", signed=True)
  assert abs(angle_raw) > 0


def test_ev4_safety_refreshes_when_card_sets_alternative_experience_after_init(monkeypatch):
  # Mirrors card.py startup order: get_car() constructs CarController while
  # CP.alternativeExperience is still 0, then card.py sets DISABLE_DISENGAGE_ON_GAS (bit 0).
  ctrl, cs, cc = make_ev4_controller(monkeypatch, alternative_experience=0)
  assert ctrl.ev4_alt2 is True
  assert ctrl.ev4_keep_on_gas is False

  # card.py updates CP.alternativeExperience after CarController.__init__.
  ctrl.CP.alternativeExperience = 1 | 32 | 128

  # Pressing gas while moving in Drive must keep both 0xCB lateral steering (active=2)
  # and 0x1A0 SCC override (ACCMode=2), not drop steering or idle SCC to ACCMode=0.
  cs.out.gasPressed = True
  cc.enabled = True
  cc.latActive = True
  cc.longActive = True
  cc.cruiseControl.override = False
  _, msgs = ctrl.update(cc.as_reader(), cs, 10_000_000)
  assert ctrl.ev4_keep_on_gas is True
  active, limit = decode_lfa_alt(msgs)
  assert active == 2 and limit > 0
  scc = decode_scc(msgs)
  assert scc["ACCMode"] == 2
  assert scc["aReqRaw"] == pytest.approx(0.0)
  assert scc["aReqValue"] == pytest.approx(0.0)

  # AlwaysLateral (cruise disengaged) also keeps 0xCB active=2 while pressing gas.
  cc.enabled = False
  cc.longActive = False
  cs.panda_controls_allowed = False
  ctrl.frame = 2
  _, msgs_always = ctrl.update(cc.as_reader(), cs, 30_000_000)
  active_always, limit_always = decode_lfa_alt(msgs_always)
  assert active_always == 2 and limit_always > 0

  # Passive transition disables ev4_alt2 on refresh.
  ctrl.CP.passive = True
  ctrl.refresh_ev4_safety()
  assert ctrl.ev4_alt2 is False


def test_ev4_brake_between_scc_frames(monkeypatch):
  ctrl, cs, cc = make_ev4_controller(monkeypatch)

  def tick(frame):
    return ctrl.update(cc.as_reader(), cs, frame * 10_000_000)[1]

  assert decode_scc(tick(1))["ACCMode"] == 1
  cs.out.brakePressed = True
  assert not any(m[0] == 0x1A0 for m in tick(2))
  cs.out.brakePressed = False
  idle = decode_scc(tick(3))
  assert [idle[k] for k in ("ACCMode", "StopReq", "aReqRaw", "aReqValue")] == pytest.approx([0] * 4)
  tick(4)
  assert decode_scc(tick(5))["ACCMode"] == 1


@pytest.mark.parametrize("target", [0.69, -0.29])
def test_ev4_gas_release_preserves_deceleration(monkeypatch, target):
  ctrl, cs, cc = make_ev4_controller(monkeypatch)
  cs.out.gasPressed = True
  cc.cruiseControl.override = True
  idle = decode_scc(ctrl.update(cc.as_reader(), cs, 10_000_000)[1])
  assert idle["aReqRaw"] == pytest.approx(0)
  cs.out.gasPressed = False
  cc.cruiseControl.override = False
  cc.actuators.accel = target
  ctrl.update(cc.as_reader(), cs, 20_000_000)
  active = decode_scc(ctrl.update(cc.as_reader(), cs, 30_000_000)[1])
  assert active["ACCMode"] == 1
  if target > 0:
    assert 0 < active["aReqValue"] < target
    assert active["aReqRaw"] == pytest.approx(active["aReqValue"])
  else:
    assert active["aReqRaw"] == pytest.approx(target)
