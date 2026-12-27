from types import SimpleNamespace

import pytest

from opendbc.can import CANPacker
from opendbc.car.hyundai import hyundaicanfd
from opendbc.car.hyundai.values import CAR, HyundaiFlags


def state():
  return SimpleNamespace(
    cruise_buttons_alt2={"LFA_BTN": 0, "CRUISE_BUTTONS": 0},
    lfahda_cluster={"HDA_LFA_SymSta": 0, "HDA_CntrlModSta": 0},
    MainMode_ACC=False, ACCMode=0, scc_control={"InfoDisplay": 0},
    out=SimpleNamespace(vEgo=20., brakeHoldActive=False, parkingBrake=False),
  )


def request(cs, frame, enabled=True, stopping=False):
  address, data, bus = hyundaicanfd.create_alt2_adas_button_request(
    CANPacker("hyundai_canfd_generated"), SimpleNamespace(CAM=2), frame,
    SimpleNamespace(enabled=enabled), cs, stopping,
  )
  assert (address, bus, len(data)) == (0x10B, 2, 16)
  assert int.from_bytes(data[:2], "little") == hyundaicanfd.hkg_can_fd_checksum(address, None, bytearray(data))
  assert not any(data[2:10] + data[11:])  # intent only; Panda supplies the actual frame
  return data[10]


def test_retry_sequence_has_release_between_lfa_and_scc():
  cs = state()
  values = [request(cs, frame) for frame in range(0, 400, 2)]
  for offset in (0, 100):
    assert values[offset:offset + 15] == [0, 128, 128, 128, 128, 128, 0, 0, 0, 0, 0, 8, 8, 8, 0]


@pytest.mark.parametrize("stock_lfa", (1, 2, 3))
def test_lfa_retry_stops_when_stock_lfa_is_not_off(stock_lfa):
  cs = state()
  cs.lfahda_cluster["HDA_LFA_SymSta"] = stock_lfa
  assert request(cs, 2) == 0


def test_unknown_stock_lfa_is_not_treated_as_off():
  cs = state()
  cs.lfahda_cluster = None
  assert request(cs, 2) == 0


@pytest.mark.parametrize("key,value", (("LFA_BTN", 1), ("CRUISE_BUTTONS", 1), ("CRUISE_BUTTONS", 2),
                                      ("CRUISE_BUTTONS", 4), ("CRUISE_BUTTONS", 8), ("CRUISE_BUTTONS", 15)))
def test_driver_buttons_suppress_automatic_requests(key, value):
  cs = state()
  cs.cruise_buttons_alt2[key] = value
  assert request(cs, 2) == 0
  assert request(cs, 22) == 0


@pytest.mark.parametrize("mode", (1, 2))
def test_active_scc_is_not_toggled_off_when_hda_is_off(mode):
  cs = state()
  cs.MainMode_ACC, cs.ACCMode = True, mode
  assert not any(request(cs, f) & 15 for f in range(0, 1000, 2))


@pytest.mark.parametrize("mode", (0, 4))
def test_scc_main_on_but_cancelled_requests_set(mode):
  cs = state()
  cs.MainMode_ACC, cs.ACCMode = True, mode
  assert request(cs, 22) == 2


@pytest.mark.parametrize("interlock", ("brakeHoldActive", "parkingBrake"))
def test_interlock_blocks_scc_activation(interlock):
  cs = state()
  setattr(cs.out, interlock, True)
  assert request(cs, 22) == 0


def test_scc_requires_enabled_and_speed():
  cs = state()
  assert request(cs, 22, enabled=False) == 0
  cs.out.vEgo = 3.
  assert request(cs, 22) == 0


def test_standstill_resume_retains_existing_stopping_guard():
  cs = state()
  cs.MainMode_ACC, cs.ACCMode = True, 1
  cs.scc_control["InfoDisplay"] = 4
  assert request(cs, 12) == 2
  assert request(cs, 12, stopping=True) == 0


@pytest.mark.parametrize("alt2", (False, True))
def test_ccnc_routes_button_request_to_observed_format(monkeypatch, alt2):
  monkeypatch.setattr(hyundaicanfd, "Params", lambda: SimpleNamespace(get_int=lambda key: 0))
  cs = state()
  if not alt2:
    cs.cruise_buttons_alt2 = None
  cs.cruise_buttons_msg = {"NORMAL_CRUISE_MAIN_BTN": 0, "LFA_BTN": 0, "CRUISE_BUTTONS": 0}
  cs.cruise_btns_msg_canfd = "CRUISE_BUTTONS_ALT"
  cs.modelV2 = cs.adrv_0x161 = cs.adrv_0x200 = cs.adrv_0x1ea = cs.ccnc_0x162 = None
  msgs = hyundaicanfd.create_ccnc_messages(
    SimpleNamespace(flags=HyundaiFlags.CAMERA_SCC.value), CANPacker("hyundai_canfd_generated"),
    SimpleNamespace(CAM=2, ECAN=0), 2, SimpleNamespace(enabled=True, latActive=True), cs,
    SimpleNamespace(), 0, False, False, 0, False, 0, 0,
  )
  assert len(msgs) == 1
  assert msgs[0][0] == (0x10B if alt2 else 0x1AA)
  assert msgs[0][2] == 2


def cluster_main_request(monkeypatch, *, alt2=True, longitudinal=True, corner=2,
                         camera=True, main=False, mode=0, driver=None, **out_values):
  from opendbc.car import structs
  from opendbc.can.parser import get_raw_value

  # AutoEngage and AutoCruiseControl remain zero in this normal entry-point test.
  monkeypatch.setattr(hyundaicanfd, "Params", lambda: SimpleNamespace(get_int=lambda key: 0))
  cs = state()
  cs.out = structs.CarState(canValid=True, gearShifter="drive", vEgo=20.)
  for key, value in out_values.items():
    setattr(cs.out, key, value)
  cs.MainMode_ACC, cs.ACCMode = main, mode
  cs.scc_control["InfoDisplay"] = 4
  cs.modelV2 = cs.adrv_0x161 = cs.adrv_0x200 = cs.adrv_0x1ea = cs.ccnc_0x162 = None
  cs.cruise_buttons_msg = {"NORMAL_CRUISE_MAIN_BTN": 0, "ADAPTIVE_CRUISE_MAIN_BTN": 0,
                           "LFA_BTN": 0, "CRUISE_BUTTONS": 0}
  cs.cruise_btns_msg_canfd = "CRUISE_BUTTONS_ALT"
  if driver:
    cs.cruise_buttons_msg.update(driver)
    cs.cruise_buttons_alt2.update(driver)
  if not alt2:
    cs.cruise_buttons_alt2 = None
  packer = CANPacker("hyundai_canfd_generated")
  cp = structs.CarParams(flags=int(HyundaiFlags.CAMERA_SCC) if camera else 0,
                        openpilotLongitudinalControl=longitudinal)
  frames = []
  for frame in range(0, 400, 2):
    messages = hyundaicanfd.create_ccnc_messages(
      cp, packer, SimpleNamespace(CAM=2, ECAN=0), frame,
      SimpleNamespace(enabled=False, latActive=False), cs, SimpleNamespace(),
      0, False, False, corner, False, 0, 0,
    )
    for address, data, bus in messages:
      if address not in (0x10B, 0x1AA):
        continue
      assert bus == 2
      assert int.from_bytes(data[:2], "little") == hyundaicanfd.hkg_can_fd_checksum(address, None, bytearray(data))
      name = "CRUISE_BUTTONS_ALT2" if alt2 else "CRUISE_BUTTONS_ALT"
      values = {key: get_raw_value(data, sig) for key, sig in packer.dbc.name_to_msg[name].sigs.items()}
      frames.append((frame, values))
  return frames


@pytest.mark.parametrize("alt2", (False, True))
def test_cluster_main_activates_with_ssikssik_disabled(monkeypatch, alt2):
  frames = cluster_main_request(monkeypatch, alt2=alt2)
  if alt2:
    asserted = [frame for frame, values in frames if values["CRUISE_BUTTONS"] == 8]
    assert asserted == [22, 24, 26, 222, 224, 226]
  else:
    asserted = [frame for frame, values in frames if values["ADAPTIVE_CRUISE_MAIN_BTN"]]
    assert asserted == [12, 14, 16, 212, 214, 216]


@pytest.mark.parametrize("alt2", (False, True))
@pytest.mark.parametrize("blocked", (
  {"longitudinal": False}, {"camera": False}, {"corner": 0},
  {"canValid": False}, {"gearShifter": "park"}, {"gearShifter": "reverse"},
  {"vEgo": 3.}, {"vEgo": float("nan")}, {"vEgo": float("inf")}, {"brakePressed": True},
  {"brakeHoldActive": True}, {"parkingBrake": True},
))
def test_cluster_main_requires_replaced_scc_and_valid_driving_state(monkeypatch, alt2, blocked):
  frames = cluster_main_request(monkeypatch, alt2=alt2, **blocked)
  assert all(values["CRUISE_BUTTONS"] == 0 and not values.get("ADAPTIVE_CRUISE_MAIN_BTN", 0)
             for _, values in frames)


@pytest.mark.parametrize("alt2", (False, True))
@pytest.mark.parametrize("mode", (0, 1, 2, 4))
def test_cluster_main_does_not_toggle_or_resume_existing_main(monkeypatch, alt2, mode):
  frames = cluster_main_request(monkeypatch, alt2=alt2, main=True, mode=mode)
  assert all(values["CRUISE_BUTTONS"] == 0 and not values.get("ADAPTIVE_CRUISE_MAIN_BTN", 0)
             for _, values in frames)


@pytest.mark.parametrize("alt2,button", [(False, b) for b in (1, 2, 4)] + [(True, b) for b in (1, 2, 4, 8, 15)])
def test_cluster_main_defers_to_driver_buttons(monkeypatch, alt2, button):
  frames = cluster_main_request(monkeypatch, alt2=alt2, driver={"CRUISE_BUTTONS": button})
  assert all(values["CRUISE_BUTTONS"] == (0 if alt2 else button)
             and not values.get("ADAPTIVE_CRUISE_MAIN_BTN", 0) for _, values in frames)


def highway_stuck_state(lfa_sym=0, hda_cntrl=0):
  return SimpleNamespace(
    cruise_buttons_alt2={"LFA_BTN": 0, "CRUISE_BUTTONS": 0},
    lfahda_cluster={"HDA_OptUsmSta": 2, "HDA_LFA_SymSta": lfa_sym, "HDA_CntrlModSta": hda_cntrl},
    adrv_0x1ea={"HDA_MODE2": 0},
    ccnc_0x162={"FAULT_LSS": 1, "FAULT_HDA": 0, "FAULT_LCA": 0, "FAULT_SCC": 0, "FAULT_DAS": 0},
    scc_control={"SysFailState": 0, "InfoDisplay": 0},
    MainMode_ACC=True, ACCMode=1,
    paddle_button_prev=0, paddle_hold_frames=0,
    out=SimpleNamespace(
      cruiseState=SimpleNamespace(available=True),
      canValid=True, canTimeout=False, gearShifter="drive",
      brakePressed=False, brakeHoldActive=False, parkingBrake=False,
      gasPressed=False, regenBraking=False,
      naviMotorway=True, vEgo=25., steeringAngleDeg=2.,
      leftBlinker=False, rightBlinker=False,
    ),
  )


def recovery_request(cs, frame, recovery, *, enabled=True, stopping=False, override=False, desire=0,
                     ev4=True, model_present=True, lane_change_active=False,
                     hud_1ea_fresh=True, camera_hud_fresh=True, now_ns=None, can_now_ns=None):
  cc = SimpleNamespace(enabled=enabled, cruiseControl=SimpleNamespace(override=override))
  address, data, bus = hyundaicanfd.create_alt2_adas_button_request(
    CANPacker("hyundai_canfd_generated"), SimpleNamespace(CAM=2), frame,
    cc, cs, stopping, recovery=recovery, desire=desire, ev4=ev4,
    model_present=model_present, lane_change_active=lane_change_active,
    hud_1ea_fresh=hud_1ea_fresh, camera_hud_fresh=camera_hud_fresh,
    now_ns=now_ns, can_now_ns=can_now_ns,
  )
  assert (address, bus, len(data)) == (0x10B, 2, 16)
  assert int.from_bytes(data[:2], "little") == hyundaicanfd.hkg_can_fd_checksum(address, None, bytearray(data))
  assert not any(data[2:10] + data[11:])
  return data[10]


@pytest.mark.parametrize("lfa_sym,hda_cntrl", [(0, 0), (2, 2)])
def test_highway_stuck_hud_toggles_camera_main_after_dwell(lfa_sym, hda_cntrl):
  cs = highway_stuck_state(lfa_sym=lfa_sym, hda_cntrl=hda_cntrl)
  rec = hyundaicanfd.Alt2HudRecovery()
  main_frames, lfa_frames = [], []
  for frame in range(0, 802, 2):
    b = recovery_request(cs, frame, rec)
    if b == 8:
      main_frames.append(frame)
    elif b == 0x80:
      lfa_frames.append(frame)
    else:
      assert b == 0
  assert main_frames == [622, 624, 626]
  assert bool(lfa_frames) == (lfa_sym == 0)


def test_early_camera_main_drop_suppresses_same_window_reengage():
  cs = highway_stuck_state(lfa_sym=2, hda_cntrl=2)
  rec = hyundaicanfd.Alt2HudRecovery()
  for frame in range(0, 622, 2):
    assert recovery_request(cs, frame, rec) == 0
  assert recovery_request(cs, 622, rec) == 8
  cs.MainMode_ACC, cs.ACCMode = False, 0
  assert recovery_request(cs, 624, rec) == 0
  assert recovery_request(cs, 626, rec) == 0
  reengage = [f for f in range(628, 832, 2) if recovery_request(cs, f, rec) == 8]
  assert reengage == [822, 824, 826]


@pytest.mark.parametrize("gate", (
  "not_ev4", "not_motorway", "disabled", "main_disabled", "not_can_valid", "can_timeout", "not_drive",
  "brake", "brake_hold", "parking_brake", "gas", "override", "regen", "paddle", "paddle_hold",
  "stopping", "slow", "speed_nan", "steer_high", "steer_nan", "missing_model", "lane_change_active",
  "left_blinker", "right_blinker", "desire", "stale_camera_hud", "acc_mode_2", "sys_fail",
  "info_display_4", "hda_opt_off", "hda_mode2_nonzero", "hda_mode2_warn_5",
  "fault_hda", "fault_lca", "fault_scc", "fault_das",
  "missing_1ea", "missing_162", "missing_lfahda", "missing_scc",
))
def test_highway_hud_recovery_gates(gate):
  cs = highway_stuck_state(lfa_sym=2, hda_cntrl=2)
  kw = {}
  if gate == "not_ev4":
    kw["ev4"] = False
  elif gate == "not_motorway":
    cs.out.naviMotorway = False
  elif gate == "disabled":
    kw["enabled"] = False
  elif gate == "main_disabled":
    cs.out.cruiseState.available = False
  elif gate == "not_can_valid":
    cs.out.canValid = False
  elif gate == "can_timeout":
    cs.out.canTimeout = True
  elif gate == "not_drive":
    cs.out.gearShifter = "reverse"
  elif gate == "brake":
    cs.out.brakePressed = True
  elif gate == "brake_hold":
    cs.out.brakeHoldActive = True
  elif gate == "parking_brake":
    cs.out.parkingBrake = True
  elif gate == "gas":
    cs.out.gasPressed = True
  elif gate == "override":
    kw["override"] = True
  elif gate == "regen":
    cs.out.regenBraking = True
  elif gate == "paddle":
    cs.paddle_button_prev = 1
  elif gate == "paddle_hold":
    cs.paddle_hold_frames = 5
  elif gate == "stopping":
    kw["stopping"] = True
  elif gate == "slow":
    cs.out.vEgo = 9.9
  elif gate == "speed_nan":
    cs.out.vEgo = float("nan")
  elif gate == "steer_high":
    cs.out.steeringAngleDeg = 30.0
  elif gate == "steer_nan":
    cs.out.steeringAngleDeg = float("nan")
  elif gate == "missing_model":
    kw["model_present"] = False
  elif gate == "lane_change_active":
    kw["lane_change_active"] = True
  elif gate == "left_blinker":
    cs.out.leftBlinker = True
  elif gate == "right_blinker":
    cs.out.rightBlinker = True
  elif gate == "desire":
    kw["desire"] = 3
  elif gate == "stale_camera_hud":
    kw["camera_hud_fresh"] = False
  elif gate == "acc_mode_2":
    cs.ACCMode = 2
  elif gate == "sys_fail":
    cs.scc_control["SysFailState"] = 1
  elif gate == "info_display_4":
    cs.scc_control["InfoDisplay"] = 4
  elif gate == "hda_opt_off":
    cs.lfahda_cluster["HDA_OptUsmSta"] = 1
  elif gate == "hda_mode2_nonzero":
    cs.adrv_0x1ea["HDA_MODE2"] = 2
  elif gate == "hda_mode2_warn_5":
    cs.adrv_0x1ea["HDA_MODE2"] = 5
  elif gate == "fault_hda":
    cs.ccnc_0x162["FAULT_HDA"] = 1
  elif gate == "fault_lca":
    cs.ccnc_0x162["FAULT_LCA"] = 1
  elif gate == "fault_scc":
    cs.ccnc_0x162["FAULT_SCC"] = 1
  elif gate == "fault_das":
    cs.ccnc_0x162["FAULT_DAS"] = 1
  elif gate == "missing_1ea":
    cs.adrv_0x1ea = None
  elif gate == "missing_162":
    cs.ccnc_0x162 = None
  elif gate == "missing_lfahda":
    cs.lfahda_cluster = None
  elif gate == "missing_scc":
    cs.scc_control = None
  rec = hyundaicanfd.Alt2HudRecovery()
  assert not any(recovery_request(cs, frame, rec, **kw) == 8 for frame in range(0, 1002, 2))


def test_highway_hud_recovery_driver_hold_and_mid_pulse_abort():
  cs = highway_stuck_state(lfa_sym=2, hda_cntrl=2)
  rec = hyundaicanfd.Alt2HudRecovery()
  for frame in range(0, 502, 2):
    assert recovery_request(cs, frame, rec) == 0
  cs.cruise_buttons_alt2["CRUISE_BUTTONS"] = 1
  assert recovery_request(cs, 502, rec) == 0
  cs.cruise_buttons_alt2["CRUISE_BUTTONS"] = 0

  fired = []
  for frame in range(504, 1032, 2):
    b = recovery_request(cs, frame, rec)
    if b == 8:
      fired.append(frame)
      if frame == 1022:
        cs.cruise_buttons_alt2["CRUISE_BUTTONS"] = 3
    if frame == 1024:
      assert b == 0
      cs.cruise_buttons_alt2["CRUISE_BUTTONS"] = 0
  assert fired == [1022]


def test_highway_hud_recovery_cooldown_cap_and_resets():
  cs = highway_stuck_state(lfa_sym=2, hda_cntrl=2)
  rec = hyundaicanfd.Alt2HudRecovery()
  starts, prev = [], 0
  for frame in range(0, 25002, 2):
    b = recovery_request(cs, frame, rec)
    if b == 8 and prev == 0:
      starts.append(frame)
    prev = b
  assert starts == [622, 6622, 12622]

  # Warning mode 5 must not reset attempt budget.
  cs.adrv_0x1ea["HDA_MODE2"] = 5
  for frame in range(25002, 25402, 2):
    assert recovery_request(cs, frame, rec) == 0
  cs.adrv_0x1ea["HDA_MODE2"] = 0
  assert not any(recovery_request(cs, frame, rec) == 8 for frame in range(25402, 26502, 2))

  # 1 s of healthy HDA_MODE2 == 2 resets attempt budget.
  cs.adrv_0x1ea["HDA_MODE2"] = 2
  for frame in range(26502, 26604, 2):
    assert recovery_request(cs, frame, rec) == 0
  cs.adrv_0x1ea["HDA_MODE2"] = 0
  assert [f for f in range(26604, 27302, 2) if recovery_request(cs, f, rec) == 8] == [27222, 27224, 27226]

  # Exhaust attempts 2 and 3, verify 5 s off-motorway does not reset, 30 s does.
  extra_starts, prev = 0, 0
  for frame in range(27302, 45002, 2):
    b = recovery_request(cs, frame, rec)
    if b == 8 and prev == 0:
      extra_starts += 1
    prev = b
  assert extra_starts == 2

  cs.out.naviMotorway = False
  for frame in range(45002, 45502, 2):
    assert recovery_request(cs, frame, rec) == 0
  cs.out.naviMotorway = True
  assert not any(recovery_request(cs, frame, rec) == 8 for frame in range(45502, 46502, 2))

  cs.out.naviMotorway = False
  for frame in range(46502, 49504, 2):
    assert recovery_request(cs, frame, rec) == 0
  cs.out.naviMotorway = True
  assert [f for f in range(49504, 50302, 2) if recovery_request(cs, f, rec) == 8] == [50022, 50024, 50026]


def test_highway_hud_recovery_waits_for_full_window_start():
  cs = highway_stuck_state(lfa_sym=2, hda_cntrl=2)
  rec = hyundaicanfd.Alt2HudRecovery()
  fired = [f for f in range(126, 902, 2) if recovery_request(cs, f, rec) == 8]
  assert fired == [822, 824, 826]


@pytest.mark.parametrize("scenario", ("acc_0", "acc_4", "info_4", "missing_info_key"))
def test_early_acc_mode_or_info_display_drop_never_emits_set_in_same_window(scenario):
  cs = highway_stuck_state(lfa_sym=2, hda_cntrl=2)
  rec = hyundaicanfd.Alt2HudRecovery()
  # Start dwell at frame 200 so recovery fires in window 4 (822..826),
  # where 824 % 30 == 14 and 826 % 30 == 16 overlap the InfoDisplay==4 SET window.
  for frame in range(200, 822, 2):
    assert recovery_request(cs, frame, rec) == 0
  assert recovery_request(cs, 822, rec) == 8
  if scenario == "acc_0":
    cs.ACCMode = 0
  elif scenario == "acc_4":
    cs.ACCMode = 4
  elif scenario == "info_4":
    cs.scc_control["InfoDisplay"] = 4
  elif scenario == "missing_info_key":
    cs.scc_control.pop("InfoDisplay")
    cs.MainMode_ACC, cs.ACCMode = False, 0
  assert recovery_request(cs, 824, rec) == 0
  assert recovery_request(cs, 826, rec) == 0


@pytest.mark.parametrize("blocker", (
  "brake", "not_can_valid", "can_timeout", "blinker", "lane_change", "desire",
  "gas", "override", "regen", "paddle", "paddle_hold", "stopping",
  "steer_high", "missing_model", "driver_hold", "stale_camera_hud",
  "sys_fail", "fault_scc", "hda_mode2_warn_5",
))
def test_recovery_reengage_main_on_blocks_unsafe_conditions_and_resumes_when_safe(blocker):
  cs = highway_stuck_state(lfa_sym=2, hda_cntrl=2)
  rec = hyundaicanfd.Alt2HudRecovery()
  for frame in range(0, 622, 2):
    assert recovery_request(cs, frame, rec) == 0
  assert recovery_request(cs, 622, rec) == 8
  cs.MainMode_ACC, cs.ACCMode = False, 0
  assert recovery_request(cs, 624, rec) == 0
  assert recovery_request(cs, 626, rec) == 0

  kw = {}
  if blocker == "brake":
    cs.out.brakePressed = True
  elif blocker == "not_can_valid":
    cs.out.canValid = False
  elif blocker == "can_timeout":
    cs.out.canTimeout = True
  elif blocker == "blinker":
    cs.out.leftBlinker = True
  elif blocker == "lane_change":
    kw["lane_change_active"] = True
  elif blocker == "desire":
    kw["desire"] = 3
  elif blocker == "gas":
    cs.out.gasPressed = True
  elif blocker == "override":
    kw["override"] = True
  elif blocker == "regen":
    cs.out.regenBraking = True
  elif blocker == "paddle":
    cs.paddle_button_prev = 1
  elif blocker == "paddle_hold":
    cs.paddle_hold_frames = 5
  elif blocker == "stopping":
    kw["stopping"] = True
  elif blocker == "steer_high":
    cs.out.steeringAngleDeg = 30.0
  elif blocker == "missing_model":
    kw["model_present"] = False
  elif blocker == "driver_hold":
    cs.cruise_buttons_alt2["CRUISE_BUTTONS"] = 1
    assert recovery_request(cs, 700, rec) == 0
    cs.cruise_buttons_alt2["CRUISE_BUTTONS"] = 0
  elif blocker == "stale_camera_hud":
    kw["camera_hud_fresh"] = False
  elif blocker == "sys_fail":
    cs.scc_control["SysFailState"] = 1
  elif blocker == "fault_scc":
    cs.ccnc_0x162["FAULT_SCC"] = 1
  elif blocker == "hda_mode2_warn_5":
    cs.adrv_0x1ea["HDA_MODE2"] = 5

  start_check = 702 if blocker == "driver_hold" else 628
  for frame in range(start_check, 862, 2):
    assert recovery_request(cs, frame, rec, **kw) == 0, f"{blocker} leaked MAIN ON at {frame}"

  # Clear blocker (exiting motorway must not deadlock MAIN ON re-engage).
  cs.out.brakePressed = False
  cs.out.canValid = True
  cs.out.canTimeout = False
  cs.out.leftBlinker = False
  cs.out.gasPressed = False
  cs.out.regenBraking = False
  cs.paddle_button_prev = 0
  cs.paddle_hold_frames = 0
  cs.out.steeringAngleDeg = 1.0
  cs.out.naviMotorway = False
  cs.scc_control["SysFailState"] = 0
  cs.ccnc_0x162["FAULT_SCC"] = 0
  cs.adrv_0x1ea["HDA_MODE2"] = 0

  end_frame = 1232 if blocker == "driver_hold" else 1032
  resumed = [f for f in range(862, end_frame, 2) if recovery_request(cs, f, rec) == 8]
  assert resumed == ([1222, 1224, 1226] if blocker == "driver_hold" else [1022, 1024, 1026])


def test_early_main_rise_during_reengage_suppresses_same_window_set():
  cs = highway_stuck_state(lfa_sym=2, hda_cntrl=2)
  rec = hyundaicanfd.Alt2HudRecovery()
  for frame in range(0, 622, 2):
    assert recovery_request(cs, frame, rec) == 0
  assert recovery_request(cs, 622, rec) == 8
  cs.MainMode_ACC, cs.ACCMode = False, 0
  for frame in range(624, 822, 2):
    assert recovery_request(cs, frame, rec) == 0
  assert recovery_request(cs, 822, rec) == 8
  cs.MainMode_ACC = True
  assert recovery_request(cs, 824, rec) == 0
  assert recovery_request(cs, 826, rec) == 0
  # Next window keeps pending_reengage active until ACCMode restores:
  # unsafe condition (CAN timeout / brake) must block SET (2) at 1022..1026.
  cs.out.canTimeout = True
  for frame in range(828, 1032, 2):
    assert recovery_request(cs, frame, rec) == 0
  cs.out.canTimeout = False
  sets = [f for f in range(1032, 1232, 2) if recovery_request(cs, f, rec) == 2]
  assert sets == [1222, 1224, 1226]


def test_stale_cached_main_on_across_window_boundary_cannot_clear_pending_reengage():
  cs = highway_stuck_state(lfa_sym=2, hda_cntrl=2)
  rec = hyundaicanfd.Alt2HudRecovery()
  for frame in range(0, 622, 2):
    assert recovery_request(cs, frame, rec) == 0
  assert recovery_request(cs, 622, rec) == 8
  # CAN goes stale across the window boundary with cached MainMode_ACC still True.
  for frame in range(624, 802, 2):
    assert recovery_request(cs, frame, rec, camera_hud_fresh=False) == 0
  # Delayed MainMode_ACC=0 arrives at 802 while brake is pressed.
  cs.MainMode_ACC, cs.ACCMode = False, 0
  cs.out.brakePressed = True
  for frame in range(802, 832, 2):
    assert recovery_request(cs, frame, rec) == 0


@pytest.mark.parametrize("case", ("acc_mode_3_fault", "info_display_4"))
def test_acc_mode_3_fault_or_info_display_4_cannot_clear_pending_reengage(case):
  cs = highway_stuck_state(lfa_sym=2, hda_cntrl=2)
  rec = hyundaicanfd.Alt2HudRecovery()
  for frame in range(0, 622, 2):
    assert recovery_request(cs, frame, rec) == 0
  assert recovery_request(cs, 622, rec) == 8
  cs.MainMode_ACC, cs.ACCMode = False, 0
  for frame in range(624, 822, 2):
    assert recovery_request(cs, frame, rec) == 0
  assert recovery_request(cs, 822, rec) == 8
  cs.MainMode_ACC = True
  if case == "acc_mode_3_fault":
    cs.ACCMode = 3
    cs.scc_control["SysFailState"] = 1
  else:
    cs.ACCMode = 1
    cs.scc_control["InfoDisplay"] = 4
    cs.adrv_0x1ea["HDA_MODE2"] = 5
  for frame in range(824, 1002, 2):
    assert recovery_request(cs, frame, rec) == 0
  cs.out.brakePressed = True
  if case == "acc_mode_3_fault":
    cs.ACCMode = 0
    cs.scc_control["SysFailState"] = 0
  for frame in range(1002, 1032, 2):
    assert recovery_request(cs, frame, rec) == 0, f"{case} leaked button at {frame}"


def test_real_loop_stall_and_frozen_can_batch_fail_closed_while_boottime_offset_works():
  cs = highway_stuck_state(lfa_sym=2, hda_cntrl=2)
  rec = hyundaicanfd.Alt2HudRecovery()
  boot_offset = 36_000_000_000_000
  mono_ns = 10_000_000_000
  for frame in range(0, 490, 2):
    assert recovery_request(cs, frame, rec, now_ns=mono_ns, can_now_ns=mono_ns + boot_offset) == 0
    mono_ns += 20_000_000
  # Real 150 ms loop stall on consecutive frames (488 -> 490) resets dwell.
  mono_ns += 150_000_000
  fired = []
  for frame in range(490, 1102, 2):
    if recovery_request(cs, frame, rec, now_ns=mono_ns, can_now_ns=mono_ns + boot_offset) == 8:
      fired.append(frame)
    mono_ns += 20_000_000
  assert fired == [1022, 1024, 1026]

  # Frozen CAN batch blocks MAIN ON re-engage and blocks healthy HDA_MODE2 cap reset.
  cs.MainMode_ACC, cs.ACCMode = False, 0
  frozen_can = mono_ns + boot_offset
  for frame in range(1102, 1302, 2):
    assert recovery_request(cs, frame, rec, now_ns=mono_ns, can_now_ns=frozen_can) == 0
    mono_ns += 20_000_000
  cs.adrv_0x1ea["HDA_MODE2"] = 2
  for frame in range(1302, 1502, 2):
    assert recovery_request(cs, frame, rec, now_ns=mono_ns, can_now_ns=frozen_can) == 0
    mono_ns += 20_000_000
  assert rec.attempts == 1


def test_ccnc_messages_production_freshness_wiring_and_partial_parser_mock(monkeypatch):
  monkeypatch.setattr(hyundaicanfd, "Params", lambda: SimpleNamespace(get_int=lambda _: 0))
  packer = CANPacker("hyundai_canfd_generated")
  can = SimpleNamespace(ECAN=0, ACAN=1, CAM=2)
  cp_ev4 = SimpleNamespace(
    carFingerprint=CAR.KIA_EV4,
    flags=HyundaiFlags.CANFD | HyundaiFlags.CAMERA_SCC | HyundaiFlags.CANFD_HDA2,
    openpilotLongitudinalControl=True,
  )

  def make_parsers(can_now):
    cam = SimpleNamespace(
      bus_timeout=False,
      _last_update_nanos=can_now,
      dat={0x1EA: bytes(32), 0x1A0: bytes(32), 0x1E0: bytes(16), 0x162: bytes(32)},
      ts_nanos={
        "ADRV_0x1ea": {"HDA_MODE2": can_now - 20_000_000},
        "SCC_CONTROL": {"MainMode_ACC": can_now - 10_000_000},
        "LFAHDA_CLUSTER": {"HDA_OptUsmSta": can_now - 20_000_000},
        "CCNC_0x162": {"FAULT_SCC": can_now - 20_000_000},
      },
      vl={"ADRV_0x1ea": {}, "SCC_CONTROL": {}, "LFAHDA_CLUSTER": {}, "CCNC_0x162": {}},
    )
    pt = SimpleNamespace(
      bus_timeout=False,
      _last_update_nanos=can_now,
      dat={0x10B: bytes(16)},
      ts_nanos={"CRUISE_BUTTONS_ALT2": {"CRUISE_BUTTONS": can_now - 10_000_000}},
      vl={"CRUISE_BUTTONS_ALT2": {}},
    )
    return pt, cam

  def zeros(addr):
    return {k: 0 for k in packer.dbc.msgs[addr].sigs}

  def make_ccnc_cs():
    cs = highway_stuck_state(lfa_sym=2, hda_cntrl=2)
    cs.adrv_0x1ea = zeros(0x1EA)
    cs.ccnc_0x162 = zeros(0x162)
    cs.ccnc_0x162["FAULT_LSS"] = 1
    cs.modelV2 = SimpleNamespace(meta=SimpleNamespace(desire=SimpleNamespace(raw=0), desireState=[], laneChangeState="off", laneChangeDouble=False))
    cs.adrv_0x161 = cs.adrv_0x200 = cs.adrv_0x160 = None
    cs.is_metric = True
    cs.out.vEgoCluster = 25.0
    cs.out.naviTunnel = False
    return cs

  # 1) Partial parser mock without CANParser attributes must not raise.
  cs_partial = make_ccnc_cs()
  cs_partial.cp = SimpleNamespace()
  cs_partial.cp_cam = SimpleNamespace()
  cc = SimpleNamespace(enabled=True, latActive=True, cruiseControl=SimpleNamespace(override=False))
  hud = SimpleNamespace(setSpeed=25.0, lanesVisible=True, leadVisible=False, leadDistanceBars=2,
                        rightLaneVisible=True, leftLaneVisible=True, visualAlert=0)
  msgs = hyundaicanfd.create_ccnc_messages(
    cp_ev4, packer, can, 2, cc, cs_partial, hud, 0., 0, 0, 2, False, 0, 0,
    now_nanos=1_000_000_000, alt2_hud_recovery=hyundaicanfd.Alt2HudRecovery(),
  )
  assert any(addr == 0x10B and data[10] == 0 for addr, data, _ in msgs)

  # 2) Multi-packet replay (now_nanos < can_now) & Linux suspend CLOCK_BOOTTIME offset both succeed.
  for boot_offset in (15_000_000, 36_000_000_000_000):
    cs = make_ccnc_cs()
    rec = hyundaicanfd.Alt2HudRecovery()
    fired = []
    mono_ns = 10_000_000_000
    for frame in range(0, 640, 2):
      cs.cp, cs.cp_cam = make_parsers(mono_ns + boot_offset)
      msgs = hyundaicanfd.create_ccnc_messages(
        cp_ev4, packer, can, frame, cc, cs, hud, 0., 0, 0, 2, False, 0, 0,
        now_nanos=mono_ns, alt2_hud_recovery=rec,
      )
      b = [data[10] for addr, data, _ in msgs if addr == 0x10B][0]
      if b == 8:
        fired.append(frame)
      mono_ns += 20_000_000
    assert fired == [622, 624, 626], f"boot_offset={boot_offset}"

  # 3) Stale ADRV_0x1ea blocks recovery through create_ccnc_messages.
  cs = make_ccnc_cs()
  rec = hyundaicanfd.Alt2HudRecovery()
  mono_ns = 10_000_000_000
  for frame in range(0, 640, 2):
    cs.cp, cs.cp_cam = make_parsers(mono_ns)
    cs.cp_cam.ts_nanos["ADRV_0x1ea"]["HDA_MODE2"] = mono_ns - 300_000_000
    msgs = hyundaicanfd.create_ccnc_messages(
      cp_ev4, packer, can, frame, cc, cs, hud, 0., 0, 0, 2, False, 0, 0,
      now_nanos=mono_ns, alt2_hud_recovery=rec,
    )
    assert [data[10] for addr, data, _ in msgs if addr == 0x10B][0] == 0
    mono_ns += 20_000_000


def test_stale_1ea_cannot_reset_cap_and_frame_jumps_or_wrap_cannot_bypass_limits():
  cs = highway_stuck_state(lfa_sym=2, hda_cntrl=2)
  rec = hyundaicanfd.Alt2HudRecovery()
  # Forward jump breaks continuous dwell (490 frames + 20-frame gap restarts dwell).
  for frame in range(0, 490, 2):
    assert recovery_request(cs, frame, rec) == 0
  fired_after_jump = [f for f in range(510, 1102, 2) if recovery_request(cs, f, rec) == 8]
  assert fired_after_jump == [1022, 1024, 1026]

  for frame in range(1102, 20002, 2):
    recovery_request(cs, frame, rec)
  assert rec.attempts == hyundaicanfd.ALT2_HUD_RECOVERY_MAX_ATTEMPTS

  # Stale HDA_MODE2 == 2 must not reset attempts.
  cs.adrv_0x1ea["HDA_MODE2"] = 2
  for frame in range(20002, 20202, 2):
    assert recovery_request(cs, frame, rec, hud_1ea_fresh=False) == 0
  assert rec.attempts == hyundaicanfd.ALT2_HUD_RECOVERY_MAX_ATTEMPTS

  # Backward frame wrap must not reset attempts.
  cs.adrv_0x1ea["HDA_MODE2"] = 0
  for frame in range(0, 1002, 2):
    assert recovery_request(cs, frame, rec) == 0
  assert rec.attempts == hyundaicanfd.ALT2_HUD_RECOVERY_MAX_ATTEMPTS
