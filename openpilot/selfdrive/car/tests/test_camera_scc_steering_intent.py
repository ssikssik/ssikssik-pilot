import ast
from pathlib import Path
from types import SimpleNamespace

import pytest

from openpilot.cereal import car
from openpilot.selfdrive.car import cruise
from opendbc.car.hyundai.carstate import CarState
from opendbc.car.hyundai.values import Buttons, HyundaiFlags


@pytest.fixture
def setup_driver(monkeypatch):
  def setup(auto_engage=0, ev4_mode=0):
    class Settings:
      def __init__(self, *args):
        pass

      def get_int(self, key):
        return {"AutoEngage": auto_engage, "CruiseButtonLongDelay": 40,
                "CruiseSpeedUnit": 10, "CruiseSpeedUnitBasic": 1, "CancelButtonMode": 0 if ev4_mode else 1}.get(key, 0)

      def get_float(self, key):
        return float(self.get_int(key))

      def get_bool(self, key):
        return False

    monkeypatch.setattr(cruise, "Params", Settings)
    monkeypatch.setattr(cruise, "CommandReader", lambda *args: SimpleNamespace(read=lambda **kwargs: None))
    cp = car.CarParams(brand="hyundai", flags=int(HyundaiFlags.CANFD | HyundaiFlags.CAMERA_SCC),
                       openpilotLongitudinalControl=True, pcmCruise=False)
    if ev4_mode:
      cp.carFingerprint = "KIA_EV4"
      cp.safetyConfigs = [dict(safetyModel="hyundaiCanfd", safetyParam=ev4_mode)]
    state = CarState.__new__(CarState)
    state.CP = cp
    state.main_enabled = auto_engage == 2
    state.manual_main_off_latched = False
    state.MainMode_ACC = False
    helper = cruise.VCruiseSsikssik(cp)
    cs = car.CarState(canValid=True, gearShifter="drive", vEgo=20., vEgoCluster=20.)
    sm = type("Messages", (dict,), {"alive": {"longitudinalPlan": False, "radarState": False,
                                             "drivingModelData": False}, "seen": {"carrotMan": False}})(
      carControl=car.CarControl(enabled=False, latActive=False, longActive=False))

    def tick(stock_main, *, main_release=False, button=Buttons.NONE, event=None):
      cs.radarInput.lastCanMonoTime += 10_000_000
      cs.radarInput.receiveMonoTime = cs.radarInput.lastCanMonoTime + 500_000
      cs.radarInput.canPacketCount = 1
      state.MainMode_ACC = stock_main
      state._update_canfd_main_enabled(button, main_release)
      cs.cruiseState.available = state.main_enabled  # Initialized/ready card path.
      cs.buttonEvents = [] if event is None else [car.CarState.ButtonEvent(type=event[0], pressed=event[1])]
      helper.update_v_cruise(cs, sm, True)
      cs.latEnabled = helper._lat_enabled  # Same publication as card.update.
      return cs

    return state, helper, tick
  return setup


@pytest.mark.parametrize("cancel", ["mainCruise"])
@pytest.mark.parametrize("resume", ["accelCruise", "decelCruise", "lfaButton"])
def test_ev4_main_lock_needs_a_paired_driver_action(setup_driver, cancel, resume):
  _, helper, tick = setup_driver(auto_engage=1, ev4_mode=189 | 8192 | 16384)
  assert tick(False).latEnabled
  assert not tick(False, event=(cancel, True)).latEnabled
  assert not tick(False, event=(cancel, False), main_release=cancel == "mainCruise").latEnabled
  helper._lat_enabled = True  # An automatic or remote request cannot release the lock.
  assert not tick(True).latEnabled
  assert not tick(True, event=(resume, False)).latEnabled
  assert not tick(True, event=(resume, True)).latEnabled
  assert tick(True, event=(resume, False)).latEnabled
  tick(True, event=("lfaButton", True))
  assert not tick(True, event=("lfaButton", False)).latEnabled


def test_ev4_cancel_ends_cruise_but_keeps_lateral(setup_driver):
  # origin/main parity: CANCEL does not lock steering; CancelButtonMode 0 keeps it.
  _, helper, tick = setup_driver(auto_engage=1, ev4_mode=189 | 8192 | 16384)
  assert tick(False).latEnabled
  assert tick(False, event=("cancel", True)).latEnabled
  assert tick(False, event=("cancel", False)).latEnabled
  assert tick(False).latEnabled
  assert not helper.ev4_lateral_lock.locked


@pytest.mark.parametrize("fault", ["brakePressed", "regenBraking", "gasPressed", "canTimeout", "reverse", "stale", "gap"])
def test_ev4_lateral_lock_rejects_invalid_release(fault):
  lock = cruise.EV4LateralLock(car.CarParams())
  cs = car.CarState(canValid=True, gearShifter="drive")
  cs.radarInput.canPacketCount = 1
  for stamp, kind, pressed in [(10, "mainCruise", True), (50, "accelCruise", True), (90, "accelCruise", False)]:
    cs.radarInput.lastCanMonoTime = stamp * 1_000_000
    cs.buttonEvents = [dict(type=kind, pressed=pressed)]
    if not pressed:
      if fault == "reverse":
        cs.gearShifter = "reverse"
      elif fault == "gap":
        cs.radarInput.lastCanMonoTime += 120_000_000
      elif fault != "stale":
        setattr(cs, fault, True)
    cs.radarInput.receiveMonoTime = cs.radarInput.lastCanMonoTime + (120_000_000 if not pressed and fault == "stale" else 0)
    lock.update(cs)
    assert lock.locked


def test_ev4_recorded_legacy_mode_preserves_cancel_setting(setup_driver):
  _, _, tick = setup_driver(auto_engage=1, ev4_mode=189)
  assert tick(False, event=("cancel", True)).latEnabled
  assert tick(False, event=("cancel", False)).latEnabled


@pytest.mark.parametrize("auto_engage", (0, 1, 2))
def test_stock_main_feedback_does_not_create_a_driver_enable(setup_driver, auto_engage):
  state, helper, tick = setup_driver(auto_engage)
  for stock_main in [False] * 5 + [True] * 20 + [False] * 5 + [True] * 20:
    cs = tick(stock_main)
    assert state.main_enabled == (auto_engage == 2)
    assert cs.latEnabled == (auto_engage > 0)
    assert helper._activate_cruise == 0


def test_driver_lfa_toggle_remains_off_through_stock_main_changes(setup_driver):
  _, _, tick = setup_driver()
  assert not tick(True).latEnabled
  for expected in (True, False, True, False):
    tick(True, event=("lfaButton", True))
    assert tick(True, event=("lfaButton", False)).latEnabled == expected
    for main in (False, True, True):
      assert tick(main).latEnabled == expected


def test_driver_main_button_can_arm_then_disable_while_oem_main_stays_on(setup_driver):
  state, _, tick = setup_driver()
  assert not tick(True).latEnabled
  assert tick(True, main_release=True).latEnabled
  tick(True, main_release=True)
  assert not state.main_enabled
  # Explicit LFA off must survive subsequent OEM MAIN feedback as well.
  tick(True, event=("lfaButton", True))
  assert not tick(True, event=("lfaButton", False)).latEnabled
  for main in (True, False, True):
    assert not tick(main).latEnabled


@pytest.mark.parametrize("button,event", [(Buttons.RES_ACCEL, "accelCruise"), (Buttons.SET_DECEL, "decelCruise")])
def test_driver_set_resume_can_enable_after_automatic_stock_main(setup_driver, button, event):
  state, _, tick = setup_driver()
  assert not tick(True).latEnabled
  tick(True, button=button, event=(event, True))
  assert tick(True, event=(event, False)).latEnabled
  assert state.main_enabled


@pytest.mark.parametrize("always_lateral", (False, True))
def test_production_lateral_gate_remains_closed_without_driver_intent(setup_driver, always_lateral):
  _, _, tick = setup_driver()
  source = Path(__file__).resolve().parents[2] / "controls/controlsd.py"
  node = next(node for node in ast.parse(source.read_text(encoding="utf-8")).body
              if isinstance(node, ast.FunctionDef) and node.name == "lateral_control_allowed")
  scope = {}
  exec(compile(ast.Module(body=[node], type_ignores=[]), str(source), "exec"), scope)
  for main in (False, True, True, False, True):
    cs = tick(main)
    assert not scope["lateral_control_allowed"](False, always_lateral, cs.latEnabled,
                                                False, False, False, False, False)
