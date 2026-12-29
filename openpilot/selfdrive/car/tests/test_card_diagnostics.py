import time
import unittest
from types import SimpleNamespace

import pytest

from opendbc.can.parser import MessageState

from openpilot.selfdrive.car.card_diagnostics import (
  invalid_can_messages,
  CARD_DIAG_LOOP_WARN_US,
  CARD_DIAG_PROCESS_WARN_US,
  should_log_card_diagnostics,
)


class TestCardDiagnostics(unittest.TestCase):
  def test_normal_card_timing_does_not_log(self):
    # Representative upper bounds from recent multi-vehicle route analysis.
    self.assertFalse(should_log_card_diagnostics(loop_max_us=25_865, process_max_us=10_798, can_timeouts=0))

  def test_card_problem_logs(self):
    cases = [
      (CARD_DIAG_LOOP_WARN_US, 0, 0),
      (0, CARD_DIAG_PROCESS_WARN_US, 0),
      (0, 0, 1),
    ]
    for loop_max_us, process_max_us, can_timeouts in cases:
      with self.subTest(loop_max_us=loop_max_us, process_max_us=process_max_us, can_timeouts=can_timeouts):
        self.assertTrue(should_log_card_diagnostics(loop_max_us, process_max_us, can_timeouts))


def _parser(*states):
  return SimpleNamespace(message_states={s.address: s for s in states}, _last_update_nanos=10**9, bus_timeout=False)


def _state(address, name, last_nanos):
  state = MessageState(address=address, name=name, size=8, signals=[])
  state.timestamps.append(last_nanos)  # default timeout_threshold is 1e5 ns
  return state


class TestInvalidCanMessages(unittest.TestCase):
  def test_names_timed_out_message(self):
    cp = _parser(_state(0x1A0, "OK", 10**9), _state(0x1CF, "CRUISE_BUTTONS", 0))
    self.assertEqual(invalid_can_messages([cp]), "CRUISE_BUTTONS 0x1CF")

  def test_caps_names_and_empty_when_valid(self):
    lost = _parser(*[_state(0x100 + i, f"M{i}", 0) for i in range(6)])
    self.assertEqual(invalid_can_messages([lost]), "M0 0x100, M1 0x101")
    self.assertEqual(invalid_can_messages([_parser(_state(0x1A0, "OK", 10**9))]), "")


@pytest.mark.parametrize("hda2", [1, 0])  # CanfdHDA2: HDA2 and non-HDA2 branches of the ALT_BUTTONS check
def test_ioniq5pe_missing_1cf_keeps_cruise_buttons(monkeypatch, hda2):
  from opendbc.car import gen_empty_fingerprint
  from opendbc.car.hyundai import carcontroller, carstate, hyundaicanfd, interface
  from opendbc.car.hyundai.values import CAR, HyundaiFlags, HyundaiSafetyFlags
  values = {"HyundaiCameraSCC": 2, "CanfdHDA2": hda2}

  class FakeParams:
    def get_int(self, k, *a, **kw): return values.get(k, 0)
    def get(self, k, *a, **kw): return str(gen_empty_fingerprint()) if k == "FingerPrints" else None
    def get_bool(self, k, *a, **kw): return False
    def __getattr__(self, name): return lambda *a, **kw: 0

  fake = FakeParams()
  monkeypatch.setattr(interface, "Params", lambda: fake)
  monkeypatch.setattr(carstate, "Params", lambda: fake)
  monkeypatch.setattr(carcontroller, "Params", lambda: fake)
  monkeypatch.setattr(hyundaicanfd, "Params", lambda: fake)
  # Another CAN-FD car without 0x1CF is still the ALT_BUTTONS variant
  ev6 = interface.CarInterface.get_params(CAR.KIA_EV6, gen_empty_fingerprint(), [], False, False, False)
  assert ev6.flags & HyundaiFlags.CANFD_ALT_BUTTONS
  CP = interface.CarInterface.get_params(CAR.HYUNDAI_IONIQ_5_PE, gen_empty_fingerprint(), [], False, False, False)
  assert not CP.flags & HyundaiFlags.CANFD_ALT_BUTTONS
  assert not any(cfg.safetyParam & HyundaiSafetyFlags.CANFD_ALT_BUTTONS for cfg in CP.safetyConfigs)

  # 0x1CF stays registered, so its absence becomes canValid=False (canError) instead of a silent variant switch
  CI = interface.CarInterface(CP)
  assert any(0x1CF in cp.message_states for cp in CI.can_parsers.values())
  t = time.monotonic_ns() + 3 * 10**9  # past the parser's 2 s grace for never-seen messages
  for i in range(10):
    CS = CI.update([(t + i * 10**7, [])])
  assert not CS.canValid
  assert invalid_can_messages(CI.can_parsers.values())


def test_card_step_resets_pre_init_loop_diag_on_initialized_transition():
  import ast
  from pathlib import Path

  path = Path(__file__).parents[1] / "card.py"
  tree = ast.parse(path.read_text(encoding="utf-8"))
  cls = next(node for node in tree.body if isinstance(node, ast.ClassDef) and node.name == "Car")
  method = next(node for node in cls.body if isinstance(node, ast.FunctionDef) and node.name == "step")
  ns = {
    "time": SimpleNamespace(thread_time=lambda: 0.0, monotonic_ns=lambda: 1_000_000_000, monotonic=lambda: 1.0),
    "EventName": SimpleNamespace(selfdriveInitializing="selfdriveInitializing"),
    "CAN_BACKEND": "test",
  }
  exec(compile(ast.Module(body=[method], type_ignores=[]), str(path), "exec"), ns)

  class Inputs(dict):
    seen = {"onroadEvents": True}

  state = SimpleNamespace(buttonEvents=[])
  controls_seen = []

  def fake_controls_update(cs, cc):
    controls_seen.append((
      car.card_diag_slow_loop,
      car.card_diag_loop_max_us,
      car.card_diag_can_timeouts,
      car.card_diag_prev_recv_ns,
    ))

  car = SimpleNamespace(
    state_update=lambda: state,
    state_publish=lambda cs: None,
    cruise_main_toggle=SimpleNamespace(update=lambda *a: False),
    CP=SimpleNamespace(passive=False),
    CI=SimpleNamespace(CC=None),
    aprk_diag=SimpleNamespace(supported=False, update=lambda *a, **k: []),
    sm=Inputs(carControl=SimpleNamespace(enabled=False), onroadEvents=[SimpleNamespace(name="selfdriveInitializing")]),
    v_cruise_helper=SimpleNamespace(frame=1, runtime_timing={}),
    runtime_diagnostics=SimpleNamespace(record=lambda **k: None),
    card_diag_recv_ns=999_000_000,
    card_diag_prev_recv_ns=980_000_000,
    card_diag_loop_max_us=45_000,
    card_diag_slow_loop=17,
    card_diag_can_timeouts=3,
    card_diag_stage_current={},
    initialized_prev=False,
    controls_update=fake_controls_update,
  )

  # Pre-init step: counters stay untouched.
  ns["step"](car)
  assert not car.initialized_prev
  assert (car.card_diag_slow_loop, car.card_diag_loop_max_us, car.card_diag_can_timeouts, car.card_diag_prev_recv_ns) == (
    17, 45_000, 3, 980_000_000
  )
  assert controls_seen == []

  # First initialized step (False -> True): pre-init counters reset before controls_update.
  car.sm["onroadEvents"] = []
  ns["step"](car)
  assert car.initialized_prev
  assert controls_seen == [(0, 0, 0, 0)]

  # Steady-state initialized step (True -> True): counters are NOT reset.
  car.card_diag_slow_loop = 2
  car.card_diag_loop_max_us = 15_000
  car.card_diag_can_timeouts = 1
  car.card_diag_prev_recv_ns = 1_010_000_000
  ns["step"](car)
  assert controls_seen[-1] == (2, 15_000, 1, 1_010_000_000)


def test_hyundai_init_uses_nonblocking_personality_max(monkeypatch):
  from opendbc.car import structs
  from opendbc.car.hyundai import interface

  calls = []

  class FakeParams:
    def put_int(self, key, val):
      calls.append(("put_int", key, val))

    def put_int_nonblocking(self, key, val):
      calls.append(("put_int_nonblocking", key, val))

    def get_int(self, key, *a, **kw):
      return 0

  monkeypatch.setattr(interface, "Params", lambda: FakeParams())
  CP = structs.CarParams(openpilotLongitudinalControl=False)
  interface.CarInterface.init(CP, lambda *a, **k: [], lambda *a, **k: None)
  assert calls == [("put_int_nonblocking", "LongitudinalPersonalityMax", 4)]


if __name__ == "__main__":
  unittest.main()


def test_background_stage_report_retains_field_names_and_units(capsys):
  from openpilot.selfdrive.car.card_diagnostics import report_card_stages
  names = ("decode", "ci_update", "sm_update", "vision", "state_tail", "state_total", "publish", "apply", "sendcan", "total")
  report_card_stages((1, 50000, 20000, 2, 4, 100, dict.fromkeys(names, 1234), dict.fromkeys(names, 567)))
  header, state, send = capsys.readouterr().out.splitlines()
  assert header == "card_sendcan_diag: can_timeouts=1, loop_max_us=50000, process_max_us=20000, loop_over_12ms=2, process_over_5ms=4"
  for line, group, labels in ((state, "state", ("decode", "ci", "sm", "vision", "tail", "state")),
                              (send, "send", ("publish", "apply", "sendcan", "total"))):
    assert line == f"card_stage_{group}_diag: " + ", ".join(f"{k}_avg_us=12, {k}_max_us=567" for k in labels)
