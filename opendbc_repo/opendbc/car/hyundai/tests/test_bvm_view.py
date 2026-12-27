import math

import pytest

from opendbc.can.parser import CANParser
from opendbc.car import Bus, structs
from opendbc.car.hyundai.carcontroller import CarController
from opendbc.car.hyundai.reverse_bvm import ReverseBvm
from opendbc.car.hyundai.tests.test_steering_handover_controller import setup_controller, step
from opendbc.car.hyundai.values import CAR, HyundaiFlags


def setup_reverse(monkeypatch, *, passive=False):
  original, cs, cc, settings = setup_controller(monkeypatch)
  # Use the real single-Panda offset. The shared steering fixture has no safety configs.
  cp = original.CP
  cp.carFingerprint = CAR.KIA_K8_HEV_PE
  cp.flags |= int(HyundaiFlags.CANFD_HDA2 | HyundaiFlags.CANFD_HDA2_ALT_STEERING)
  settings["HyundaiCameraSCC"] = 2
  cp.safetyConfigs = [{"safetyModel": "hyundaiCanfd"}]
  cp.passive = passive
  cs.cp = CANParser("hyundai_canfd_generated", [], 0)
  return CarController({Bus.pt: "hyundai_canfd_generated"}, cp), cs, cc, settings


def feed(controller, cs, cc, data=None, bus=0):
  now = (controller.frame + 1) * 10_000_000
  cs.cp.update([(now, [] if data is None else [(0x400, data, bus)])])
  _, messages = step(controller, cs, cc)
  return [msg for msg in messages if msg[0] == 0x400]


@pytest.mark.parametrize("gear,view", [("drive", 4), ("reverse", 0), ("reverse", 1)])
def test_retired_camera_settings_cannot_request_a_view(monkeypatch, gear, view):
  controller, cs, cc, settings = setup_reverse(monkeypatch)
  settings.update(CanfdBvmView=view, CanfdBvmAltTime=2, CanfdBvmReverse=2)
  cs.out.gearShifter = getattr(structs.CarState.GearShifter, gear)
  for i in range(101):
    assert not feed(controller, cs, cc, bytes(8) if i % 20 == 1 else None)
    assert 0x400 not in cs.cp.frame_observers


@pytest.mark.parametrize("side,view", [(1, 3), (2, 6)])
def test_reverse_only_follows_idle_frames_even_with_assistance_off(monkeypatch, side, view):
  controller, cs, cc, settings = setup_reverse(monkeypatch)
  settings["CanfdReverseBvmSide"] = side
  cc.enabled = cc.latActive = False
  cs.out.gearShifter = structs.CarState.GearShifter.reverse
  expected = (0x400, bytes([0, 0, 0, 0, view, 0, 0, 0]), 0)
  for i in range(121):
    # The request follows each new OEM message, independent of controller frame phase.
    result = feed(controller, cs, cc, bytes(8) if i % 20 == 7 else None)
    assert result == ([expected] if i in (27, 47, 67, 87, 107) else [])
  assert 0x400 not in cs.cp.addresses
  cs.out.gearShifter = structs.CarState.GearShifter.drive
  for i in range(60):
    assert not feed(controller, cs, cc, bytes(8) if i % 20 == 6 else None)


def test_side_change_and_disable_clear_the_observer(monkeypatch):
  controller, cs, cc, settings = setup_reverse(monkeypatch)
  cs.out.gearShifter = structs.CarState.GearShifter.reverse
  settings["CanfdReverseBvmSide"] = 1
  replies = []
  for i in range(120):
    if i == 24:
      settings["CanfdReverseBvmSide"] = 2
    if i == 74:
      settings["CanfdReverseBvmSide"] = 0
    replies.extend((i, msg.dat[4]) for msg in feed(controller, cs, cc, bytes(8) if i % 20 == 1 else None))
  assert replies == [(21, 3), (41, 6), (61, 6)]
  assert 0x400 not in cs.cp.frame_observers


def test_passive_and_existing_observer_are_respected(monkeypatch):
  controller, cs, cc, settings = setup_reverse(monkeypatch, passive=True)
  settings["CanfdReverseBvmSide"] = 2
  cs.out.gearShifter = structs.CarState.GearShifter.reverse
  for i in range(61):
    assert not feed(controller, cs, cc, bytes(8) if i % 20 == 1 else None)
  assert 0x400 not in cs.cp.frame_observers
  existing = cs.cp.frame_observers[0x400] = lambda *args: None
  bvm = ReverseBvm(0)
  bvm.configure(cs.cp, 1)
  assert bvm.side == 0 and cs.cp.frame_observers[0x400] is existing


def test_idle_response_does_not_drift_or_free_run():
  pt = CANParser("hyundai_canfd_generated", [], 0)
  bvm = ReverseBvm(0)
  bvm.configure(pt, 1)
  cs = structs.CarState(canValid=True, gearShifter="reverse")
  replies = []
  for i in range(800):
    now = (i + 1) * 10_000_000 + (i % 7) * 100_000
    if i < 600 and i % 20 == 0:
      pt.update([(now, [(0x400, bytes(8), 0)])])
    if bvm.request(cs, now) is not None:
      replies.append(i)
  assert replies == list(range(20, 600, 20))


@pytest.mark.parametrize("bus,side", [(1, 1), (5, 2), (1, 3), (0, -1), (0, 4), (0, 11)])
def test_unsupported_layout_or_side_stays_off(bus, side):
  pt = CANParser("hyundai_canfd_generated", [], bus)
  bvm = ReverseBvm(bus)
  bvm.configure(pt, side)
  assert bvm.side == 0 and 0x400 not in pt.frame_observers


@pytest.mark.parametrize("data", [bytes(7), bytes(24), bytes.fromhex("0000000003000000"),
                                  bytes.fromhex("0000000006000000"), bytes.fromhex("0100000000000000")])
def test_never_replace_stock_view_or_unknown_payload(data):
  pt = CANParser("hyundai_canfd_generated", [], 4)
  bvm = ReverseBvm(4)
  bvm.configure(pt, 2)
  cs = structs.CarState(canValid=True, gearShifter="reverse")
  for i, payload in enumerate((bytes(8), data, bytes(8), bytes(8)), 1):
    now = i * 200_000_000
    pt.update([(now, [(0x400, payload, 4)])])
    msg = bvm.request(cs, now)
    assert msg == ((0x400, bytes.fromhex("0000000006000000"), 4) if i == 4 else None)


@pytest.mark.parametrize("reason", ["park", "neutral", "drive", "unknown", "invalid", "timeout", "stale", "wrong_bus", "brief_r"])
def test_ineligible_frames_are_never_replayed(reason):
  pt = CANParser("hyundai_canfd_generated", [], 0)
  bvm = ReverseBvm(0)
  bvm.configure(pt, 1)
  cs = structs.CarState(canValid=True, gearShifter="reverse" if reason != "brief_r" else "park")
  pt.update([(200_000_000, [(0x400, bytes(8), 0)])])
  assert bvm.request(cs, 200_000_000) is None
  cs.gearShifter = reason if reason in ("park", "neutral", "drive", "unknown") else "reverse"
  cs.canValid = reason != "invalid"
  cs.canTimeout = reason == "timeout"
  pt.update([(400_000_000, [(0x400, bytes(8), int(reason == "wrong_bus"))])])
  now = 460_000_000 if reason == "stale" else 400_000_000
  assert bvm.request(cs, now) is None
  cs.gearShifter, cs.canValid, cs.canTimeout = "reverse", True, False
  for i in range(1, 55):
    assert bvm.request(cs, now + i * 10_000_000) is None


@pytest.mark.parametrize("sign,first,second", [(1, 3, 6), (-1, 6, 3)])
def test_steering_mode_confirms_turn_and_holds_view_through_center(monkeypatch, sign, first, second):
  controller, cs, cc, settings = setup_reverse(monkeypatch)
  settings["CanfdReverseBvmSide"] = 3
  cc.enabled = cc.latActive = False
  cs.out.gearShifter = "reverse"
  replies = []
  for i in range(162):
    if i < 31:
      angle = 11.9
    elif i <= 61:
      angle = 12
    elif 88 <= i <= 101:  # a short opposite turn, including the next camera packet
      angle = -24
    elif 126 <= i <= 141:  # exactly 150 ms before the next packet
      angle = -18
    else:
      angle = 17.9 if i % 2 else -17.9
    cs.out.steeringAngleDeg = sign * angle
    replies.extend((i, msg.dat[4]) for msg in feed(controller, cs, cc, bytes(8) if i % 20 == 1 else None))
  assert replies == [(61, first), (81, first), (101, first), (121, first), (141, second), (161, second)]


@pytest.mark.parametrize("reset", ["gear", "timeout", "invalid", "sensor", "nan", "infinite", "mode", "disable"])
def test_steering_mode_does_not_reuse_previous_side(reset):
  pt = CANParser("hyundai_canfd_generated", [], 0)
  bvm = ReverseBvm(0)
  bvm.configure(pt, 3)
  cs = structs.CarState(canValid=True, gearShifter="reverse", steeringAngleDeg=30)
  replies = []
  for i in range(101):
    now = (i + 1) * 10_000_000
    if i % 20 == 0:
      pt.update([(now, [(0x400, bytes(8), 0)])])
    if i == 40:
      cs.steeringAngleDeg = {"nan": math.nan, "infinite": math.inf}.get(reset, 0)
      cs.gearShifter = "drive" if reset == "gear" else "reverse"
      cs.canValid = reset != "invalid"
      cs.canTimeout = reset == "timeout"
      cs.vehicleSensorsInvalid = reset == "sensor"
      if reset in ("mode", "disable"):
        bvm.configure(pt, 2 if reset == "mode" else 0)
    if i == 41:
      cs = structs.CarState(canValid=True, gearShifter="reverse", steeringAngleDeg=0)
      bvm.configure(pt, 3)
    if i == 85:
      cs.steeringAngleDeg = -13
    msg = bvm.request(cs, now)
    if msg is not None:
      replies.append((i, msg.dat[4]))
  assert replies == ([(20, 3), (40, 6), (100, 6)] if reset == "mode" else [(20, 3), (100, 6)])


def test_steering_ignores_unconfirmed_time_gaps_and_unsent_views():
  pt = CANParser("hyundai_canfd_generated", [], 0)
  bvm = ReverseBvm(0)
  bvm.configure(pt, 3)
  cs = structs.CarState(canValid=True, gearShifter="reverse", steeringAngleDeg=30)
  for i in (0, *range(20, 81)):
    now = (i + 1) * 10_000_000
    if i % 20 == 0:
      payload = bytes.fromhex("0000000006000000") if i == 40 else bytes(8)
      pt.update([(now, [(0x400, payload, 0)])])
    if i == 45:
      cs.steeringAngleDeg = 0
    assert bvm.request(cs, now) is None
