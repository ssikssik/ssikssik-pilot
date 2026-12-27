import pytest

from opendbc.car import Bus, structs
from opendbc.car.common.navi_fork import BranchRecord, SECOND, SelectedFork
from opendbc.car.hyundai.tests.test_speed_camera import _make_real_canfd_navi
from opendbc.car.hyundai.values import CAR


# Captured SEGMENT, alternate SEGMENT and two STUBs at the same fork.
RIGHT = ((0x4B9, "ce0779492570fcff"), (0x4C1, "ce2739591530fcff"),
         (0x4BF, "ce0719a9a90225e3"), (0x4BF, "c6073949a9f915e0"))
LEFT = ((0x4B9, "d00779591510fcff"), (0x4C1, "d02739492510fcff"),
        (0x4BF, "d00719a9a9f915e0"), (0x4BF, "d0073949a90225e1"))
HEARTBEAT = ((0x4A3, "41649a0940000100"), (0x4B4, "03000d4050750420"))


def _setup(monkeypatch, car=CAR.KIA_K8_HEV_PE):
  state, parsers = _make_real_canfd_navi(monkeypatch, car)
  assert state.fork_receiver is None
  state.op_params.get_bool.side_effect = lambda key: key in ("VehicleNaviRouteDrive", "ControlsReady")
  state._read_vehicle_navi_curve_params()
  state.controls_ready_count = 122
  state.monitor_fingerprint(parsers, True)
  cp = parsers[Bus.pt]

  def step(ms, frames=(), *, distance=0., valid=True, gear="drive", live=True, later=()):
    batches = [(ms, [*HEARTBEAT, *frames] if live else list(frames)), *later]
    cp.update([(t * 1_000_000, [(address, bytes.fromhex(data), cp.bus) for address, data in packets]) for t, packets in batches])
    state.totalDistance = distance
    ret = structs.CarState(canValid=valid, gearShifter=gear, vEgo=16.)
    state._update_vehicle_navi_events(cp, ret, False)
    state.fork_receiver.update(cp, state, ret)
    return ret

  return state, step


@pytest.mark.parametrize(("frames", "side", "target"), [(RIGHT, 2, 1998.), (LEFT, 1, 2000.)])
def test_selected_fork_burst(monkeypatch, frames, side, target):
  state, step = _setup(monkeypatch)
  step(1000, frames[:1])
  assert not step(1100, frames).vehicleNaviAdasisForkSide
  assert not step(1600, [(0x4B9, "ffffffffffffffff")]).vehicleNaviAdasisForkSide
  ret = step(2200, distance=18.)
  assert (ret.vehicleNaviAdasisForkSide, ret.vehicleNaviAdasisForkDistance) == (side, target - 18.)
  assert (ret.vehicleNaviTurnSource, ret.vehicleNaviTurnInfo) == (2, -1)
  state.op_params.get_bool.side_effect = lambda key: key == "ControlsReady"
  state._read_vehicle_navi_curve_params()
  assert state.fork_receiver is None


@pytest.mark.parametrize("other", [(), ((0x4C1, "ce2739591530fc"),), ((0x4C1, "ce2779591530fcff"),),
                                    ((0x4C1, "ce2739592530fcff"),), ((0x4C1, "002039591530fcff"),)])
def test_missing_short_or_inconsistent_alternate(monkeypatch, other):
  _, step = _setup(monkeypatch)
  step(1000, RIGHT[:1])
  step(1100, [RIGHT[0], *other, *RIGHT[2:]])
  step(1600)
  assert not step(2200).vehicleNaviAdasisForkSide


@pytest.mark.parametrize("reason", ["cancel", "can_invalid", "position_lost", "reverse", "explicit", "cancel_burst"])
def test_fork_cannot_survive_invalid_input(monkeypatch, reason):
  state, step = _setup(monkeypatch)
  step(1000, RIGHT[:1])
  step(1100, RIGHT)
  step(1600)
  assert step(2200).vehicleNaviAdasisForkSide
  state.navi_turn.explicit_tbt_seen = reason == "explicit"
  cancel = [(0x4B9, "0000b85925000000")] if reason.startswith("cancel") else []
  if reason == "cancel_burst":
    cancel.extend(RIGHT)
  lost = reason == "position_lost"
  assert not step(3300 if lost else 2400, cancel, live=not lost, valid=reason != "can_invalid",
                  gear="reverse" if reason == "reverse" else "drive").vehicleNaviAdasisForkSide
  assert not step(3400, RIGHT[:1]).vehicleNaviAdasisForkSide
  assert not step(4100).vehicleNaviAdasisForkSide


@pytest.mark.parametrize("car", [CAR.KIA_K8_HEV_1ST_GEN, CAR.HYUNDAI_IONIQ_5, CAR.GENESIS_GV80_PE])
def test_same_wire_protocol_uses_the_same_pairing(monkeypatch, car):
  _, step = _setup(monkeypatch, car)
  step(1000, RIGHT[:1])
  step(1100, RIGHT)
  step(1600)
  assert step(2200).vehicleNaviAdasisForkSide == 2


@pytest.mark.parametrize("car", [CAR.KIA_EV4, CAR.KIA_PV5])
def test_wrapped_protocol_keeps_its_native_receiver(monkeypatch, car):
  state, _ = _setup(monkeypatch, car)
  assert state.fork_receiver is None


def test_stale_parts_do_not_join():
  matcher = SelectedFork(5)
  matcher.add(BranchRecord(SECOND, 500., True, 5, 2))
  matcher.add(BranchRecord(SECOND, 500., False, 5, 1))
  matcher.add(BranchRecord(10 * SECOND, 500., True, 5, 2, -5.))
  matcher.add(BranchRecord(10 * SECOND, 500., False, 5, 1, 5.))
  assert matcher.guidance(12 * SECOND, 30.) is None


def test_common_matcher_expiry_contradiction_and_nearby_forks():
  def add(matcher, target, a=-10., b=5.):
    for chosen, angle in ((True, None), (False, None), (True, a), (False, b)):
      matcher.add(BranchRecord(SECOND, target, chosen, 5, 1, angle))

  matcher = SelectedFork(5)
  add(matcher, 500.)
  add(matcher, 503.)
  assert matcher.guidance(2 * SECOND, 10.) == (1, 490.)
  assert matcher.guidance(122 * SECOND, 10.) is None
  assert matcher.guidance(2 * SECOND, 501.) is None
  add(matcher, 500., 5., -10.)
  add(matcher, 500.)
  assert matcher.guidance(2 * SECOND, 10.) is None
  matcher.clear()
  add(matcher, 500.)
  add(matcher, 550.)
  assert matcher.guidance(2 * SECOND, 10.) is None
  for angle in (0., -5., 45.):
    matcher.clear()
    add(matcher, 500., b=angle)
    assert matcher.guidance(2 * SECOND, 10.) is None


@pytest.mark.parametrize("same_batch", [False, True])
def test_branch_cancel_then_new_route_forgets_the_old_fork(monkeypatch, same_batch):
  state, step = _setup(monkeypatch)
  step(1000, RIGHT[:1])
  step(1100, RIGHT)
  step(1600)
  assert step(2200).vehicleNaviAdasisForkSide == 2
  # The chosen branch loses its guidance bit, then a new route starts on the same path 10 ms later.
  cancel = (0x4BF, "ce0719a9a10225e3")
  if same_batch:
    ret = step(2300, [cancel], later=[(2310, [RIGHT[0]])])
  else:
    assert not step(2300, [cancel]).vehicleNaviAdasisForkSide
    ret = step(2310, [RIGHT[0]])
  assert not ret.vehicleNaviAdasisForkSide and state.navi_turn.path == 8 and state.fork_receiver.route_time
  assert not step(3000).vehicleNaviAdasisForkSide
  # The new route describes its own fork again.
  step(3100, RIGHT)
  step(3700)
  assert step(4200).vehicleNaviAdasisForkSide == 2
