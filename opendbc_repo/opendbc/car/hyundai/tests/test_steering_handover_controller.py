import itertools
from types import SimpleNamespace as NS

import pytest

from opendbc.car import Bus, structs
from opendbc.car.hyundai import carcontroller, hyundaicanfd
from opendbc.car.hyundai.values import CAR, HyundaiFlags


def setup_controller(monkeypatch, *, mode=None, angle=True, camera=True, car=CAR.KIA_EV6):
  settings = {"MaxAngleFrames": 89}
  if mode is not None:
    settings["SteerHandoverMode"] = mode  # leftover value on an upgraded device

  def get_int(key):
    assert key != "SteerHandoverMode", "retired setting must not be read"
    return settings.get(key, 0)

  params = NS(get_int=get_int, get_bool=lambda key: False)
  monkeypatch.setattr(carcontroller, "Params", lambda: params)
  monkeypatch.setattr(hyundaicanfd, "Params", lambda: params)
  # Keep actual angle limiting, legacy authority and steering
  # CAN packing. Unrelated cluster/button paths are outside this fixture.
  monkeypatch.setattr(hyundaicanfd, "create_lfahda_cluster", lambda *a, **kw: [])
  monkeypatch.setattr(hyundaicanfd, "create_lfa_icon_non_camera_scc", lambda *a, **kw: [])
  monkeypatch.setattr(carcontroller.CarController, "create_button_messages", lambda *a, **kw: [])
  flags = HyundaiFlags.CANFD
  if angle:
    flags |= HyundaiFlags.ANGLE_CONTROL
  if camera:
    flags |= HyundaiFlags.CAMERA_SCC
  cp = structs.CarParams(carFingerprint=car, flags=int(flags), wheelbase=3.0, steerRatio=14.26)
  controller = carcontroller.CarController({Bus.pt: "hyundai_canfd_generated"}, cp)
  controller.lkas_max_torque = 25
  cs = NS(out=structs.CarState(canValid=True, steeringPressed=True, steeringTorque=300, vEgoRaw=15),
          modelV2=NS(frameId=1, position=NS(yStd=[0.1] * 33)), is_metric=True,
          blinker_stalks=None, adrv_0x161=None, mdps=None, steer_touch_2af=None, lfa_alt={}, lfa={})
  cc = structs.CarControl(enabled=True, latActive=True)
  cc.actuators.steeringAngleDeg = 0.5
  return controller, cs, cc, settings


def step(controller, cs, cc, *, fresh=True):
  if fresh:
    cs.modelV2.frameId = controller.frame // 5 + 1
  return controller.update(cc.as_reader(), cs, (controller.frame + 1) * 10_000_000)


@pytest.mark.parametrize("driver", [-350, 350])
@pytest.mark.parametrize("target", [-6., -0.5, 0.5, 6.])
def test_ev4_keeps_minimum_authority_until_driver_releases(monkeypatch, driver, target):
  controller, cs, cc, _ = setup_controller(monkeypatch, car=CAR.KIA_EV4)
  cs.out.steeringPressed = False
  cs.out.steeringTorque = 0
  for _ in range(120):
    output, _ = step(controller, cs, cc)
  assert output.torqueOutputCan == 250

  cc.actuators.steeringAngleDeg = target
  cs.out.steeringTorque = driver
  cs.out.steeringPressed = True
  for frame in range(160):
    if frame == 120:
      cs.out.steeringTorque = -driver
    output, messages = step(controller, cs, cc)
    expected = max(25, 250 - 20 * (frame + 1))
    assert output.torqueOutputCan == expected
    assert next(data[6] for address, data, _ in messages if address == 0xCB) == expected

  cs.out.steeringPressed = False
  cs.out.steeringTorque = 0
  cc.actuators.steeringAngleDeg = 0.5
  for _ in range(35):
    output, _ = step(controller, cs, cc)
  assert 25 < output.torqueOutputCan < 250

  # Reapplying force during recovery must yield again, even if the model goes stale.
  cs.out.steeringPressed = True
  cs.out.steeringTorque = driver
  cc.actuators.steeringAngleDeg = target
  for _ in range(40):
    previous = output.torqueOutputCan
    output, _ = step(controller, cs, cc, fresh=False)
    assert output.torqueOutputCan <= previous
  assert output.torqueOutputCan == 25

  cs.out.steeringPressed = False
  cs.out.steeringTorque = 0
  for _ in range(200):
    output, _ = step(controller, cs, cc)
  assert output.torqueOutputCan == 250


@pytest.mark.parametrize("camera", [False, True])
def test_experimental_output_reaches_can_without_mutating_legacy(monkeypatch, camera):
  controller, cs, cc, _ = setup_controller(monkeypatch, mode=3, camera=camera)
  for _ in range(115):
    actuators, messages = step(controller, cs, cc)
  assert 70 < actuators.torqueOutputCan <= 80
  assert controller.lkas_max_torque == 25
  assert cs.out.steeringPressed
  if camera:
    data = next(data for address, data, bus in messages if address == 0xCB)
    assert abs(data[6] - actuators.torqueOutputCan) <= 0.5
  else:
    data = next(data for address, data, bus in messages if address == 0x12A)
    assert abs(data[12] - actuators.torqueOutputCan) <= 0.5
  assert actuators.steeringAngleDeg == pytest.approx(0.5)


@pytest.mark.parametrize("saved", [None, 0, 1, 2, 3, -1, 99])
def test_combined_recovery_is_standard_regardless_of_retired_setting(monkeypatch, saved):
  controller, cs, cc, _ = setup_controller(monkeypatch, mode=saved)
  for _ in range(115):
    output, _ = step(controller, cs, cc)
  assert controller.steer_handover.mode == 3
  assert 70 < output.torqueOutputCan <= 80
  assert controller.lkas_max_torque == 25


def test_retired_setting_changes_cannot_reset_recovery(monkeypatch):
  controller, cs, cc, settings = setup_controller(monkeypatch)
  for _ in range(100):
    step(controller, cs, cc)
  assert controller.steer_handover.state == "offering"
  offer_since = controller.steer_handover.offer_since
  for saved in (0, 1, 2, 3):
    settings["SteerHandoverMode"] = saved
    for _ in range(5):
      output, _ = step(controller, cs, cc)
    assert controller.steer_handover.mode == 3
    assert controller.steer_handover.offer_since == offer_since
    assert controller.steer_handover.effort is not None
  # The unchanged no-response timeout may start gradual withdrawal here.
  assert output.torqueOutputCan > 25


@pytest.mark.parametrize("bad_input", ["can", "temporary", "permanent", "model", "uncertain", "frozen"])
def test_controller_rejects_unhealthy_or_stale_input(monkeypatch, bad_input):
  controller, cs, cc, _ = setup_controller(monkeypatch, mode=3)
  for _ in range(115):
    step(controller, cs, cc)
  if bad_input == "can":
    cs.out.canValid = False
  elif bad_input == "temporary":
    cs.out.steerFaultTemporary = True
  elif bad_input == "permanent":
    cs.out.steerFaultPermanent = True
  elif bad_input == "model":
    cs.modelV2 = None
  elif bad_input == "uncertain":
    cs.modelV2.position.yStd = [0.5] * 33
  for _ in range(20):
    actuators, _ = step(controller, cs, cc, fresh=bad_input not in ("frozen", "model"))
  assert actuators.torqueOutputCan == 25


@pytest.mark.parametrize("camera", [False, True])
def test_torque_control_does_not_call_handover(monkeypatch, camera):
  def unexpected_handover(*args, **kwargs):
    pytest.fail("torque-control platform must not use angle handover")

  traces = []
  for mode in range(4):
    controller, cs, cc, _ = setup_controller(monkeypatch, mode=mode, angle=False, camera=camera)
    monkeypatch.setattr(controller.steer_handover, "update", unexpected_handover)
    cc.actuators.torque = 0.1
    trace = [step(controller, cs, cc) for _ in range(120)]
    traces.append([(a.torqueOutputCan, a.steeringAngleDeg, messages) for a, messages in trace])
    assert controller.steer_handover.mode == 0
  assert all(trace == traces[0] for trace in traces[1:])


def test_disengagement_clears_authority_and_experimental_evidence(monkeypatch):
  controller, cs, cc, _ = setup_controller(monkeypatch, mode=3)
  for _ in range(115):
    step(controller, cs, cc)
  cc.latActive = False
  output, messages = step(controller, cs, cc)
  assert output.torqueOutputCan == 0
  assert next(data[6] for address, data, bus in messages if address == 0xCB) == 0
  assert controller.steer_handover.effort is None


@pytest.mark.parametrize("camera", [False, True])
def test_combined_recovery_preserves_legacy_angle_commands(monkeypatch, camera):
  angles = []
  for legacy in (False, True):
    controller, cs, cc, _ = setup_controller(monkeypatch, camera=camera)
    if legacy:
      monkeypatch.setattr(controller.steer_handover, "update", lambda **kw: kw["baseline"])
    trace = []
    for tick in range(300):
      cc.actuators.steeringAngleDeg = 30 if tick < 150 else -10
      cs.out.steeringAngleDeg = 25 if tick < 120 else 20
      cs.out.steeringTorque = 350 if tick < 100 else 0
      cs.out.steeringPressed = tick < 100
      output, _ = step(controller, cs, cc)
      trace.append(output.steeringAngleDeg)
    angles.append(trace)
  assert all(trace == angles[0] for trace in angles[1:])


@pytest.mark.parametrize("camera", [False, True])
def test_recovery_selected_total_cap_reaches_both_can_paths(monkeypatch, camera):
  controller, cs, cc, _ = setup_controller(monkeypatch, camera=camera)
  cc.actuators.steeringAngleDeg = 12
  cs.out.steeringTorque = -300  # against the command
  for _ in range(100):
    step(controller, cs, cc)
  cs.out.steeringPressed = False
  cs.out.steeringTorque = 0
  for _ in range(10):
    step(controller, cs, cc)
  assert controller.steer_handover.state == "recover"
  # Force the independent legacy recovery ahead: it cannot bypass the helper.
  controller.lkas_max_torque = 250
  output, messages = step(controller, cs, cc)
  assert 25 < output.torqueOutputCan < 80
  address, byte = (0xCB, 6) if camera else (0x12A, 12)
  data = next(data for addr, data, _ in messages if addr == address)
  assert abs(data[byte] - output.torqueOutputCan) <= 0.5


@pytest.mark.parametrize('angle', [False, True])
def test_missing_camera_template_cannot_accumulate_first_transmitted_command(monkeypatch, angle):
  controller, cs, cc, settings = setup_controller(monkeypatch, angle=angle)
  settings.update(CustomSteerMax=409, CustomSteerDeltaUp=3)
  cs.out.steeringPressed = False
  cs.out.steeringTorque = 0
  cs.out.steeringAngleDeg = -2.2
  cc.actuators.torque = 1.0
  cc.actuators.steeringAngleDeg = 30
  attr = 'lfa_alt' if angle else 'lfa'
  setattr(cs, attr, None)
  address = 0xCB if angle else 0x12A
  for _ in range(200):
    output, messages = step(controller, cs, cc)
    assert not any(addr == address for addr, _, _ in messages)
    assert output.torqueOutputCan == 0
    assert controller.apply_torque_last == 0
    assert controller.apply_angle_last == pytest.approx(-2.2)
    assert controller.lkas_max_torque == 0
    assert cc.latActive  # local guard must not mutate the subscription
  setattr(cs, attr, {})
  output, messages = step(controller, cs, cc)
  data = next(data for addr, data, _ in messages if addr == address)
  if angle:
    assert output.torqueOutputCan == controller.params.ANGLE_MIN_TORQUE
    assert abs(output.steeringAngleDeg - cs.out.steeringAngleDeg) <= 1.0
    assert data[6] == controller.params.ANGLE_MIN_TORQUE
  else:
    assert output.torqueOutputCan == 3
    assert ((int.from_bytes(data, 'little') >> 41) & 0x7ff) - 1024 == 3


@pytest.mark.parametrize('angle', [False, True])
def test_initial_template_guard_does_not_rearm_during_operation(monkeypatch, angle):
  controller, cs, cc, _ = setup_controller(monkeypatch, angle=angle)
  cs.out.steeringPressed = False
  cs.out.steeringTorque = 0
  cc.actuators.torque = 1.0
  cc.actuators.steeringAngleDeg = 30
  step(controller, cs, cc)
  assert controller.steering_template_ready
  setattr(cs, 'lfa_alt' if angle else 'lfa', None)
  for _ in range(10):
    output, _ = step(controller, cs, cc)
    assert output.torqueOutputCan > 0
  cc.latActive = False
  step(controller, cs, cc)
  cc.latActive = True
  output, _ = step(controller, cs, cc)
  assert output.torqueOutputCan > 0 and controller.steering_template_ready


def _press_then_recover(controller, cs, cc, press_frames):
  cs.out.steeringPressed, cs.out.steeringTorque = True, 300
  for _ in range(press_frames):
    step(controller, cs, cc)
  cs.out.steeringPressed, cs.out.steeringTorque = False, 0
  for _ in range(200):
    step(controller, cs, cc)
  assert controller.lkas_max_torque >= controller.angle_max_torque


def test_short_press_blips_do_not_stretch_recovery(monkeypatch):
  controller, cs, cc, _ = setup_controller(monkeypatch)
  _press_then_recover(controller, cs, cc, 100)
  assert controller.repeated_override_count == 0 and controller.full_recovery_frames > 0
  for _ in range(3):
    _press_then_recover(controller, cs, cc, 20)  # 0.2 s hand-resting blip
  assert controller.repeated_override_count == 0
  _press_then_recover(controller, cs, cc, 40)  # 0.4 s real press inside the 5 s window
  assert controller.repeated_override_count == 1


def test_steering_handover_info_logs_skip_idle_waiting_and_keep_transitions_and_active_1hz(monkeypatch):
  records = []
  monkeypatch.setattr(carcontroller.carlog, "info", lambda msg, *args: records.append(msg % args))
  controller, cs, cc, _ = setup_controller(monkeypatch)
  # Idle waiting across 300 frames (including frames 0, 100, 200): zero Info logs.
  cs.out.steeringPressed = False
  cs.out.steeringTorque = 0
  for _ in range(300):
    step(controller, cs, cc)
  assert controller.steer_handover.state == "waiting"
  assert [r for r in records if r.startswith("SteeringHandover")] == []

  # Active handover: logs transitions and 1 Hz periodic updates while non-waiting.
  cs.out.steeringPressed = True
  cs.out.steeringTorque = 300
  for _ in range(120):
    step(controller, cs, cc)
  handover_logs = [r for r in records if r.startswith("SteeringHandover")]
  assert controller.steer_handover.state != "waiting"
  assert any("state=offering" in r for r in handover_logs)
  # Ensure a periodic 1 Hz log fires while staying in an active non-waiting state.
  before = len(handover_logs)
  for _ in range(100):
    step(controller, cs, cc)
  assert len([r for r in records if r.startswith("SteeringHandover")]) > before

  # Disengaging transitions back to waiting: that transition IS logged, then stays silent.
  records.clear()
  cc.latActive = False
  for _ in range(250):
    step(controller, cs, cc)
  after_logs = [r for r in records if r.startswith("SteeringHandover")]
  assert len(after_logs) == 1
  assert "state=waiting" in after_logs[0]


def settle(controller, cs, cc, *, torque, error, frames):
  # The measured angle keeps a fixed distance to the limited command.
  for _ in range(frames):
    cs.out.steeringTorque = torque
    cs.out.steeringPressed = abs(torque) > 250
    cs.out.steeringAngleDeg = controller.apply_angle_last - error
    cc.actuators.steeringAngleDeg = cs.out.steeringAngleDeg + 2 * error
    output, _ = step(controller, cs, cc)
  return output.torqueOutputCan


@pytest.mark.parametrize("side", [-1, 1])
def test_driver_turning_toward_command_keeps_partial_authority(monkeypatch, side):
  controller, cs, cc, _ = setup_controller(monkeypatch)
  controller.lkas_max_torque = 250
  assert settle(controller, cs, cc, torque=side * 500, error=side * 6, frames=100) == 120
  assert controller.repeated_override_count == 0
  # Turning back yields at once.
  assert settle(controller, cs, cc, torque=-side * 500, error=side * 6, frames=8) == 25


@pytest.mark.parametrize("error,y_std", [(-6, .1), (0, .1), (6, .4)])
def test_opposing_or_uncertain_input_still_yields(monkeypatch, error, y_std):
  controller, cs, cc, _ = setup_controller(monkeypatch)
  controller.lkas_max_torque = 250
  cs.modelV2.position.yStd = [y_std] * 33
  assert settle(controller, cs, cc, torque=500, error=error, frames=20) == 25


def test_release_after_helping_restores_full_authority_quickly(monkeypatch):
  controller, cs, cc, _ = setup_controller(monkeypatch)
  controller.lkas_max_torque = 250
  settle(controller, cs, cc, torque=500, error=6, frames=60)
  assert settle(controller, cs, cc, torque=0, error=1, frames=80) == 250


@pytest.mark.parametrize("bad_input", ["can", "temporary", "permanent", "frozen"])
def test_unhealthy_input_ends_assistance(monkeypatch, bad_input):
  controller, cs, cc, _ = setup_controller(monkeypatch)
  controller.lkas_max_torque = 250
  assert settle(controller, cs, cc, torque=500, error=6, frames=60) == 120
  if bad_input == "can":
    cs.out.canValid = False
  elif bad_input == "temporary":
    cs.out.steerFaultTemporary = True
  elif bad_input == "permanent":
    cs.out.steerFaultPermanent = True
  for _ in range(24):
    output, _ = step(controller, cs, cc, fresh=bad_input != "frozen")
  assert output.torqueOutputCan == 25


def test_holding_past_the_command_becomes_an_ordinary_override(monkeypatch):
  controller, cs, cc, _ = setup_controller(monkeypatch)
  controller.lkas_max_torque = 250
  assert settle(controller, cs, cc, torque=400, error=2, frames=60) == 120
  assert settle(controller, cs, cc, torque=400, error=-8, frames=5) == 25
  assert max(settle(controller, cs, cc, torque=400, error=-8, frames=1) for _ in range(60)) == 25
  assert not controller.driver_helping
  # The usual quick release recovery is available again.
  assert settle(controller, cs, cc, torque=0, error=-1, frames=80) == 250


@pytest.mark.parametrize("ending", ["hold", "reverse", "uncertain"])
def test_assistance_continues_from_the_owned_cap(monkeypatch, ending):
  controller, cs, cc, _ = setup_controller(monkeypatch)
  controller.lkas_max_torque = 250
  settle(controller, cs, cc, torque=-350, error=6, frames=100)
  settle(controller, cs, cc, torque=0, error=6, frames=80)
  caps = [settle(controller, cs, cc, torque=350, error=6, frames=1) for _ in range(7)]
  if ending == "hold":
    caps += [settle(controller, cs, cc, torque=350, error=6, frames=1) for _ in range(100)]
    rising = [b - a for a, b in zip(caps, caps[1:], strict=False)]
    assert caps[-1] == 120 and max(rising) <= 1.51 and max(caps[1:]) <= max(caps[0], 120)
  elif ending == "reverse":
    settle(controller, cs, cc, torque=0, error=6, frames=1)
    # The driver now leans against the command without a confirmed press.
    assert max(settle(controller, cs, cc, torque=-180, error=6, frames=1) for _ in range(100)) <= caps[-1]
  else:
    cs.modelV2.position.yStd = [.45] * 33
    assert settle(controller, cs, cc, torque=350, error=6, frames=1) <= caps[-1] - 20


def test_assistance_lowers_an_already_owned_cap(monkeypatch):
  controller, cs, cc, _ = setup_controller(monkeypatch)
  controller.lkas_max_torque = 250
  settle(controller, cs, cc, torque=-300, error=6, frames=40)
  settle(controller, cs, cc, torque=0, error=1, frames=50)
  assert settle(controller, cs, cc, torque=300, error=6, frames=100) == 120


def test_turning_back_after_helping_never_raises_authority(monkeypatch):
  controller, cs, cc, _ = setup_controller(monkeypatch)
  controller.lkas_max_torque = 250
  previous = settle(controller, cs, cc, torque=300, error=6, frames=100)
  # The press is confirmed five frames late in both directions.
  for torque, pressed, frames in ((0, True, 4), (0, False, 3), (-500, False, 5), (-500, True, 6)):
    cs.out.steeringTorque, cs.out.steeringPressed = torque, pressed
    for _ in range(frames):
      output, _ = step(controller, cs, cc)
      assert output.torqueOutputCan <= previous
      previous = output.torqueOutputCan
    if torque and not pressed:
      assert previous <= 40  # yields before the press is confirmed
  assert previous == 25


def test_recovered_authority_ignores_the_earlier_helping_side(monkeypatch):
  controller, cs, cc, _ = setup_controller(monkeypatch)
  controller.lkas_max_torque = 250
  settle(controller, cs, cc, torque=500, error=6, frames=60)
  assert settle(controller, cs, cc, torque=0, error=1, frames=100) == 250
  assert settle(controller, cs, cc, torque=-160, error=1, frames=100) == 250


@pytest.mark.parametrize("sequence", [
  ((300, 100), (180, 35), (-150, 8), (-180, 150)),
  ((300, 100), (-300, 1), (-180, 150)),
])
def test_leaning_against_the_command_after_helping_stays_yielded(monkeypatch, sequence):
  controller, cs, cc, _ = setup_controller(monkeypatch)
  controller.lkas_max_torque = 250
  for torque, frames in sequence[:-1]:
    settle(controller, cs, cc, torque=torque, error=2, frames=frames)
  torque, frames = sequence[-1]
  settle(controller, cs, cc, torque=torque, error=2, frames=10)
  assert max(settle(controller, cs, cc, torque=torque, error=2, frames=1) for _ in range(frames)) == 25


@pytest.mark.parametrize("error,y_std", [(-.2, .1), (2, .45)])
def test_light_force_past_the_command_or_uncertain_yields(monkeypatch, error, y_std):
  controller, cs, cc, _ = setup_controller(monkeypatch)
  controller.lkas_max_torque = 250
  settle(controller, cs, cc, torque=300, error=2, frames=100)
  assert settle(controller, cs, cc, torque=180, error=2, frames=100) == 120
  cs.modelV2.position.yStd = [y_std] * 33
  assert settle(controller, cs, cc, torque=180, error=error, frames=10) == 25


def test_opposing_force_restarts_the_release_timer(monkeypatch):
  controller, cs, cc, _ = setup_controller(monkeypatch)
  for torque, frames in ((300, 6), (0, 9), (-180, 4), (0, 1)):
    settle(controller, cs, cc, torque=torque, error=2, frames=frames)
  assert max(settle(controller, cs, cc, torque=-500, error=2, frames=1) for _ in range(20)) == 25


@pytest.mark.parametrize("late", [False, True])
def test_assistance_keeps_a_higher_offered_cap(monkeypatch, late):
  controller, cs, cc, _ = setup_controller(monkeypatch)
  controller.lkas_max_torque = 250
  offered = settle(controller, cs, cc, torque=300, error=.5, frames=100)
  assert offered > 60
  if late:
    settle(controller, cs, cc, torque=300, error=1.5, frames=1)
  caps = [settle(controller, cs, cc, torque=300, error=1.5, frames=1) for _ in range(60)]
  assert caps == sorted(caps) and caps[0] >= offered and caps[-1] == 120


def test_opposing_force_stops_the_recovery_after_helping(monkeypatch):
  controller, cs, cc, _ = setup_controller(monkeypatch)
  controller.lkas_max_torque = 250
  settle(controller, cs, cc, torque=300, error=2, frames=100)
  assert settle(controller, cs, cc, torque=0, error=2, frames=20) > 120
  settle(controller, cs, cc, torque=-210, error=2, frames=10)
  assert max(settle(controller, cs, cc, torque=-210, error=2, frames=1) for _ in range(120)) == 25


def test_brief_gap_does_not_pin_the_authority_high(monkeypatch):
  controller, cs, cc, _ = setup_controller(monkeypatch)
  controller.lkas_max_torque = 250
  settle(controller, cs, cc, torque=300, error=1.2, frames=1)
  settle(controller, cs, cc, torque=240, error=.9, frames=1)
  assert settle(controller, cs, cc, torque=300, error=.9, frames=20) == 120


@pytest.mark.parametrize("frames", [20, 35])
def test_override_after_helping_recovers_like_any_override(monkeypatch, frames):
  traces = []
  for helped in (True, False):
    controller, cs, cc, _ = setup_controller(monkeypatch)
    controller.lkas_max_torque = 250
    settle(controller, cs, cc, torque=300 if helped else 0, error=2, frames=100)
    settle(controller, cs, cc, torque=0, error=2, frames=4)
    settle(controller, cs, cc, torque=-300, error=2, frames=frames)
    traces.append([settle(controller, cs, cc, torque=0, error=2, frames=1) for _ in range(60)])
  assert all(a >= b - 5 for a, b in zip(*traces, strict=True))


def test_reversing_after_passing_the_command_stays_yielded(monkeypatch):
  for passed, start in itertools.product(range(12, 24), (1, 22)):
    controller, cs, cc, _ = setup_controller(monkeypatch)
    controller.lkas_max_torque = 250
    settle(controller, cs, cc, torque=0, error=1.5, frames=start)
    settle(controller, cs, cc, torque=300, error=1.5, frames=30)
    settle(controller, cs, cc, torque=300, error=-.4, frames=passed)
    for torque in range(240, -180, -60):
      settle(controller, cs, cc, torque=torque, error=-.4, frames=1)
    settle(controller, cs, cc, torque=-180, error=2, frames=110)
    assert settle(controller, cs, cc, torque=-210, error=2, frames=60) == 25, passed
