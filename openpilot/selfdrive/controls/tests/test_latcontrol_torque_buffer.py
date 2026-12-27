from types import SimpleNamespace as NS

import pytest

from openpilot.cereal import car, log
from opendbc.car.vehicle_model import VehicleModel
from openpilot.selfdrive.controls.lib import latcontrol_torque as lct
from openpilot.selfdrive.controls.tests.test_torque_steering_fixes import FakeParams, make_ci, make_torque_cp
from openpilot.selfdrive.modeld.constants import ModelConstants


@pytest.fixture
def step(monkeypatch):
  """Run the NNFF controller at 30 m/s and return its state after each update."""
  monkeypatch.setattr(lct, "Params", lambda: FakeParams())
  cp = make_torque_cp()
  seen = []

  def nn(values):
    seen.append(list(values))
    return 0.1 * values[1] if len(values) > 1 else 0.

  ci = make_ci()
  ci.use_nnff, ci.get_ff_nn, ci.lat_torque_nn_model = True, nn, NS(friction_override=False, model_id="")
  controller, vm = lct.LatControlTorque(cp, ci), VehicleModel(cp)
  cs = car.CarState.new_message(vEgo=30.)
  params, cc = log.LiveParametersData.new_message(), car.CarControl.new_message()
  zeros = [0.] * len(ModelConstants.T_IDXS)
  model = NS(orientation=NS(x=zeros, y=zeros), acceleration=NS(y=zeros))

  def run(active, curvature, count=1):
    for _ in range(count):
      seen.clear()
      out = controller.update(active, cs, vm, params, False, curvature, cc, False, model)
    return controller, out, list(seen)

  return run


def test_request_history_is_bounded_and_feeds_the_past_inputs(step):
  controller, _, _ = step(True, 0.001, 50)
  accel = 0.001 * 30. ** 2
  assert len(controller.lateral_accel_desired_deque) == controller.lateral_accel_desired_deque.maxlen == 30
  assert list(controller.lateral_accel_desired_deque) == pytest.approx([accel] * 30)
  # Ten frames after the request ends, only the samples from 0.3 s and 0.2 s ago still see it.
  _, _, calls = step(True, 0., 11)
  feedforward = max(calls, key=lambda values: values[4:7])
  assert feedforward[4:7] == pytest.approx([accel, accel, 0.])


def test_inactive_control_outputs_zero_and_adds_no_history(step):
  controller, _, _ = step(True, 0.001, 40)
  before = list(controller.lateral_accel_desired_deque)
  controller, (torque, angle, state), calls = step(False, 0.002, 20)
  assert torque == 0. and angle == 0. and not state.active and not calls
  assert list(controller.lateral_accel_desired_deque) == before
