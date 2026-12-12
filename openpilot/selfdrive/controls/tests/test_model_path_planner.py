"""Exercise the production planner's model path without the native MPC/IPC backend."""

import ast
from pathlib import Path
from types import SimpleNamespace

import numpy as np

from openpilot.selfdrive.controls.lib.lane_avoidance import LaneAvoidance
from opendbc.car.lateral_geometry import LateralGeometry


class StubMpc:
  def reset(self, x0):
    self.x_sol = np.zeros((33, 4))
    self.u_sol = np.zeros((32, 1))
    self.solution_status = 0
    self.cost = 0.0
    self.solve_time = 0.0

  def set_weights(self, *args):
    pass

  def run(self, x0, p, y, heading, yaw_rate):
    self.input_speed = p[:, 0].copy()
    self.input_geometry = p[:, 1].copy()


class StubLanePlanner:
  def __init__(self):
    self.debugText = ''
    self.lane_width = 3.6
    self.clamp_max_correction = 0.0
    self.offset_total = 0.0

  def parse_model(self, md):
    pass

  def update_lane_geometry(self, speed):
    pass

  def apply_min_distance_clamp(self, path, speed):
    return path


def make_planner(cp=None):
  # Compile the complete, unchanged production class. Only the numerical MPC,
  # lane geometry, Params and IPC imports are substituted for routing tests.
  source = Path(__file__).parents[1] / 'lib/lateral_planner.py'
  tree = ast.parse(source.read_text(encoding='utf8'))
  params = SimpleNamespace(get_int=lambda _: 1, get_float=lambda _: 1.0)
  namespace = {
    'np': np,
    'DT_MDL': 0.05,
    'TRAJECTORY_SIZE': 33,
    'CONTROL_N': 17,
    'MIN_SPEED': 1.0,
    'LAT_MPC_N': 32,
    'Params': lambda: params,
    'LateralMpc': StubMpc,
    'LanePlanner': StubLanePlanner,
    'LateralGeometry': LateralGeometry,
    'time': SimpleNamespace(monotonic=lambda: 0),
    'log': SimpleNamespace(Desire=SimpleNamespace(none=0)),
    'messaging': SimpleNamespace(new_message=lambda _: SimpleNamespace(
      lateralPlan=SimpleNamespace(useLaneLines=False, laneAvoidance=SimpleNamespace(), position=SimpleNamespace()),
    )),
  }
  for node in tree.body:
    if isinstance(node, ast.Assign) and isinstance(node.targets[0], ast.Name) and node.targets[0].id.endswith('_COST'):
      namespace[node.targets[0].id] = ast.literal_eval(node.value)
  exec(
    compile(ast.Module(body=[n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'LateralPlanner'], type_ignores=[]), str(source), 'exec'),
    namespace,
  )
  cp = cp or SimpleNamespace(wheelbase=2.7, centerToFront=1.1, mass=1800, tireStiffnessFront=110000, tireStiffnessRear=100000)
  return namespace['LateralPlanner'](cp)


def inputs(speed=30.0, start=30.0, end=30.0):
  model = SimpleNamespace(
    position=SimpleNamespace(x=np.linspace(0, 300, 33), y=np.zeros(33), z=np.zeros(33), t=np.linspace(0, 10, 33)),
    orientation=SimpleNamespace(x=np.zeros(33), z=np.zeros(33)),
    orientationRate=SimpleNamespace(z=np.zeros(33)),
    velocity=SimpleNamespace(x=np.linspace(start, end, 33), y=np.zeros(33), z=np.zeros(33)),
    acceleration=SimpleNamespace(x=np.zeros(33)),
    meta=SimpleNamespace(desire=0, laneWidthLeft=3.5, laneWidthRight=3.5, laneChangeState='off', laneChangeDirection='none'),
  )
  return {
    'modelV2': model,
    'carState': SimpleNamespace(vEgo=speed),
    'controlsState': SimpleNamespace(curvature=0.0),
    'liveParameters': SimpleNamespace(centerToFrontRatio=0.0),
    'carrotMan': SimpleNamespace(vTurnSpeed=200),
  }


def update(planner, sm):
  planner.update(sm, SimpleNamespace(atc_active=False))


def test_experimental_diagnostic_preserves_published_model_path():
  class PlannerMessages(dict):
    logMonoTime = {'modelV2': 123}

    def all_checks(self, service_list):
      return True

  planner = make_planner()
  carrot = SimpleNamespace(atc_active=False)
  sm = PlannerMessages(inputs())
  published = []
  pm = SimpleNamespace(send=lambda _, msg: published.append(msg.lateralPlan))
  sm['modelV2'].position.y[:] = -0.45
  for _ in range(21):
    planner.update(sm, carrot)
  candidate = LaneAvoidance("tracked", side=1, strength=1.0, start=5.0)

  planner.publish(sm, pm, carrot)
  planner.publish(sm, pm, carrot, candidate)
  planner.publish(sm, pm, carrot, candidate, apply_avoidance=True)

  baseline, shadow, experimental = published
  assert not any(msg.useLaneLines for msg in published)
  np.testing.assert_allclose(planner.path_xyz[:, 1], -0.45 + planner.pathOffset)
  assert not shadow.laneAvoidance.applyEnabled
  assert experimental.laneAvoidance.applyEnabled
  assert experimental.laneAvoidance.approachStart == 5.0
  for msg in (shadow, experimental):
    assert msg.dPathPoints == baseline.dPathPoints
    assert msg.position == baseline.position
    assert msg.psis == baseline.psis
    assert msg.distances == baseline.distances
    assert msg.curvatures == baseline.curvatures
    assert msg.curvatureRates == baseline.curvatureRates
