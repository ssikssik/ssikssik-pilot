import pytest
import itertools
from openpilot.common.parameterized import parameterized_class

from openpilot.cereal import log

from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import desired_follow_distance
from openpilot.selfdrive.test.longitudinal_maneuvers.maneuver import Maneuver


# Independent of the planner. These are the four default Ssikssik gaps in
# seconds, not the legacy model's get_T_FOLLOW values.
DEFAULT_GAP = {
  log.LongitudinalPersonality.aggressive: 1.10,
  log.LongitudinalPersonality.standard: 1.20,
  log.LongitudinalPersonality.relaxed: 1.40,
  log.LongitudinalPersonality.moreRelaxed: 1.60,
}


@pytest.mark.parametrize("gap", DEFAULT_GAP.values())
@pytest.mark.parametrize("speed", [0., 10., 20., 30., 35.])
def test_equal_speed_preserves_full_time_gap(speed, gap):
  assert desired_follow_distance(speed, speed, 2.5, 6.0, gap) == pytest.approx(6.0 + speed * gap)


def run_following_distance_simulation(v_lead, t_end=100.0, e2e=False, personality=0):
  man = Maneuver(
    '',
    duration=t_end,
    initial_speed=float(v_lead),
    lead_relevancy=True,
    initial_distance_lead=100,
    speed_lead_values=[v_lead],
    breakpoints=[0.],
    e2e=e2e,
    personality=personality,
  )
  valid, output = man.evaluate()
  assert valid
  return output[-1,2] - output[-1,1]


@parameterized_class(("e2e", "personality", "speed"), itertools.product(
                      [True, False], # e2e
                      DEFAULT_GAP,
                      [0,10,35])) # speed
class TestFollowingDistance:
  def test_following_distance(self):
    v_lead = float(self.speed)
    simulation_steady_state = run_following_distance_simulation(v_lead, e2e=self.e2e, personality=self.personality)
    correct_steady_state = 6.0 + v_lead * DEFAULT_GAP[self.personality]
    err_ratio = 0.2 if self.e2e else 0.1
    abs_err_margin = 0.5 if v_lead > 0.0 else 1.15
    assert simulation_steady_state == pytest.approx(correct_steady_state, abs=err_ratio * correct_steady_state + abs_err_margin)
