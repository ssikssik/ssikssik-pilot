"""openpilot 0.11.3 lead-only MPC (commaai/openpilot 825e2ae257).

The local solver exposes the upstream comfort brake and stop distance as
two extra parameters. Share its dynamics, grid, weight cache and solver
lifecycle, but never run the Carrot obstacle or cruise calculations here.
"""
import numpy as np

from openpilot.cereal import log
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import (
  LongitudinalMpc, T_IDXS, T_DIFFS, FCW_IDXS, CRASH_DISTANCE, LIMIT_COST, DANGER_ZONE_COST, get_jerk_factor,
)
from openpilot.selfdrive.controls.radar_constants import LEAD_ACCEL_TAU
from openpilot.selfdrive.modeld.constants import ModelConstants

# 0.11.3 opendbc 66b40028 limits. The vehicle interface can restrict these further.
ACCEL_MIN, ACCEL_MAX = -3.5, 2.0
MPC_SOURCES = ('lead0', 'lead1')
LEAD_DANGER_FACTOR = 0.75
COMFORT_BRAKE = 2.5
STOP_DISTANCE = 6.0
MIN_X_LEAD_FACTOR = 0.5

# model/radar fusion
RADAR_RESIDUAL_DECAY_T = 2.0
RADAR_RESIDUAL_W = np.exp(-T_IDXS / RADAR_RESIDUAL_DECAY_T)
CLIP_MODEL_LEAD_ACCEL = 2.0
LEAD_FALLBACK_RANGE = [2.5, 3.5]


def get_stopped_equivalence_factor(v_lead, brake=COMFORT_BRAKE):
  return (v_lead**2) / (2 * brake)


class AutoSpeedMpc(LongitudinalMpc):
  def set_weights(self, prev_accel_constraint=True, personality=log.LongitudinalPersonality.standard):
    jerk_factor = get_jerk_factor(personality)
    self.a_change_cost = 200. * jerk_factor if prev_accel_constraint else 0.
    self.set_cost_weights([3., 0., 0., 0., self.a_change_cost, 5. * jerk_factor],
                          [LIMIT_COST, LIMIT_COST, LIMIT_COST, DANGER_ZONE_COST])

  @staticmethod
  def integrate_lead(x_lead, v_lead, a_lead_traj):
    v_lead_traj = np.clip(v_lead + np.cumsum(T_DIFFS * a_lead_traj), 0.0, 1e8)
    x_lead_traj = x_lead + np.cumsum(T_DIFFS * v_lead_traj)
    return np.column_stack((x_lead_traj, v_lead_traj))

  def process_lead(self, model_lead, radar_lead):
    v_ego = self.x0[1]
    if radar_lead is not None and radar_lead.status:
      x_lead = radar_lead.dRel
      v_lead = radar_lead.vLead
      a_lead = radar_lead.aLeadK
      a_lead_tau = radar_lead.aLeadTau
      model_prob = radar_lead.modelProb
    else:
      # Fake a fast lead car, so mpc can keep running in the same mode
      x_lead = 50.0
      v_lead = v_ego + 10.0
      a_lead = 0.0
      a_lead_tau = LEAD_ACCEL_TAU
      model_prob = 0.0

    # MPC will not converge if immediate crash is expected
    # Clip lead distance to what is still possible to brake for
    min_x_lead = MIN_X_LEAD_FACTOR * (v_ego + v_lead) * (v_ego - v_lead) / (-ACCEL_MIN * 2)
    x_lead = np.clip(x_lead, min_x_lead, 1e8)
    v_lead = np.clip(v_lead, 0.0, 1e8)
    a_lead = np.clip(a_lead, -10., 5.)

    # radar only lead traj estimate
    a_radar = a_lead * np.exp(-a_lead_tau * (T_IDXS**2) / 2.)
    radar_xv = self.integrate_lead(x_lead, v_lead, a_radar)

    if (model_lead is not None and model_prob > 0.5 and len(model_lead.a) == len(ModelConstants.LEAD_T_IDXS)
        and np.isfinite(model_lead.a).all()):
      a_model = np.interp(T_IDXS, ModelConstants.LEAD_T_IDXS, np.clip(model_lead.a, -10., CLIP_MODEL_LEAD_ACCEL))
      a_lead_traj = np.clip(a_model + (a_lead - a_model[0]) * RADAR_RESIDUAL_W, -10., np.maximum(a_radar, CLIP_MODEL_LEAD_ACCEL))
      lead_xv = self.integrate_lead(x_lead, v_lead, a_lead_traj)

      # smoothly fall back to the more pessimistic radar trajectory when radar requires hard braking
      x_obs_radar = radar_xv[0, 0] + get_stopped_equivalence_factor(radar_xv[0, 1], brake=max(-ACCEL_MIN, -a_lead))
      d_hi, d_lo = (STOP_DISTANCE + get_stopped_equivalence_factor(v_ego, brake=a) for a in LEAD_FALLBACK_RANGE)
      w = np.interp(x_obs_radar, [d_lo, d_hi + 0.5], [1.0, 0.0])

      x_obs_fused_comfort = lead_xv[:, 0] + get_stopped_equivalence_factor(lead_xv[:, 1])
      x_obs_radar_comfort = radar_xv[:, 0] + get_stopped_equivalence_factor(radar_xv[:, 1])
      pessimistic = np.where((x_obs_radar_comfort < x_obs_fused_comfort)[:, None], radar_xv, lead_xv)
      lead_xv = (1.0 - w) * lead_xv + w * pessimistic
      return lead_xv

    return radar_xv

  def update(self, modelV2, radarstate, personality=log.LongitudinalPersonality.standard):
    self.t_follow = 1.25 if personality == log.LongitudinalPersonality.aggressive else 1.45
    leads = modelV2.leadsV3
    lead_xv_0 = self.process_lead(leads[0] if len(leads) else None, radarstate.leadOne)
    # The fork's leadTwo can be a corner or radar-only object, not the model's
    # second lead, so do not attach leadsV3[1]'s prediction to it.
    lead_xv_1 = self.process_lead(None, radarstate.leadTwo)

    # To estimate a safe distance from a moving lead, we calculate how much stopping
    # distance that lead needs as a minimum. We can add that to the current distance
    # and then treat that as a stopped car/obstacle at this new distance.
    lead_0_obstacle = lead_xv_0[:,0] + get_stopped_equivalence_factor(lead_xv_0[:,1])
    lead_1_obstacle = lead_xv_1[:,0] + get_stopped_equivalence_factor(lead_xv_1[:,1])

    x_obstacles = np.column_stack([lead_0_obstacle, lead_1_obstacle])
    self.source = MPC_SOURCES[np.argmin(x_obstacles[0])]

    # Lead-only tracking uses the zero references installed by reset().
    self.params[:,0] = ACCEL_MIN
    self.params[:,1] = ACCEL_MAX
    self.params[:,2] = np.min(x_obstacles, axis=1)
    self.params[:,3] = self.prev_a
    self.params[:,4] = self.t_follow
    self.params[:,5] = LEAD_DANGER_FACTOR
    self.params[:,6] = COMFORT_BRAKE
    self.params[:,7] = STOP_DISTANCE

    if self.run() != 0:
      return False
    if (np.any(lead_xv_0[FCW_IDXS,0] - self.x_sol[FCW_IDXS,0] < CRASH_DISTANCE) and
            radarstate.leadOne.modelProb > 0.9):
      self.crash_cnt += 1
    else:
      self.crash_cnt = 0
    return True
