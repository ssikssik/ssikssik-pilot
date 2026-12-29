"""Native MPC, serialized FCW and the speed controller, without live IPC or vehicle settings."""
from types import SimpleNamespace as NS

import numpy as np
import pytest

from opendbc.car.drive_profiles import drive_profile
from openpilot.cereal import car, log, messaging
from openpilot.selfdrive.controls.lib import longcontrol, longitudinal_planner
from openpilot.selfdrive.ssikssik.ssikssik_functions import SsikssikPlanner


class Messages(dict):
  def all_checks(self, service_list):
    return all(self.valid[s] for s in service_list)


class Sink:
  def send(self, name, msg):
    assert name == "longitudinalPlan" and msg.valid
    self.packet = msg.to_bytes()


class Driving(NS):
  # Keep admission and the fallback to ordinary following, even for a synthetic lane change.
  protect_lane_change_follow = SsikssikPlanner.protect_lane_change_follow
  _reset_lane_change_ignore_lead = SsikssikPlanner._reset_lane_change_ignore_lead
  _update_lane_change_ignore_lead = SsikssikPlanner._update_lane_change_ignore_lead


@pytest.mark.parametrize("vehicle, aligned", [("KIA_EV4", True), ("KIA_EV4", False), ("GENESIS_GV80", True)])
@pytest.mark.parametrize("distance, accel", [(41.72, .7), (40.54, -.7)])
def test_native_lane_change_fcw_limits_only_propulsion(monkeypatch, vehicle, aligned, distance, accel):
  # The lead will enter the original crash threshold on the second of four 20 Hz plans.
  ego, cruise, closing = 20., 21., 9.
  clock = NS(ns=1_000_000_000)
  params = NS(get_bool=lambda _: False, get_int=lambda _: 0, get_float=lambda k: {"StoppingAccel": -50., "VEgoStopping": 50.}.get(k, 20.))
  monkeypatch.setattr(longitudinal_planner, "Params", lambda: params)
  monkeypatch.setattr(longcontrol, "Params", lambda: params)
  monkeypatch.setattr(longitudinal_planner, "time", NS(monotonic=lambda: clock.ns * 1e-9))
  monkeypatch.setattr(longitudinal_planner, "boottime_ns", lambda: clock.ns)
  monkeypatch.setattr(longitudinal_planner.cloudlog, "info", lambda *args, **kwargs: None)
  bus = NS(new_message=lambda name: messaging.new_message(name, logMonoTime=clock.ns))
  monkeypatch.setattr(longitudinal_planner, "messaging", bus)

  cp = car.CarParams.new_message(brand="hyundai", carFingerprint=vehicle, openpilotLongitudinalControl=True)
  cp.longitudinalTuning = {"kpBP": [0.], "kpV": [1.], "kiBP": [0.], "kiV": [0.], "kf": 1.}
  planner = longitudinal_planner.LongitudinalPlanner(cp, init_v=ego, init_a=accel)
  control = longcontrol.LongControl(cp)
  driving = Driving(lane_change_ignore_lead=True, mode="acc", comfort_brake=2.5, stop_distance=6., v_cruise=cruise, stop_dist=1000.,
                    trafficStopDistanceAdjust=100., trafficStopModelLeadOffset=2., get_T_FOLLOW=lambda *args: 1.45,
                    jerk_factor=1., leadAccelResponse=0, autoNaviSpeedDecelRate=1., lane_change_active=True,
                    lane_change_accel_boost=False, stopGoAssist=0, soft_hold_active=False, get_ssikssik_accel=lambda _: 1.6,
                    aChangeCostStarting=10., start_decision=None, prepare_decision=None, prepare_control_active=False,
                    events=NS(to_msg=list), update=lambda *args: cruise * 3.6, xState=NS(name="lead", value=1),
                    trafficState=NS(name="off", value=0), myDrivingMode=NS(value=3), signal_detection_suspended=False,
                    signal_observation_color=0, signal_green_active=False)
  driving._reset_lane_change_ignore_lead()
  model = log.ModelDataV2.new_message()
  model.meta.laneChangeState = "laneChangeStarting"
  model.meta.laneChangeDirection = "left"
  times = np.asarray(longitudinal_planner.ModelConstants.T_IDXS)
  model.position.x = (ego * times).tolist()
  model.velocity.x = [ego] * len(times)
  model.acceleration.x = [0.] * len(times)
  model.action.desiredVelocity = ego
  cs = car.CarState.new_message(vEgo=ego, aEgo=accel, vCruise=cruise * 3.6, vCluRatio=1., canValid=True, gearShifter="drive")
  sm = Messages(carState=cs, modelV2=model.as_reader(), radarState=None, controlsState=log.ControlsState.new_message(longControlState="pid"),
                selfdriveState=log.SelfdriveState.new_message(enabled=True, active=True, personality="standard"),
                carControl=car.CarControl.new_message(longActive=True))
  sm.alive = sm.valid = sm.updated = dict.fromkeys(sm, True)

  for i in range(4):
    clock.ns += 50_000_000
    sm.logMonoTime = dict.fromkeys(sm, clock.ns - 4_000_000)
    sm.logMonoTime["radarState"] = clock.ns - 2_000_000
    radar = log.RadarState.new_message(mdMonoTime=sm.logMonoTime["modelV2"], carStateMonoTime=sm.logMonoTime["carState"])
    if not aligned and i == 1:
      radar.mdMonoTime -= 50_000_000
    radar.leadOne = {"status": True, "radar": True, "radarTrackId": 4, "modelProb": .97, "aLeadTau": 1.5,
                     "dRel": distance - closing * .05 * i, "vRel": -closing, "vLead": ego - closing, "vLeadK": ego - closing}
    sm["radarState"] = radar.as_reader()
    profile = drive_profile(vehicle)
    if profile.accel_transitions and profile.propulsion_guard:
      planner.mpc.fcw_boundary.receive(clock.ns, sm.logMonoTime["modelV2"], sm.logMonoTime["radarState"], sm["radarState"], ego, True)
    driving._update_lane_change_ignore_lead(sm)
    planner.update(sm, driving)
    assert driving.lane_change_ignore_lead_active and planner.mpc.solution_status == 0
    assert planner.mpc.crash_cnt == i and planner.fcw == (i == 3)
    sink = Sink()
    planner.publish(sm, sink, driving)
    with log.Event.from_bytes(sink.packet) as event:
      plan = event.longitudinalPlan
      assert plan.fcw == (i == 3 or (i == 2 and vehicle == "KIA_EV4" and aligned))
      # Five real PID ticks per plan. Hyundai's fixed tuning is unit P and feedforward, zero I.
      unguarded = plan.aTarget + plan.vTargetNow - ego
      assert unguarded * accel > 0.
      for tick in range(5):
        out = control.update(True, cs, plan, (-3.5, 2.), .01 * tick, sm["radarState"],
                             radar_age=.01 * tick, plan_valid=True, lane_changing=True)
        expected = min(0., unguarded) if vehicle == "KIA_EV4" and plan.fcw else unguarded
        assert out[0] == pytest.approx(expected, abs=1e-6)
