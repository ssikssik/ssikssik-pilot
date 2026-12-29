#!/usr/bin/env python3
"""Independent RadarD using vision primary matching and physical dPath leadTwo."""

from __future__ import annotations

import time
from typing import Any

from opendbc.car.drive_profiles import drive_profile
from openpilot.cereal import car, log, messaging
from openpilot.common.params import Params
from openpilot.common.realtime import Priority, config_realtime_process
from openpilot.common.runtime_diagnostics import RuntimeDiagnostics
from openpilot.selfdrive.ssikssik.radar_motion.native import BACKEND as MOTION_BACKEND
from openpilot.common.swaglog import cloudlog
from openpilot.common.time_helpers import boottime_ns
from opendbc.car.rear_opening import SignedRearGap
from opendbc.car.hyundai.values import CAR, HyundaiExtFlags
from openpilot.selfdrive.ssikssik.radar import effective_radar_track_mode
from openpilot.selfdrive.ssikssik.radar.ev4_return import ReturnTracker
from openpilot.selfdrive.ssikssik.radar_motion.coordinates import device_yaw_to_radar
from openpilot.selfdrive.ssikssik.radar_motion.timing import front_radar_distance_delay_s
from openpilot.selfdrive.ssikssik.radar_motion import (
  DPathRadarController,
)
from openpilot.selfdrive.ssikssik.radar_motion.controller import CutInLoadShed


CORNER_RADAR_FLAGS = int(
  HyundaiExtFlags.CORNER_RADAR_OBJECTS_235
  | HyundaiExtFlags.CORNER_RADAR_OBJECTS_180
  | HyundaiExtFlags.CORNER_RADAR_OBJECTS_430
)
PRODUCTION_CUT_IN_SENSITIVITY = 3
EMPTY_LEAD = {
  "dRel": 0.0,
  "yRel": 0.0,
  "vRel": 0.0,
  "aRel": 0.0,
  "vLead": 0.0,
  "aLead": 0.0,
  "dPath": 0.0,
  "vLat": 0.0,
  "vLeadK": 0.0,
  "aLeadK": 0.0,
  "fcw": False,
  "status": False,
  "aLeadTau": 0.0,
  "modelProb": 0.0,
  "radar": False,
  "radarTrackId": -1,
  "jLead": 0.0,
  "score": 0.0,
  "cutOutTime": 0.0,
  "cutOutConfidence": 0.0,
}


def empty_lead() -> dict[str, Any]:
  return EMPTY_LEAD.copy()


def corner_radar_enabled(CP: car.CarParams, enable_corner_radar: int) -> bool:
  return (
    CP.brand == "hyundai"
    and enable_corner_radar > 0
    and bool(int(CP.extFlags) & CORNER_RADAR_FLAGS)
  )


def bosch_radar_tracks_active(CP: car.CarParams, enable_radar_tracks: int) -> bool:
  """Cars whose liveTracks cadence comes from RadarInterface's frame counter.

  This is the same condition that builds the Hyundai Bosch provider in
  opendbc hyundai/radar_interface.py, so it selects exactly the configurations
  whose liveTracks publication is gated on `self.frame % 5 == 0` inside
  radarcan's exact 100 Hz card-batch stream instead of a radar CAN trigger.
  """
  return (
    CP.brand == "hyundai"
    and bool(int(CP.extFlags) & int(HyundaiExtFlags.BOSCH_RADAR))
    and enable_radar_tracks > 0
  )


def _yaw_rate(live_pose: Any) -> float:
  angular_velocity = getattr(live_pose, "angularVelocityDevice", None)
  if (
    angular_velocity is not None
    and bool(getattr(angular_velocity, "valid", False))
    and bool(getattr(live_pose, "inputsOK", False))
    and bool(getattr(live_pose, "sensorsOK", False))
  ):
    value = float(getattr(angular_velocity, "z", 0.0))
    return device_yaw_to_radar(value)
  return 0.0


def _model_measurement_time_s(sm: messaging.SubMaster) -> float:
  """Use the camera exposure time, not model publication time."""
  timestamp_eof_ns = int(getattr(sm["modelV2"], "timestampEof", 0))
  model_log_ns = int(sm.logMonoTime["modelV2"])
  return float(timestamp_eof_ns if timestamp_eof_ns > 0 else model_log_ns) * 1e-9


class DPathRadarD:
  """Own and publish radarState without importing controls.radard."""

  def __init__(self, CP: car.CarParams, enable_radar_tracks: int | None = None) -> None:
    params = Params()
    if enable_radar_tracks is None:
      enable_radar_tracks = effective_radar_track_mode(CP.brand, CP.radarUnavailable, params.get_int("EnableRadarTracks"))
    prefer_corner = corner_radar_enabled(CP, params.get_int("EnableCornerRadar"))
    self.return_tracker = ReturnTracker() if drive_profile(CP.carFingerprint).lane_clear_s else None
    self.ev4_corner = prefer_corner and CP.carFingerprint == CAR.KIA_EV4 and bool(CP.extFlags & HyundaiExtFlags.CORNER_RADAR_OBJECTS_235)
    self.controller = DPathRadarController(
      prefer_corner_radar=prefer_corner,
      enable_radar_tracks=enable_radar_tracks,
      cut_in_sensitivity=PRODUCTION_CUT_IN_SENSITIVITY,
      front_radar_measurement_delay_s=front_radar_distance_delay_s(CP),
      production_live_tracks=True,
    )
    self.radar_state = log.RadarState.new_message()
    self.rear_gaps = [SignedRearGap(), SignedRearGap()]
    self.radar_state_valid = False
    self.load_shed = CutInLoadShed(params.get_int("RadarCutInLoadShed") > 0)

  def update(self, sm: messaging.SubMaster, rr: car.RadarData) -> None:
    self.controller.cutin_load_shed = self.load_shed.active
    self.radar_state_valid = sm.all_checks()
    # Cap'n Proto arenas cannot reclaim replaced lists/structs. Keeping this
    # builder across frames retains old allocations for the whole drive, even
    # though publish() copies only the currently reachable data.
    self.radar_state = log.RadarState.new_message()
    self.radar_state.mdMonoTime = sm.logMonoTime["modelV2"]
    self.radar_state.carStateMonoTime = sm.logMonoTime["carState"]
    self.radar_state.radarErrors = rr.errors
    # Inspect measured points before the forward motion/lead filters. Do not use displayPoints.
    stamp = sm.logMonoTime["liveTracks"]
    err = rr.errors
    healthy = (self.radar_state_valid and sm["carState"].canValid and
               not (err.canError or err.wrongConfig or err.radarFault or err.radarUnavailableTemporary) and
               0 < stamp <= boottime_ns() <= stamp + 200_000_000)
    sides = ([], [])
    if healthy:
      for p in rr.points:
        if p.measured and -80 <= p.dRel < 0 and .5 <= abs(p.yRel) <= 5.5:
          sides[int(p.yRel < 0)].append(((p.trackId * 8 + p.radarSource.raw) if p.trackId < (1 << 60) else -1, p.dRel, abs(p.yRel), p.vRel))
    mask = 0
    for side, gap in enumerate(self.rear_gaps):
      blocked = gap.update(stamp, sides[side]) if healthy else gap.invalidate()
      if blocked:
        mask |= 1 << side
    self.radar_state.rearGapBlocked = mask

    model_time_s = _model_measurement_time_s(sm)
    radar_time_s = float(sm.logMonoTime["liveTracks"]) * 1e-9
    time_s = (
      model_time_s
      if model_time_s > 0.0
      else 1e-9 * max(sm.logMonoTime.values())
    )
    output = self.controller.update(
      time_s=time_s,
      v_ego=float(sm["carState"].vEgo),
      radar_points=rr.points,
      model=sm["modelV2"],
      yaw_rate_rad_s=_yaw_rate(sm["livePose"]),
      radar_to_model_time_s=model_time_s - radar_time_s,
      ev4_corner_ns=sm.logMonoTime["liveTracks"] if self.ev4_corner else None,
    )
    self.radar_state.leadOne = output.lead_one or empty_lead()
    self.radar_state.leadTwo = output.lead_two or empty_lead()
    self.radar_state.leadLeft = output.lead_left or empty_lead()
    self.radar_state.leadRight = output.lead_right or empty_lead()
    self.radar_state.leadsLeft = output.leads_left
    self.radar_state.leadsCenter = output.leads_center
    self.radar_state.leadsRight = output.leads_right
    self.radar_state.leadsCutIn = output.leads_cutin
    self.radar_state.closingMerge = output.closing_merge
    self.radar_state.leadCutInRisk = output.lead_cutin_risk or empty_lead()
    self.radar_state.leadsLeft2 = output.leads_left2
    self.radar_state.leadsRight2 = output.leads_right2
    if self.return_tracker is not None:
      err = rr.errors
      valid = self.radar_state_valid and sm["carState"].canValid and not (
        err.canError or err.wrongConfig or err.radarFault or err.radarUnavailableTemporary)
      lead = self.return_tracker.update(boottime_ns(), sm.logMonoTime["liveTracks"], sm.logMonoTime["modelV2"],
                                        sm.logMonoTime["carState"], valid, sm["carState"].vEgo, sm["modelV2"], rr.points)
      if lead is not None:
        self.radar_state.ev4ReturnLead = lead

  def publish(self, pm: messaging.PubMaster) -> None:
    radar_msg = messaging.new_message("radarState")
    radar_msg.valid = self.radar_state_valid
    radar_msg.radarState = self.radar_state
    pm.send("radarState", radar_msg)
    shed = self.load_shed.active
    if self.load_shed.update(time.monotonic()) != shed:
      cloudlog.event("radard cut-in load shed", active=not shed, hz=round(self.load_shed.hz, 1))


def main() -> None:
  # Keep card isolated on core5 (dominant 100Hz load at 1.7GHz cap); colocate
  # the 20Hz radarcan -> radard_dpath -> plannerd pipeline on core4.
  config_realtime_process(4, Priority.CTRL_LOW)

  cloudlog.info("dPath radard is waiting for CarParams")
  CP = messaging.log_from_bytes(
    Params().get("CarParams", block=True),
    car.CarParams,
  )
  cloudlog.info("dPath radard got CarParams")

  # Hyundai Bosch publishes liveTracks on RadarInterface's 20 Hz frame counter,
  # driven by card's exact batches and independent of modelV2. A conflated read
  # once per modelV2 wake therefore aliases 2:1 whenever the two 20 Hz clocks
  # drift onto the same boundary, and the conflated queue discards the second
  # record. Waking on liveTracks as well keeps the observed cadence equal to the
  # publication cadence.
  # The EV4 also has two independent 20 Hz clocks. Consume both, retaining
  # the 11.2 Hz lower bound and model-only publication.
  poll: str | list[str] = "modelV2"
  mode = effective_radar_track_mode(CP.brand, CP.radarUnavailable, Params().get_int("EnableRadarTracks"))
  if (bosch_radar_tracks_active(CP, mode) or
      (CP.brand == "hyundai" and mode > 0 and not CP.radarUnavailable and drive_profile(CP.carFingerprint).poll_live_tracks)):
    poll = ["modelV2", "liveTracks"]

  sm = messaging.SubMaster(
    ["modelV2", "carState", "liveTracks", "livePose"],
    poll=poll,
    ignore_alive=["livePose"],
    ignore_valid=["livePose"],
  )
  pm = messaging.PubMaster(["radarState"])
  # Subscription and processing must agree even if a setting changes at startup.
  radar = DPathRadarD(CP, mode)
  diagnostics = RuntimeDiagnostics('radard', cloudlog.event, interval=5.)

  while True:
    sm.update()
    if sm.updated["modelV2"]:
      start, cpu_start = time.monotonic(), time.thread_time()
      radar.update(sm, sm["liveTracks"])
      radar.publish(pm)
      diagnostics.record(context={'motion_backend': MOTION_BACKEND}, work_ms=(time.monotonic() - start) * 1000,
                         thread_cpu_ms=(time.thread_time() - cpu_start) * 1000,
                         model_age_ms=(start - sm.logMonoTime['modelV2'] * 1e-9) * 1000,
                         tracks_age_ms=(start - sm.logMonoTime['liveTracks'] * 1e-9) * 1000)


if __name__ == "__main__":
  main()
