"""Map a confirmed JetLink model handback separately from loss of inference."""

from opendbc.car.drive_profiles import drive_profile
from openpilot.cereal import log

EventName = log.OnroadEvent.EventName


def jetlink_event(swaps, sm, enabled: bool, now_ns: int, fingerprint: str) -> int | None:
  model = sm['modelV2']
  cc = sm['carControl']
  valid = sm.alive['modelV2'] and sm.valid['modelV2']
  in_control = enabled or cc.enabled or cc.latActive or cc.longActive
  flags = swaps.update(valid, valid and model.jetlinkBig, in_control, model.jetlinkState)
  if not (flags.link_lost or flags.no_entry):
    return None
  if not drive_profile(fingerprint).jetlink_handback:
    return EventName.commIssue

  # A working local model reports its own current frame during handback.
  # Check both message age and camera age so republishing a stuck frame
  # cannot masquerade as a successful switch. All service checks still run.
  if not (valid and sm.freq_ok['modelV2'] and 0 < model.timestampEof <= sm.logMonoTime['modelV2'] <= now_ns and
          now_ns - sm.logMonoTime['modelV2'] <= 150_000_000 and now_ns - model.timestampEof <= 200_000_000 and
          0 <= model.frameDropPerc <= 20):
    return EventName.commIssue

  if flags.link_lost and not flags.no_entry and not model.jetlinkBig and model.jetlinkState in ('retrying', 'joining', 'ready', 'unavailable'):
    return EventName.jetlinkFallback
  if flags.no_entry and not in_control and model.jetlinkBig and model.jetlinkState == 'running':
    return EventName.jetlinkSwitching
  return EventName.commIssue
