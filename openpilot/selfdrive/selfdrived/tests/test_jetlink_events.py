from types import SimpleNamespace

import pytest

from jetlink.openpilot.events import SwapEvents
from openpilot.cereal import log
from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.selfdrived.events import ET, EventName, Events
from openpilot.selfdrive.selfdrived.jetlink_events import jetlink_event
from openpilot.selfdrive.selfdrived.state import State, StateMachine


class ModelInput(dict):
  def __init__(self, state='retrying', big=False):
    super().__init__(modelV2=log.ModelDataV2.new_message(jetlinkState=state, jetlinkBig=big, timestampEof=900_000_000),
                     carControl=SimpleNamespace(enabled=False, latActive=False, longActive=False))
    self.alive = {'modelV2': True}
    self.valid = {'modelV2': True}
    self.freq_ok = {'modelV2': True}
    self.logMonoTime = {'modelV2': 950_000_000}


def handback(sm):
  swaps = SwapEvents(DT_CTRL)
  swaps.running = True
  return jetlink_event(swaps, sm, True, 1_000_000_000, 'KIA_EV4')


@pytest.mark.parametrize('state', ['retrying', 'joining', 'ready', 'unavailable'])
def test_healthy_local_model_warns_throughout_handback(state):
  sm = ModelInput(state)
  swaps = SwapEvents(DT_CTRL)
  swaps.running = True
  machine = StateMachine()
  machine.state = State.enabled
  events = Events()
  for _ in range(500):
    events.clear()
    events.add(jetlink_event(swaps, sm, True, 1_000_000_000, 'KIA_EV4'))
    assert events.contains(ET.WARNING) and not events.contains(ET.NO_ENTRY)
    machine.update(events)
    assert machine.state == State.enabled
  assert jetlink_event(swaps, sm, True, 1_000_000_000, 'KIA_EV4') is None


@pytest.mark.parametrize('fault', ['alive', 'valid', 'freq_ok', 'logMonoTime', 'timestampEof', 'frameDropPerc', 'jetlinkState'])
def test_unconfirmed_handback_keeps_fault(fault):
  sm = ModelInput()
  if hasattr(sm, fault):
    getattr(sm, fault)['modelV2'] = 0
  else:
    setattr(sm['modelV2'], fault, {'timestampEof': 700_000_000, 'frameDropPerc': 21, 'jetlinkState': 'running'}[fault])
  assert handback(sm) == EventName.commIssue


@pytest.mark.parametrize('fault, expected', [(EventName.commIssue, State.softDisabling),
                                            (EventName.canError, State.disabled), (EventName.pedalPressed, State.disabled)])
def test_fallback_cannot_hide_other_disables(fault, expected):
  machine = StateMachine()
  machine.state = State.enabled
  events = Events()
  events.add(handback(ModelInput()))
  events.add(fault)
  machine.update(events)
  assert machine.state == expected


def test_rejoin_blocks_engagement_for_full_second():
  sm = ModelInput('running', True)
  swaps = SwapEvents(DT_CTRL)
  machine = StateMachine()
  for _ in range(100):
    events = Events()
    event = jetlink_event(swaps, sm, False, 1_000_000_000, 'KIA_EV4')
    assert event == EventName.jetlinkSwitching
    events.add(event)
    events.add(EventName.buttonEnable)
    assert events.contains(ET.NO_ENTRY) and not events.contains(ET.SOFT_DISABLE)
    machine.update(events)
    assert machine.state == State.disabled
  assert jetlink_event(swaps, sm, False, 1_000_000_000, 'KIA_EV4') is None
  sm['carControl'].longActive = True
  assert jetlink_event(SwapEvents(DT_CTRL), sm, False, 1_000_000_000, 'KIA_EV4') == EventName.commIssue


@pytest.mark.parametrize('big', [True, False])
def test_other_cars_retain_existing_swap_event(big):
  sm = ModelInput('running' if big else 'retrying', big)
  swaps = SwapEvents(DT_CTRL)
  swaps.running = not big
  assert jetlink_event(swaps, sm, not big, 1_000_000_000, 'OTHER') == EventName.commIssue


@pytest.mark.parametrize("fault", [EventName.driverDistracted3, EventName.driverUnresponsive3])
def test_profile_handback_preserves_critical_driver_alert(monkeypatch, fault):
  from opendbc.car import drive_profiles
  from openpilot.selfdrive.selfdrived.events import AlertStatus

  monkeypatch.setitem(drive_profiles._PROFILES, "TEST_CAR", drive_profiles.DriveProfile(jetlink_handback=True))
  swaps = SwapEvents(DT_CTRL)
  swaps.running = True
  fallback = jetlink_event(swaps, ModelInput(), True, 1_000_000_000, "TEST_CAR")
  assert fallback == EventName.jetlinkFallback
  events = Events()
  events.add(fallback)
  events.add(fault)
  alerts = events.create_alerts([ET.WARNING, ET.PERMANENT])
  assert len(alerts) == 2
  highest = max(alerts, key=lambda alert: alert.priority)
  assert highest.event_type == ET.PERMANENT and highest.alert_status == AlertStatus.critical
