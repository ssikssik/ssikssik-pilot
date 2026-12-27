from types import SimpleNamespace

import pytest

from openpilot.selfdrive.controls.lib.desire_lib import auto_signal_echo as echo


@pytest.fixture
def signal(monkeypatch):
  clock = SimpleNamespace(now=10.)
  monkeypatch.setattr(echo, 'time', SimpleNamespace(monotonic=lambda: clock.now))
  state = echo.AutoSignalEcho()
  state.update(echo.LaneChangeDirection.right, True)
  badge = dict(state='ready', source_ready=True, time=10., last_command=dict(time=10., lane='right'))
  monkeypatch.setattr(echo, 'read_json', lambda *args: badge)
  cs = SimpleNamespace(leftBlinker=False, rightBlinker=True, canValid=True)
  return state, cs, badge, clock


TAP = (2, True, True, 2, 2, 1)
LAMP = (2, False, True, 0, 0, 0)
OFF = (0, False, False, 0, 0, 0)


@pytest.mark.parametrize('patch', [
  dict(last_command=None), dict(last_command={'time':9.9, 'lane':'right'}), dict(last_command={'time':10., 'lane':'left'}),
  dict(time=11.), dict(time='bad'), dict(state='driver_override'), dict(source_ready=False), dict(state='auth'),
])
def test_no_matching_command(signal, patch):
  state, cs, badge, _ = signal
  badge.update(patch)
  assert state.filter(cs, True, *TAP) == TAP


@pytest.mark.parametrize('case', ['hazard', 'latched', 'driver', 'can', 'off', 'late', 'stale', 'opposite', 'turn'])
def test_override_cannot_rearm_same_request(signal, case):
  state, cs, badge, clock = signal
  args = TAP
  if case == 'hazard':
    cs.leftBlinker = True
  elif case == 'latched':
    args = (*TAP[:-1], 2)
  elif case == 'driver':
    cs.turnSignalDriverValid, cs.turnSignalDriverDirection = True, 2
  elif case == 'can':
    cs.canValid = False
  elif case == 'late':
    clock.now = badge['time'] = 10.51
  elif case == 'stale':
    clock.now = 10.7
  elif case == 'opposite':
    args = (2, True, True, 1, 1, 1)
  elif case == 'turn':
    state.update(echo.LaneChangeDirection.right, False)
  assert state.filter(cs, case != 'off', *args) == args
  cs.leftBlinker, cs.canValid, cs.turnSignalDriverValid = False, True, False
  badge['time'] = clock.now
  assert state.filter(cs, True, *TAP) == TAP


@pytest.mark.parametrize('case', ['immediate', 'dark', 'timeout'])
def test_lamp_tail_is_bounded(signal, case):
  state, cs, _, _ = signal
  assert state.filter(cs, True, *TAP) == OFF
  state.update(echo.LaneChangeDirection.none, False)
  assert state.filter(cs, True, *LAMP) == OFF
  if case == 'immediate':
    assert state.filter(cs, True, *TAP) == TAP
  elif case == 'dark':
    cs.rightBlinker = False
    for _ in range(12):
      state.filter(cs, True, *OFF)
    assert not state.side
  else:
    for _ in range(30):
      state.filter(cs, True, *LAMP)
    assert not state.side


@pytest.mark.parametrize('reason', ['expired', 'disabled', 'turn', 'timeout'])
def test_loss_of_ownership_does_not_create_new_lamp_edge(signal, reason):
  state, cs, _, clock = signal
  assert state.filter(cs, True, *TAP) == OFF
  if reason == 'expired':
    clock.now += 1.
  if reason == 'turn':
    state.update(echo.LaneChangeDirection.right, False)
  if reason == 'timeout':
    state.update(echo.LaneChangeDirection.none, False)
    for _ in range(29):
      assert state.filter(cs, True, *LAMP) == OFF
  assert state.filter(cs, reason != 'disabled', *LAMP) == LAMP
