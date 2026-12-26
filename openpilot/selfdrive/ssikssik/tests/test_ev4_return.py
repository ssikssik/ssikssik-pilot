from types import SimpleNamespace as NS

import pytest

from openpilot.cereal import log
from openpilot.selfdrive.ssikssik.radar.ev4_return import ReturnTracker


def line(y, end=200.):
  return NS(x=[0., 100., end], y=[y] * 3)


def model():
  return NS(position=line(0.), laneLines=[line(-5.), line(-1.7), line(1.7), line(5.2)], laneLineProbs=[.9] * 4)


def point(**kw):
  return NS(**dict({"trackId": 34, "radarSource": "frontRadar", "measured": True, "dRel": 137., "yRel": -3.5, "vRel": -5.}, **kw))


def step(tracker, frame, points=None, m=None, valid=True, delay=0):
  t = 1_000_000_000 + frame * 50_000_000
  return tracker.update(t + delay, t, t, t, valid, 29., model() if m is None else m, [point()] if points is None else points)


def test_only_stable_measured_track_exported_and_near_lists_untouched():
  tr = ReturnTracker()
  for i in range(9):
    assert step(tr, i) is None
    assert step(tr, i) is None
  result = step(tr, 9)
  assert result and result["radarTrackId"] == 34 and result["dPath"] == -3.5
  r = log.RadarState.new_message(ev4ReturnLead=result)
  assert r.ev4ReturnLead.radar and r.ev4ReturnLead.status and r.ev4ReturnLead.vLead == 24.
  assert not r.leadOne.status and not r.leadRight.status and not r.leadsRight and not r.leadsRight2
  assert step(tr, 10, []) is None
  assert step(tr, 11) is None


@pytest.mark.parametrize("change", [{"trackId": 10}, {"vRel": -10.}, {"dRel": 141.}, {"measured": False},
                                   {"radarSource": "cornerFrontRight"}, {"vRel": 0.}, {"vRel": -28.},
                                   {"trackId": 2**31}, {"dRel": float("nan")}, {"vRel": -float("inf")},
                                   {"yRel": -1.}, {"yRel": -5.25}, {"yRel": 3.}, {"dRel": 181.}])
def test_id_discontinuity_and_invalid_points_break_history(change):
  tr = ReturnTracker()
  for i in range(9):
    step(tr, i)
  assert step(tr, 9, [point(**change)]) is None
  assert step(tr, 10) is None


@pytest.mark.parametrize("issue", ["weak", "narrow", "short", "reversed", "no_line", "path", "nonfinite", "duplicate", "stale", "future",
                                  "invalid", "jump", "rollback"])
def test_breaks_confirmation(issue):
  tr, m, pts = ReturnTracker(), model(), [point()]
  for i in range(9):
    step(tr, i)
  if issue == "weak":
    m.laneLineProbs[3] = .49
  if issue == "narrow":
    m.laneLines[3] = line(3.7)
  if issue == "short":
    m.laneLines[3] = line(5.2, 136.)
  if issue == "reversed":
    m.position.x[1] = -1.
  if issue == "no_line":
    m.laneLines.pop()
  if issue == "path":
    m.position = line(3.)
  if issue == "nonfinite":
    m.laneLines[2].y[1] = float("nan")
  if issue == "duplicate":
    pts.append(point())
  frame = {"rollback": 6, "jump": 12}.get(issue, 9)
  assert step(tr, frame, pts, m, issue != "invalid", {"stale": 150_000_000, "future": -1}.get(issue, 0)) is None
  assert step(tr, frame + 1) is None


def test_projected_closest_stays_covered_through_100m_handoff():
  tr = ReturnTracker()
  for i in range(10):
    result = step(tr, i, [point(dRel=105. - i * .5, vRel=-10.), point(trackId=40, dRel=104., vRel=-2.)])
  assert result and result["radarTrackId"] == 34
  assert step(tr, 10, [point(dRel=100., vRel=-10.)])["dRel"] == 100.
  assert step(tr, 11, [point(dRel=99.5, vRel=-10.)])["dRel"] == 99.5
  assert all(step(tr, i, [point(trackId=39, dRel=90.)]) is None for i in range(12, 24))



def test_actual_publisher_forwards_only_live_clean_ev4_observation(monkeypatch):
  from openpilot.selfdrive.ssikssik.tests.test_radard_message_memory import publisher_fixture

  radar, _, sm, rr, _ = publisher_fixture()
  radar.return_tracker = ReturnTracker()
  sm["carState"] = NS(canValid=True, vEgo=29.)
  sm["modelV2"] = model()
  sm["modelV2"].timestampEof = 0
  rr.points = [vars(point())]
  monkeypatch.setitem(radar.update.__globals__, "boottime_ns", lambda: sm.logMonoTime["modelV2"])
  for i in range(11):
    for key in sm.logMonoTime:
      sm.logMonoTime[key] = 1_000_000_000 + i * 50_000_000
    rr.errors.canError = i == 10
    radar.update(sm, rr)
    assert radar.radar_state.ev4ReturnLead.status == (i == 9)
    assert not radar.radar_state.leadOne.status and not radar.radar_state.leadsRight


def test_equally_closing_tracks_use_id_independent_of_radar_order():
  tr = ReturnTracker()
  for i in range(10):
    result = step(tr, i, [point(trackId=34), point(trackId=12)])
  assert result["radarTrackId"] == 12
