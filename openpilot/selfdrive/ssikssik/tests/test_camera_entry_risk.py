import math
from types import SimpleNamespace

import pytest

from openpilot.selfdrive.ssikssik.radar_motion.camera_entry import CameraEntryRisk


def first_risk(change=lambda t, s: None):
  """A slower vehicle drifts in from the right while the camera range slides from the lead at 70 m to it."""
  tracker = CameraEntryRisk()
  for frame in range(60):
    t = frame * 0.05
    point = SimpleNamespace(source="frontRadar", track_id=43, d_rel=50 - 6 * t, y_rel=-3.8 + 0.3 * t, v_rel=-6.0, v_lead=14.0, measured=True)
    vision = SimpleNamespace(probability=0.9, d_rel=70.0 if t < 1.5 else max(70 - 40 * (t - 1.5), point.d_rel), y_rel=-1.0,
                             velocity=20.0 if t < 1.5 else 14.5)
    s = SimpleNamespace(point=point, vision=vision, lead={"status": True, "dRel": 70.0}, yaw=0.0)
    change(t, s)
    if tracker.update(t, 20.0, s.yaw, (s.point,), s.vision, ((0.0, 0.0), (100.0, 0.0)), s.lead) is not None:
      return t
  return None


def test_camera_and_radar_together_report_an_entering_vehicle():
  assert 1.5 <= first_risk() < 2.5
  assert first_risk(lambda t, s: setattr(s.point, "track_id", 0)) == first_risk()  # Toyota and Honda count from 0


@pytest.mark.parametrize("change", [
  pytest.param(lambda t, s: setattr(s.vision, "d_rel", 70.0), id="camera stays on the lead"),
  pytest.param(lambda t, s: (setattr(s.vision, "d_rel", 62.0), setattr(s.vision, "velocity", 28.0 if t < 1.5 else 14.5)), id="camera range is fixed"),
  pytest.param(lambda t, s: setattr(s.point, "y_rel", -3.8 + 0.6 * min(t, 1.2) - 0.28 * max(t - 1.2, 0.0)), id="already going back out"),
  pytest.param(lambda t, s: setattr(s.vision, "d_rel", max(s.vision.d_rel, 62.0)), id="camera stops far beyond it"),
  pytest.param(lambda t, s: (s.lead.update(dRel=120.0), setattr(s.point, "d_rel", 32.0 - 6 * t),
                             setattr(s.vision, "d_rel", 120.0 if t < 1.5 else max(120 - 100 * (t - 1.5), 69.5))), id="camera vehicle is far beyond it"),
  pytest.param(lambda t, s: setattr(s.point, "y_rel", -3.5), id="keeps its lane"),
  pytest.param(lambda t, s: setattr(s.point, "y_rel", -2.5 - 0.3 * t), id="moves away"),
  pytest.param(lambda t, s: setattr(s.point, "y_rel", -6.0 + 0.3 * t), id="two lanes away"),
  pytest.param(lambda t, s: setattr(s.point, "y_rel", -s.point.y_rel), id="other side"),
  pytest.param(lambda t, s: s.lead.update(dRel=s.point.d_rel), id="already the lead"),
  pytest.param(lambda t, s: setattr(s, "lead", None), id="no lead"),
  pytest.param(lambda t, s: setattr(s.point, "v_rel", -1.0), id="not closing"),
  pytest.param(lambda t, s: setattr(s.point, "v_lead", 9.0), id="different speed"),
  pytest.param(lambda t, s: setattr(s.vision, "probability", 0.5), id="low probability"),
  pytest.param(lambda t, s: setattr(s, "vision", None if round(t * 20) % 10 == 0 else s.vision), id="camera drops out"),
  pytest.param(lambda t, s: setattr(s.vision, "velocity", math.nan), id="invalid camera"),
  pytest.param(lambda t, s: setattr(s, "yaw", 0.1), id="turning"),
  pytest.param(lambda t, s: setattr(s.point, "source", "corner235"), id="corner radar"),
  pytest.param(lambda t, s: setattr(s.point, "track_id", 1 + int(t * 4)), id="track keeps changing"),
])
def test_neither_sign_alone_nor_a_doubtful_input_reports_an_entry(change):
  assert first_risk(change) is None
