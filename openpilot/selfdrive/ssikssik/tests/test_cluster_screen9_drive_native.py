"""Exercise screen 9's renderer ABI without a window or an OpenGL context."""
import ctypes as ct
from dataclasses import replace
from itertools import product
import math
from pathlib import Path
import sys
from types import SimpleNamespace

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "cluster"))
import cluster_surround_blindspot as blind
import cluster_surround_drive as drive
from cluster_live import standby_state
from cluster_scene import build_cluster_scene


@pytest.fixture
def native():
  library = drive._native()
  if library is None:
    pytest.skip("screen 9 native library unavailable")
  return library


def test_command_geometry_and_warning_parity(monkeypatch, native):
  base = standby_state()
  def record(lib):
    monkeypatch.setattr(drive, "_native", lambda: lib)
    events = []
    def draw(*args, **kwargs):
      events.append((args, kwargs))
    renderer = SimpleNamespace(_draw_text=draw, _rounded_rect=draw)
    for dark, ko, active, brake, accel in product(
        (False, True), (False, True), (False, True), (None, False, True),
        (None, math.nan, -math.inf, -3.5, -.26, -.05, 0., .05, .455, 4.)):
      state = replace(base, sent_accel_mps2=accel, assist_activity=(True, active),
                      rear_lamps=None if brake is None else (False, False, brake))
      events.append(drive.command_readout(state, dark, ko))
      drive.draw_command(renderer, state, 1352.25, dark, ko)
    for flags in product((False, True), repeat=7):
      valid, left, right, lamp_l, lamp_r, rear_l, rear_r = flags
      events.append(drive.warning_side(replace(base, blindspot_data_valid=valid, left_signal=left, right_signal=right,
                                                rear_lamps=(lamp_l, lamp_r, True), left_blindspot=rear_l,
                                                right_blindspot=rear_r)))
    return events
  assert record(native) == record(None)


def test_floor_and_blindspot_vertex_parity(monkeypatch, native):
  # Pass recording callbacks through the same C ABI as rlVertex3f and rlColor4ub.
  events = []
  ink = None
  def color(*rgba):
    nonlocal ink
    ink = rgba
  def vertex(*xyz):
    events.append((ink, tuple(ct.c_float(x).value for x in xyz)))
  callbacks = (ct.CFUNCTYPE(None, *([ct.c_float] * 3))(vertex), ct.CFUNCTYPE(None, *([ct.c_uint8] * 4))(color))
  calls = SimpleNamespace(rl_color4ub=color, rl_vertex3f=vertex, RL_TRIANGLES=0)
  for name in ("rl_begin", "rl_end", "rl_draw_render_batch_active", "rl_disable_depth_mask", "rl_enable_depth_mask"):
    setattr(calls, name, lambda *_: None)
  monkeypatch.setattr(drive, "rl", calls)
  monkeypatch.setattr(blind, "rl", calls)
  monkeypatch.setattr(drive, "_callbacks", lambda _: callbacks)
  monkeypatch.setattr(drive.cluster_effects, "draw_quads", lambda *_: False)
  state = replace(standby_state(), gear_text="D", onroad=True, steering=.15, blindspot_data_valid=True,
                  left_signal=True, left_blindspot=True, right_blindspot=True)
  scene = build_cluster_scene(state, surround=True)
  ego = next(v for v in scene.vehicles if not v.source)
  truck = replace(ego, object_kind="truck", source="cornerRadar", confidence=.4, forward_x=.6, forward_y=.8,
                  right_x=.8, right_y=-.6)
  def record(lib):
    monkeypatch.setattr(drive, "_native", lambda: lib)
    events.clear()
    for night in (False, True):
      drive.draw_floor_effects((ego, truck), night)
    cue = blind.SurroundBlindSpotCue()
    for now in (0., .13, .5, .89):
      cue.draw(scene, state, now=now, ground_z=-.03, enhanced=True)
    cue.draw(scene, replace(state, left_blindspot=False, right_blindspot=False), now=1., ground_z=-.03, enhanced=True)
    return tuple(events)
  expected = record(None)
  # Do not allow a false positive if the native functions silently fall back.
  monkeypatch.setattr(drive, "_footprint", lambda *_: pytest.fail("native shadow/beam inactive"))
  calls.rl_vertex3f = lambda *_: pytest.fail("native warning mesh inactive")
  actual = record(native)
  assert len(actual) == 4 * 384 + 1344 + 8 * 576
  for (color, xyz), (ref_color, ref_xyz) in zip(actual, expected, strict=True):
    assert color == ref_color
    assert xyz == pytest.approx(ref_xyz, abs=1e-6)
