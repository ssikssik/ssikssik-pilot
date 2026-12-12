"""Nonblocking model map input. Unsupported driving models do no map work."""
import time

import numpy as np

from openpilot.selfdrive.navigation.helpers import NavigationInputTracker, VALHALLA_COMMAND_COUNT, VALHALLA_TURN_TYPES
from openpilot.selfdrive.navigation.unmapped_turn import UnmappedTurn


def _read_nav_model_command(params) -> int:
  """NavModelCommand: 0 off, 1 original command vector, 2 camera-confirmed missing turns only."""
  if params is None:
    return 0
  try:
    raw = params.get('NavModelCommand')
    if raw is None:
      return 0
    if isinstance(raw, (bytes, bytearray)):
      raw = raw.decode('utf-8', errors='ignore')
    return {'1': 1, '2': 2}.get(str(raw).strip(), 0)
  except Exception:
    return 0


class MapInput:
  def __init__(self, *, nav_command_enabled: bool | None = None):
    self.client = None
    self.retry_at = 0.
    self.image = None
    self.image_time = 0.
    self.image_time_ns = 0
    self.route_time = 0
    self.instruction_route = None
    self.nav_tracker = NavigationInputTracker()
    self._params = None
    self._cmd_checked = -1e9
    self._cmd_override = nav_command_enabled
    self._command_mode = int(nav_command_enabled or 0)
    self.unmapped = UnmappedTurn()
    self.blank = False

  def observe_camera(self, event):
    if self._command_mode == 2:
      self.unmapped.observe(event)

  def _poll_command_mode(self, now: float) -> int:
    if self._cmd_override is not None:
      return self._cmd_override
    if now - self._cmd_checked >= 1.0:
      self._cmd_checked = now
      if self._params is None:
        try:
          from openpilot.common.params import Params
          self._params = Params()
        except Exception:
          self._params = None
      self._command_mode = _read_nav_model_command(self._params)
    return self._command_mode

  def update(self, model, sm, speed):
    if 'nav_map' not in getattr(model, 'input_shapes', {}) and 'nav_map' not in getattr(model, 'views', {}):
      self.image = None
      self.nav_tracker.reset()
      self.unmapped.reset()
      return {}
    note_map = getattr(model, "set_nav_metadata", None)
    if note_map is not None:
      note_map(None)
    now = time.monotonic()
    if self.client is None:
      from msgq.visionipc import VisionIpcClient, VisionStreamType
      self.client = VisionIpcClient('mapsd', VisionStreamType.VISION_STREAM_MAP, True)
    if not self.client.is_connected() and now >= self.retry_at:
      self.client.connect(False)
      self.retry_at = now + 1.
    if self.client.is_connected():
      buf = self.client.recv(0)
      if buf is not None:
        self.image = None
        if (buf.width, buf.height) == (256, 256) and len(buf.data) >= 65536:
          self.image = np.frombuffer(buf.data, np.uint8, count=65536).reshape(256, 256).copy()
          self.blank = not self.image.any()
          self.image_time_ns = int(self.client.timestamp_eof)
          self.image_time = self.image_time_ns * 1e-9
          self.route_time = self.client.timestamp_sof
    result = {}
    if sm.valid['navInstructionCarrot'] and 0 <= now - sm.recv_time['navInstructionCarrot'] < 2:
      route = sm['navRoute'].carrotRouteId if sm.valid['navRoute'] else None
      if route != self.instruction_route:
        self.nav_tracker.reset()
        self.instruction_route = route
      nav_map_valid = (
        self.image is not None and 0 <= now - self.image_time < .5
        and self.route_time != 0 and self.route_time == sm['navRoute'].carrotRouteId and sm.valid['navRoute']
      )
      mode = self._poll_command_mode(now)
      if mode != 2:
        self.unmapped.reset()
      if mode == 1:
        result['navigation'] = self.nav_tracker.update(
          sm['navInstructionCarrot'].allManeuvers,
          max(0., speed) * (now - sm.recv_time['navInstructionCarrot']),
          now,
          speed,
          nav_map_valid=nav_map_valid,
        )
      else:
        self.nav_tracker.reset()
        result['navigation'] = np.zeros(VALHALLA_COMMAND_COUNT + 1, dtype=np.float32)
      if mode == 2 and self.unmapped.update(sm, now, route, self.image_time_ns, nav_map_valid and self.blank):
        step = sm['navInstructionCarrot'].allManeuvers[0]
        remaining = step.distance - speed * (now - sm.recv_time['navInstructionCarrot'])
        if 0. < remaining <= 12.:
          result['navigation'][VALHALLA_TURN_TYPES[step.modifier]] = 1.
          result['navigation'][-1] = remaining / 100.
      if nav_map_valid:
        result['nav_map'] = self.image
        if note_map is not None:
          note_map((int(self.route_time), self.image_time_ns,
                    min(self.image_time_ns + 500_000_000, int((sm.recv_time['navInstructionCarrot'] + 2.) * 1e9))))
    else:
      self.nav_tracker.reset()
      self.unmapped.reset()
    return result
