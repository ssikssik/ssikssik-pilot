"""Stabilize the external monitor's lane number without changing the car's ATC lane inputs."""
from collections import deque

from opendbc.car.hyundai.canfd_signals import fresh_values


class NaviLaneEstimator:
  WINDOW_NS = 2_000_000_000
  INIT_HOLD_NS = 1_000_000_000
  CHANGE_HOLD_NS = 1_500_000_000
  BLINKER_HOLD_NS = 700_000_000
  MULTI_JUMP_HOLD_NS = 3_000_000_000
  DROPOUT_HOLD_NS = 2_000_000_000
  MODE_RATIO_MIN = 0.80
  MAX_STEER_DEG_HOLD = 45.0
  STANDSTILL_LOCK_SPEED_MS = 2.8   # ~10 km/h: freeze lane switches while stopped/crawling
  INIT_MIN_SPEED_MS = 1.5          # ~5.4 km/h: require motion before initial lane lock

  def __init__(self):
    self.display_count = 0
    self._confirmed = (0, 0)
    self._cand = None
    self._cand_since = 0
    self._last_valid_now = 0
    self._last_now = 0
    self._window = deque(maxlen=256)  # (now_ns, (lane, count))

  def reset(self):
    self._confirmed = (0, 0)
    self._cand = None
    self._cand_since = 0
    self._last_valid_now = 0
    self._window.clear()

  @staticmethod
  def _camera_edge_contradicts(lane: int, count: int, left_lane_line: int, right_lane_line: int) -> bool:
    if left_lane_line > 0:
      l_typ = left_lane_line % 10
      # Solid yellow centerline (21/24) or road-edge/barrier (type 3/8) on left -> must be lane 1
      if (left_lane_line in (21, 24) or l_typ in (3, 8)) and lane > 1:
        return True
    if right_lane_line > 0:
      r_typ = right_lane_line % 10
      # Road-edge/barrier (type 3/8) on right -> must be outermost lane (count)
      if r_typ in (3, 8) and lane < count:
        return True
    return False

  def update(self, cp, cp_cam, now: int, *, blinker_dir: int = 0, steering_angle_deg: float = 0.0,
             v_ego: float = 10.0, left_lane_line: int = 0, right_lane_line: int = 0) -> tuple[int, int]:
    # This optional message can be absent or unregistered during camera discovery.
    camera = fresh_values(cp_cam, "ADRV_0x1ea", 0x1EA, 32, now)
    raw = camera.get("SET_ME_FF") if camera else None
    packed = int(raw) if isinstance(raw, (int, float)) and 0 <= raw < 255 else 0
    lane, count = packed >> 4, packed & 15
    if now < self._last_now:
      self.reset()
    self._last_now = now

    pos = fresh_values(cp, "NEW_MSG_4B4", 0x4B4, 8, now, 1_000_000_000)
    mapped = pos.get("MAP_LANE_COUNT") if pos else None
    map_count = int(mapped) if isinstance(mapped, (int, float)) and 1 <= mapped < 15 else 0
    map_valid = map_count != 0
    self.display_count = map_count
    valid = 1 <= lane <= count and map_valid and count == map_count
    if self._confirmed[1] and self._confirmed[1] != self.display_count:
      self.reset()

    while self._window and now - self._window[0][0] > self.WINDOW_NS:
      self._window.popleft()

    # Standstill/crawl lock on the same road: ignore sensor jitter from passing vehicles
    if (self._confirmed != (0, 0) and v_ego < self.STANDSTILL_LOCK_SPEED_MS and
        map_valid and map_count == self._confirmed[1] and abs(steering_angle_deg) <= self.MAX_STEER_DEG_HOLD):
      if valid:
        self._last_valid_now = now
      if now - self._last_valid_now <= self.DROPOUT_HOLD_NS:
        self._cand = None
        return self._confirmed

    if valid:
      val = (lane, count)
      self._last_valid_now = now
      self._window.append((now, val))
      edge_contra = self._camera_edge_contradicts(lane, count, left_lane_line, right_lane_line)

      if self._confirmed == (0, 0):
        if edge_contra or v_ego < self.INIT_MIN_SPEED_MS:
          self._cand = None
        elif self._cand != val:
          self._cand = val
          self._cand_since = now
        elif now - self._cand_since >= self.INIT_HOLD_NS:
          self._confirmed = val
          self._cand = None
      elif val == self._confirmed:
        self._cand = None
      elif edge_contra:
        self._cand = None
      else:
        if self._cand != val:
          self._cand = val
          self._cand_since = now
        delta = val[0] - self._confirmed[0]
        blinker_matches = (blinker_dir == 1 and delta < 0) or (blinker_dir == 2 and delta > 0)
        if abs(delta) >= 2:
          need_ns = self.MULTI_JUMP_HOLD_NS
          need_ratio = self.MODE_RATIO_MIN
        elif blinker_matches:
          need_ns = self.BLINKER_HOLD_NS
          need_ratio = 0.0
        else:
          need_ns = self.CHANGE_HOLD_NS
          need_ratio = self.MODE_RATIO_MIN

        if now - self._cand_since >= need_ns:
          if need_ratio <= 0.0:
            self._confirmed = val
            self._cand = None
          else:
            ratio = sum(1 for _, v in self._window if v == val) / max(1, len(self._window))
            if ratio >= need_ratio:
              self._confirmed = val
              self._cand = None
      return self._confirmed

    # Invalid reading or MAP_LANE_COUNT mismatch: hold briefly only on the same road
    # without sharp steering, otherwise fail closed immediately.
    if self._confirmed != (0, 0):
      same_road = map_valid and map_count == self._confirmed[1]
      sharp_turn = abs(steering_angle_deg) > self.MAX_STEER_DEG_HOLD
      if not same_road or sharp_turn or (now - self._last_valid_now > self.DROPOUT_HOLD_NS):
        self.reset()
    else:
      self._cand = None
      self._window.clear()
    return self._confirmed
