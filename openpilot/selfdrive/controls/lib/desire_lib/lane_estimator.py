"""Hybrid lane-position estimator: stock camera lane position first, multi-sensor fallback when unavailable.

Priority:
1. Stock navigation lane position (e.g. EV4 vNAVI vehicleNaviCurrentLane / vehicleNaviLaneCount)
   when in range and consistent with the available mainline map count. Also anchors the background EMA
   so temporary stock-navi dropouts (tunnels, new roads, junctions) transition smoothly.
2. Multi-sensor fallback fusing:
   - Comma vision modelV2 roadEdges & adjacent lane availability
   - OEM camera lane-line colors (yellow centerline -> lane 1, blue bus lane -> adjacent to lane 1)
   - Radar adjacent-lane vehicle lateral distribution (leadsLeft/leadsLeft2/leadsRight/leadsRight2)
   - Lane-change completion odometry shift
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Iterable, Optional

from openpilot.common.atc_params import atc_activation_distance


ATC_PRE_LANE_MAX_DIST_M = 2000.0
ATC_PRE_LANE_EXTRA_LANE_DIST_M = 500.0
ATC_PRE_LANE_MAX_SCALED_DIST_M = 3500.0
ATC_PRE_LANE_MOVE_S = 10.0
_PREP_TYPES = {1: 'turn left prepare', 2: 'turn right prepare', 3: 'fork left prepare', 4: 'fork right prepare'}

# Korean controlled-access highway shoulders outside outer lane lines:
# left median clearance (~0.9-1.1 m) and right shoulder (~2.2-3.0 m).
HWY_LEFT_SHOULDER_M = 0.9
HWY_RIGHT_SHOULDER_M = 1.8
HWY_LEFT_SOLID_EDGE_MAX_M = 3.8
HWY_RIGHT_SOLID_EDGE_MAX_M = 5.5

# Temporal stabilization for sensor fallback (20 Hz model ticks):
# hold committed estimate while stopped/crawling and require sustained frames
# before accepting a non-safety-critical lane/count change.
STOP_HOLD_SPEED_MPS = 1.5
SENSOR_DWELL_FRAMES = 12


def is_solid_lane_line(raw: int) -> bool:
  """True only for confirmed solid/edge/barrier markings (excludes undecided raw=0/2/6 and dashed 0/5)."""
  if raw <= 0:
    return False
  line_type = raw % 10
  line_color = raw // 10
  return line_type in (1, 3, 4, 8) or (line_color > 0 and line_type not in (0, 2, 5, 6))


def freeway_prep_distance(lanes_needed: int, base_distance: float = ATC_PRE_LANE_MAX_DIST_M) -> float:
  """Distance reserved for lane preparation. This does not authorize a lane change."""
  base = max(0.0, float(base_distance))
  if base <= 0.0:
    return 0.0
  cap = max(base, ATC_PRE_LANE_MAX_SCALED_DIST_M)
  return min(cap, base + max(0, lanes_needed - 1) * ATC_PRE_LANE_EXTRA_LANE_DIST_M)


@dataclass(frozen=True)
class LanePositionEstimate:
  current_lane: int = 0       # 1 = leftmost lane .. total_lanes = rightmost lane (0 = unknown)
  total_lanes: int = 0        # estimated one-way lane count (0 = unknown)
  lanes_left: int = 0
  lanes_right: int = 0
  confidence: float = 0.0     # 0.0 .. 1.0
  source: str = "none"        # "navi" | "camera/map" | "sensor" | "none"
  label: str = ""             # e.g. "2/4"


def _stock_fork_source_matches(cs, nav, now_ns: int, max_distance: float) -> bool:
  if not now_ns or not getattr(nav, 'vehicleNaviAtcActive', False) or getattr(nav, 'externalRouteActive', False):
    return False
  stamp = cs.vehicleNaviStockTbtMonoTime
  turn, distance = cs.vehicleNaviTurnInfo, cs.vehicleNaviTurnDistance
  if not (cs.canValid and cs.vehicleNaviMainline and cs.vehicleNaviTurnSource == 1 and not cs.vehicleNaviTurnDistanceUnconfirmed and
          stamp > 0 and 0 <= now_ns - stamp <= 550_000_000 and turn in (3, 4) and turn == nav.xTurnInfo and
          30 <= distance <= max_distance and nav.xDistToTurn > 0 and abs(nav.xDistToTurn - distance) <= 30):
    return False
  name = 'left' if turn == 3 else 'right'
  if nav.atcType not in ('fork ' + name, 'fork ' + name + ' prepare', 'atc ' + name):
    return False
  lane, count, base = cs.vehicleNaviCurrentLane, cs.vehicleNaviLaneCount, cs.vehicleNaviMappedLaneCount
  return 2 <= base <= 5 and count in (base, base + 1) and 1 <= lane <= count


def stock_fork_matches(cs, nav, now_ns: int) -> bool:
  """Match the EV4 prediction to the currently active native fork, including its release frame."""
  if not _stock_fork_source_matches(cs, nav, now_ns, 700):
    return False
  lane, base = cs.vehicleNaviCurrentLane, cs.vehicleNaviMappedLaneCount
  if cs.vehicleNaviTurnInfo == 3:
    return lane == cs.vehicleNaviForkLane < base
  # A target outside the current mainline is a forecast, not an open lane.
  return cs.vehicleNaviForkLane == base + 1 and lane >= base


def ev4_late_atc_move(cs, nav, *, repeat: bool) -> bool:
  """Keep unconfirmed, short native instructions available for navigation and driver confirmation only."""
  if (not getattr(nav, 'vehicleNaviAtcActive', False) or getattr(nav, 'externalRouteActive', False) or
      getattr(cs, 'vehicleNaviTurnSource', 0) != 1 or not cs.canValid):
    return False
  turn = cs.vehicleNaviTurnInfo
  distance = cs.vehicleNaviTurnDistance
  if not (turn == nav.xTurnInfo and 0 < nav.xDistToTurn and 0 < distance and abs(distance - nav.xDistToTurn) <= 30):
    return False
  lane, count = cs.vehicleNaviCurrentLane, cs.vehicleNaviLaneCount
  if 1 <= lane <= count < 15:
    return False

  # After the first crossing, a city turn alone does not locate another
  # through lane. Do not initiate a second move with less than one move left.
  if repeat and turn in (1, 2) and nav.atcType == ('atc left' if turn == 1 else 'atc right'):
    return not cs.vehicleNaviMainline and distance <= 5.0 * cs.vEgo

  # A projected right exit can replace a much farther straight-ahead cue.
  # A dashed line alone cannot prove which side of the gore is on route.
  if not (turn == 4 and nav.atcType == 'fork right' and cs.vehicleNaviTurnDisplayType == 0x93 and
          cs.vehicleNaviMainline and cs.vehicleNaviCurveRouteState != 1 and distance <= 4.0 * cs.vEgo):
    return False
  matched = (cs.vehicleNaviJunctionType == 1 and cs.vehicleNaviJunctionSide == 2 and
             cs.vehicleNaviJunctionDistance > 0 and abs(cs.vehicleNaviJunctionDistance - distance) <= 15)
  return not matched


def _external_lane_target(cs, nav, *, sensor_lane=0, sensor_count=0, confidence_percent=0) -> tuple[int, int | None] | None:
  """Current lane and nearest recommendation in the requested direction. Never reverse direction."""
  mask = getattr(nav, "atcRecommendedLaneMask", 0)
  if not mask or not getattr(nav, "externalRouteActive", False):
    return None
  count = getattr(nav, "atcLaneCount", 0)
  if not (2 <= count < 15 and 0 < mask < (1 << count) and cs.canValid and
          getattr(cs, "vehicleNaviMappedLaneCount", 0) in (0, count) and
          nav.xTurnInfo in (1, 2, 3, 4) and nav.xDistToTurn > 0):
    return None
  lane, total = getattr(cs, "vehicleNaviCurrentLane", 0), getattr(cs, "vehicleNaviLaneCount", 0)
  # A matching diverge outside the numbered mainline is a separate exit,
  # not another preparation move. Leave its normal entry checks in charge.
  if (total == count and nav.xTurnInfo in (3, 4) and lane == (1 if nav.xTurnInfo == 3 else count) and
      nav.atcType == ('fork left' if nav.xTurnInfo == 3 else 'fork right') and
      getattr(cs, 'vehicleNaviJunctionType', 0) == 1 and cs.vehicleNaviJunctionSide == nav.xTurnInfo - 2 and
      cs.vehicleNaviJunctionDistance > 0 and abs(cs.vehicleNaviJunctionDistance - nav.xDistToTurn) <= 15):
    return None
  if not (lane or total) and 65 <= confidence_percent <= 100:
    lane, total = sensor_lane, sensor_count
  if total != count or not 1 <= lane <= count:
    return None
  step = -1 if nav.xTurnInfo in (1, 3) else 1
  candidates = range(lane, 0 if step < 0 else count + 1, step)
  return lane, next((n for n in candidates if mask & (1 << (n - 1))), None)


def atc_lane_change_unneeded(cs, nav, *, sensor_lane=0, sensor_count=0, confidence_percent=0, stock_now_ns=0) -> bool:
  """Veto only. Never choose a new direction or grant permission to cross a line."""
  if getattr(nav, 'vehicleNaviAtcActive', False):
    return bool(getattr(cs, 'vehicleNaviForkLaneHold', False) and stock_fork_matches(cs, nav, stock_now_ns))
  match = _external_lane_target(cs, nav, sensor_lane=sensor_lane, sensor_count=sensor_count, confidence_percent=confidence_percent)
  return match is not None and match[1] in (None, match[0])


@dataclass(frozen=True)
class LanePreparation:
  target: int | None  # None when changes is an upper bound until a native forecast arrives
  changes: int
  start_distance: float
  wait: bool


def atc_prep_plan(cs, nav, *, freeway: bool, max_distance: float, stock_now_ns=0, delay=0.,
                  sensor_lane=0, sensor_count=0, confidence_percent=0) -> LanePreparation | None:
  """Delay preparation only. A valid plan never authorizes a change."""
  turn = getattr(nav, 'xTurnInfo', 0)
  if turn not in _PREP_TYPES or nav.atcType != _PREP_TYPES[turn]:
    return None
  if not (math.isfinite(max_distance) and max_distance > 0 and math.isfinite(cs.vEgo) and cs.vEgo > 0 and math.isfinite(delay)):
    return None
  if getattr(nav, 'vehicleNaviAtcActive', False):
    target = getattr(cs, 'vehicleNaviForkPrepLane', 0) or None
    # The distance setting applies to the live ATC cue. Its CAN sample can lag
    # by the same 30 m allowed when matching that cue.
    if not (freeway and _stock_fork_source_matches(cs, nav, stock_now_ns, 2500 if target else max_distance + 30) and
            cs.vehicleNaviCurveRouteState == 1 and cs.vehicleNaviLaneCount == cs.vehicleNaviMappedLaneCount):
      return None
    lane, base = cs.vehicleNaviCurrentLane, cs.vehicleNaviMappedLaneCount
    if target is None:
      # The fork pair and taper often arrive just inside the configured window.
      # Allow time for every possible move to the edge, without choosing that edge
      # as a target. Hand back to the existing close-range logic by 700 m.
      if not 700 < nav.xDistToTurn <= max_distance or cs.vehicleNaviTurnDistance <= 700:
        return None
      changes = lane - 1 if turn == 3 else base - lane
      if not changes:
        return None
    elif (turn == 3 and 1 <= target <= lane and target < base) or (turn == 4 and target == base):
      changes = abs(target - lane)
    else:
      return None
  else:
    # High-confidence hybrid lane estimates (matching atcLaneCount) can also
    # schedule preparation timing when stock camera lane numbers are absent.
    match = _external_lane_target(cs, nav, sensor_lane=sensor_lane, sensor_count=sensor_count,
                                  confidence_percent=confidence_percent)
    if match is None or match[1] is None:
      return None
    lane, target = match
    changes = abs(target - lane)

  if changes == 0:
    return LanePreparation(target, 0, 0., True)
  # Leave room for the active fork/turn. Budget one maneuver plus the configured
  # delay per crossing, with extra space to find another freeway gap.
  reserve = 350. if freeway else atc_activation_distance(getattr(nav, 'nRoadLimitSpeed', 0))
  move = max(200. if freeway else 100., cs.vEgo * (ATC_PRE_LANE_MOVE_S + max(0., delay)))
  extra = max(move, ATC_PRE_LANE_EXTRA_LANE_DIST_M) if freeway else move
  start = min(max_distance, max(700. if target is None else 0., reserve + move + (changes - 1) * extra))
  return LanePreparation(target, changes, start, nav.xDistToTurn > start)


class HybridLaneEstimator:
  DEFAULT_LANE_W = 3.45
  MAX_TOTAL_LANES = 6

  def __init__(self) -> None:
    self._ema_left_m: Optional[float] = None
    self._ema_right_m: Optional[float] = None
    self._committed_lane: int = 0
    self._committed_total: int = 0
    self._committed_conf: float = 0.0
    self._pending_pos: Optional[tuple[int, int]] = None
    self._pending_frames: int = 0
    self._force_commit: bool = False
    self._last_est = LanePositionEstimate()

  @property
  def estimate(self) -> LanePositionEstimate:
    return self._last_est

  def notify_lane_change_completed(self, direction: str, lane_w: float = DEFAULT_LANE_W) -> None:
    """Shift background EMA immediately by one lane width upon completing a lane change."""
    w = max(2.8, min(4.2, float(lane_w)))
    if direction == "left":
      if self._ema_left_m is not None:
        self._ema_left_m = max(0.5 * w, self._ema_left_m - w)
      if self._ema_right_m is not None:
        self._ema_right_m += w
      self._pending_pos = None
      self._pending_frames = 0
      self._force_commit = True
    elif direction == "right":
      if self._ema_right_m is not None:
        self._ema_right_m = max(0.5 * w, self._ema_right_m - w)
      if self._ema_left_m is not None:
        self._ema_left_m += w
      self._pending_pos = None
      self._pending_frames = 0
      self._force_commit = True

  @staticmethod
  def _radar_min_lanes_on_side(leads: Iterable, is_left: bool, lane_w: float) -> int:
    sign = 1.0 if is_left else -1.0
    max_lat = 0.0
    for obj in (leads or ()):
      if obj is None or not bool(getattr(obj, "status", False)):
        continue
      try:
        d_rel = float(getattr(obj, "dRel", 0.0))
        y_rel = float(getattr(obj, "yRel", 0.0))
      except (TypeError, ValueError):
        continue
      if not (math.isfinite(d_rel) and math.isfinite(y_rel)):
        continue
      lat = y_rel * sign
      if -60.0 <= d_rel <= 120.0 and 1.8 <= lat <= 14.0 and lat > max_lat:
        max_lat = lat
    if max_lat <= 0.0:
      return 0
    # Require a clear lateral margin before claiming >=2 lanes (prevents a wide adjacent-lane
    # truck at ~5.2 m from expanding a 2-lane map into 3 lanes).
    if max_lat < 1.75 * lane_w:
      return 1
    return min(3, max(2, int(round(max_lat / lane_w))))

  def update(
      self,
      *,
      navi_current_lane: int = 0,
      navi_lane_count: int = 0,
      mapped_lane_count: int = 0,
      external_lane_count: int = 0,
      controlled: bool = False,
      lane_width_m: float = DEFAULT_LANE_W,
      left_road_edge_m: float = 0.0,
      right_road_edge_m: float = 0.0,
      left_lane_available: bool = False,
      right_lane_available: bool = False,
      left_line_yellow: bool = False,
      left_line_blue: bool = False,
      left_line_solid: bool = False,
      right_line_solid: bool = False,
      left_line_dashed: bool = False,
      right_line_dashed: bool = False,
      left_blindspot: bool = False,
      right_blindspot: bool = False,
      left_radar_leads: Iterable = (),
      right_radar_leads: Iterable = (),
      v_ego: Optional[float] = None,
  ) -> LanePositionEstimate:
    w = float(lane_width_m) if (math.isfinite(lane_width_m) and 2.7 <= lane_width_m <= 4.5) else self.DEFAULT_LANE_W

    # Keep a camera lane number when it fits both sources. A disagreement is not an exact road width.
    if 1 <= navi_current_lane <= navi_lane_count < 15:
      self._pending_pos = None
      self._pending_frames = 0
      self._force_commit = False
      if mapped_lane_count and mapped_lane_count != navi_lane_count:
        lane = navi_current_lane if navi_current_lane <= mapped_lane_count else 0
        self._ema_left_m = (lane - 0.5) * w if lane else None
        self._ema_right_m = None
        self._committed_lane = 0
        self._committed_total = 0
        self._committed_conf = 0.0
        self._last_est = LanePositionEstimate(current_lane=lane, lanes_left=max(0, lane - 1),
                                              source="camera/map", label=f"{lane}/?" if lane else "?/?")
        return self._last_est
      n_left = navi_current_lane - 1
      n_right = navi_lane_count - navi_current_lane
      # Anchor background EMA to stock navi so any subsequent dropout continues seamlessly.
      self._ema_left_m = (n_left + 0.5) * w
      self._ema_right_m = (n_right + 0.5) * w
      self._committed_lane = navi_current_lane
      self._committed_total = navi_lane_count
      self._committed_conf = 1.0
      self._last_est = LanePositionEstimate(
          current_lane=navi_current_lane,
          total_lanes=navi_lane_count,
          lanes_left=n_left,
          lanes_right=n_right,
          confidence=1.0,
          source="navi",
          label=f"{navi_current_lane}/{navi_lane_count}",
      )
      return self._last_est

    # 2. Priority 2: 다중 센서 + 순정네비 전체 차로 수(0x4B4) 융합 추정
    # (콤마 비전 roadEdges + 순정 카메라 색상/실선/점선 + 레이더 옆차로 + BSD + 0x4B4 도로 차로 수)
    prev_ema_left = self._ema_left_m
    prev_ema_right = self._ema_right_m
    left_edge_valid = math.isfinite(left_road_edge_m) and 1.0 <= left_road_edge_m <= 22.0
    right_edge_valid = math.isfinite(right_road_edge_m) and 1.0 <= right_road_edge_m <= 22.0

    radar_left = self._radar_min_lanes_on_side(left_radar_leads, is_left=True, lane_w=w)
    radar_right = self._radar_min_lanes_on_side(right_radar_leads, is_left=False, lane_w=w)

    # On controlled highways, solid outer markings plus a shoulder-width road edge (without side traffic)
    # anchor lane 1 / last lane so the highway shoulder is not counted as an extra travel lane.
    left_solid_anchored = (
      controlled and left_line_solid and not left_line_blue and not left_blindspot and radar_left == 0 and
      left_edge_valid and left_road_edge_m <= HWY_LEFT_SOLID_EDGE_MAX_M
    )
    right_solid_anchored = (
      controlled and right_line_solid and not right_blindspot and radar_right == 0 and
      right_edge_valid and right_road_edge_m <= HWY_RIGHT_SOLID_EDGE_MAX_M
    )

    if left_edge_valid:
      raw_left_m = max(0.5 * w, float(left_road_edge_m) - (HWY_LEFT_SHOULDER_M if controlled else 0.0))
    else:
      raw_left_m = 0.5 * w if not left_lane_available else 1.5 * w
    if left_line_yellow or left_solid_anchored:
      raw_left_m = 0.5 * w
    elif left_line_blue:
      raw_left_m = min(raw_left_m, 1.5 * w)
    elif not left_lane_available and left_line_solid and not left_blindspot:
      raw_left_m = min(raw_left_m, 0.6 * w)

    if right_edge_valid:
      raw_right_m = max(0.5 * w, float(right_road_edge_m) - (HWY_RIGHT_SHOULDER_M if controlled else 0.0))
    else:
      raw_right_m = 0.5 * w if not right_lane_available else 1.5 * w
    if right_solid_anchored:
      raw_right_m = 0.5 * w
    elif not right_lane_available and right_line_solid and not right_blindspot:
      raw_right_m = min(raw_right_m, 0.6 * w)

    alpha_l = 0.45 if left_line_yellow or left_solid_anchored or (not left_lane_available and not left_blindspot) else 0.18
    alpha_r = 0.45 if right_solid_anchored or (not right_lane_available and not right_blindspot) else 0.18
    self._ema_left_m = raw_left_m if self._ema_left_m is None else (alpha_l * raw_left_m + (1.0 - alpha_l) * self._ema_left_m)
    self._ema_right_m = raw_right_m if self._ema_right_m is None else (alpha_r * raw_right_m + (1.0 - alpha_r) * self._ema_right_m)

    n_left = max(0, int(round((self._ema_left_m - 0.5 * w) / w)))
    n_right = max(0, int(round((self._ema_right_m - 0.5 * w) / w)))

    # 레이더 옆차로 차량·BSD(측후방 경보)·명확한 점선으로 최소 차로 하한 계산
    min_left_hard = 0 if (left_line_yellow or left_solid_anchored) else max(
        radar_left if left_lane_available else 0,
        1 if left_blindspot else 0,
        1 if (left_line_dashed and left_lane_available) else 0,
    )
    min_right_hard = 0 if right_solid_anchored else max(
        radar_right if right_lane_available else 0,
        1 if right_blindspot else 0,
        1 if (right_line_dashed and right_lane_available) else 0,
    )

    left_anchored = left_line_yellow or left_solid_anchored or (not left_lane_available and min_left_hard == 0)
    right_anchored = right_solid_anchored or (not right_lane_available and min_right_hard == 0)

    if left_anchored:
      n_left = 0
    else:
      n_left = max(n_left, min_left_hard)
      if left_line_blue:
        n_left = min(n_left, 1)

    if right_anchored:
      n_right = 0
    else:
      n_right = max(n_right, min_right_hard)

    # 순정네비 도로 전체 차로 수(mapped_lane_count: 1..MAX_TOTAL_LANES) 융합 보정
    # 구버전 지도(확장 전 도로) 방어: 양쪽 도로 경계가 모두 유효하고 센서 추정이 지도보다 2차로 이상 넓으면
    # 지도로 강제 축소하지 않고 센서 값을 우선한다.
    sensor_total = max(1, min(self.MAX_TOTAL_LANES, n_left + 1 + n_right))
    map_raw = int(mapped_lane_count or 0)
    map_outdated = left_edge_valid and right_edge_valid and sensor_total >= map_raw + 2
    # 양쪽 모두 옆차로가 확인되지 않으면(실선 구간·인식 저하) 여러 차로 중 어디인지 알 수 없으므로 지도로 위치를 확정하지 않는다.
    position_unknown = left_anchored and right_anchored and map_raw > 1
    map_valid = (1 <= map_raw <= self.MAX_TOTAL_LANES) and not map_outdated and not position_unknown
    # CAN 지도 차로 수가 없는 차종/시내 구간에서는 외부 내비(TMAP 7714) 차로 수를 보조 입력으로 사용한다.
    # 양쪽 도로 경계가 모두 보일 때는 센서 총 차로 수와 일치할 때만 보강(순환 자기확증 방지)하고,
    # 한쪽 경계가 가려진 경우에는 반대쪽 앵커가 있을 때만 총 차로 수를 보완한다.
    ext_raw = int(external_lane_count or 0)
    if (not map_valid and map_raw <= 0 and 2 <= ext_raw <= self.MAX_TOTAL_LANES and
        not (left_anchored and right_anchored) and
        ((left_edge_valid and right_edge_valid and sensor_total == ext_raw) or
         (left_edge_valid != right_edge_valid and (left_anchored or right_anchored)))):
      map_raw = ext_raw
      map_valid = True
    if map_valid:
      map_total = map_raw
      total = min(self.MAX_TOTAL_LANES, max(map_total, min_left_hard + 1 + min_right_hard))
      if left_anchored and not right_anchored:
        cur_lane = 1
      elif right_anchored and not left_anchored:
        cur_lane = total
      elif left_anchored and right_anchored:
        cur_lane = 1  # 지도도 1차로인 도로·램프
      else:
        # 중간 차로: 더 가까운 도로 경계(또는 파란선 버스전용 기준)를 앵커로 현재 차로 보정
        min_cur = 1 + min_left_hard
        max_cur = max(min_cur, total - min_right_hard)
        if left_line_blue or (left_edge_valid and (not right_edge_valid or self._ema_left_m <= self._ema_right_m)):
          cur_lane = max(min_cur, min(max_cur, n_left + 1))
        else:
          cur_lane = max(min_cur, min(max_cur, total - n_right))
      n_right = max(0, total - cur_lane)
    else:
      total = max(1, min(self.MAX_TOTAL_LANES, n_left + 1 + n_right))
      # 6차로 상한에 걸려도 오른쪽에서 확인된 차로 수는 남긴다.
      cur_lane = max(1, min(total - min_right_hard, n_left + 1))
      n_right = max(0, total - cur_lane)

    conf = 0.35
    if left_edge_valid and right_edge_valid:
      conf += 0.30
    if left_line_yellow or left_line_blue or left_line_solid or right_line_solid or not left_lane_available or not right_lane_available:
      conf += 0.15
    if left_blindspot or right_blindspot or radar_left > 0 or radar_right > 0:
      conf += 0.05
    if map_valid:
      conf += 0.10
    if not left_edge_valid and not right_edge_valid:
      # 도로 경계가 하나도 없으면 차로 번호는 기본값 추정이다. 자동 차로 제어 기준(0.65)에 닿지 않게 한다.
      conf = min(conf, 0.60)
    conf = round(min(0.90 if map_valid else 0.85, conf), 2)

    # Temporal stabilization for sensor fallback:
    # - Commit immediately on first estimate, right after a completed lane change,
    #   or when a hard outer boundary anchor pulls the lane to an edge (safety-conservative veto).
    # - While stopped/crawling (<1.5 m/s), freeze EMA and hold the committed lane/count.
    # - While moving, require SENSOR_DWELL_FRAMES consecutive frames before switching.
    committed_valid = self._committed_total > 0
    hard_edge_veto = committed_valid and (
      ((left_line_yellow or left_solid_anchored) and cur_lane == 1 and self._committed_lane > 1) or
      (right_solid_anchored and cur_lane == total and self._committed_lane < self._committed_total)
    )
    stopped = v_ego is not None and math.isfinite(v_ego) and v_ego < STOP_HOLD_SPEED_MPS
    if not committed_valid or self._force_commit or hard_edge_veto:
      self._committed_lane = cur_lane
      self._committed_total = total
      self._committed_conf = conf
      self._pending_pos = None
      self._pending_frames = 0
      self._force_commit = False
      out_lane, out_total, out_conf = cur_lane, total, conf
    elif stopped:
      self._ema_left_m = prev_ema_left
      self._ema_right_m = prev_ema_right
      self._pending_pos = None
      self._pending_frames = 0
      out_lane = self._committed_lane
      out_total = self._committed_total
      out_conf = min(self._committed_conf, conf)
    elif (cur_lane, total) == (self._committed_lane, self._committed_total):
      self._committed_conf = conf
      self._pending_pos = None
      self._pending_frames = 0
      out_lane, out_total, out_conf = cur_lane, total, conf
    else:
      raw_pos = (cur_lane, total)
      if self._pending_pos == raw_pos:
        self._pending_frames = min(self._pending_frames + 1, SENSOR_DWELL_FRAMES)
      else:
        self._pending_pos = raw_pos
        self._pending_frames = 1
      if self._pending_frames >= SENSOR_DWELL_FRAMES:
        self._committed_lane = cur_lane
        self._committed_total = total
        self._committed_conf = conf
        self._pending_pos = None
        self._pending_frames = 0
        out_lane, out_total, out_conf = cur_lane, total, conf
      else:
        out_lane = self._committed_lane
        out_total = self._committed_total
        out_conf = min(self._committed_conf, conf)

    self._last_est = LanePositionEstimate(
        current_lane=out_lane,
        total_lanes=out_total,
        lanes_left=max(0, out_lane - 1),
        lanes_right=max(0, out_total - out_lane),
        confidence=out_conf,
        source="sensor",
        label=f"{out_lane}/{out_total}",
    )
    return self._last_est
