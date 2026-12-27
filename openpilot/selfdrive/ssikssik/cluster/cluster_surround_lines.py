"""Display-only lane position and stationary road geometry for screen 8."""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import TYPE_CHECKING

from cluster_config import YELLOW
from cluster_models import RADAR_CROSS_TRAFFIC_MIN_LATERAL_SPEED_MPS

if TYPE_CHECKING:
    from cluster_models import ClusterUiState
    from cluster_scene import ClusterScene, MeshStrip
    from cluster_stock_guidance import StockLanes


@dataclass(frozen=True, slots=True)
class RoadLines:
    scene_shift_x_m: float
    road_edges: tuple[MeshStrip, ...]
    lane_markings: tuple[MeshStrip, ...]


class StoppedRoadLines:
    # vEgo can fluctuate a few cm/s at rest. Use the measured value, never the
    # rounded speedometer, and don't delay the first moving frame.
    STOP_KPH = .18
    SETTLE_S = .35
    CHANGE_S = .60

    def __init__(self) -> None:
        self.reset()

    def reset(self) -> None:
        self._last = self._since = self._changed = None
        self._context = self._layout = self._pending = None
        self._lines: RoadLines | None = None

    def update(self, state: ClusterUiState, scene: ClusterScene, now: float, dark: bool) -> RoadLines | None:
        if not 0 <= state.speed_kph <= self.STOP_KPH or state.lane_change_phase == "changing":
            if self._last is not None:
                self.reset()
            return None

        context = (state.car_fingerprint, state.camera_view_mode, state.surround_view_active, dark)
        if context != self._context or self._last is None or not 0 <= now - self._last <= .4:
            self.reset()
            self._since = now
            self._context = context
        self._last = now
        if now - self._since < self.SETTLE_S:
            return None

        # Changes in position, width and curvature are noise at rest. New or
        # lost markings must persist before replacing the snapshot.
        layout = (
            tuple((i, line.style, line.color) for i, line in enumerate(state.lanes) if line.visible),
            state.left_road_edge_offset is not None, state.right_road_edge_offset is not None,
            bool(scene.lane_markings), bool(scene.road_edges),
        )
        if self._lines is not None:
            if layout == self._layout:
                self._pending = None
                return self._lines
            if layout != self._pending:
                self._pending, self._changed = layout, now
            if now - self._changed < self.CHANGE_S:
                return self._lines

        self._layout, self._pending = layout, None
        self._lines = RoadLines(scene.scene_shift_x_m, scene.road_edges, scene.lane_markings)
        return self._lines


class LaneHint:
    """Fill gaps in the HUD only. Never write a guess into StockLanes or the planner."""
    CONFIRM_S = .65
    CROSS_CONFIRM_S = .15
    HOLD_S = 2.

    def __init__(self) -> None:
        self.reset()

    def reset(self) -> None:
        self._total = self._shown = self._pending = 0
        self._last = self._seen = self._since = -math.inf
        self._approach = self._crossed = 0
        self._near_at = self._crossed_at = -math.inf
        self._extra = self._checking = 0
        self._checking_since = self._supported = -math.inf
        self._changing_at = self._wide_at = -math.inf

    def _crossing(self, state: ClusterUiState, now: float) -> int:
        # The camera's lane center moves away from the car, then jumps
        # across it when the model starts following the adjacent lane.
        direction = int(state.right_signal) - int(state.left_signal)
        offset = state.camera_lane_center_offset_m
        if (not direction or state.speed_kph < 5. or offset is None or not math.isfinite(offset)
                or not 2.4 <= state.lane_width_m <= 4.6):
            self._approach = self._crossed = 0
            return 0
        if self._crossed != direction or now - self._crossed_at > 1.:
            self._crossed = 0
        if self._approach != direction or now - self._near_at > .6:
            self._approach = 0
        shift = direction * offset
        if (state.lane_change_phase == "changing" and state.lane_change == ("right" if direction > 0 else "left")
                and shift <= -.25 * state.lane_width_m):
            self._approach, self._near_at = direction, now
        elif self._approach and shift >= .12 * state.lane_width_m:
            self._crossed, self._crossed_at = direction, now
            self._approach = 0
        return self._crossed

    @staticmethod
    def _traffic_rows(state: ClusterUiState, lane: int) -> tuple[bool, bool]:
        """Return full moving-row evidence and weaker far-row support for a queue."""
        rows = 0
        far = False
        nearest, furthest = math.inf, 0.
        for point in state.radar_points:
            speed = point.absolute_speed_kph
            if (point.source != "cornerRadar" or point.valid != 1 or point.promotion_held
                    or point.motion_consistent is False or point.object_kind not in ("", "car", "truck")
                    or not 0 <= point.longitudinal_m <= 30. or speed is None or not 0. <= speed < math.inf
                    or abs(point.lateral_speed_mps or 0.) >= RADAR_CROSS_TRAFFIC_MIN_LATERAL_SPEED_MPS):
                continue
            side = -point.lateral_m / state.lane_width_m
            if not .55 <= side <= lane + .45:
                continue
            row = round(side)
            if abs(side - row) > .45:
                continue
            if row == lane:
                far = True
            if speed >= 3.:
                rows |= 1 << (row - 1)
                nearest, furthest = min(nearest, side), max(furthest, side)
        # Two tracks straddling a rounding boundary need not be in two rows.
        return rows == (1 << lane) - 1 and furthest - nearest >= lane - 1.25, far

    def _extra_row(self, state: ClusterUiState, now: float) -> int:
        """A turn pocket can add a row to the left of the mapped through lanes."""
        lane = self._shown
        if self._extra != lane + 1:
            self._extra = 0
        if state.speed_kph <= StoppedRoadLines.STOP_KPH:
            self._checking = 0
            return self._extra
        width, left = state.lane_width_m, state.left_road_edge_distance_m
        if (not 2 <= lane <= 4 or not 2.4 <= width <= 4.6
                or (not self._extra and not state.extra_left_lane_visible) or self._left_centerline(state)):
            self._extra = self._checking = 0
            return 0
        if state.lane_change_phase == "changing":
            self._changing_at = now
        # Don't drop the previously shown row just because the driver
        # signalled or the camera is temporarily between markings.
        if (left is None or not (lane - 1.25) * width <= left <= 20.
                or abs(state.steering_angle_deg or 0.) > 10. or now - self._changing_at < .35):
            self._checking = 0
            if self._crossed or now - self._supported > self.HOLD_S + .35:
                self._extra = 0
            return self._extra

        # Require a visible neighboring lane and separate rows of co-moving
        # traffic. Neither shoulder width nor parked cars can start an override.
        moving, far = self._traffic_rows(state, lane)
        if self._extra and far:
            self._supported = now
        # In a queue the next car may take several seconds to become visible.
        # Allow the extra time only while the camera still sees enough road.
        if left >= (lane - .5) * width:
            self._wide_at = now
        queued = state.speed_kph < 15. and now - self._wide_at <= self.CONFIRM_S
        if now - self._supported > (2 * self.HOLD_S if queued else self.HOLD_S):
            self._extra = 0
        if state.extra_left_lane_visible and moving and (lane < self._total or left >= (lane - .4) * width):
            if self._checking != lane:
                self._checking, self._checking_since = lane, now
            elif now - self._checking_since >= self.CONFIRM_S:
                self._extra, self._supported = lane + 1, now
        else:
            self._checking = 0
        return self._extra

    @staticmethod
    def _left_centerline(state: ClusterUiState) -> bool:
        # The stock camera can still see a solid yellow centerline when
        # vision measures the opposing carriageway as more room on the left.
        for line in state.lanes:
            if line.visible and -.75 <= line.offset <= -.25 and line.color == YELLOW and line.style == "solid":
                return True
        return False

    def _candidate(self, state: ClusterUiState, total: int) -> int:
        if total == 1 or self._left_centerline(state):
            return 1
        # These are margins outside the ego lane, not distances from the
        # vehicle center. Normalizing both sides helps on narrower roads.
        left, right = state.left_road_edge_distance_m, state.right_road_edge_distance_m
        width = state.lane_width_m if 2.4 <= state.lane_width_m <= 4.6 else 3.5
        have_left = left is not None and 0 <= left <= 20.
        have_right = right is not None and 0 <= right <= 20.
        lo, hi = 1 + int(state.extra_left_lane_visible), total - int(state.extra_right_lane_visible)
        if lo > hi:
            lo, hi = 1, total
        if lo == hi:
            return lo
        if have_left and have_right:
            if left + right < .5 * width:
                return 0
            slots = (total - 1) * left / (left + right)
        elif have_left:
            slots = left / width
        elif have_right:
            slots = total - 1 - right / width
        else:
            return 0
        # Allow some jitter around the midpoint between two lane numbers.
        if lo <= self._shown <= hi and abs(slots - (self._shown - 1)) < .7:
            return self._shown
        return min(hi, max(lo, 1 + math.floor(slots + .5)))

    def update(self, state: ClusterUiState, lanes: StockLanes | None, now: float | None) -> int:
        if now is None or (lanes is not None and not 1 <= lanes.total < 15):
            self.reset()
            return 0
        if lanes is None:
            # Hide immediately on missing CAN, but keep the previous position
            # across a single dropped frame. Do not advance its timestamp.
            self._pending = self._checking = self._approach = self._crossed = 0
            return 0
        if 1 <= lanes.current <= lanes.total and not lanes.estimated:
            self.reset()
            self._last, self._total = now, lanes.total
            self._shown, self._seen = lanes.current, now
            return 0
        if self._total != lanes.total or not 0 <= now - self._last <= .4:
            self.reset()
        self._last, self._total = now, lanes.total
        hint = self._position(state, lanes, now)
        return self._extra_row(state, now) or hint

    def _position(self, state: ClusterUiState, lanes: StockLanes, now: float) -> int:
        crossing = self._crossing(state, now)
        if 1 <= lanes.current <= lanes.total:
            self._shown, self._pending, self._seen = lanes.current, 0, now
            return 0  # Use the boundary estimate unless an extra row is verified.
        if self._shown and 0 <= state.speed_kph <= StoppedRoadLines.STOP_KPH:
            self._pending, self._seen = 0, now
            return self._shown
        candidate = self._candidate(state, lanes.total)
        if not candidate:
            self._pending = 0
            if now - self._seen > self.HOLD_S:
                self._shown = 0
            return self._shown
        self._seen = now
        if candidate != self._pending:
            self._pending, self._since = candidate, now
        fast = crossing and candidate == self._shown + crossing
        if (not self._shown or now - self._since >= self.CONFIRM_S
                or (fast and now - max(self._since, self._crossed_at) >= self.CROSS_CONFIRM_S)):
            if self._shown != candidate:
                self._crossed = 0
            self._shown = candidate
        return self._shown
