"""Read-only turn guidance for the external display. Never promote a junction to a route."""
from __future__ import annotations

from dataclasses import dataclass
from functools import lru_cache
import math


@dataclass(frozen=True, slots=True)
class StockFork:
    selected_deg: float
    other_deg: float
    selected_curve: tuple[int, ...] = ()
    other_curve: tuple[int, ...] = ()


@dataclass(frozen=True, slots=True)
class StockTurn:
    info: int
    distance_m: float
    display_type: int = 0
    path_fresh: bool = False
    fork: StockFork | None = None
    angle_deg: float = 0.  # Signed selected city turn, positive right. Zero means unavailable.


@dataclass(frozen=True, slots=True)
class StockLanes:
    total: int
    current: int = 0  # one-based from left; 0 means unknown
    estimated: bool = False  # boundary inference in the display, never an ATC input


@dataclass(frozen=True, slots=True)
class _LaneView:
    stamp: float
    left: float
    right: float
    left_edge: bool
    right_edge: bool
    left_room: bool
    right_room: bool
    left_neighbor: bool
    right_neighbor: bool


class StockLaneDisplay:
    """Read-only lane strip. The navigation count alone says nothing about the car's lane."""
    __slots__ = ("_last_t", "_candidate", "_since", "_last", "_view", "_outer_lock")
    CONFIRM_S = .35

    def __init__(self):
        self._last_t = -math.inf
        self._candidate = 0
        self._since = 0.
        self._last: StockLanes | None = None
        self._view: _LaneView | None = None
        self._outer_lock = False

    def update_model(self, stamp, lines, probs, edges, stds) -> None:
        """Cache only near-field geometry from a single valid modelV2 sample."""
        self._view = None
        if (len(lines) != 4 or len(edges) != 2 or probs is None or len(probs) != 4
                or stds is None or len(stds) != 2):
            return
        if any(not line or line[0].forward_m > 2. for line in (*lines, *edges)):
            return
        outer_l, left, right, outer_r = (line[0].lateral_m for line in lines)
        p0, p1, p2, p3 = probs
        if not all(math.isfinite(value) and value >= 0 for value in stds):
            return
        if not (left < 0 < right and 2.4 <= right - left <= 4.6 and .55 <= p1 <= 1. and .55 <= p2 <= 1.):
            return
        # A shoulder alone is not a lane. Look for a second lane marking
        # at a plausible spacing and enough pavement on the same side.
        lm, rm = left - edges[0][0].lateral_m, edges[1][0].lateral_m - right
        # The far edge of a wide road can be poorly localized even when
        # the next lane marking is clear. Keep the near-edge check strict.
        next_left = .35 <= p0 <= 1. and 2.4 <= left - outer_l <= 4.6
        next_right = .35 <= p3 <= 1. and 2.4 <= outer_r - right <= 4.6
        left_room = 2.5 <= lm <= 24. and (0 <= stds[0] <= 2.5 or (next_left and p0 >= .55))
        right_room = 2.5 <= rm <= 24. and (0 <= stds[1] <= 2.5 or (next_right and p3 >= .55))
        self._view = _LaneView(
            stamp, left, right,
            -.3 <= lm <= 1.8 and 0 <= stds[0] <= .8 and 0 <= p0 <= .20,
            -.3 <= rm <= 1.8 and 0 <= stds[1] <= .8 and 0 <= p3 <= .20,
            left_room, right_room,
            left_room and next_left, right_room and next_right,
        )

    def _snapshot(self, total: int, current: int = 0, estimated: bool = False) -> StockLanes:
        # Replay frames can share the same frozen value until the displayed lane changes.
        last = self._last
        if last is None or last.total != total or last.current != current or last.estimated != estimated:
            self._last = last = StockLanes(total, current, estimated)
        return last

    @staticmethod
    def _boundary_lane(cs, total: int, now: float, view: _LaneView | None = None) -> int | None:
        # None breaks continuity. Zero means geometry is still reliable
        # but the markings are insufficient to assign a lane number.
        speed, steer = getattr(cs, "vEgo", 0.), getattr(cs, "steeringAngleDeg", 0.)
        if (getattr(cs, "leftBlinker", False) or getattr(cs, "rightBlinker", False)
                or not (2.8 <= speed < math.inf and abs(steer) < 30)):
            return None
        stamp = getattr(cs, "laneLineInfoMonoTime", 0)
        if not stamp or not 0 <= now - stamp / 1_000_000_000. <= .25:
            return None
        geom = getattr(cs, "stockLaneGeometry", None)
        stamp = getattr(geom, "receivedMonoTime", 0)
        if not stamp or not 0 <= now - stamp / 1_000_000_000. <= .25:
            return None
        if not (geom.leftValid and geom.rightValid):
            return None
        left, right = geom.leftPositionM, geom.rightPositionM
        if not (left < 0 < right and 2.4 <= right - left <= 4.6 and abs(left + right) <= 1.2):
            return None
        ll, rr = getattr(cs, "leftLaneLine", 0), getattr(cs, "rightLaneLine", 0)
        left_edge = ll in (21, 24) or ll % 10 in (3, 8)
        right_edge = rr % 10 in (3, 8)
        if total > 1 and left_edge and rr == 10:
            return 1
        if total > 1 and right_edge and ll == 10:
            return total
        # White solid lines can also be interior. Require independent vision
        # evidence for the edge and the lane on the other side of the car.
        if view is None or abs(view.left - left) > .55 or abs(view.right - right) > .55:
            return 0
        if total == 1:
            return int(view.left_edge and view.right_edge and (left_edge or ll == 11) and (right_edge or rr == 11))
        if ((left_edge or ll in (11, 14)) and view.left_edge
                and ((rr == 10 and view.right_room) or (rr in (11, 14) and view.right_neighbor))):
            return 1
        if ((right_edge or rr in (11, 14, 21, 24)) and view.right_edge
                and ((ll == 10 and view.left_room) or (ll in (11, 14) and view.left_neighbor))):
            return total
        if total == 3 and ll == rr == 10 and view.left_neighbor and view.right_neighbor:
            return 2
        return 0

    def read(self, cs, *, valid: bool, event_t: float, hud_t: float, can_clock_offset: float = 0.) -> StockLanes | None:
        if not 0 <= event_t - self._last_t <= .30:
            self._candidate = 0
            self._outer_lock = False
        self._last_t = event_t
        if (not valid or not 0 <= hud_t - event_t <= .30 or not getattr(cs, "canValid", False)
                or getattr(cs, "canTimeout", False)):
            self._candidate = 0
            self._outer_lock = False
            return None
        # Use a lane and its count from the same producer. Never pair a partial
        # display estimate with the independent navigation camera estimate.
        lane = getattr(cs, "stockDisplayCurrentLane", 0)
        count = getattr(cs, "stockDisplayLaneCount", 0)
        if not (lane or count):
            lane = getattr(cs, "vehicleNaviCurrentLane", 0)
            count = getattr(cs, "vehicleNaviLaneCount", 0)
        total = getattr(cs, "stockMapLaneCount", 0) or getattr(cs, "vehicleNaviMappedLaneCount", 0)
        if 1 <= lane <= count < 15 and (not total or count == total):
            self._candidate = 0
            self._outer_lock = count == 3 and lane != 2
            return self._snapshot(count, lane)
        if not 1 <= total < 15:
            self._candidate = 0
            self._outer_lock = False
            return None
        # Never reinterpret a conflicting or malformed estimate as a valid lane.
        view = self._view
        # Vision is on the HUD's monotonic clock. Only the CAN stamps use the offset.
        if view is not None and not 0 <= hud_t - view.stamp <= .25:
            view = None
        edge = None if lane or count else self._boundary_lane(cs, total, hud_t + can_clock_offset, view)
        if edge is None or total != 3:
            self._outer_lock = False
        # A centerline changing colour without any lateral movement need
        # not mean a lane change. Avoid counting opposing traffic as lane 1.
        if edge is None or (self._outer_lock and edge == 2):
            edge = 0
        if edge != self._candidate or self._last is None or self._last.total != total:
            self._candidate = edge
            self._since = event_t
        if edge and event_t - self._since >= self.CONFIRM_S:
            self._outer_lock = total == 3 and edge != 2
            return self._snapshot(total, edge, estimated=True)
        return self._snapshot(total)


def _display_fork(cs, info: int, path_fresh: bool) -> StockTurn | None:
    fork = getattr(cs, "stockDisplayFork", None)
    if fork is None or not 0 < fork.distanceM <= 2000:
        return None
    a, b = fork.selectedDeg, fork.otherDeg
    side = 3 if a < b else 4
    # A selected highway exit can leave a perfectly straight main road.
    # Require the live route for this display-only case, including on replay.
    exit_pair = (b == 0 and info == -1 and getattr(cs, "vehicleNaviControlledAccessRoad", False)
                 and getattr(cs, "vehicleNaviCurveRouteState", 0) == 1 and getattr(cs, "vehicleNaviCurveRouteActive", False))
    if not ((a * b < 0 or exit_pair) and 5 <= abs(a - b) < 45 and info in (-1, side)):
        return None
    if info == side and not (0 < cs.vehicleNaviTurnDistance and abs(cs.vehicleNaviTurnDistance - fork.distanceM) < 1.):
        return None
    shape = StockFork(a, b)
    if path_fresh and len(fork.selectedCurve) == len(fork.otherCurve) == 10:
        chosen, other = tuple(fork.selectedCurve), tuple(fork.otherCurve)
        if all(abs(v) <= 4000 for series in (chosen, other) for v in series):
            shape = StockFork(a, b, chosen, other)
    return StockTurn(side, fork.distanceM, path_fresh=path_fresh, fork=shape)


def stock_turn(car_state, *, valid: bool, age: float, path_fresh: bool) -> StockTurn | None:
    if (not valid or not 0 <= age <= .30 or not getattr(car_state, "canValid", False)
            or getattr(car_state, "canTimeout", False)):
        return None
    source = getattr(car_state, "vehicleNaviTurnSource", 0)
    info = getattr(car_state, "vehicleNaviTurnInfo", -1)
    if source == 1 and getattr(car_state, "vehicleNaviTurnDistanceUnconfirmed", False):
        # The new icon can arrive one CAN update before its own distance.
        return None
    # The display pair comes from its own calculated-route receiver. A curve speed
    # source can be unavailable (3) between sparse segment messages.
    if source == 2 and info == -1:
        route = getattr(car_state, "vehicleNaviCurveRouteState", 0)
        if route == 3 or (route == 1 and getattr(car_state, "vehicleNaviCurveRouteActive", False)):
            return _display_fork(car_state, info, path_fresh)
        return None
    if source in (2, 3):
        # ADASIS city turns and selected branches both need a calculated route.
        # vehicleNaviActive can drop between unrelated camera/bump announcements.
        if (not getattr(car_state, "vehicleNaviCurveRouteActive", False)
                or getattr(car_state, "vehicleNaviCurveRouteState", 0) != 1):
            return None
        if source == 3 and info in (3, 4):
            branch = _display_fork(car_state, info, path_fresh)
            if branch is not None:
                return branch
        if info not in ((1, 2) if source == 2 else (3, 4)):
            return None
    elif source != 1 or info not in (1, 2, 3, 4, 6, 7, 8, 9, 10):
        return None
    distance = getattr(car_state, "vehicleNaviTurnDistance", None)
    # The controller may retain a turn for 35 m past the node. Don't show a passed turn.
    if distance is None or not math.isfinite(distance) or distance <= 0:
        return None
    display_type = getattr(car_state, "vehicleNaviTurnDisplayType", 0) if source == 1 else 0
    angle = getattr(car_state, "vehicleNaviTurnAngle", 0.) if source == 2 and info in (1, 2) else 0.
    signed = angle if info == 2 else -angle
    return StockTurn(info, distance, display_type, path_fresh, angle_deg=angle if 45. <= signed <= 135. else 0.)


# Keep the renderer independent of ssikssik_serv's device-only imports. These
# short labels mirror the head-unit codes used by ssik's navigation service.
_TURN_LABELS = {
    1: ("좌회전", "Left turn"), 2: ("우회전", "Right turn"),
    3: ("좌측 분기", "Left fork"), 4: ("우측 분기", "Right fork"),
    6: ("톨게이트", "Tollgate"), 7: ("유턴", "U-turn"),
    8: ("목적지", "Destination"), 9: ("직진", "Straight"),
    10: ("회전교차로", "Roundabout"),
}
_ROUNDABOUT_LABELS = {
    0x43: ("회전교차로 출구", "Roundabout exit"),
    0x44: ("회전교차로 우측 연결로", "Roundabout right bypass"),
    0x45: ("회전교차로 좌측 방향 출구", "Roundabout exit to the left"),
    0x66: ("회전교차로 통과", "Continue through roundabout"),
    **dict.fromkeys((0x60, 0x61, 0x68, 0x69, 0x6B), ("회전교차로 진입", "Enter roundabout")),
}


@lru_cache(maxsize=64)
def turn_label(info: int, display_type: int, korean: bool) -> str:
    labels = _TURN_LABELS.get(info, ("", ""))
    if info == 10:
        labels = _ROUNDABOUT_LABELS.get(display_type, labels)
    elif info == 1 and display_type in (0x47, 0x0D):
        labels = ("좌측 방향", "Slight left")
    elif info != 9:
        if display_type in (0xA4, 0x11, 0x51, 0x93, 0x95) or (display_type == 0x2C and info in (2, 4)):
            labels = ("우측 출구", "Right exit")
        elif display_type == 0xA1:
            labels = ("고속도로 진입", "Highway entry")
    return labels[0 if korean else 1]
