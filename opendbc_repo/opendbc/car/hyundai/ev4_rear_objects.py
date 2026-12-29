"""Read-only EV4 object-list cross-check for automatic passes with HDA off.

Coordinates inferred from EV4 captures, not a general Hyundai object protocol.
Treats the radar as alive while 0x1DB..0x1DE, 0x1BA, and 0x36A stay fresh,
CRC/counter-valid, and free of status faults, requiring consecutive empty scans or a single consistently receding vehicle.
"""
from binascii import crc_hqx
from collections import deque

from opendbc.car.rear_opening import RearOpening

SATURATION_CLEAR_RADIUS_DM = 550
FAR_SAFE_MIN_GAP_DM = 280
FAR_SAFE_DISTANT_GAP_DM = 400
FAR_SAFE_REQUIRED = 5
FAR_SAFE_MAX = 6
EXIT_CARRYOVER_MIN_GAP_DM = 470


class Ev4RearObjects:
  def __init__(self):
    self.opening = [RearOpening(), RearOpening()]
    self.pending = {}
    self.stamp = self.start = self.bsd_stamp = 0
    self.counter = self.bsd_counter = None
    self.bsd = 0
    self.bsd_standby = False
    self.corner_stamp = 0
    self.corner_counter = None
    self.corner = 3
    self.clear = [0, 0]
    self.far_hist = [deque(maxlen=FAR_SAFE_MAX), deque(maxlen=FAR_SAFE_MAX)]
    self.far_safe = [0, 0]

  def _clear_scan_only(self):
    self.pending.clear()
    self.stamp = self.start = 0
    self.counter = None
    self.clear = [0, 0]
    for track in self.opening:
      track.update(0, None)
    for hist in self.far_hist:
      hist.clear()
    self.far_safe = [0, 0]

  def update(self, packets):
    for now, frames in packets:
      for addr, data, bus in frames:
        bsd = bus == 2 and addr == 0x1BA
        corner = bus == 0 and addr == 0x36A
        if not corner and not bsd and (bus != 0 or not 0x1DB <= addr <= 0x1DE):
          continue
        size, xor = (16, 0x041D) if corner else (24, 0x819D) if bsd else (32, 0x9F5B)
        if (len(data) != size or now <= 0 or
            crc_hqx(data[2:] + addr.to_bytes(2, "little"), 0) ^ xor != int.from_bytes(data[:2], "little")):
          self.__init__()
          continue
        if corner:
          # ECAN 0x36A can veto a gap. Its silence cannot establish rear coverage.
          if (data[3] & ~0x18 != 2 or
              (self.corner_counter is not None and
               (data[2] != (self.corner_counter + 1) % 256 or not 0 < now - self.corner_stamp <= 100_000_000))):
            self.__init__()
            continue
          self.corner_stamp, self.corner_counter = now, data[2]
          self.corner = ((data[3] >> 4) & 1) | ((data[3] >> 2) & 2)
          for s in (0, 1):
            if self.corner & (1 << s):
              self.clear[s] = 0
              self.opening[s].update(now, None)
              self.far_hist[s].clear()
              self.far_safe[s] = 0
          continue
        if bsd:
          mode = data[3] & 63
          if (mode not in (2, 3) or data[3] >> 6 > 2 or data[4] & 3 > 2 or data[8] != 3 or data[17] & 3 != 1 or data[23] != 15 or
              (self.bsd_counter is not None and
               (data[2] != (self.bsd_counter + 1) % 256 or not 0 < now - self.bsd_stamp <= 100_000_000))):
            self.__init__()
            continue
          self.bsd_stamp, self.bsd_counter = now, data[2]
          self.bsd_standby = mode != 3
          left_bsd = (data[3] >> 6) > 0 or bool(data[4] & 0x04)
          right_bsd = (data[4] & 3) > 0 or bool(data[4] & 0x10)
          self.bsd = int(left_bsd) | (int(right_bsd) << 1)
          if self.bsd_standby:
            self.clear = [0, 0]
            for track in self.opening:
              track.update(now, None)
            for hist in self.far_hist:
              hist.clear()
            self.far_safe = [0, 0]
          else:
            for s in (0, 1):
              if self.bsd & (1 << s):
                self.clear[s] = 0
                self.opening[s].update(now, None)
                self.far_hist[s].clear()
                self.far_safe[s] = 0
          continue
        if self.pending:
          if now < self.start or (addr in self.pending and data[2] == self.counter and now - self.start <= 25_000_000):
            self.__init__()
            continue
          if data[2] != self.counter or now - self.start > 25_000_000:
            # Abandon the incomplete prior scan without dropping this fresh frame.
            self._clear_scan_only()
            self.counter, self.start = data[2], now
        else:
          if self.counter is not None and (data[2] != (self.counter + 1) % 256 or not 65_000_000 <= now - self.stamp <= 135_000_000):
            self._clear_scan_only()
          self.counter, self.start = data[2], now
        self.pending[addr] = int.from_bytes(data, "little")
        if len(self.pending) == 4:
          self._complete(now)

  def _complete(self, now):
    if not 0 < self.bsd_stamp <= now <= self.bsd_stamp + 100_000_000:
      self.__init__()
      return
    occupied = used = 0
    targets = [None, None]
    ambiguous = 0
    near_blocked = 0
    far_vel_blocked = 0
    far_nearest = [None, None]
    max_sq = 0
    for z in self.pending.values():
      for bit, vx_bit in ((31, 64), (92, 115), (145, 168), (199, 222)):
        kind = (z >> (bit - 7)) & 127
        x = ((z >> bit) + 2048) % 4096 - 2048
        y = ((z >> (bit + 12)) + 1024) % 2048 - 1024
        if kind == 0 and x == 2047 and y == 0:
          continue
        if not 33 <= kind <= 58 or x in (-2048, 2047) or abs(y) >= 1023:
          self.__init__()
          return
        vx_raw = ((z >> vx_bit) + 1024) % 2048 - 1024
        vx_valid = vx_raw not in (-1024, 1023)
        used += 1
        sq = x * x + y * y
        if sq > max_sq:
          max_sq = sq
        # Align opening target uniqueness with the monitored -50..+12 m box so
        # distant vehicles outside the box do not spuriously reset a receding track.
        if -500 <= x <= 120 and 5 <= abs(y) <= 55:
          side = int(y < 0)
          if targets[side] is not None or x > -200 or not 20 <= abs(y) <= 50:
            ambiguous |= 1 << side
          # Conservative fast-closing veto: never let a closing target confirm receding.
          if vx_valid and vx_raw >= 30:
            ambiguous |= 1 << side
          targets[side] = (-x, abs(y))
        elif -40 <= x <= 120 and abs(y) < 5:
          ambiguous |= 3
        # Decimetres, positive forward/left. Block adjacent lane within -50..+12 m, ±5.5 m;
        # keep near centerline (x >= -4 m, |y| < 0.5 m) blocking both sides, but skip same-lane trailing cars.
        if -500 <= x <= 120:
          if abs(y) < 5:
            if x >= -40:
              occupied |= 3
              near_blocked |= 3
          elif abs(y) <= 55:
            occupied |= 1 if y > 0 else 2
        if -800 <= x <= 120 and 5 <= abs(y) <= 55:
          side = int(y < 0)
          if x > -FAR_SAFE_MIN_GAP_DM:
            near_blocked |= 1 << side
          else:
            gap = -x
            if far_nearest[side] is None or gap < far_nearest[side]:
              far_nearest[side] = gap
            if vx_valid and vx_raw > 15:
              rel_vx = vx_raw * 0.1
              gap_m = gap * 0.1
              if rel_vx >= 6.0 or gap_m < 6.5 * rel_vx or gap_m - 3.0 * rel_vx < 25.0:
                far_vel_blocked |= 1 << side
    if used == 16 and max_sq < SATURATION_CLEAR_RADIUS_DM * SATURATION_CLEAR_RADIUS_DM:
      # Close-range saturated 16-slot scan can hide a 17th vehicle inside 50 m: block clearance.
      for track in self.opening:
        track.update(now, None)
      self.clear = [0, 0]
      for hist in self.far_hist:
        hist.clear()
      self.far_safe = [0, 0]
      self.stamp = now
      self.pending.clear()
      return
    corner_fresh = 0 < self.corner_stamp <= now <= self.corner_stamp + 100_000_000
    for s in (0, 1):
      bit = 1 << s
      healthy = corner_fresh and not self.bsd_standby and not (self.bsd | self.corner) & bit
      was_exiting = self.opening[s].confirmed() and self.opening[s].samples[-1][1] >= EXIT_CARRYOVER_MIN_GAP_DM
      valid = healthy and not (ambiguous & bit)
      self.opening[s].update(now, targets[s] if valid else None)
      if healthy and not (occupied & bit):
        self.clear[s] = 21 if was_exiting else min(21, self.clear[s] + 1)
      else:
        self.clear[s] = 0
      if not healthy or ((near_blocked | far_vel_blocked) & bit):
        self.far_hist[s].clear()
        self.far_safe[s] = 0
      elif far_nearest[s] is None:
        self.far_hist[s].clear()
        self.far_safe[s] = min(FAR_SAFE_MAX, self.far_safe[s] + 1)
      else:
        gap = far_nearest[s]
        hist = self.far_hist[s]
        if hist:
          prev_t, prev_g = hist[-1]
          if not (65_000_000 <= now - prev_t <= 135_000_000) or gap < prev_g - 15:
            hist.clear()
            self.far_safe[s] = 0
        hist.append((now, gap))
        if len(hist) >= FAR_SAFE_REQUIRED:
          old_t, old_g = hist[0]
          dt_s = (now - old_t) * 1e-9
          if dt_s >= 0.35:
            v_close = (old_g - gap) / 10.0 / dt_s
            gap_m = gap / 10.0
            safe = (
              (v_close <= 1.0 and gap_m >= FAR_SAFE_MIN_GAP_DM / 10.0)
              or (v_close <= 6.0 and gap_m >= FAR_SAFE_DISTANT_GAP_DM / 10.0
                  and gap_m >= 6.5 * v_close and gap_m - 3.0 * v_close >= 25.0)
            )
            self.far_safe[s] = min(FAR_SAFE_MAX, self.far_safe[s] + 1) if safe else 0
          else:
            self.far_safe[s] = 0
        else:
          self.far_safe[s] = 0
    self.stamp = now
    self.pending.clear()

  def _inputs_fresh(self, now):
    return (not self.pending and 0 < self.corner_stamp <= now <= self.corner_stamp + 100_000_000 and
            0 < self.stamp <= now <= self.stamp + 150_000_000 and
            0 < self.bsd_stamp <= now <= self.bsd_stamp + 100_000_000)

  def observation_time(self, now):
    """Time of the oldest input to the current complete observation, independent of clearance."""
    return min(self.stamp, self.corner_stamp, self.bsd_stamp) if self._inputs_fresh(now) else 0

  def left_diagnostic(self, now):
    """Read-only status, distinct from the directional permission mask."""
    if not self._inputs_fresh(now):
      return 1
    if self.corner & 1:
      return 2
    if self.bsd & 1:
      return 3
    if self.bsd_standby or (self.clear[0] != 21 and not self.opening[0].confirmed()):
      return 4
    return 6 if self.mask(now) & 1 else 5

  def mask(self, now):
    if not self._inputs_fresh(now) or self.bsd_standby:
      return 0
    return sum(1 << s for s in (0, 1) if self.clear[s] == 21 or self.opening[s].confirmed())

  def far_safe_mask(self, now):
    """Directional clearance for HDA-on 25 m display saturation using true ECAN range and closing rate."""
    if not self._inputs_fresh(now) or self.bsd_standby:
      return 0
    return sum(1 << s for s in (0, 1) if self.far_safe[s] >= FAR_SAFE_REQUIRED)
