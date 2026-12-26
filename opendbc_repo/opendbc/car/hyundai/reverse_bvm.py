"""Reverse-only cluster view based on Joongyu's CanfdBvmReverse (36ba0e927).

Use a new opt-in key so a retired lab setting cannot activate the display.
"""
from opendbc.car import CanData, DT_CTRL, structs

SVM_STATUS = 0x400
IDLE = bytes(8)
VIEW = {1: bytes.fromhex("00 00 00 00 03 00 00 00"), 2: bytes.fromhex("00 00 00 00 06 00 00 00")}
PERIOD_NS = 200_000_000
FRESH_NS = 50_000_000
TICK_NS = round(DT_CTRL * 1e9)
REVERSE_CONFIRM_NS = 100_000_000


class ReverseBvm:
  def __init__(self, bus: int):
    self.bus = bus
    self.side = 0
    self.observers = None
    self.last_idle = 0
    self.pending = 0
    self.next_tx = 0
    self.reverse_since = None

  def configure(self, pt, side: int):
    # Observe only the supported E-CAN layout while enabled. A-CAN can use
    # the same ID for radar tracks. Do not add a required CAN message.
    observers = None
    if side in VIEW and self.bus % 4 == 0 and getattr(pt, "bus", None) == self.bus:
      observers = pt.frame_observers
      if observers.get(SVM_STATUS) not in (None, self.observe):
        observers = None
    if observers is not self.observers:
      if self.observers is not None and self.observers.get(SVM_STATUS) == self.observe:
        del self.observers[SVM_STATUS]
      self.observers = observers
      self.pending = self.last_idle = 0
      self.reverse_since = None
      if observers is not None:
        observers[SVM_STATUS] = self.observe
    self.side = side if observers is not None else 0

  def observe(self, batch_time, timestamp, address, data, values):
    # A stock view, malformed packet or a gap cancels any unsent request.
    # Require two idle packets at the observed 5 Hz cadence before responding.
    self.pending = 0
    if data != IDLE or not 0 <= batch_time - timestamp <= FRESH_NS:
      self.last_idle = 0
      return
    if self.last_idle and abs(timestamp - self.last_idle - PERIOD_NS) <= FRESH_NS:
      self.pending = timestamp
    self.last_idle = timestamp

  def request(self, car_state: structs.CarState, now_nanos: int) -> CanData | None:
    if (not self.side or not car_state.canValid or car_state.canTimeout
        or car_state.gearShifter != structs.CarState.GearShifter.reverse):
      self.reverse_since = None
      self.pending = 0
      return None
    if self.reverse_since is None:
      self.reverse_since = now_nanos
    if not self.pending:
      return None
    # Ignore brief R indications during a gear change.
    if now_nanos - self.reverse_since < REVERSE_CONFIRM_NS or not 0 <= now_nanos - self.pending <= FRESH_NS:
      self.pending = 0
      return None
    # Allow one control tick of scheduling jitter without accumulating drift.
    # One reply per new idle packet, 5 Hz on average, never a periodic off command.
    if now_nanos + TICK_NS < self.next_tx:
      return None
    self.pending = 0
    self.next_tx = max(now_nanos, self.next_tx) + PERIOD_NS
    return CanData(SVM_STATUS, VIEW[self.side], self.bus)
