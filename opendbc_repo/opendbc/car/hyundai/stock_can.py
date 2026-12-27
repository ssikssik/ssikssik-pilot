"""Read-only stock display and navigation observations, independent of control decisions."""
from struct import pack, unpack

from opendbc.can.parser import CANParser, MessageState
from opendbc.car import structs
from opendbc.car.hyundai.stock_display import StockDisplay
from opendbc.car.hyundai.values import CAR


_ICON_FIELDS = (
  ("FF_DETECT", "FF_DISTANCE", "FF_LATERAL"),
  ("FF_DETECT_ALT", "FF_DISTANCE_ALT", "FF_LATERAL_ALT"),
  ("LF_DETECT", "LF_DETECT_DISTANCE", "LF_DETECT_LATERAL"),
  ("RF_DETECT", "RF_DETECT_DISTANCE", "RF_DETECT_LATERAL"),
  ("LR_DETECT", "LR_DETECT_DISTANCE", "LR_DETECT_LATERAL"),
  ("RR_DETECT", "RR_DETECT_DISTANCE", "RR_DETECT_LATERAL"),
)
_KINDS = ("unknown", "car", "truck", "person", "bicycle", "motorcycle", "cone")
_HUD = ("LANELINE_LEFT", "LANELINE_RIGHT", "LANELINE_LEFT_POSITION", "LANELINE_RIGHT_POSITION",
        "LANELINE_CURVATURE", "LANELINE_CURVATURE_DIRECTION")
_BODY = {
  0x161: _HUD,
  0x162: tuple(name for fields in _ICON_FIELDS for name in fields),
  0x1B5: ("COUNTER", "LEFT_QUAL", "LEFT_POSITION", "LEFT_HEADING", "LEFT_CURVATURE",
          "RIGHT_QUAL", "RIGHT_POSITION", "RIGHT_HEADING", "RIGHT_CURVATURE"),
  0x412: ("DISPLAY_STOP_LAMP", "DISPLAY_STOP_LAMP_CONFIRM"),
  0x413: ("LEFT_LAMP", "LEFT_LAMP_ALT", "RIGHT_LAMP", "RIGHT_LAMP_ALT"),
  0x41C: ("LIGHT_LEVEL", "IS_DARK"),
}
_NAV = (0x4B9, 0x4BA, 0x4BE, 0x4BF, 0x4DC)
# The source uses a single-precision scale before multiplying and storing Float32.
_RADIUS_SCALE = unpack("f", pack("f", 3.8))[0]
_MAX_SAMPLES = 64


def _sample(ts, address, data, values):
  if len(data) != 8 or data == b"\xff" * 8 or data == bytes(8):
    return None

  # 0x4DC has no DBC entry. Keep the wire fallback for missing optional fields only.
  def field(name, shift, mask):
    if values is not None and name in values:
      return int(values[name])
    return (int.from_bytes(data, "little") >> shift) & mask

  row = {"receivedMonoTime": ts, "address": address}
  if address in (0x4B9, 0x4C1):
    header = field("BYTE_1", 0, 255) | (field("BYTE_2", 8, 255) << 8) | (field("BYTE_3", 16, 255) << 16)
    path, offset = (header >> 13) & 63, header & 8191
    row.update(routeState=header >> 22, roadForm=field("SEGMENT_FOW", 32, 15), laneCountRaw=field("SEGMENT_LANE_COUNT", 36, 15))
  elif address == 0x4BF:
    path, offset = field("STUB_PATH_INDEX", 13, 63), field("STUB_OFFSET", 0, 8191)
    lanes = field("STUB_LANE_FOW", 48, 255)
    angle = values.get("STUB_TURN_ANGLE") if values is not None else None
    row.update(branchType=field("STUB_BRANCH_TYPE", 24, 255), subPathFlags=field("STUB_SUB_PATH_FLAGS", 21, 7),
               roadAttr=field("STUB_ROAD_ATTR", 32, 255), roadForm=lanes & 15, laneCountRaw=lanes >> 4,
               turnAngleDeg=angle if angle is not None else int.from_bytes(data[5:6], "little", signed=True) * 1.40625)
  elif address == 0x4BE:
    path, offset = field("PROLONG_PATH_INDEX", 48, 63), field("PROLONG_OFFSET", 32, 8191)
    profile, value = field("PROLONG_PROFILE_TYPE", 54, 31), field("PROLONG_VALUE", 0, 0xffffffff)
    row.update(profileType=profile, profileValue=value, speedBump=profile == 16 and value == 6 and 1 <= offset <= 2500)
  else:
    path, offset = field("PROSHORT_PATH_INDEX", 13, 63), field("PROSHORT_OFFSET", 0, 8191)
    if (address, path) not in ((0x4BA, 8), (0x4DC, 9)) or field("PROSHORT_PROFILE_TYPE", 53, 31) != 1:
      return None
    span, code = 2 * field("PROSHORT_DISTANCE", 23, 1023), field("PROSHORT_VALUE_0", 33, 1023)
    radius = (code - 511) * _RADIUS_SCALE
    if offset > 2500 or not 10 <= span <= 500 or not 1 <= code <= 1022 or abs(radius) < 25:
      return None
    row.update(profileType=1, spanM=span, signedRadiusM=radius)

  if path == 63 or offset == 8191:
    return None
  return dict(row, pathIndex=path, offsetM=offset)


class StockCan:
  """Attach only to the matching vehicle's existing bus parsers. Never add required messages."""

  def __init__(self, pt: CANParser, cam: CANParser, alt: CANParser):
    body = pt if pt.bus == (cam.bus // 4) * 4 else alt
    self.display: StockDisplay | None = None
    self.latest = {}
    self.samples = []
    self.lane_counter = None
    self.lane_stamp = 0
    self.fallback = {}
    self.messages = {}
    self._sources = {}
    for address in _BODY:
      parser = cam if address in (0x161, 0x162) else body
      msg = parser.dbc.addr_to_msg.get(address)
      if msg is not None:
        self.messages[address] = msg
        self._sources[address] = parser.frame_observers
    self._observers = pt.frame_observers
    self._rejections = pt.frame_rejections
    self.enabled = False

  def configure(self, enabled: bool, surround: bool):
    """Detach optional consumers when off. Never change the parser's required IDs."""
    if self.enabled != enabled:
      if enabled:
        for address, observers in self._sources.items():
          observers[address] = self._observe_body
        for address in _NAV:
          self._observers[address] = self._observe_nav
      else:
        for address, observers in self._sources.items():
          observers.pop(address, None)
        for address in _NAV:
          self._observers.pop(address, None)
        self.latest.clear()
        self.samples.clear()
        self.fallback.clear()
        self.lane_counter, self.lane_stamp = None, 0
      self.enabled = enabled
    self.set_display_enabled(enabled and surround)

  def set_display_enabled(self, enabled: bool):
    # Alternate SEGMENT is private to the display and never a required CAN message.
    if enabled and self.display is None:
      self.display = StockDisplay()
      self._observers[0x4C1] = self._observe_nav
      # The shared ATC receiver already registers the alternate segment.
      # Its strict length checks may discard a frame before observation.
      for address in (*_NAV, 0x4C1):
        self._rejections[address] = self.display.invalidate
    elif not enabled and self.display is not None:
      for address in (*_NAV, 0x4C1):
        self._rejections.pop(address, None)
      self._observers.pop(0x4C1, None)
      self.display = None

  def _observe_nav(self, now, ts, address, data, values):
    if len(self.samples) >= _MAX_SAMPLES or not (ts > 0 and 0 <= now - ts <= 500_000_000):
      if self.display is not None:
        self.display.invalidate()
      return
    sample = _sample(ts, address, data, values)
    if self.display is not None and address != 0x4BE:
      if len(data) != 8 or (address == 0x4B9 and sample is None and data != b"\xff" * 8):
        self.display.invalidate()
      elif sample is not None:
        self.display.observe(sample, data)
    if sample is not None and address != 0x4C1:
      self.samples.append(sample)

  def _observe_body(self, now, ts, address, data, values):
    msg = self.messages[address]
    if len(data) != msg.size:
      return
    if values is None:
      # Optional messages and startup before dynamic registration. Keep validation
      # state private so these frames cannot change parser timeouts or CAN validity.
      state = self.fallback.get(address)
      if state is None:
        state = MessageState(address, msg.name, msg.size, list(msg.sigs.values()), ignore_alive=True)
        self.fallback[address] = state
      for history in state.all_vals:
        history.clear()
      if not state.parse(ts, data):
        return
      values = dict(zip(msg.sigs, state.vals, strict=True))
    else:
      self.fallback.pop(address, None)
    # vl is mutable and overwritten on the next frame, even within one batch.
    self.latest[address] = ts, {name: values[name] for name in _BODY[address] if name in values}

  def _fresh(self, address, now, lifetime):
    ts, values = self.latest.get(address, (0, None))
    return values if ts > 0 and 0 <= now - ts <= lifetime else None

  def publish(self, now: int, ret: structs.CarStateT):
    if self.samples:
      ret.stockNaviSamples = self.samples
      self.samples.clear()

    light = self._fresh(0x41C, now, 500_000_000)
    if light and 256 <= light.get("LIGHT_LEVEL", 0) < 1023:
      ret.stockAmbientLevel = int(light["LIGHT_LEVEL"])
      ret.stockAmbientDark = light.get("IS_DARK") == 1

    blink = self._fresh(0x413, now, 500_000_000)
    stop = self._fresh(0x412, now, 500_000_000)
    brake = stop.get("DISPLAY_STOP_LAMP") if stop is not None else None
    if stop is not None and brake != stop.get("DISPLAY_STOP_LAMP_CONFIRM"):
      brake = None
    if blink is not None or brake is not None:
      lamp = ret.init("rearLamps")
      lamp.available = True
      lamp.brake = brake == 1
      if blink is not None:
        lamp.leftTurn = blink.get("LEFT_LAMP") == 1 or blink.get("LEFT_LAMP_ALT") == 1
        lamp.rightTurn = blink.get("RIGHT_LAMP") == 1 or blink.get("RIGHT_LAMP_ALT") == 1

    geometry = self._fresh(0x1B5, now, 150_000_000)
    if geometry and "COUNTER" in geometry:
      self._geometry(now, ret, geometry)

    hud = self._fresh(0x161, now, 150_000_000)
    if hud and len(hud) == len(_HUD):
      lanes = ret.init("stockHudLanes")
      lanes.receivedMonoTime = self.latest[0x161][0]
      lanes.leftCode, lanes.rightCode = int(hud["LANELINE_LEFT"]), int(hud["LANELINE_RIGHT"])
      lanes.leftPositionRaw, lanes.rightPositionRaw = int(hud["LANELINE_LEFT_POSITION"]), int(hud["LANELINE_RIGHT_POSITION"])
      lanes.curvatureCode = int(hud["LANELINE_CURVATURE"])
      lanes.curvatureDirection = bool(hud["LANELINE_CURVATURE_DIRECTION"])

    icons = self._fresh(0x162, now, 100_000_000)
    if icons is not None:
      ts = self.latest[0x162][0]
      ret.stockDisplayIconMonoTime = ts
      ret.stockDisplayIconAgeMs = (now - ts) // 1_000_000
      rows = []
      for zone, (tag, dx, dy) in enumerate(_ICON_FIELDS):
        code = int(icons.get(tag, 0))
        if not 1 <= code <= (4 if zone == 1 else 14) or dx not in icons or dy not in icons:
          continue
        kind = "cone" if zone == 1 and code >= 3 else _KINDS[(code - 1) // 2]
        rows.append(dict(zone=zone, code=code, kind=kind, forwardDm=round(icons[dx] * 10), lateralDm=round(icons[dy] * 10)))
      if rows:
        ret.stockDisplayIcons = rows

  def _geometry(self, now, ret, values):
    ts = self.latest[0x1B5][0]
    if ts > self.lane_stamp and self.lane_counter != values["COUNTER"]:
      self.lane_counter = values["COUNTER"]
      self.lane_stamp = ts
    if not self.lane_stamp or not 0 <= now - self.lane_stamp <= 150_000_000:
      return
    g = ret.init("stockLaneGeometry")
    g.receivedMonoTime = self.lane_stamp
    for side, sign in (("left", -1), ("right", 1)):
      prefix = side.upper() + "_"
      quality = int(values.get(prefix + "QUAL", 0))
      pos = values.get(prefix + "POSITION", 0)
      setattr(g, side + "Quality", quality)
      if quality in (2, 3) and 0 < sign * pos < 511 * 0.0039625:
        setattr(g, side + "Valid", True)
        setattr(g, side + "PositionM", pos)
        heading = values.get(prefix + "HEADING")
        curve = values.get(prefix + "CURVATURE")
        if heading is not None and curve is not None and abs(heading) < 511 * 0.000976563 and abs(curve) < 32767e-6:
          setattr(g, side + "ShapeValid", True)
          setattr(g, side + "HeadingRad", heading)
          setattr(g, side + "CurvatureInvM", curve)


# Register only vehicles verified with this message format and bus layout.
# Other display protocols may provide a different receiver in this table.
DISPLAY_RECEIVERS = {CAR.KIA_K8_HEV_PE: StockCan}
