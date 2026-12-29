"""EV4 receive path only. All CAN frames are synthetic and stay in memory."""
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from opendbc.can import CANPacker
from opendbc.car import gen_empty_fingerprint
from opendbc.car.hyundai import hyundaicanfd, interface, radar_interface
from opendbc.car.hyundai.rear_gap import ev4_rear_display_active, ev4_rear_targets
from opendbc.car.hyundai.values import CAR


def radar(monkeypatch, enabled=True):
  params = Mock()
  params.get_int.side_effect = lambda k: int(k in ("HyundaiCameraSCC", "CanfdHDA2") or (enabled and k == "EnableCornerRadar"))
  params.get_bool.return_value = False
  params.get.return_value = None
  for module in (hyundaicanfd, interface, radar_interface):
    monkeypatch.setattr(module, "Params", lambda: params)
  fp = gen_empty_fingerprint()
  fp[1] = dict.fromkeys(range(0x235, 0x249), 32)
  fp[2] = {0x1a0: 32, 0x1ba: 24, 0x110: 32, 0x1ea: 32}
  cp = interface.CarInterface.get_params(CAR.KIA_EV4, fp, [], False, False, False)
  return radar_interface.RadarInterface(cp)


def frame(address=0x235, obj_id=10, distance=12.0, quality=95):
  packer = CANPacker(radar_interface.CORNER_OBJECT_235_DBC)
  return packer.make_can_msg(f"CORNER_RADAR_235_OBJECTS_{address:x}", 1, {
    "OBJ_QUAL_LEVEL": quality, "OBJ_AGE": 21, "OBJ_OBJECT_ID": obj_id,
    "OBJ_REL_POS_X": distance, "OBJ_REL_POS_Y": 3.2, "OBJ_REL_VEL_X": -1.5, "OBJ_REL_VEL_Y": -0.5,
  })


def publish(r, ms, frames, early=()):
  for offset in (40, 30, 20, 10):
    assert r.update([1_000_000 * (ms - offset), early if offset == 40 else []]) is None
  result = r.update([1_000_000 * ms, frames])
  return [p for p in result.points if str(p.radarSource) == "corner235"]


def test_ev4_split_scan_missing_slot_and_handoff(monkeypatch):
  r = radar(monkeypatch)
  a, b = frame(), frame(0x248, 11, 24.0)
  first = publish(r, 100, [b], [a])
  assert len(first) == 2
  ids = {round(p.dRel): p.trackId for p in first}
  assert [p.trackId for p in publish(r, 150, [b])] == [ids[24]]
  assert [p.trackId for p in publish(r, 200, [frame(0x241, 11, 24.1)])] == [ids[24]]
  assert not publish(r, 250, [])
  assert publish(r, 300, [b])[0].trackId != ids[24]


def test_ev4_partial_scan_does_not_resurrect_old_target(monkeypatch):
  r = radar(monkeypatch)
  assert publish(r, 100, [frame()])
  empty_slots = [frame(addr, quality=0) for addr in range(0x236, 0x249)]
  assert not publish(r, 150, empty_slots)
  # One target appears in a split scan before another slot arrives.
  assert len(publish(r, 200, [frame(0x236, 11, 27)], [frame(), empty_slots[-1]])) == 2


def test_ev4_corrupt_or_replayed_slots_cannot_refresh_a_track(monkeypatch):
  r = radar(monkeypatch)
  addr, data, bus = frame()
  assert publish(r, 100, [frame()])
  assert not publish(r, 150, [(addr, data[:24], bus)])
  assert not publish(r, 200, [frame(quality=0)])
  assert publish(r, 250, [frame()])
  assert not publish(r, 250, [frame()])
  assert not publish(r, 150, [frame()])
  assert publish(r, 200, [frame()])


def test_ev4_delayed_batch_expires_independently(monkeypatch):
  r = radar(monkeypatch)
  for _ in range(4):
    assert r.update([100_000_000, []]) is None
  result = r.update([(110_000_000, [frame()]), (190_000_000, [frame(0x248, 11, 24.0)])])
  assert [round(p.dRel) for p in result.points if str(p.radarSource) == "corner235"] == [24]


def test_ev4_disabled_keeps_parser_off(monkeypatch):
  assert radar(monkeypatch, False).rcp_corner_objects is None


def test_ev4_corner_uses_8bit_track_id_independent_of_motion_state(monkeypatch):
  r = radar(monkeypatch)
  from opendbc.car.hyundai.hyundaicanfd import hkg_can_fd_checksum

  def raw_corner(addr, track_id, motion_state, dist):
    _, data, bus = frame(addr, obj_id=1, distance=dist)
    buf = bytearray(data)
    buf[5] = track_id
    buf[6] = (buf[6] & 0xF0) | (motion_state & 0x0F)
    buf[0:2] = hkg_can_fd_checksum(addr, None, buf).to_bytes(2, "little")
    return addr, bytes(buf), bus

  # Two simultaneous targets sharing upper nibble (0x91 vs 0x9E) must NOT collide.
  first = publish(r, 100, [raw_corner(0x235, 0x91, 1, 15.0), raw_corner(0x236, 0x9E, 1, 25.0)])
  assert len(first) == 2
  by_d = {round(p.dRel): p.trackId for p in first}
  assert by_d[15] != by_d[25]

  # Changing byte 6 motion_state (previously mixed into 44|7 OBJ_OBJECT_ID) must preserve trackId.
  second = publish(r, 150, [raw_corner(0x235, 0x91, 7, 15.2), raw_corner(0x236, 0x9E, 4, 25.2)])
  by_d2 = {round(p.dRel): p.trackId for p in second}
  assert by_d2[15] == by_d[15]
  assert by_d2[25] == by_d[25]

  # TRACK_ID 255 with positive quality is valid; TRACK_ID 0 is empty.
  third = publish(r, 200, [raw_corner(0x237, 255, 2, 18.0), raw_corner(0x238, 0, 2, 22.0)])
  assert [round(p.dRel) for p in third] == [18]


def rear_camera():
  return SimpleNamespace(bus_timeout=False, dat={0x1EA: bytes(32), 0x162: bytes(32)},
                         ts_nanos={name: {"COUNTER": 500_000_000} for name in ("ADRV_0x1ea", "CCNC_0x162")})


def rear_slot(distance, lateral):
  return {"LR_DETECT": 1, "LR_DETECT_DISTANCE": distance, "LR_DETECT_LATERAL": lateral,
          "RR_DETECT": 0, "RR_DETECT_DISTANCE": 0, "RR_DETECT_LATERAL": 3.0}


def test_ev4_nearest_target_keeps_its_own_lateral_and_oem_veto():
  ret = SimpleNamespace(leftBlindspot=False, rightBlindspot=True)
  ev4_rear_targets(rear_camera(), 500_000_000, rear_slot(22, 4), rear_slot(3, 1), ret)
  assert (ret.leftRearLongDist, ret.leftRearLatDist) == (3, 1)
  assert (ret.rightRearLongDist, ret.rightRearLatDist) == (0, 0)
  assert not ret.leftBlindspot and ret.rightBlindspot


@pytest.mark.parametrize("fault", ("timeout", "short", "old", "future"))
def test_ev4_lost_channel_never_supplies_frozen_distances(fault):
  camera = rear_camera()
  if fault == "timeout":
    camera.bus_timeout = True
  elif fault == "short":
    camera.dat[0x1EA] = bytes(24)
  else:
    camera.ts_nanos["ADRV_0x1ea"]["COUNTER"] += -150_000_001 if fault == "old" else 1
  ret = SimpleNamespace(leftBlindspot=False, rightBlindspot=False)
  ev4_rear_targets(camera, 500_000_000, rear_slot(2, 1), rear_slot(9, 3), ret)
  assert ret.leftRearLongDist == (0 if fault == "timeout" else 9)
  assert ret.leftBlindspot and ret.rightBlindspot


@pytest.mark.parametrize("status,distance", [(0, 3), (4, 9), (1, 0), (1, 25.5)])
def test_ev4_invalid_display_only_vetoes_affected_side(status, distance):
  ret = SimpleNamespace(leftBlindspot=False, rightBlindspot=False)
  ev4_rear_targets(rear_camera(), 500_000_000, dict(rear_slot(distance, 2), LR_DETECT=status), None, ret)
  assert (ret.leftRearLongDist, ret.leftRearLatDist) == (0, 0)
  assert ret.leftBlindspot and not ret.rightBlindspot


@pytest.mark.parametrize("hda,hda_age,adrv_age,hda_len,adrv_len,expected", [
  (0, 0, 0, 16, 32, False),
  (1, 0, 0, 16, 32, True),
  (2, 0, 0, 16, 32, True),
  (2, 150_000_001, 0, 16, 32, False),
  (2, 0, 150_000_001, 16, 32, False),
  (2, -1, 0, 16, 32, False),
  (2, 0, 0, 8, 32, False),
  (2, 0, 0, 16, 24, False),
])
def test_ev4_rear_display_active_requires_fresh_hda_and_adrv(hda, hda_age, adrv_age, hda_len, adrv_len, expected):
  now = 500_000_000
  camera = SimpleNamespace(
    bus_timeout=False,
    dat={0x1E0: bytes(hda_len), 0x1EA: bytes(adrv_len)},
    ts_nanos={
      "LFAHDA_CLUSTER": {"COUNTER": now - hda_age},
      "ADRV_0x1ea": {"COUNTER": now - adrv_age},
    },
  )
  assert ev4_rear_display_active(camera, now, {"HDA_CntrlModSta": hda}, rear_slot(0, 0)) is expected
  assert not ev4_rear_display_active(camera, now, None, rear_slot(0, 0))
  assert not ev4_rear_display_active(camera, now, {"HDA_CntrlModSta": hda}, None)
