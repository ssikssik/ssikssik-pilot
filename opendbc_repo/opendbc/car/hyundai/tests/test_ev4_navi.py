from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from opendbc.can import CANPacker
from opendbc.car import Bus, structs
from opendbc.car.hyundai import carstate, hyundaicanfd
from opendbc.car.hyundai.values import CAR, HyundaiFlags


@pytest.fixture(params=[False, True], ids=['hda1', 'hda2'])
def ev4(request, monkeypatch):
  params = Mock()
  params.get_int.return_value = 0
  params.get_bool.side_effect = lambda key: key in ('ControlsReady', 'VehicleNaviSectionAvgControl')
  params.get.return_value = '{0: {}, 1: {}, 2: {}}'
  monkeypatch.setattr(carstate, 'Params', lambda: params)
  monkeypatch.setattr(hyundaicanfd, 'Params', lambda: params)
  flags = HyundaiFlags.CANFD | HyundaiFlags.EV | HyundaiFlags.CANFD_CAMERA_SCC
  if request.param:
    flags |= HyundaiFlags.CANFD_HDA2
  cp = structs.CarParams(carFingerprint=CAR.KIA_EV4, flags=int(flags), safetyConfigs=[{}])
  state = carstate.CarState(cp)
  state.is_metric = True
  state.vehicleNaviCanControl = 1
  parsers = state.get_can_parsers(cp)
  for parser in parsers.values():
    parser.controls_ready = True
  return state, parsers, CANPacker('hyundai_canfd_generated')


def receive(state, parsers, time_s, frames=()):
  for parser in parsers.values():
    parser.update([int(time_s * 1e9), list(frames)])
  state.monitor_fingerprint(parsers, True)


def output(state, parser, speed=0.):
  ret = SimpleNamespace(speedLimit=speed, vEgo=0.)
  state._update_vehicle_navi_events(parser, ret, False)
  return ret


def test_ev4_camera_preview_preserves_current_road_limit(ev4):
  state, parsers, packer = ev4
  parser = parsers[Bus.pt]
  state.controls_ready_count = 122
  hda = packer.make_can_msg("CANFD_HDA_INFO_364", parser.bus, {"SPEED_LIMIT": 100, "MapSource": 1, "LinkClass": 1})
  preview = bytes.fromhex("000000000000000010010000c8e70814ffffffffffffffff")
  receive(state, parsers, 1., [hda, (0x93, preview, parser.bus)])
  ret = output(state, parser, 100.)
  assert ret.vehicleNaviRoadLimit == 100.
  assert ret.speedLimit == 80. and state.vehicleNaviCameraTarget == 1992.
  receive(state, parsers, 3.1)
  assert output(state, parser, 100.).vehicleNaviRoadLimit == 0.


def test_ev4_logged_camera_is_cached_before_fingerprint_registration(ev4):
  state, parsers, _ = ev4
  parser = parsers[Bus.pt]
  # EV4 0000030c/8, camera preview 60 km/h at 2000 m.
  receive(state, parsers, 1., [(0x93, bytes.fromhex('89090cffffffffffd1000000d0e70814ffffffffffffffff'), parser.bus)])
  state.controls_ready_count = 122
  receive(state, parsers, 1.2)
  assert state.navi_profile_4be is parser.vl[carstate.CANFD_NAVI_PROFILE_MSG]
  ret = output(state, parser)
  assert ret.vehicleNaviAvailable and ret.vehicleNaviActive
  assert ret.speedLimit == 60.
  assert state.vehicleNaviCameraTarget == 2000.


@pytest.mark.parametrize('mode,route,expected', [(0, 1, False), (1, 0, True), (2, 0, False), (2, 1, True), (3, 1, True)])
def test_ev4_bump_uses_existing_mode_and_route_admission(ev4, mode, route, expected):
  state, parsers, packer = ev4
  parser = parsers[Bus.pt]
  state.vehicleNaviCanControl = mode
  state.controls_ready_count = 122
  raw = (8 << 13) | (route << 22) | (3 << 24)
  frames = [
    packer.make_can_msg(carstate.CANFD_NAVI_SEGMENT_MSG, parser.bus,
                       {f'BYTE_{i+1}': (raw >> (8*i)) & 255 for i in range(8)}),
    packer.make_can_msg(carstate.CANFD_NAVI_PROFILE_MSG, parser.bus,
                       {'PROLONG_VALUE': 6, 'PROLONG_OFFSET': 150, 'PROLONG_PATH_INDEX': 8, 'PROLONG_PROFILE_TYPE': 16}),
  ]
  receive(state, parsers, 1., frames)
  ret = output(state, parser)
  assert ret.vehicleNaviActive == expected
  assert ret.speedBumpDistance == (150 if expected else 0)


@pytest.mark.parametrize('ending', ['surface', 'ramp', 'path_change', 'reset', 'stale_hda', 'turn_before_bump'])
def test_ev4_retains_route_bump_preview_until_a_confirmed_surface_approach(ev4, ending):
  state, parsers, packer = ev4
  parser = parsers[Bus.pt]
  bus = parser.bus
  state.controls_ready_count = 122

  def segment(path=8, road=1, route=1, offset=0):
    raw = offset | (path << 13) | (route << 22) | (road << 24)
    return packer.make_can_msg(carstate.CANFD_NAVI_SEGMENT_MSG, bus,
                                {f'BYTE_{i+1}': (raw >> (8*i)) & 255 for i in range(8)})

  receive(state, parsers, 1., [
    _hda_lc_frame(packer, bus, 100),
    segment(),
    packer.make_can_msg(carstate.CANFD_NAVI_PROFILE_MSG, bus,
                        {'PROLONG_VALUE': 6, 'PROLONG_OFFSET': 1993, 'PROLONG_PATH_INDEX': 8, 'PROLONG_PROFILE_TYPE': 16}),
  ])
  assert output(state, parser).speedBumpDistance == 0
  receive(state, parsers, 1.1, [packer.make_can_msg(carstate.CANFD_NAVI_PROFILE_MSG, bus,
                                 {'PROLONG_VALUE': 6, 'PROLONG_OFFSET': 1999,
                                  'PROLONG_PATH_INDEX': 9, 'PROLONG_PROFILE_TYPE': 16})])
  assert output(state, parser).speedBumpDistance == 0

  # Observing a future surface segment does not authorize a bump from the motorway.
  receive(state, parsers, 2., [segment(road=5, offset=1400), _hda_lc_frame(packer, bus, 100)])
  state.totalDistance = 1900.
  assert output(state, parser).speedBumpDistance == 0

  if ending == 'reset':
    receive(state, parsers, 3., [segment(route=2), _hda_lc_frame(packer, bus, 40, link_class=5)])
    assert output(state, parser).speedBumpDistance == 0
  frames = [segment(path=9 if ending == 'path_change' else 8, road=5)]
  if ending != 'stale_hda':
    frames.append(_hda_lc_frame(packer, bus, 40, link_class=2 if ending == 'ramp' else 5))
  if ending == 'turn_before_bump':
    frames.append(CANPacker(carstate.CANFD_NAVI_TBT_DBC).make_can_msg(carstate.CANFD_NAVI_TBT_MSG, bus,
                                    {'TBT_DISPLAY_TYPE': 0x43, 'TBT_DISTANCE_TURN_POINT': 10}))
  receive(state, parsers, 5., frames)
  ret = output(state, parser)
  if ending == 'turn_before_bump':
    assert ret.vehicleNaviTurnInfo == 2 and ret.vehicleNaviTurnDistance == 10
  assert ret.speedBumpDistance == (93. if ending == 'surface' else 0.)

  if ending == 'surface':
    # A restored candidate must disappear on a subsequent switch back to a ramp.
    receive(state, parsers, 6., [_hda_lc_frame(packer, bus, 40, link_class=2)])
    assert output(state, parser).speedBumpDistance == 0


def test_ev4_padding_does_not_refresh_route_or_keep_bump_after_timeout(ev4):
  state, parsers, packer = ev4
  parser = parsers[Bus.pt]
  state.vehicleNaviCanControl = 2
  state.controls_ready_count = 122
  raw = (8 << 13) | (1 << 22) | (3 << 24)
  receive(state, parsers, 1., [packer.make_can_msg(carstate.CANFD_NAVI_SEGMENT_MSG, parser.bus,
                             {f'BYTE_{i+1}': (raw >> (8*i)) & 255 for i in range(8)})])
  output(state, parser)
  state._add_vehicle_navi_event('bump', 0, 6, 100.)
  padding = (0x99, bytes.fromhex('502627ffffffffffffffffffffffffffffffffffffffffff'), parser.bus)
  receive(state, parsers, 1.1, [padding])
  assert output(state, parser).speedBumpDistance == 100.
  assert state.vehicleNaviSegmentTimestamp == 1_000_000_000
  receive(state, parsers, 3.1, [padding])
  assert output(state, parser).speedBumpDistance == 0.
  assert state.vehicleNaviRouteState == 0


def test_ev4_unvalidated_position_cannot_activate_section(ev4):
  state, parsers, _ = ev4
  parser = parsers[Bus.pt]
  state.controls_ready_count = 122
  # Real EV4 0x092 payload. The proposed legacy-position mapping decodes an
  # impossible 384 km/h average and would incorrectly establish a section cap.
  receive(state, parsers, 1., [(0x92, bytes.fromhex('24da2affffffffffd40c0070113dffff'), parser.bus)])
  assert not output(state, parser, 100.).vehicleNaviSectionActive


def test_ev4_logged_hda_marks_availability_without_profile(ev4):
  state, parsers, _ = ev4
  parser = parsers[Bus.pt]
  state.controls_ready_count = 122
  receive(state, parsers, 1., [(0x364, bytes.fromhex('a4517e0000000000416e9a0900000100'), parser.bus)])
  ret = output(state, parser)
  assert ret.vehicleNaviAvailable
  assert not ret.vehicleNaviActive
  assert state.hda_info_4a3['SPEED_LIMIT'] == 110
  assert state.hda_info_4a3['CountryCode'] == 410


def test_ev4_logged_bump_uses_profile_distance(ev4):
  state, parsers, _ = ev4
  parser = parsers[Bus.pt]
  state.controls_ready_count = 122
  receive(state, parsers, 1., [(0x93, bytes.fromhex('7b04ecffffffffff060000005de40804ffffffffffffffff'), parser.bus)])
  ret = output(state, parser)
  assert ret.vehicleNaviActive
  assert ret.speedBumpDistance == 1117.


def test_ev4_missing_optional_navigation_does_not_add_timeouts(ev4):
  state, parsers, packer = ev4
  parser = parsers[Bus.pt]
  for frame in range(1, 301):
    receive(state, parsers, frame * .02, [packer.make_can_msg('CRUISE_BUTTONS', parser.bus, {'COUNTER': frame % 16})])
  assert parser.can_valid
  assert not output(state, parser).vehicleNaviAvailable


# Logged EV4 frames, 0000033a--5e9dbab0d4 (2026-11-21 school-zone passes).
EV4_PROFILE_77 = bytes.fromhex('f00c8affffffffff7700000000e0080cffffffffffffffff')
EV4_PROFILE_D7 = bytes.fromhex('80d412ffffffffffd700000000e0080cffffffffffffffff')
EV4_STATUS = {  # (warning byte 10, limit byte 12) -> A-CAN 0x380/24B
  (0, 0): bytes.fromhex('a4d3a9000000200000000012001071000000000000000000'),
  (0, 30): bytes.fromhex('4ce6120000002000000000121e1071000000000000000000'),
  (0, 60): bytes.fromhex('5567f10000002000000000123c1071000000000000000000'),
  (1, 0): bytes.fromhex('2102d1000000200000000112001071000000000000000000'),
  (1, 30): bytes.fromhex('4d1ea40000002000000001121e1071000000000000000000'),
  # 00000320--5f1dce4517 (2026-11-18 motorway, three confirmed section-enforcement entries)
  (0, 100): bytes.fromhex('a6f177000000200000000012641071000000000000000000'),
  (0x10, 100): bytes.fromhex('3d8600000000200000001012641071000000000000000000'),
  (0x1b, 100): bytes.fromhex('6c392a000000200000001b12641071000000000000000000'),
  (0x10, 60): bytes.fromhex('b3257c0000002000000010123c1071000000000000000000'),
}


def school_output(state, parsers):
  ret = SimpleNamespace(speedLimit=0., vEgo=0.)
  state._update_vehicle_navi_events(parsers[Bus.pt], ret, False, parsers[Bus.alt])
  return ret


def school_receive(state, parsers, time_s, status=None, profile=None):
  frames = []
  if status is not None:
    frames.append((0x380, EV4_STATUS[status], parsers[Bus.alt].bus))
  if profile is not None:
    frames.append((0x93, profile, parsers[Bus.pt].bus))
  receive(state, parsers, time_s, frames)
  return school_output(state, parsers)


def school_zone_entered(ev4):
  state, parsers, _ = ev4
  state.vehicleNaviSchoolZoneControl = True
  state.controls_ready_count = 122
  # 0x380 shows 30 about 0.6 s before 0x77 (5/5 logged school-zone passes).
  school_receive(state, parsers, 1.0, status=(0, 30))
  assert state.navi_status_380 is parsers[Bus.alt].vl[carstate.CANFD_NAVI_STATUS_MSG]
  ret = school_receive(state, parsers, 1.6, status=(0, 30), profile=EV4_PROFILE_77)
  return state, parsers, ret


def test_ev4_school_zone_confirmed_by_acan_limit(ev4):
  state, parsers, ret = school_zone_entered(ev4)
  # 0x364 stays MapSource=1 on EV4; the A-CAN 30 confirms instead.
  assert ret.schoolZoneActive
  assert ret.speedLimit == 30
  assert state.vehicleNaviSchoolZoneUsesNaviStatus
  assert not state.vehicleNaviSchoolZoneUsesCameraStatus


@pytest.mark.parametrize('status', [None, (0, 0), (0, 60)])
def test_ev4_school_zone_needs_acan_30(ev4, status):
  state, parsers, _ = ev4
  state.vehicleNaviSchoolZoneControl = True
  state.controls_ready_count = 122
  school_receive(state, parsers, 1.0, status=status)
  ret = school_receive(state, parsers, 1.6, status=status, profile=EV4_PROFILE_77)
  assert not ret.schoolZoneActive
  assert not state.vehicleNaviSchoolZoneActive


def test_ev4_acan_30_alone_does_not_activate_school_zone(ev4):
  state, parsers, _ = ev4
  state.vehicleNaviSchoolZoneControl = True
  state.controls_ready_count = 122
  for t in (1.0, 1.5, 2.0):
    ret = school_receive(state, parsers, t, status=(0, 30))
  assert not ret.schoolZoneActive


def test_ev4_school_zone_holds_through_logged_gaps(ev4):
  state, parsers, _ = school_zone_entered(ev4)
  t = 1.6
  # Logged inside-zone gaps: 30 hidden ~4 s without warning, ~7.7 s while
  # the pedestrian warning (code 1) stays on.
  for status, duration in (((0, 0), 4.0), ((1, 30), 5.0), ((1, 0), 7.7), ((0, 30), 2.0)):
    end = t + duration
    while t < end:
      t = round(t + 0.5, 3)
      ret = school_receive(state, parsers, t, status=status)
      assert ret.schoolZoneActive, (status, t)


def test_ev4_school_zone_releases_after_sustained_loss(ev4):
  state, parsers, _ = school_zone_entered(ev4)
  # The release timer starts at the first frame showing limit 0 / no warning.
  lost_start = t = 2.1
  while t < lost_start + 7.5:
    assert school_receive(state, parsers, t, status=(0, 0)).schoolZoneActive, t
    t = round(t + 0.5, 3)
  t = round(lost_start + 8.0, 3)
  assert not school_receive(state, parsers, t, status=(0, 0)).schoolZoneActive
  assert not state.vehicleNaviSchoolZoneActive


def test_ev4_school_zone_releases_on_different_limit(ev4):
  state, parsers, _ = school_zone_entered(ev4)
  ret = school_receive(state, parsers, 2.0, status=(0, 60))
  assert not ret.schoolZoneActive


def test_ev4_school_zone_releases_when_acan_goes_stale(ev4):
  state, parsers, _ = school_zone_entered(ev4)
  ret = school_receive(state, parsers, 1.6 + 1.5)  # no 0x380 for 1.5 s
  assert not ret.schoolZoneActive


def test_ev4_school_zone_new_non_30_zone_profile_clears(ev4):
  state, parsers, _ = school_zone_entered(ev4)
  ret = school_receive(state, parsers, 2.0, status=(0, 60), profile=EV4_PROFILE_D7)
  assert not ret.schoolZoneActive


def test_ev4_school_zone_disabled_by_setting(ev4):
  state, parsers, _ = ev4
  state.vehicleNaviSchoolZoneControl = False
  state.controls_ready_count = 122
  school_receive(state, parsers, 1.0, status=(0, 30))
  ret = school_receive(state, parsers, 1.6, status=(0, 30), profile=EV4_PROFILE_77)
  assert not ret.schoolZoneActive


# 17:50:33 section entry: kind 7, offset 0, 100 km/h (0x157). The identical
# profile also arrives without a 0x380 section alert (17:28:40, not a section).
EV4_PROFILE_SECTION_100 = bytes.fromhex('e20b3affffffffff5701000000e0080cffffffffffffffff')


def section_entered(ev4):
  state, parsers, _ = ev4
  state.controls_ready_count = 122
  # 0x380 shows 0x10 at the section limit ~0.2-0.5 s before kind 7 (3/3 confirmed).
  school_receive(state, parsers, 1.0, status=(0x10, 100))
  ret = school_receive(state, parsers, 1.4, status=(0x10, 100), profile=EV4_PROFILE_SECTION_100)
  return state, parsers, ret


def test_ev4_section_confirmed_by_acan_alert(ev4):
  state, parsers, ret = section_entered(ev4)
  assert ret.vehicleNaviSectionActive
  assert ret.vehicleNaviSpeed == 100
  assert state.vehicleNaviSpeedZoneUsesNaviStatus


@pytest.mark.parametrize('status', [None, (0, 100), (0x10, 60), (0x1b, 100)])
def test_ev4_section_needs_alert_at_same_limit(ev4, status):
  state, parsers, _ = ev4
  state.controls_ready_count = 122
  school_receive(state, parsers, 1.0, status=status)
  ret = school_receive(state, parsers, 1.4, status=status, profile=EV4_PROFILE_SECTION_100)
  assert not ret.vehicleNaviSectionActive
  assert not state.vehicleNaviSpeedZoneActive


def test_ev4_section_alert_alone_does_not_activate(ev4):
  state, parsers, _ = ev4
  state.controls_ready_count = 122
  for t in (1.0, 1.5, 2.0):
    ret = school_receive(state, parsers, t, status=(0x10, 100))
  assert not ret.vehicleNaviSectionActive


def test_ev4_section_holds_while_limit_agrees(ev4):
  state, parsers, _ = section_entered(ev4)
  t = 1.4
  # The alert drops after ~5 s, a later 0x1B notice and an alert-less repeat
  # of the same profile must not end the section (17:50 pass).
  for status, duration, profile in (((0, 100), 10.0, None), ((0x1b, 100), 5.0, None),
                                    ((0, 100), 0.5, EV4_PROFILE_SECTION_100), ((0, 100), 60.0, None)):
    end = t + duration
    while t < end:
      t = round(t + 0.5, 3)
      ret = school_receive(state, parsers, t, status=status, profile=profile)
      profile = None
      assert ret.vehicleNaviSectionActive, (status, t)
      assert ret.vehicleNaviSpeed == 100


def test_ev4_section_releases_on_different_limit(ev4):
  state, parsers, _ = section_entered(ev4)
  ret = school_receive(state, parsers, 2.0, status=(0, 60))
  assert not ret.vehicleNaviSectionActive
  assert not state.vehicleNaviSpeedZoneActive


def test_ev4_section_releases_when_acan_goes_stale(ev4):
  state, parsers, _ = section_entered(ev4)
  ret = school_receive(state, parsers, 1.4 + 1.5)
  assert not ret.vehicleNaviSectionActive


def test_ev4_section_releases_after_sustained_blank_limit(ev4):
  state, parsers, _ = section_entered(ev4)
  lost_start = t = 2.0
  while t < lost_start + 7.5:
    assert school_receive(state, parsers, t, status=(0, 0)).vehicleNaviSectionActive, t
    t = round(t + 0.5, 3)
  assert not school_receive(state, parsers, round(lost_start + 8.0, 3), status=(0, 0)).vehicleNaviSectionActive


# 00000348--52a1230766 (2026-11-22). 0x094 announces the section once, with the
# start camera's 0x093 profile: 16:41:51 offset 1990 m, 397 x 20 m, 90 km/h;
# the driver confirmed the 16:43-16:51 section (7.9 km by odometer).
EV4_SECTION_094_7940 = bytes.fromhex('34a1c8ffffffffffc607f9c60000136e' + 'ff' * 16)
EV4_CURVE_094 = bytes.fromhex('7db8aaffffffffffce07f94f0460006a' + 'ff' * 16)  # type 1 curve slot
EV4_STATUS[(0, 90)] = bytes.fromhex('f210690000002000000000125a1071000000000000000000')


def section_094_receive(state, parsers, time_s, distance, status=(0, 90), proshort=None):
  state.totalDistance = distance
  frames = [(0x380, EV4_STATUS[status], parsers[Bus.alt].bus)] if status is not None else []
  if proshort is not None:
    frames.append((0x94, proshort, parsers[Bus.pt].bus))
  receive(state, parsers, time_s, frames)
  return school_output(state, parsers)


def section_094_announced(ev4):
  state, parsers, _ = ev4
  state.controls_ready_count = 122
  ret = section_094_receive(state, parsers, 1.0, 1000., proshort=EV4_SECTION_094_7940)
  assert state.navi_proshort_094 is parsers[Bus.pt].vl[carstate.CANFD_NAVI_PROSHORT_MSG]
  return state, parsers, ret


def test_ev4_094_decodes_logged_section():
  values = {'PROSHORT_OFFSET': 1990, 'PROSHORT_PATH_INDEX': 8, 'PROSHORT_DISTANCE': 397,
            'PROSHORT_VALUE_0': 0, 'PROSHORT_VALUE_1': 608, 'PROSHORT_PROFILE_TYPE': 16}
  assert carstate.CarState._decode_ev4_navi_section(values) == (1990, 7940, 90, 8)
  assert carstate.CarState._decode_ev4_navi_section({**values, 'PROSHORT_VALUE_1': 544})[2] == 80


@pytest.mark.parametrize('change', [{'PROSHORT_PROFILE_TYPE': 1}, {'PROSHORT_VALUE_0': 2},
                                    {'PROSHORT_VALUE_1': 10}, {'PROSHORT_VALUE_1': 0x80},
                                    {'PROSHORT_DISTANCE': 0}, {'PROSHORT_OFFSET': 0}])
def test_ev4_094_rejects_non_section_profiles(change):
  values = {'PROSHORT_OFFSET': 1990, 'PROSHORT_PATH_INDEX': 8, 'PROSHORT_DISTANCE': 397,
            'PROSHORT_VALUE_0': 0, 'PROSHORT_VALUE_1': 608, 'PROSHORT_PROFILE_TYPE': 16}
  assert carstate.CarState._decode_ev4_navi_section({**values, **change}) is None


def test_ev4_094_section_spans_start_to_end(ev4):
  state, parsers, ret = section_094_announced(ev4)
  assert not ret.vehicleNaviSectionActive  # start camera is still 1990 m ahead
  t = 1.0
  for distance, inside in ((2989., False), (2990., True), (6000., True), (10929., True), (10930., False)):
    t = round(t + 0.5, 3)
    ret = section_094_receive(state, parsers, t, distance)
    assert ret.vehicleNaviSectionActive == inside, distance
    if inside:
      assert ret.vehicleNaviSpeed == 90
  assert state.ev4Section is None


def test_ev4_094_curve_slot_is_not_a_section(ev4):
  state, parsers, _ = ev4
  state.controls_ready_count = 122
  section_094_receive(state, parsers, 1.0, 1000., proshort=EV4_CURVE_094)
  assert state.ev4Section is None
  assert not section_094_receive(state, parsers, 1.5, 3000.).vehicleNaviSectionActive


def test_ev4_094_section_kept_through_different_approach_limit(ev4):
  state, parsers, _ = ev4
  state.controls_ready_count = 122
  # 16:11:03 / 16:57:59 / 17:31:58: announced while still on a 40/90/70 road.
  section_094_receive(state, parsers, 1.0, 1000., status=(0, 60), proshort=EV4_SECTION_094_7940)
  t = 1.0
  for _ in range(20):
    t = round(t + 0.5, 3)
    assert not section_094_receive(state, parsers, t, 2000., status=(0, 60)).vehicleNaviSectionActive
  assert state.ev4Section is not None
  assert section_094_receive(state, parsers, t + 0.5, 3000.).vehicleNaviSectionActive


def test_ev4_094_section_survives_blank_and_brief_other_limit(ev4):
  state, parsers, _ = section_094_announced(ev4)
  # Inside: 0x380 blanks its limit, and a ramp limit flickers for <3 s
  # (suspended meanwhile, never capped at the wrong road's limit).
  t, distance = 1.0, 3000.
  for status in [(0, 0)] * 10 + [(0, 60)] * 5 + [(0, 90)] * 2:
    t = round(t + 0.5, 3)
    distance += 10.
    ret = section_094_receive(state, parsers, t, distance, status=status)
    assert ret.vehicleNaviSectionActive == (status != (0, 60)), (t, status)
  assert state.ev4Section is not None


def test_ev4_094_section_drops_when_leaving_the_road(ev4):
  state, parsers, _ = section_094_announced(ev4)
  # 16:15:17: the driver took a 60 km/h exit; the start point is then reached
  # on that other road, which suspends and then drops the section.
  t = 1.0
  for _ in range(6):  # first 60 past the start at 1.5 s; still held at 4.0 s
    t = round(t + 0.5, 3)
    assert not section_094_receive(state, parsers, t, 3000., status=(0, 60)).vehicleNaviSectionActive
  assert state.ev4Section is not None
  section_094_receive(state, parsers, 4.5, 3000., status=(0, 60))
  assert state.ev4Section is None
  assert not section_094_receive(state, parsers, 5.0, 4000.).vehicleNaviSectionActive


def test_ev4_094_section_needs_navi_can_control(ev4):
  state, parsers, _ = section_094_announced(ev4)
  state.vehicleNaviCanControl = 0
  assert not section_094_receive(state, parsers, 1.5, 3000.).vehicleNaviSectionActive


def test_ev4_094_section_cleared_by_route_reset(ev4):
  state, parsers, _ = section_094_announced(ev4)
  state._clear_vehicle_navi_events()
  assert not section_094_receive(state, parsers, 1.5, 3000.).vehicleNaviSectionActive


# Real logged EV4 bus 0 0x363 frames (16B):
# - avg=0 during Route 348 S2 (POS_OFFSET=12, POS_RANGE_AVG_SPEED=0)
# - avg=510 (0x1FE) cold-boot invalid from 0000031f--0
EV4_POS_363_ZERO = bytes.fromhex('10f88600000000000c0009403092d004')
EV4_POS_363_BOOT_510 = bytes.fromhex('32b20000000000000000c03f00000000')
# EV9 0x4B4 active payload (0c00454b3092d08c, POS_RANGE_AVG_SPEED=90) in CANFD 0x363 wrapper
EV4_POS_363_AVG_90 = bytes.fromhex('00000000000000000c00454b3092d08c')
# Real EV4 bus 0 0x093 frames:
# - end90: Route 348 seg 49 t=3279.81, kind=0 90 km/h @ 1998 m (section end camera)
# - slot1: Route 348 seg 53 t=3523.60, slot 0 = ff*8, slot 1 = kind=2 40 km/h @ 840 m
EV4_PROFILE_093_END90 = bytes.fromhex('e61a72ffffffffff30010000cee7080cffffffffffffffff')
EV4_PROFILE_093_SLOT1_ONLY = bytes.fromhex('62c676ffffffffffffffffffffffffff9200000048e30904')


def _hda_frame(packer, bus, limit_kph, map_source=1):
  return packer.make_can_msg(carstate.CANFD_HDA_INFO_MSG, bus, {
    'LinkClass': 1,
    'SPEED_LIMIT': limit_kph,
    'CountryCode': 410,
    'MapSource': map_source,
  })


def _pos_363_receive(state, parsers, time_s, distance, frame_363, *, speed=90., status=None):
  state.totalDistance = distance
  frames = [(0x363, frame_363, parsers[Bus.pt].bus)] if frame_363 is not None else []
  if status is not None:
    frames.append((0x380, EV4_STATUS[status], parsers[Bus.alt].bus))
  receive(state, parsers, time_s, frames)
  ret = SimpleNamespace(speedLimit=speed, vEgo=20.)
  state._update_vehicle_navi_events(parsers[Bus.pt], ret, False, parsers[Bus.alt])
  return ret


def test_ev4_363_position_dbc_ignores_zero_and_boot_invalid_and_keeps_094_and_380(ev4):
  state, parsers, _ = ev4
  state.controls_ready_count = 122
  parser = parsers[Bus.pt]

  ret = _pos_363_receive(state, parsers, 1.0, 100., EV4_POS_363_ZERO)
  assert state.navi_position_4b4 is parser.vl[carstate.CANFD_NAVI_POSITION_MSG]
  assert state.navi_position_4b4['POS_OFFSET'] == 12
  assert state.navi_position_4b4['POS_RANGE_AVG_SPEED'] == 0
  assert not ret.vehicleNaviSectionActive

  ret = _pos_363_receive(state, parsers, 1.2, 105., EV4_POS_363_BOOT_510)
  assert state.navi_position_4b4['POS_RANGE_AVG_SPEED'] == 510
  assert not ret.vehicleNaviSectionActive

  # Streaming avg=0 on 0x363 must never clear an active 0x094 section.
  section_094_receive(state, parsers, 1.5, 1000., proshort=EV4_SECTION_094_7940)
  ret = _pos_363_receive(state, parsers, 2.0, 3500., EV4_POS_363_ZERO, speed=0., status=(0, 90))
  assert ret.vehicleNaviSectionActive
  assert ret.vehicleNaviSpeed == 90
  assert state.ev4Section is not None

  # Nor may avg=0 clear an active A-CAN 0x380 kind-7 section.
  state.ev4Section = None
  school_receive(state, parsers, 2.2, status=(0x10, 100))
  school_receive(state, parsers, 2.6, status=(0x10, 100), profile=EV4_PROFILE_SECTION_100)
  ret = _pos_363_receive(state, parsers, 3.0, 3520., EV4_POS_363_ZERO, speed=0., status=(0, 100))
  assert ret.vehicleNaviSectionActive
  assert ret.vehicleNaviSpeed == 100


def test_ev4_363_range_average_activates_overrides_and_releases(ev4, monkeypatch):
  state, parsers, _ = ev4
  state.controls_ready_count = 122

  # Active 0x094 section takes backseat when 0x363 provides authoritative range average,
  # and both release cleanly when 0x363 drops back to 0 near section end.
  section_094_receive(state, parsers, 1.0, 1000., proshort=EV4_SECTION_094_7940)
  assert _pos_363_receive(state, parsers, 1.5, 3000., EV4_POS_363_ZERO, speed=0., status=(0, 90)).vehicleNaviSectionActive

  ret = _pos_363_receive(state, parsers, 2.0, 3050., EV4_POS_363_AVG_90, speed=90.)
  assert ret.vehicleNaviSectionActive
  assert ret.vehicleNaviSpeed == 90
  assert state.vehicleNaviSpeedZoneUsesPosition

  ret = _pos_363_receive(state, parsers, 2.5, 10880., EV4_POS_363_ZERO, speed=90.)
  assert not ret.vehicleNaviSectionActive
  assert not state.vehicleNaviSpeedZoneUsesPosition
  assert state.ev4Section is None

  # 0x363 timeout releases the position-latched section.
  ret = _pos_363_receive(state, parsers, 3.0, 12000., EV4_POS_363_AVG_90, speed=90.)
  assert ret.vehicleNaviSectionActive
  assert _pos_363_receive(state, parsers, 3.8, 12020., None, speed=90.).vehicleNaviSectionActive
  assert not _pos_363_receive(state, parsers, 4.1, 12030., None, speed=90.).vehicleNaviSectionActive

  # PV5 (canfd_wrapped_navi) also registers CANFD_NAVI_POSITION_363 and honors avg > 0.
  params = Mock()
  params.get_int.return_value = 0
  params.get_bool.side_effect = lambda key: key in ('ControlsReady', 'VehicleNaviSectionAvgControl')
  params.get.return_value = '{0: {}, 1: {}, 2: {}}'
  monkeypatch.setattr(carstate, 'Params', lambda: params)
  monkeypatch.setattr(hyundaicanfd, 'Params', lambda: params)
  pv5_cp = structs.CarParams(carFingerprint=CAR.KIA_PV5,
                             flags=int(HyundaiFlags.CANFD | HyundaiFlags.EV | HyundaiFlags.CANFD_CAMERA_SCC),
                             safetyConfigs=[{}])
  pv5_state = carstate.CarState(pv5_cp)
  pv5_state.is_metric = True
  pv5_state.vehicleNaviCanControl = 1
  pv5_parsers = pv5_state.get_can_parsers(pv5_cp)
  for p in pv5_parsers.values():
    p.controls_ready = True
  pv5_state.controls_ready_count = 122
  assert _pos_363_receive(pv5_state, pv5_parsers, 1.0, 100., EV4_POS_363_AVG_90, speed=90.).vehicleNaviSectionActive
  assert not _pos_363_receive(pv5_state, pv5_parsers, 1.5, 120., EV4_POS_363_ZERO, speed=90.).vehicleNaviSectionActive


def test_ev4_093_end_camera_snap_and_filters(ev4):
  state, parsers, packer = ev4
  state.controls_ready_count = 122
  bus = parsers[Bus.pt].bus

  section_094_receive(state, parsers, 1.0, 1000., proshort=EV4_SECTION_094_7940)
  assert state.ev4Section['end'] == 10930.

  # Mid-section 90 km/h kind=3 mobile camera near end, wrong-speed kind=0, and far kind=0 must NOT snap.
  state.totalDistance = 10000.
  ignored_frames = [
    packer.make_can_msg(carstate.CANFD_NAVI_PROFILE_MSG, bus,
                        {'PROLONG_VALUE': 0x133, 'PROLONG_OFFSET': 880, 'PROLONG_CYCLIC_COUNTER': 1, 'PROLONG_PROFILE_TYPE': 16}),
    packer.make_can_msg(carstate.CANFD_NAVI_PROFILE_MSG, bus,
                        {'PROLONG_VALUE': 0x110, 'PROLONG_OFFSET': 890, 'PROLONG_CYCLIC_COUNTER': 2, 'PROLONG_PROFILE_TYPE': 16}),
    packer.make_can_msg(carstate.CANFD_NAVI_PROFILE_MSG, bus,
                        {'PROLONG_VALUE': 0x130, 'PROLONG_OFFSET': 400, 'PROLONG_CYCLIC_COUNTER': 3, 'PROLONG_PROFILE_TYPE': 16}),
  ]
  for i, frame in enumerate(ignored_frames):
    receive(state, parsers, 2.0 + i * 0.2, [frame])
    school_output(state, parsers)
  assert state.ev4Section['end'] == 10930.
  assert not state.ev4Section['end_snapped']

  # Too close to start (<= start + 500 m) cannot snap either.
  state.totalDistance = 3000.
  receive(state, parsers, 3.0, [packer.make_can_msg(carstate.CANFD_NAVI_PROFILE_MSG, bus, {
    'PROLONG_VALUE': 0x130, 'PROLONG_OFFSET': 400, 'PROLONG_CYCLIC_COUNTER': 0, 'PROLONG_PROFILE_TYPE': 16})])
  school_output(state, parsers)
  assert state.ev4Section['end'] == 10930.

  # Real logged 0x093 kind=0 90 km/h @ 1998 m from d=8880 -> target=10878 (52 m before 10930).
  state.totalDistance = 8880.
  receive(state, parsers, 4.0, [(0x93, EV4_PROFILE_093_END90, bus)])
  school_output(state, parsers)
  assert state.ev4Section['end'] == 10878.
  assert state.ev4Section['end_snapped']
  assert section_094_receive(state, parsers, 4.5, 10877.).vehicleNaviSectionActive
  assert not section_094_receive(state, parsers, 5.0, 10878.).vehicleNaviSectionActive


def test_ev4_364_mapsource_falling_syncs_start_and_end(ev4):
  state, parsers, packer = ev4
  state.controls_ready_count = 122
  bus = parsers[Bus.pt].bus

  section_094_receive(state, parsers, 1.0, 1000., proshort=EV4_SECTION_094_7940)  # start=2990, end=10930

  # Start approach: MapSource=2 at 2960, drops 2->1 at 2975 (15 m before 2990).
  state.totalDistance = 2960.
  receive(state, parsers, 1.5, [_hda_frame(packer, bus, 90, map_source=2)])
  assert not state._update_vehicle_navi_events(parsers[Bus.pt], SimpleNamespace(speedLimit=90., vEgo=20.), True, parsers[Bus.alt])
  state.totalDistance = 2975.
  receive(state, parsers, 2.0, [_hda_frame(packer, bus, 90, map_source=1)])
  ret = SimpleNamespace(speedLimit=90., vEgo=20.)
  state._update_vehicle_navi_events(parsers[Bus.pt], ret, False, parsers[Bus.alt])
  assert state.ev4Section['start'] == 2975.
  assert state.ev4Section['end'] == 10915.
  assert state.ev4Section['entered']
  assert ret.vehicleNaviSectionActive

  # Mid-section MapSource 2->1 at d=5000 must NOT end the section.
  state.totalDistance = 4900.
  receive(state, parsers, 2.5, [_hda_frame(packer, bus, 90, map_source=2)])
  state._update_vehicle_navi_events(parsers[Bus.pt], SimpleNamespace(speedLimit=90., vEgo=20.), True, parsers[Bus.alt])
  state.totalDistance = 5000.
  receive(state, parsers, 3.0, [_hda_frame(packer, bus, 90, map_source=1)])
  ret = SimpleNamespace(speedLimit=90., vEgo=20.)
  state._update_vehicle_navi_events(parsers[Bus.pt], ret, False, parsers[Bus.alt])
  assert ret.vehicleNaviSectionActive
  assert state.ev4Section is not None

  # End camera MapSource 2->1 at d=10865 (50 m before 10915) finishes immediately.
  state.totalDistance = 10700.
  receive(state, parsers, 3.5, [_hda_frame(packer, bus, 90, map_source=2)])
  state._update_vehicle_navi_events(parsers[Bus.pt], SimpleNamespace(speedLimit=90., vEgo=20.), True, parsers[Bus.alt])
  state.totalDistance = 10865.
  receive(state, parsers, 4.0, [_hda_frame(packer, bus, 90, map_source=1)])
  ret = SimpleNamespace(speedLimit=90., vEgo=20.)
  state._update_vehicle_navi_events(parsers[Bus.pt], ret, False, parsers[Bus.alt])
  assert not ret.vehicleNaviSectionActive
  assert state.ev4Section is None


def test_ev4_093_slot1_decodes_logged_frame_and_queues_camera(ev4):
  state, parsers, packer = ev4
  state.controls_ready_count = 122
  bus = parsers[Bus.pt].bus

  # Logged EV4_PROFILE_093_SLOT1_ONLY has path_index=9 (off-path branch camera): decoded, then filtered out.
  decoded_slot1 = carstate.CarState._decode_canfd_profile_slot1(EV4_PROFILE_093_SLOT1_ONLY)
  assert decoded_slot1 is not None and decoded_slot1['PROLONG_PATH_INDEX'] == 9
  state.totalDistance = 200.
  receive(state, parsers, 1.0, [(0x93, EV4_PROFILE_093_SLOT1_ONLY, bus)])
  school_output(state, parsers)
  assert state.vehicleNaviEvents == []

  # Mainline path_index=8 camera in slot 1 IS queued cleanly.
  slot1_mainline = bytes.fromhex('62c676ffffffffffffffffffffffffff9200000048e30804')
  receive(state, parsers, 1.5, [(0x93, slot1_mainline, bus)])
  school_output(state, parsers)
  assert len(state.vehicleNaviEvents) == 1
  assert state.vehicleNaviEvents[0] == {'type': 'camera', 'speed': 40, 'kind': 2, 'target': 1040.0}

  # Zero-padded slot 1 (from CANPacker single-slot msg) is ignored cleanly.
  state.vehicleNaviEvents.clear()
  receive(state, parsers, 2.0, [packer.make_can_msg(carstate.CANFD_NAVI_PROFILE_MSG, bus, {
    'PROLONG_VALUE': 0xffffffff, 'PROLONG_OFFSET': 8191, 'PROLONG_PROFILE_TYPE': 31})])
  school_output(state, parsers)
  assert state.vehicleNaviEvents == []


def test_ev4_094_queues_back_to_back_next_section(ev4):
  state, parsers, packer = ev4
  state.controls_ready_count = 122
  bus = parsers[Bus.pt].bus

  section_094_receive(state, parsers, 1.0, 1000., proshort=EV4_SECTION_094_7940)  # A: 2990..10930, 90 kph
  assert section_094_receive(state, parsers, 1.5, 3000.).vehicleNaviSectionActive

  # Approaching A's end at d=9000, announce B starting at 9000 + 1990 = 10990 (80 kph, 6520 m).
  next_094 = packer.make_can_msg(carstate.CANFD_NAVI_PROSHORT_MSG, bus, {
    'PROSHORT_OFFSET': 1990, 'PROSHORT_PATH_INDEX': 8, 'PROSHORT_DISTANCE': 326,
    'PROSHORT_VALUE_0': 0, 'PROSHORT_VALUE_1': 17 << 5, 'PROSHORT_PROFILE_TYPE': 16})[1]
  ret = section_094_receive(state, parsers, 2.0, 9000., proshort=next_094)
  assert ret.vehicleNaviSectionActive and ret.vehicleNaviSpeed == 90
  assert state.ev4NextSection is not None and state.ev4NextSection['speed'] == 80

  # Exiting A promotes B without activating early before 10990.
  ret = section_094_receive(state, parsers, 2.5, 10930.)
  assert not ret.vehicleNaviSectionActive
  assert state.ev4Section is not None and state.ev4Section['speed'] == 80
  assert state.ev4NextSection is None

  # Entering B at 10990 activates 80 kph cap.
  ret = section_094_receive(state, parsers, 3.0, 10990., status=(0, 0))
  assert ret.vehicleNaviSectionActive and ret.vehicleNaviSpeed == 80


def test_ev4_364_limit_mismatch_fallback_drops_section_when_380_blank(ev4):
  state, parsers, packer = ev4
  state.controls_ready_count = 122
  bus = parsers[Bus.pt].bus

  section_094_receive(state, parsers, 1.0, 1000., proshort=EV4_SECTION_094_7940)
  assert section_094_receive(state, parsers, 1.5, 3000., status=(0, 90)).vehicleNaviSectionActive

  # 0x380 blanks limit to 0 on exit ramp, while fresh 0x364 switches SPEED_LIMIT to 60.
  state.totalDistance = 3100.
  t = 2.0
  for step in range(6):
    t = round(2.0 + step * 0.5, 2)
    receive(state, parsers, t, [(0x380, EV4_STATUS[(0, 0)], parsers[Bus.alt].bus), _hda_frame(packer, bus, 60)])
    assert not school_output(state, parsers).vehicleNaviSectionActive
  assert state.ev4Section is not None  # < 3 s elapsed (2.0..4.5 = 2.5 s)

  receive(state, parsers, 5.0, [(0x380, EV4_STATUS[(0, 0)], parsers[Bus.alt].bus), _hda_frame(packer, bus, 60)])
  assert not school_output(state, parsers).vehicleNaviSectionActive
  assert state.ev4Section is None


def test_ev4_363_zero_does_not_latch_unconfirmed_kind7(ev4):
  state, parsers, _ = ev4
  state.controls_ready_count = 122

  _pos_363_receive(state, parsers, 1.0, 100., EV4_POS_363_ZERO, speed=100.)
  for time_s, cam_active in ((1.4, False), (1.8, True)):
    receive(state, parsers, time_s, [(0x93, EV4_PROFILE_SECTION_100, parsers[Bus.pt].bus),
                                     (0x363, EV4_POS_363_ZERO, parsers[Bus.pt].bus)])
    ret = SimpleNamespace(speedLimit=100. if cam_active else 0., vEgo=20.)
    state._update_vehicle_navi_events(parsers[Bus.pt], ret, cam_active, parsers[Bus.alt])
    assert not ret.vehicleNaviSectionActive
    assert not state.vehicleNaviSpeedZoneActive


def test_ev4_route_reset_keeps_entered_section_but_clears_unentered_and_next(ev4):
  state, parsers, packer = ev4
  state.controls_ready_count = 122
  bus = parsers[Bus.pt].bus
  reset_raw = (2 << 22) | (1 << 24)
  reset_msg = lambda: packer.make_can_msg(
    carstate.CANFD_NAVI_SEGMENT_MSG, bus, {f'BYTE_{i + 1}': (reset_raw >> (8 * i)) & 255 for i in range(8)})

  # Before entry, CalculatedRoute == 2 still clears the pending announcement.
  section_094_receive(state, parsers, 1.0, 1000., proshort=EV4_SECTION_094_7940)
  assert state.ev4Section is not None and not state.ev4Section['entered']
  receive(state, parsers, 1.2, [reset_msg()])
  assert not school_output(state, parsers).vehicleNaviSectionActive
  assert state.ev4Section is None

  # Once entered (e.g., tunnel GPS re-anchor), CalculatedRoute == 2 preserves ev4Section
  # while still dropping any queued ev4NextSection.
  section_094_receive(state, parsers, 2.0, 1000., proshort=EV4_SECTION_094_7940)
  assert section_094_receive(state, parsers, 2.5, 3000.).vehicleNaviSectionActive
  next_094 = packer.make_can_msg(carstate.CANFD_NAVI_PROSHORT_MSG, bus, {
    'PROSHORT_OFFSET': 1990, 'PROSHORT_PATH_INDEX': 8, 'PROSHORT_DISTANCE': 326,
    'PROSHORT_VALUE_0': 0, 'PROSHORT_VALUE_1': 17 << 5, 'PROSHORT_PROFILE_TYPE': 16})[1]
  assert section_094_receive(state, parsers, 3.0, 9000., proshort=next_094).vehicleNaviSectionActive
  assert state.ev4NextSection is not None

  state.totalDistance = 9050.
  receive(state, parsers, 3.5, [reset_msg(), (0x380, EV4_STATUS[(0, 90)], parsers[Bus.alt].bus)])
  ret = school_output(state, parsers)
  assert ret.vehicleNaviSectionActive
  assert ret.vehicleNaviSpeed == 90
  assert state.ev4Section is not None and state.ev4Section['entered']
  assert state.ev4NextSection is None


def test_ev4_section_end_clears_matching_380_kind7_zone(ev4):
  state, parsers, packer = ev4
  state.controls_ready_count = 122
  bus = parsers[Bus.pt].bus

  sec_100 = packer.make_can_msg(carstate.CANFD_NAVI_PROSHORT_MSG, bus, {
    'PROSHORT_OFFSET': 1990, 'PROSHORT_PATH_INDEX': 8, 'PROSHORT_DISTANCE': 397,
    'PROSHORT_VALUE_0': 0, 'PROSHORT_VALUE_1': 21 << 5, 'PROSHORT_PROFILE_TYPE': 16})[1]
  section_094_receive(state, parsers, 1.0, 1000., status=(0, 100), proshort=sec_100)  # 2990..10930
  assert section_094_receive(state, parsers, 1.5, 3000., status=(0, 100)).vehicleNaviSectionActive

  # Late-section repeat of 0x380 0x10 + 0x093 kind=7 at the same 100 km/h limit.
  state.totalDistance = 10500.
  receive(state, parsers, 2.0, [(0x380, EV4_STATUS[(0x10, 100)], parsers[Bus.alt].bus)])
  school_output(state, parsers)
  receive(state, parsers, 2.2, [(0x380, EV4_STATUS[(0x10, 100)], parsers[Bus.alt].bus),
                                (0x93, EV4_PROFILE_SECTION_100, bus)])
  ret = school_output(state, parsers)
  assert ret.vehicleNaviSectionActive and ret.vehicleNaviSpeed == 100
  assert state.vehicleNaviSpeedZoneUsesNaviStatus

  # Advancing past the section endpoint releases both ev4Section and matching kind-7 latch
  # even if 0x380 stays at highway limit (0, 100).
  ret = section_094_receive(state, parsers, 2.5, 10930., status=(0, 100))
  assert state.ev4Section is None
  assert not ret.vehicleNaviSectionActive
  assert not state.vehicleNaviSpeedZoneActive


def test_ev4_094_start_does_not_activate_early_on_kind7_and_holds_after_mapsource_drop(ev4):
  """Regression for 0000034e--2b1a03be10 (2026-11-27): 0x094 5560m 80kph announced at -1996m,
  0x364 MapSource=2 + unconfirmed 0x093 kind=7 at -622m must NOT activate section early,
  then MapSource 2->1 at start activates and holds 80 kph across the section."""
  state, parsers, packer = ev4
  state.controls_ready_count = 122
  bus = parsers[Bus.pt].bus

  ev4_094_5560_80 = bytes.fromhex('0000000000000000cc07798b0000116a' + 'ff' * 16)
  ev4_093_kind7_80 = packer.make_can_msg(carstate.CANFD_NAVI_PROFILE_MSG, bus, {
    'PROLONG_VALUE': 0x117, 'PROLONG_OFFSET': 0, 'PROLONG_CYCLIC_COUNTER': 1, 'PROLONG_PATH_INDEX': 8, 'PROLONG_PROFILE_TYPE': 16})
  section_094_receive(state, parsers, 1.0, 4375.5, status=(0, 100), proshort=ev4_094_5560_80)
  assert state.ev4Section is not None and state.ev4Section['speed'] == 80

  # 622 m before start: MapSource=2 + unconfirmed kind=7 must NOT activate section early.
  state.totalDistance = 5749.9
  receive(state, parsers, 2.0, [_hda_frame(packer, bus, 80, map_source=2), ev4_093_kind7_80])
  ret = SimpleNamespace(speedLimit=80., vEgo=21.)
  state._update_vehicle_navi_events(parsers[Bus.pt], ret, True, parsers[Bus.alt])
  assert not ret.vehicleNaviSectionActive
  assert not state.vehicleNaviSpeedZoneActive

  # Start camera passage (-2.3 m): MapSource 2->1 syncs start and holds 80 kph section.
  state.totalDistance = 6369.2
  receive(state, parsers, 3.0, [_hda_frame(packer, bus, 80, map_source=1)])
  ret = SimpleNamespace(speedLimit=80., vEgo=21.)
  state._update_vehicle_navi_events(parsers[Bus.pt], ret, False, parsers[Bus.alt])
  assert ret.vehicleNaviSectionActive
  assert ret.vehicleNaviSpeed == 80

  # Still inside section 1 km past start.
  state.totalDistance = 7369.2
  receive(state, parsers, 4.0, [_hda_frame(packer, bus, 80, map_source=1)])
  ret = SimpleNamespace(speedLimit=80., vEgo=21.)
  state._update_vehicle_navi_events(parsers[Bus.pt], ret, False, parsers[Bus.alt])
  assert ret.vehicleNaviSectionActive
  assert ret.vehicleNaviSpeed == 80

  # Respects VehicleNaviSectionAvgControl == False suppression.
  state.speedcamSectionAvgControl = False
  ret = SimpleNamespace(speedLimit=80., vEgo=21.)
  state._update_vehicle_navi_events(parsers[Bus.pt], ret, False, parsers[Bus.alt])
  assert not ret.vehicleNaviSectionActive


def _hda_lc_frame(packer, bus, limit_kph, map_source=1, link_class=1):
  return packer.make_can_msg(carstate.CANFD_HDA_INFO_MSG, bus, {
    'LinkClass': link_class,
    'SPEED_LIMIT': limit_kph,
    'CountryCode': 410,
    'MapSource': map_source,
  })


def test_ev4_094_ignores_section_when_live_364_never_saw_start_camera(ev4):
  """If 0x094 announced a section but the car merged/bypassed around the start gate
  (live 0x364 approached start without MapSource=2), section control MUST NOT activate."""
  state, parsers, packer = ev4
  state.controls_ready_count = 122
  bus = parsers[Bus.pt].bus

  section_094_receive(state, parsers, 1.0, 1000., proshort=EV4_SECTION_094_7940)  # start=2990, end=10930
  # Live 0x364 streaming MapSource=1 during approach (no start camera warning).
  for i, dist in enumerate((2600., 2800., 2950., 2995., 3100.)):
    state.totalDistance = dist
    receive(state, parsers, 2.0 + i * 0.5, [_hda_lc_frame(packer, bus, 90, map_source=1, link_class=1)])
    ret = SimpleNamespace(speedLimit=90., vEgo=25.)
    state._update_vehicle_navi_events(parsers[Bus.pt], ret, False, parsers[Bus.alt])
    assert not ret.vehicleNaviSectionActive

  # Past start + sync margin without ever seeing start camera -> section dropped cleanly.
  state.totalDistance = 3200.
  receive(state, parsers, 5.0, [_hda_lc_frame(packer, bus, 90, map_source=1, link_class=1)])
  ret = SimpleNamespace(speedLimit=90., vEgo=25.)
  state._update_vehicle_navi_events(parsers[Bus.pt], ret, False, parsers[Bus.alt])
  assert not ret.vehicleNaviSectionActive
  assert state.ev4Section is None


def test_ev4_kind7_380_requires_start_camera_pass_when_364_live(ev4):
  """Regression for 00000356--8, 0000035d--22, 0000035d--92..93 and mid-section merges:
  with live 0x364, 0x380 0x10 + 0x093 kind=7 without passing a start camera must NOT latch."""
  state, parsers, packer = ev4
  state.controls_ready_count = 122
  bus = parsers[Bus.pt].bus

  # Case 1: Non-section road / mid-section ramp merge (LinkClass 2 -> 1, MapSource=1).
  state.totalDistance = 100.
  receive(state, parsers, 1.0, [_hda_lc_frame(packer, bus, 60, map_source=1, link_class=2)])
  state._update_vehicle_navi_events(parsers[Bus.pt], SimpleNamespace(speedLimit=60., vEgo=15.), False, parsers[Bus.alt])

  state.totalDistance = 160.
  receive(state, parsers, 2.0, [
    _hda_lc_frame(packer, bus, 100, map_source=1, link_class=1),
    (0x380, EV4_STATUS[(0x10, 100)], parsers[Bus.alt].bus),
  ])
  state._update_vehicle_navi_events(parsers[Bus.pt], SimpleNamespace(speedLimit=100., vEgo=22.), False, parsers[Bus.alt])

  state.totalDistance = 170.
  receive(state, parsers, 2.4, [
    _hda_lc_frame(packer, bus, 100, map_source=1, link_class=1),
    (0x380, EV4_STATUS[(0x10, 100)], parsers[Bus.alt].bus),
    (0x93, EV4_PROFILE_SECTION_100, bus),
  ])
  ret = SimpleNamespace(speedLimit=100., vEgo=22.)
  state._update_vehicle_navi_events(parsers[Bus.pt], ret, False, parsers[Bus.alt])
  assert not ret.vehicleNaviSectionActive
  assert not state.vehicleNaviSpeedZoneActive

  # Case 2: Approaching start camera (MapSource=2 still ON, not yet passed; e.g. 0000035d--22 exit ramp)
  # must also NOT prematurely latch on 0x380 0x10 + kind=7.
  state.totalDistance = 500.
  receive(state, parsers, 10.0, [
    _hda_lc_frame(packer, bus, 100, map_source=2, link_class=1),
    (0x380, EV4_STATUS[(0x10, 100)], parsers[Bus.alt].bus),
  ])
  state._update_vehicle_navi_events(parsers[Bus.pt], SimpleNamespace(speedLimit=100., vEgo=22.), True, parsers[Bus.alt])
  state.totalDistance = 510.
  receive(state, parsers, 10.4, [
    _hda_lc_frame(packer, bus, 100, map_source=2, link_class=1),
    (0x380, EV4_STATUS[(0x10, 100)], parsers[Bus.alt].bus),
    (0x93, EV4_PROFILE_SECTION_100, bus),
  ])
  ret2 = SimpleNamespace(speedLimit=100., vEgo=22.)
  state._update_vehicle_navi_events(parsers[Bus.pt], ret2, True, parsers[Bus.alt])
  assert not ret2.vehicleNaviSectionActive

  # Case 3: Genuine start camera pass (MapSource 2 -> 1) followed immediately by 0x380 0x10 + kind=7 DOES latch.
  state.totalDistance = 650.
  receive(state, parsers, 15.0, [
    _hda_lc_frame(packer, bus, 100, map_source=1, link_class=1),
    (0x380, EV4_STATUS[(0x10, 100)], parsers[Bus.alt].bus),
  ])
  state._update_vehicle_navi_events(parsers[Bus.pt], SimpleNamespace(speedLimit=100., vEgo=22.), False, parsers[Bus.alt])
  state.totalDistance = 660.
  receive(state, parsers, 15.4, [
    _hda_lc_frame(packer, bus, 100, map_source=1, link_class=1),
    (0x380, EV4_STATUS[(0x10, 100)], parsers[Bus.alt].bus),
    (0x93, EV4_PROFILE_SECTION_100, bus),
  ])
  ret3 = SimpleNamespace(speedLimit=100., vEgo=22.)
  state._update_vehicle_navi_events(parsers[Bus.pt], ret3, False, parsers[Bus.alt])
  assert ret3.vehicleNaviSectionActive
  assert ret3.vehicleNaviSpeed == 100


def test_ev4_ramp_merge_before_start_gate_still_activates_section(ev4):
  """Regression for 0000035d--125..127: merging from IC ramp BEFORE the start gate,
  then seeing MapSource=2 start camera, activates section enforcement normally."""
  state, parsers, packer = ev4
  state.controls_ready_count = 122
  bus = parsers[Bus.pt].bus

  # Announced on approach road (lc=5), then IC ramp (lc=2) -> freeway (lc=1) BEFORE start gate.
  state.totalDistance = 1000.
  receive(state, parsers, 1.0, [
    _hda_lc_frame(packer, bus, 60, map_source=1, link_class=5),
    (0x94, EV4_SECTION_094_7940, bus),
  ])
  state._update_vehicle_navi_events(parsers[Bus.pt], SimpleNamespace(speedLimit=60., vEgo=18.), False, parsers[Bus.alt])

  state.totalDistance = 1800.
  receive(state, parsers, 20.0, [_hda_lc_frame(packer, bus, 60, map_source=1, link_class=2)])
  state._update_vehicle_navi_events(parsers[Bus.pt], SimpleNamespace(speedLimit=60., vEgo=18.), False, parsers[Bus.alt])

  state.totalDistance = 2100.
  receive(state, parsers, 30.0, [_hda_lc_frame(packer, bus, 90, map_source=1, link_class=1)])
  state._update_vehicle_navi_events(parsers[Bus.pt], SimpleNamespace(speedLimit=90., vEgo=24.), False, parsers[Bus.alt])

  # Start camera warning approaches and passes at d=2990.
  state.totalDistance = 2600.
  receive(state, parsers, 45.0, [_hda_lc_frame(packer, bus, 90, map_source=2, link_class=1)])
  state._update_vehicle_navi_events(parsers[Bus.pt], SimpleNamespace(speedLimit=90., vEgo=24.), True, parsers[Bus.alt])

  state.totalDistance = 2990.
  receive(state, parsers, 60.0, [
    _hda_lc_frame(packer, bus, 90, map_source=1, link_class=1),
    (0x380, EV4_STATUS[(0, 90)], parsers[Bus.alt].bus),
  ])
  ret = SimpleNamespace(speedLimit=90., vEgo=24.)
  state._update_vehicle_navi_events(parsers[Bus.pt], ret, False, parsers[Bus.alt])
  assert ret.vehicleNaviSectionActive
  assert ret.vehicleNaviSpeed == 90


def test_ev4_363_mid_section_merge_ignores_section_but_keeps_end_camera(ev4):
  """Merging from an IC ramp straight into an active 0x363 range-avg section without
  passing a start gate ignores section-avg control while still decelerating for the end camera."""
  state, parsers, packer = ev4
  state.controls_ready_count = 122
  bus = parsers[Bus.pt].bus

  # 1. On IC ramp (lc=2, MapSource=1, avg=0).
  state.totalDistance = 100.
  receive(state, parsers, 1.0, [
    _hda_lc_frame(packer, bus, 40, map_source=1, link_class=2),
    (0x363, EV4_POS_363_ZERO, bus),
  ])
  ret_ramp = SimpleNamespace(speedLimit=40., vEgo=15.)
  state._update_vehicle_navi_events(parsers[Bus.pt], ret_ramp, False, parsers[Bus.alt])
  assert not ret_ramp.vehicleNaviSectionActive

  # 2. Merge directly into mid-section (lc=1, MapSource=2, avg=90 simultaneously -> no start camera pass!).
  state.totalDistance = 150.
  receive(state, parsers, 3.0, [
    _hda_lc_frame(packer, bus, 90, map_source=2, link_class=1),
    (0x363, EV4_POS_363_AVG_90, bus),
  ])
  ret_merge = SimpleNamespace(speedLimit=90., vEgo=25.)
  state._update_vehicle_navi_events(parsers[Bus.pt], ret_merge, True, parsers[Bus.alt])
  state.update_speed_limit(ret_merge, True, distance_time_changed=False)
  assert state.vehicleNaviSectionMergeIgnored
  assert not ret_merge.vehicleNaviSectionActive
  assert not ret_merge.vehicleNaviActive
  assert ret_merge.speedLimitDistance == 0.0

  # 3. Approaching end camera inside the merged section -> end camera DOES decelerate normally.
  state.totalDistance = 2000.
  state.vehicleNaviEvents = [{'type': 'camera', 'speed': 90, 'kind': 0, 'target': 2300.0}]
  receive(state, parsers, 75.0, [
    _hda_lc_frame(packer, bus, 90, map_source=2, link_class=1),
    (0x363, EV4_POS_363_AVG_90, bus),
  ])
  ret_end = SimpleNamespace(speedLimit=90., vEgo=25.)
  state._update_vehicle_navi_events(parsers[Bus.pt], ret_end, True, parsers[Bus.alt])
  state.update_speed_limit(ret_end, True, distance_time_changed=False)
  assert not ret_end.vehicleNaviSectionActive
  assert ret_end.vehicleNaviActive
  assert ret_end.speedLimitDistance == pytest.approx(300.0 - 25.0 * carstate.DT_CTRL)

  # 4. After exiting section (avg=0), ignore flag clears for future sections.
  state.totalDistance = 2350.
  receive(state, parsers, 90.0, [
    _hda_lc_frame(packer, bus, 90, map_source=1, link_class=1),
    (0x363, EV4_POS_363_ZERO, bus),
  ])
  ret_exit = SimpleNamespace(speedLimit=90., vEgo=25.)
  state._update_vehicle_navi_events(parsers[Bus.pt], ret_exit, False, parsers[Bus.alt])
  assert not state.vehicleNaviSectionMergeIgnored
  assert not ret_exit.vehicleNaviSectionActive


def test_ev4_motor_power_estimate_crc_and_freshness():
  import math
  from opendbc.can.packer import CANPacker
  from opendbc.can.parser import CANParser
  from opendbc.car.hyundai.canfd_signals import ev4_drive_power_estimate

  name = "EV4_DRIVE_MOTOR_ESTIMATE"
  parser = CANParser("hyundai_canfd_generated", [], 0)
  parser._add_message(name, math.nan, ignore_counter=True)
  packer = CANPacker("hyundai_canfd_generated")
  assert ev4_drive_power_estimate(parser, 1_000_000_000) is None
  for t, rpm, torque in ((1_000_000_000, 6000, 50), (1_050_000_000, 6000, -25),
                         (1_100_000_000, -1000, -25), (1_150_000_000, 0, 20)):
    frame = packer.make_can_msg(name, 0, {"MOTOR_SPEED": rpm, "MOTOR_TORQUE_ESTIMATE": torque})
    parser.update([(t, [frame])])
    assert ev4_drive_power_estimate(parser, t) == pytest.approx(rpm * torque * 2.0 * math.pi / 60_000)
  address, data, bus = frame
  damaged = data[:3] + bytes([data[3] ^ 0x80]) + data[4:]
  t = 1_350_000_000
  parser.update([(t, [(address, damaged, bus)])])
  assert ev4_drive_power_estimate(parser, t) is None
  assert parser.can_valid


def test_ev4_motor_power_estimate_combines_front_and_rear():
  import math
  from opendbc.can.packer import CANPacker
  from opendbc.can.parser import CANParser
  from opendbc.car.hyundai.canfd_signals import ev4_drive_power_estimate

  front_name = "EV4_DRIVE_MOTOR_ESTIMATE"
  rear_name = "EV4_REAR_DRIVE_MOTOR_ESTIMATE"
  parser = CANParser("hyundai_canfd_generated", [], 0)
  for name in (front_name, rear_name):
    parser._add_message(name, math.nan, ignore_counter=True)
  packer = CANPacker("hyundai_canfd_generated")
  front = packer.make_can_msg(front_name, 0, {"MOTOR_SPEED": 6000, "MOTOR_TORQUE_ESTIMATE": 30})
  rear_drive = packer.make_can_msg(rear_name, 0, {"MOTOR_SPEED": 5200, "MOTOR_TORQUE_ESTIMATE": 15})
  rear_regen = packer.make_can_msg(rear_name, 0, {"MOTOR_SPEED": 5200, "MOTOR_TORQUE_ESTIMATE": -40})
  scale = 2.0 * math.pi / 60_000
  t = 1_000_000_000
  parser.update([(t, [front])])
  assert ev4_drive_power_estimate(parser, t) == pytest.approx(180_000 * scale)
  t += 10_000_000
  parser.update([(t, [rear_drive])])
  assert ev4_drive_power_estimate(parser, t) == pytest.approx(258_000 * scale)
  t += 150_000_001
  parser.update([(t, [front])])
  assert ev4_drive_power_estimate(parser, t) is None
  assert parser.can_valid
  t += 10_000_000
  parser.update([(t, [rear_regen])])
  assert ev4_drive_power_estimate(parser, t) == pytest.approx(-28_000 * scale)


def test_ev4_display_power_prefers_fresh_crc_valid_frame():
  import math
  from opendbc.can.packer import CANPacker
  from opendbc.can.parser import CANParser
  from opendbc.car.hyundai.canfd_signals import ev4_drive_power_estimate

  front_name = "EV4_DRIVE_MOTOR_ESTIMATE"
  display_name = "EV4_DISPLAY_POWER_ESTIMATE"
  parser = CANParser("hyundai_canfd_generated", [], 0)
  for name in (front_name, display_name):
    parser._add_message(name, math.nan, ignore_counter=True)
  packer = CANPacker("hyundai_canfd_generated")
  front = packer.make_can_msg(front_name, 0, {"MOTOR_SPEED": 6000, "MOTOR_TORQUE_ESTIMATE": 30})
  t = 1_000_000_000
  for value in (22, -24, 0):
    display = packer.make_can_msg(display_name, 0, {"DISPLAY_POWER_ESTIMATE": value})
    parser.update([(t, [front, display])])
    assert ev4_drive_power_estimate(parser, t) == value
    t += 200_000_000

  assert ev4_drive_power_estimate(parser, t) == 0
  address, data, bus = display
  corrupt = data[:21] + bytes([data[21] ^ 1]) + data[22:]
  t += 251_000_000
  parser.update([(t, [front, (address, corrupt, bus)])])
  assert ev4_drive_power_estimate(parser, t) == pytest.approx(6 * math.pi)
  assert parser.can_valid


def test_ev4_atc_controlled_access_requires_fresh_road_evidence(ev4):
  state, parsers, packer = ev4
  parser = parsers[Bus.pt]
  state.controls_ready_count = 122
  receive(state, parsers, 1., [_hda_lc_frame(packer, parser.bus, 100)])
  assert output(state, parser).vehicleNaviControlledAccessRoad

  receive(state, parsers, 4.)
  assert not output(state, parser).vehicleNaviControlledAccessRoad

  segment = (8 << 13) | (1 << 22) | (2 << 24)
  receive(state, parsers, 5., [
    _hda_lc_frame(packer, parser.bus, 80, link_class=0),
    packer.make_can_msg(carstate.CANFD_NAVI_SEGMENT_MSG, parser.bus,
                        {f'BYTE_{i+1}': (segment >> (8*i)) & 255 for i in range(8)}),
    packer.make_can_msg(carstate.CANFD_NAVI_POSITION_MSG, parser.bus, {}),
  ])
  assert output(state, parser).vehicleNaviControlledAccessRoad

  assert not output(state, parser).vehicleNaviExpresswayMainline
  for link in (2, 3, 5):
    receive(state, parsers, 5. + .1 * link, [_hda_lc_frame(packer, parser.bus, 80, link_class=link)])
    assert output(state, parser).vehicleNaviExpresswayMainline == (link == 5)

  receive(state, parsers, 8., [_hda_lc_frame(packer, parser.bus, 50, link_class=5)])
  assert not output(state, parser).vehicleNaviControlledAccessRoad


@pytest.mark.parametrize('lead_m', [684., 690.])
def test_ev4_camera_warning_matches_exact_093_profile_at_real_warning_lead(ev4, lead_m):
  # The real 0x093 distance remains valid even beyond the configured virtual distance.
  state, parsers, packer = ev4
  state.vehicleSpeedCameraDistanceTime = 6.
  state.controls_ready_count = 122
  bus = parsers[Bus.pt].bus
  state.totalDistance = 0.
  receive(state, parsers, 1.0, [(0x93, EV4_PROFILE_093_END90, bus)])  # kind=0 90 km/h @ 1998 m
  ret = SimpleNamespace(speedLimit=0., vEgo=25.)
  state._update_vehicle_navi_events(parsers[Bus.pt], ret, False, parsers[Bus.alt])
  assert [e['target'] for e in state.vehicleNaviEvents if e['type'] == 'camera'] == [1998.0]

  state.totalDistance = 1998. - lead_m
  receive(state, parsers, 1.2, [_hda_frame(packer, bus, 90, map_source=2)])
  ret = SimpleNamespace(speedLimit=90., vEgo=25.)
  assert state._update_vehicle_navi_events(parsers[Bus.pt], ret, True, parsers[Bus.alt])
  assert state.vehicleNaviCameraStatusEvent is not None
  assert state.vehicleNaviCameraStatusEvent['target'] == 1998.0
  assert state.vehicleNaviCameraTarget == 1998.0
  assert ret.speedLimit == 90
  state.update_speed_limit(ret, True, distance_time_changed=False)
  assert ret.speedLimitDistance == pytest.approx(lead_m - 25. * carstate.DT_CTRL)


@pytest.mark.parametrize("seconds", [1., 5., 6., 6.2, 7.6, 12., 20.])
def test_ev4_warning_without_profile_uses_configured_virtual_distance(ev4, seconds):
  state, parsers, packer = ev4
  state.controls_ready_count = 122
  state.vehicleSpeedCameraDistanceTime = seconds
  state.totalDistance = 1000.
  ret = SimpleNamespace(speedLimit=90., vEgo=0.)
  for t, travelled in [(1., 0.), (1.2, 20.)]:
    state.totalDistance = 1000. + travelled
    receive(state, parsers, t, [_hda_frame(packer, parsers[Bus.pt].bus, 90, map_source=2)])
    assert not state._update_vehicle_navi_events(parsers[Bus.pt], ret, True, parsers[Bus.alt])
    state.update_speed_limit(ret, True, distance_time_changed=False)
    assert ret.speedLimitDistance == pytest.approx(90. * seconds - travelled)


def test_ev4_virtual_camera_reloads_shorter_time_during_warning(ev4):
  state, parsers, packer = ev4
  state.controls_ready_count = 122
  state.vehicleSpeedCameraDistanceTime = 12.
  ret = SimpleNamespace(speedLimit=90., vEgo=0.)
  receive(state, parsers, 1., [_hda_frame(packer, parsers[Bus.pt].bus, 90, map_source=2)])
  assert not state._update_vehicle_navi_events(parsers[Bus.pt], ret, True, parsers[Bus.alt])
  state.update_speed_limit(ret, True, distance_time_changed=False)
  assert ret.speedLimitDistance == 1080.

  state.totalDistance = 25.
  state.op_params.get_int.side_effect = lambda key: {"VehicleSpeedCameraDistanceTime": 62, "VehicleNaviCanControl": 1}.get(key, 0)
  state.vehicleSpeedCameraParamsCounter = carstate.VEHICLE_SPEED_CAMERA_PARAM_UPDATE_FRAMES - 1
  state.update_speed_limit(ret, True)
  assert ret.speedLimitDistance == pytest.approx(558.)


def test_ev4_distant_same_speed_preview_does_not_extend_virtual_distance(ev4):
  state, parsers, packer = ev4
  state.controls_ready_count = 122
  state.vehicleSpeedCameraDistanceTime = 6.
  bus = parsers[Bus.pt].bus
  receive(state, parsers, 1., [(0x93, EV4_PROFILE_093_END90, bus)])
  output(state, parsers[Bus.pt])
  # A later camera stays outside this warning's original matching window even as we approach.
  for t, remaining in [(1.2, 750.), (1.4, 690.)]:
    state.totalDistance = 1998. - remaining
    receive(state, parsers, t, [_hda_frame(packer, bus, 90, map_source=2)])
    ret = SimpleNamespace(speedLimit=90., vEgo=0.)
    assert not state._update_vehicle_navi_events(parsers[Bus.pt], ret, True, parsers[Bus.alt])
    assert state.vehicleNaviCameraStatusEvent is None
    state.update_speed_limit(ret, True, distance_time_changed=False)
    assert ret.speedLimitDistance == pytest.approx(540. - (750. - remaining))


@pytest.mark.parametrize('display_type,tbt_m,expect_section', [
  (0x42, 3000, False),   # route exits right 3 km into the 7.94 km section: no average can be measured -> no cap
  (0x43, 3000, False),   # city right turn before the end
  (0x42, 7850, True),    # exit only 80 m before the end camera (inside the 200 m margin): keep the cap
  (0xB7, 3000, True),    # straight continuation guidance: still on the section road
  (0xB2, 3000, True),    # tollgate on the section road
])
def test_ev4_section_cap_skipped_when_route_exits_before_end(ev4, display_type, tbt_m, expect_section):
  state, parsers, packer = ev4
  state.controls_ready_count = 122
  section_094_receive(state, parsers, 1.0, 1000., proshort=EV4_SECTION_094_7940)  # 2990..10930 m, 90 km/h
  assert section_094_receive(state, parsers, 1.5, 3000.).vehicleNaviSectionActive
  tbt = CANPacker(carstate.CANFD_NAVI_TBT_DBC).make_can_msg(carstate.CANFD_NAVI_TBT_MSG,
                            parsers[Bus.pt].bus, {'ALIVE_COUNTER': 1, 'TBT_DISPLAY_TYPE': display_type,
                                                  'TBT_DISTANCE_TURN_POINT': tbt_m, 'TBT_SCALE': 0})
  state.totalDistance = 3100.
  receive(state, parsers, 2.0, [(0x380, EV4_STATUS[(0, 90)], parsers[Bus.alt].bus), tbt])
  ret = school_output(state, parsers)
  assert ret.vehicleNaviSectionActive == expect_section
  assert state.vehicleNaviSectionRouteExit == (not expect_section)
  assert state.ev4Section is not None   # the section itself is still tracked; only its cap is skipped


def test_ev4_far_lookahead_frc1_segment_does_not_clear_surface_bump(ev4):
  # Real 000003a6 seg7 sequence: car is on a surface road (FRC=5) with a bump 350 m ahead;
  # 0x099 then streams the future expressway segment 1248 m ahead (FRC=1). That distant
  # lookahead must not overwrite the current road class or purge the bump before arrival.
  state, parsers, packer = ev4
  parser = parsers[Bus.pt]
  bus = parser.bus
  state.controls_ready_count = 122
  state.totalDistance = 4900.0

  seg_frc5_now = (0) | (8 << 13) | (1 << 22) | (5 << 24)
  seg_frc1_far = (1248) | (8 << 13) | (1 << 22) | (1 << 24)
  receive(state, parsers, 1.0, [
    _hda_lc_frame(packer, bus, 60, link_class=0),
    packer.make_can_msg(carstate.CANFD_NAVI_POSITION_MSG, bus, {}),
    packer.make_can_msg(carstate.CANFD_NAVI_SEGMENT_MSG, bus,
                        {f'BYTE_{i+1}': (seg_frc5_now >> (8*i)) & 255 for i in range(8)}),
    packer.make_can_msg(carstate.CANFD_NAVI_PROFILE_MSG, bus,
                        {'PROLONG_VALUE': 6, 'PROLONG_OFFSET': 350, 'PROLONG_PATH_INDEX': 8, 'PROLONG_PROFILE_TYPE': 16}),
  ])
  ret = output(state, parser)
  assert state.vehicleNaviRoadClass == 5
  assert not ret.vehicleNaviControlledAccessRoad
  assert ret.speedBumpDistance == pytest.approx(350.0)

  state.totalDistance = 4947.0
  receive(state, parsers, 2.0, [
    _hda_lc_frame(packer, bus, 60, link_class=0),
    packer.make_can_msg(carstate.CANFD_NAVI_POSITION_MSG, bus, {}),
    packer.make_can_msg(carstate.CANFD_NAVI_SEGMENT_MSG, bus,
                        {f'BYTE_{i+1}': (seg_frc1_far >> (8*i)) & 255 for i in range(8)}),
  ])
  ret = output(state, parser)
  assert state.vehicleNaviRoadClass == 5
  assert not ret.vehicleNaviControlledAccessRoad
  assert ret.speedBumpDistance == pytest.approx(303.0)

  # Once the car actually reaches the FRC=1 segment (4947 + 1248 = 6195 m), road class updates.
  state.totalDistance = 6200.0
  receive(state, parsers, 3.0, [
    _hda_lc_frame(packer, bus, 80, link_class=0),
    packer.make_can_msg(carstate.CANFD_NAVI_POSITION_MSG, bus, {}),
  ])
  ret = output(state, parser)
  assert state.vehicleNaviRoadClass == 1
  assert ret.vehicleNaviControlledAccessRoad


@pytest.mark.parametrize('display_type,direction,link_class,expected_turn', [
  (0x51, 0x00, 0, 2),   # surface overpass right side-road exit (far icon, 000003a6 seg2..7)
  (0x51, 0x00, 1, 4),   # controlled-access right exit
  (0x2C, 0x0C, 0, 2),   # close-range right side-road exit (0x51 -> 0x2C dir=0x0C, 000003a6 seg7)
  (0x2C, 0x0C, 1, 4),   # controlled-access close-range right exit
  (0x2C, 0x24, 0, 9),   # straight overpass entry (0x58 -> 0x2C dir=0x24, 00000356/0000035d) stays straight
  (0x2C, 0x00, 0, 9),   # default/unmarked 0x2C stays straight
  (0x63, 0x00, 0, 2),   # compound right-then-left city turn (000003a8 seg7)
])
def test_ev4_tbt_overpass_right_exit_0x51_and_0x2c_direction(display_type, direction, link_class, expected_turn):
  decoded = carstate.CarState._decode_vehicle_navi_tbt({
    'TBT_DISPLAY_TYPE': display_type,
    'TBT_SIDE_STREET': 0x0000,
    'TBT_DIRECTION': direction,
    'TBT_BAR_GRAPH_LEVEL': 0,
    'TBT_DISTANCE_TURN_POINT': 90,
    'TBT_SCALE': 0,
    'TBT_DIST_DECIMAL': 0,
    'TBT_NEXT_DISTANCE': 500,
    'TBT_NEXT_SCALE': 0,
    'TBT_NEXT_DIST_DECIMAL': 0,
  }, link_class=link_class)
  assert decoded is not None
  assert decoded['turn_info'] == expected_turn


@pytest.fixture
def roundabout_tbt(ev4):
  state, parsers, packer = ev4
  parser = parsers[Bus.pt]
  state.controls_ready_count = 122
  tbt_packer = CANPacker(carstate.CANFD_NAVI_TBT_DBC)

  def tbt(time_s, code, distance, link=5, source=0):
    receive(state, parsers, time_s, [
      _hda_lc_frame(packer, parser.bus, 50, link_class=link),
      tbt_packer.make_can_msg(carstate.CANFD_NAVI_TBT_MSG, parser.bus, {
        "TBT_DISPLAY_TYPE": code, "TBT_SIDE_STREET": source, "TBT_DISTANCE_TURN_POINT": distance,
      }),
    ])
    return output(state, parser).vehicleNaviTurnInfo

  return state, tbt


def test_ev4_carplay_ambiguous_turns_require_roundabout_link(roundabout_tbt):
  _, tbt = roundabout_tbt
  for time_s, icon, distance, link, expected in (
    (1.0, 0x47, 0, 0, 1),
    (1.2, 0x45, 570, 0, -1),
    (1.4, 0x45, 5, 5, -1),
    (1.6, 0x45, 0, 0, -1),
    (1.8, 0x46, 169, 0, 1),
    (2.0, 0x45, 30, 6, 10),
    (2.2, 0x45, 20, 0, -1),
    (2.4, 0x66, 373, 0, 10),
    (2.6, 0x44, 94, 0, -1),
    (2.8, 0x44, 75, 5, -1),
    (3.0, 0x44, 70, 6, 10),
    (3.2, 0x44, 60, 0, -1),
  ):
    assert tbt(time_s, icon, distance, link, 0xFFFF) == expected


@pytest.mark.parametrize("approach,remaining,link,distance,expected", [
  (0x61, 5, 0, 0, 10),  # 000003b9/35
  (0x61, 0, 6, 20, 10),  # 000003b9/36
  (0x61, 5, 6, 10, 10),  # 000003bc/33
  (0x68, 5, 6, 50, 10),  # 000003c6/27
  (0x6B, 5, 6, 20, 10),  # 000003bb/9
  (0x61, 5, 0, 10, 2), (0x61, 10, 0, 0, 2), (0x61, 5, 5, 0, 2), (0x68, 5, 0, 0, 2),
])
def test_ev4_stock_roundabout_exit_transitions(roundabout_tbt, approach, remaining, link, distance, expected):
  _, tbt = roundabout_tbt
  assert tbt(1.0, approach, remaining, 5) == 10
  assert tbt(1.2, 0x43, distance, link) == expected
  assert tbt(1.4, 0x43, distance, link) == expected
  assert tbt(1.6, 0x43, 0, link) == expected
  assert tbt(1.8, 0x43, 10, link) == 2


@pytest.mark.parametrize("approach", [0x60, 0x61, 0x68, 0x69, 0x6B])
@pytest.mark.parametrize("exit_link,side,expected", [(6, 0, 10), (5, 0, 2), (6, 0xFFFF, 2)])
def test_ev4_stock_roundabout_tbt_preserves_confirmed_exit(roundabout_tbt, approach, exit_link, side, expected):
  state, tbt = roundabout_tbt
  assert tbt(1.0, approach, 700, source=0xFFFF) == -1
  assert tbt(1.2, approach, 700) == 10
  assert tbt(1.4, approach, 5) == 10
  assert tbt(1.6, 0x43, 30, exit_link, side) == expected
  assert tbt(1.8, 0x43, 5) == expected  # HDA link class has left the roundabout.
  assert tbt(2.0, 0x43, 45) == 2        # A fresh right turn replaces the roundabout exit.
  assert tbt(2.2, approach, 5) == 10
  assert tbt(2.4, 0x09, 0) == -1
  assert tbt(2.6, 0x43, 30, 6) == 2     # Reroute clears roundabout context.
  state.canfd_ev4_navi = False
  assert tbt(2.8, approach, 700) == -1  # The stock icons are validated for EV4.


def test_ev4_curve_buffer_skips_straight_samples_and_preserves_distant_tight_ramp(ev4):
  # Real 000003a8 Dunnae IC bug: 63/64 buffer slots were filled with R >= 800 m (>=150 km/h)
  # straight/ultra-gentle samples, so the R=49 m (36.6 km/h) IC loop ramp 1700 m ahead was evicted on arrival.
  state, _, _ = ev4
  state.totalDistance = 3750.0
  curves = []
  # 1. Straight / ultra-gentle samples (R >= 800 m -> ref >= 150 km/h) must not consume buffer slots.
  for i in range(100):
    state._add_vehicle_navi_curve(curves, {"offset": 10.0 + i * 15.0, "span": 20.0, "curvature": 1.0 / (800.0 + i * 10.0)})
  assert curves == []

  # 2. Even when > VEHICLE_NAVI_MAX_CURVES genuine gentle curves (R=700 m -> ~127 km/h) fill the buffer,
  # a sharp upcoming IC loop ramp (R=49 m -> 36.6 km/h) farther ahead must survive severity-based eviction.
  for i in range(carstate.VEHICLE_NAVI_MAX_CURVES + 20):
    state._add_vehicle_navi_curve(curves, {"offset": 10.0 + i * 10.0, "span": 20.0, "curvature": 1.0 / 700.0})
  state._add_vehicle_navi_curve(curves, {"offset": 1708.0, "span": 100.0, "curvature": 1.0 / 49.4})
  assert len(curves) == carstate.VEHICLE_NAVI_MAX_CURVES
  assert any(abs(c["target"] - (3750.0 + 1708.0)) < 1.0 and c["speed"] < 40.0 for c in curves)


def test_ev4_segment_road_horizon_preserves_future_boundary_on_nearer_update(ev4):
  state, _, _ = ev4
  state.totalDistance = 1000.0
  state._update_vehicle_navi_segment_road_horizon({"offset": 0, "functional_road_class": 5}, reset=True)
  state._update_vehicle_navi_segment_road_horizon({"offset": 1800, "functional_road_class": 6})
  state._update_vehicle_navi_segment_road_horizon({"offset": 500, "functional_road_class": 4})
  assert (2800.0, 6) in state.vehicleNaviSegmentRoadHorizon
  assert (1500.0, 4) in state.vehicleNaviSegmentRoadHorizon
  state.totalDistance = 1600.0
  state._sync_vehicle_navi_segment_road_class()
  assert state.vehicleNaviRoadClass == 4
  state.totalDistance = 2850.0
  state._sync_vehicle_navi_segment_road_class()
  assert state.vehicleNaviRoadClass == 6


# EV4 0000040a: independent path-9 segment followed 506 ms later by the path-8 stub.
FORK_SEGMENT = bytes.fromhex('66ce98ffffffffffffffffffffffffffcf2739491510fcff')
FORK_STUB = bytes.fromhex('441480ffffffffffc0073949a10b15e3ffffffffffffffff')
FORK_HDA = bytes.fromhex('a3fc9a000000000041649a0900000100')
FORK_RIGHT = bytes.fromhex('dc18cd000000000093ffff0c2600000000ff2600ffff0000')


def fork_sample(ev4, time_s, distance, *messages):
  state, parsers, _ = ev4
  parser = parsers[Bus.pt]
  state.totalDistance = distance
  receive(state, parsers, time_s, [(addr, data, parser.bus) for addr, data in messages])
  ret = structs.CarState()
  state._update_vehicle_navi_events(parser, ret, False)
  return ret


def test_ev4_fork_preview_separate_from_navigation_control(ev4):
  ev4[0].controls_ready_count = 122
  ret = fork_sample(ev4, 1., 0., (0x364, FORK_HDA), (0x099, FORK_SEGMENT))
  assert ret.vehicleNaviForkPreview.distance == 0
  ret = fork_sample(ev4, 1.506, 15., (0x09A, FORK_STUB))
  assert ret.vehicleNaviForkPreview.distance == 1984 and ret.vehicleNaviForkPreview.side == 2
  assert not ret.vehicleNaviForkPreview.guidanceMatches
  assert ret.vehicleNaviTurnInfo == -1 and ret.vehicleNaviJunctionType == 0
  ret = fork_sample(ev4, 1.55, 16., (0x09A, FORK_STUB))
  assert ret.vehicleNaviForkPreview.distance == 1983
  ret = fork_sample(ev4, 1.7, 1961., (0x2A3, FORK_RIGHT))
  assert ret.vehicleNaviForkPreview.guidanceMatches
  assert ret.vehicleNaviTurnInfo == 4 and ret.vehicleNaviTurnSource == 1
  assert fork_sample(ev4, 1.8, 2000.).vehicleNaviForkPreview.distance == 0


@pytest.mark.parametrize('fault', ['late', 'distance', 'lanes', 'form', 'road', 'path', 'kind', 'angle', 'missing', 'stale', 'reset'])
def test_ev4_fork_preview_requires_fresh_unique_geometry(ev4, fault):
  ev4[0].controls_ready_count = 122
  fork_sample(ev4, 1., 0., (0x364, FORK_HDA), (0x099, FORK_SEGMENT if fault != 'missing' else bytes([255])*24))
  stub = bytearray(FORK_STUB)
  for key, byte, mask in [('lanes', 14, 0x10), ('form', 14, 1), ('road', 12, 1), ('path', 9, 0x20),
                          ('kind', 11, 1), ('angle', 13, 11)]:
    if fault == key:
      stub[byte] ^= mask
  if fault == 'reset':
    reset = bytes(8) + (8 << 13 | 2 << 22).to_bytes(8, 'little') + bytes([255])*8
    fork_sample(ev4, 1.2, 5., (0x099, reset), (0x099, bytes([255])*24))
  ret = fork_sample(ev4, 2.2 if fault == 'late' else 1.5, 50. if fault == 'distance' else 15., (0x09A, bytes(stub)))
  if fault == 'stale':
    assert ret.vehicleNaviForkPreview.side == 2
    ret = fork_sample(ev4, 3.1, 55.)
  assert ret.vehicleNaviForkPreview.distance == 0


@pytest.mark.parametrize('icon,source,meters,expected', [
  (0x42, 0, 1984, True), (0x42, 0, 1700, False), (0x41, 0, 1984, False),
  (0x41, 65535, 1984, False), (0x95, 65535, 1984, False), (0x02, 0, 1984, False),
])
def test_ev4_fork_preview_cross_checks_explicit_turn(ev4, icon, source, meters, expected):
  ev4[0].controls_ready_count = 122
  fork_sample(ev4, 1., 0., (0x364, FORK_HDA), (0x099, FORK_SEGMENT))
  packer = CANPacker(carstate.CANFD_NAVI_TBT_DBC)
  addr, payload, _ = packer.make_can_msg(carstate.CANFD_NAVI_TBT_MSG, 0, {
    'TBT_DISPLAY_TYPE': icon, 'TBT_SIDE_STREET': source, 'TBT_DISTANCE_TURN_POINT': meters,
  })
  ret = fork_sample(ev4, 1.5, 15., (0x09A, FORK_STUB), (addr, payload))
  assert ret.vehicleNaviForkPreview.distance == 1984
  assert ret.vehicleNaviForkPreview.guidanceMatches == expected


@pytest.mark.parametrize('second', ['opposite', 'competing', 'padding'])
def test_ev4_fork_preview_burst_keeps_control_inputs_unchanged(ev4, second):
  state = ev4[0]
  state.controls_ready_count = 122
  fork_sample(ev4, 1., 0., (0x364, FORK_HDA), (0x099, FORK_SEGMENT))
  extra = bytearray(FORK_STUB)
  if second == 'opposite':
    extra[13] = 245
  elif second == 'competing':
    extra[8] -= 80
  else:
    extra[:] = bytes([255])*24
  packer = CANPacker(carstate.CANFD_NAVI_TBT_DBC)
  addr, payload, _ = packer.make_can_msg(carstate.CANFD_NAVI_TBT_MSG, 0, {
    'TBT_DISPLAY_TYPE': 0x42, 'TBT_DISTANCE_TURN_POINT': 1950,
  })
  ret = fork_sample(ev4, 1.5, 15., (0x09A, FORK_STUB), (0x09A, bytes(extra)), (addr, payload))
  assert ret.vehicleNaviForkPreview.guidanceMatches == (second == 'padding')
  assert ret.vehicleNaviTurnInfo == 4 and ret.vehicleNaviTurnDistance == 1950
  assert ret.vehicleNaviJunctionType == 0


FORK_RESET = bytes(8) + (8 << 13 | 2 << 22).to_bytes(8, 'little') + bytes([255])*8


def fork_offset(payload, offset, slot=8):
  raw = bytearray(payload)
  raw[slot:slot+2] = ((raw[slot+1] & 0xe0) << 8 | offset).to_bytes(2, 'little')
  return bytes(raw)


def test_ev4_fork_stub_first_at_consecutive_exits(ev4):
  # 000003d0: the following exit's stub arrives ~54 s before its segment.
  ev4[0].controls_ready_count = 122
  stub = bytes.fromhex('c0073949a10f13e2')
  segment = bytes.fromhex('8a2139491310fcff')
  fork_sample(ev4, 1., 0., (0x364, FORK_HDA), (0x09A, bytes(8) + stub + bytes([255])*8))
  for t in range(2, 55):
    assert not fork_sample(ev4, t, (t - 1)*29., (0x364, FORK_HDA)).vehicleNaviForkPreview.distance
  ret = fork_sample(ev4, 55., 1576., (0x099, bytes(8) + bytes([255])*8 + segment))
  assert ret.vehicleNaviForkPreview.distance == 408 and ret.vehicleNaviForkPreview.side == 2
  assert ret.vehicleNaviTurnInfo == -1 and not ret.vehicleNaviForkPreview.guidanceMatches
  ret = fork_sample(ev4, 55.1, 1579., (0x099, bytes(8) + bytes([255])*8 + segment))
  assert ret.vehicleNaviForkPreview.distance == 405 and len(ev4[0].ev4_fork_preview.forks) == 1


@pytest.mark.parametrize('fault', ['expired', 'reset', 'stale', 'angle', 'lanes', 'distance', 'conflict', 'passed', 'boundary'])
def test_ev4_reverse_pair_guards(ev4, fault):
  ev4[0].controls_ready_count = 122
  stub = bytearray(FORK_STUB)
  if fault == 'angle':
    stub[13] = 0
  if fault == 'lanes':
    stub[14] ^= 0x10
  fork_sample(ev4, 1., 0., (0x364, FORK_HDA), (0x09A, bytes(stub)))
  if fault == 'conflict':
    stub[13] = 245
    fork_sample(ev4, 1.1, 1., (0x09A, bytes(stub)))
  if fault == 'reset':
    fork_sample(ev4, 1.2, 2., (0x099, FORK_RESET))
  if fault == 'stale':
    fork_sample(ev4, 2.5, 15.)
    fork_sample(ev4, 3.1, 21.)
  for t in range(4 if fault == 'stale' else 2, 61):
    fork_sample(ev4, t, (t - 1)*30., (0x364, FORK_HDA))
  distance = 1985. if fault == 'passed' else 1800.
  offset = {'distance': 200, 'passed': 1}.get(fault, 184)
  ret = fork_sample(ev4, 61.01 if fault == 'expired' else 61., distance, (0x099, fork_offset(FORK_SEGMENT, offset, 16)))
  assert ret.vehicleNaviForkPreview.distance == (184 if fault == 'boundary' else 0)


@pytest.mark.parametrize('case', ['repeat', 'later', 'different_angle', 'separate', 'different_lanes'])
def test_ev4_fork_reannouncement_needs_fresh_pair(ev4, case):
  ev4[0].controls_ready_count = 122
  fork_sample(ev4, 1., 0., (0x364, FORK_HDA), (0x099, FORK_SEGMENT))
  fork_sample(ev4, 1.5, 15., (0x09A, FORK_STUB))
  preview = ev4[0].ev4_fork_preview
  first = preview.forks[0]
  assert not fork_sample(ev4, 2., 30., (0x099, FORK_RESET)).vehicleNaviForkPreview.distance
  for t in (3., 4.):
    assert not fork_sample(ev4, t, 30*(t-1), (0x364, FORK_HDA)).vehicleNaviForkPreview.distance
  offset = 1920 if case == 'separate' else 1915
  stub = bytearray(fork_offset(FORK_STUB, offset))
  segment = bytearray(fork_offset(FORK_SEGMENT, offset - 10, 16))
  if case == 'different_angle':
    stub[13] += 1
  if case == 'different_lanes':
    stub[14] = segment[20] = 0x25
  assert not fork_sample(ev4, 4.3, 100., (0x09A, bytes(stub))).vehicleNaviForkPreview.distance
  ret = fork_sample(ev4, 5.01 if case == 'later' else 4.7, 110., (0x099, bytes(segment)))
  assert len(preview.forks) == 1
  assert (preview.forks[0].timestamp == first.timestamp) == (case == 'repeat')
  assert ret.vehicleNaviForkPreview.distance == (1889 if case == 'repeat' else offset - 10)
  assert not ret.vehicleNaviForkPreview.guidanceMatches


def test_ev4_consecutive_stubs_remain_distinct(ev4):
  ev4[0].controls_ready_count = 122
  fork_sample(ev4, 1., 0., (0x364, FORK_HDA), (0x09A, fork_offset(FORK_STUB, 500)), (0x09A, fork_offset(FORK_STUB, 850)))
  ret = fork_sample(ev4, 2., 30., (0x099, fork_offset(FORK_SEGMENT, 820, 16)), (0x099, fork_offset(FORK_SEGMENT, 470, 16)))
  assert ret.vehicleNaviForkPreview.distance == 470
  assert len(ev4[0].ev4_fork_preview.forks) == 2
  assert fork_sample(ev4, 2.5, 501.).vehicleNaviForkPreview.distance == 349


def alternate_stub(angle=-4, offset=1999):
  stub = bytearray(fork_offset(FORK_STUB, offset))
  stub[10:15] = bytes([0x19, 0xA9, 0xA1, angle & 255, 0x22])
  return 0x09A, bytes(stub)


def fork_guidance(meters, icon=0x41, *, projected=False):
  addr, payload, _ = CANPacker(carstate.CANFD_NAVI_TBT_DBC).make_can_msg(carstate.CANFD_NAVI_TBT_MSG, 0, {
    'TBT_DISPLAY_TYPE': icon, 'TBT_SIDE_STREET': 65535 if projected else 0, 'TBT_DISTANCE_TURN_POINT': meters,
  })
  return addr, payload


@pytest.mark.parametrize('reverse', [False, True])
@pytest.mark.parametrize('side', [1, 2])
def test_ev4_alternate_preview_needs_live_countdown(ev4, reverse, side):
  ev4[0].controls_ready_count = 122
  sign = 1 if side == 1 else -1
  stub = bytearray(FORK_STUB)
  stub[13] = (sign * 11) & 255
  segment = (0x099, FORK_SEGMENT)
  alt = alternate_stub(-4 * sign)
  first = fork_sample(ev4, 1., 0., (0x364, FORK_HDA), alt, alt, *([] if reverse else [segment]))
  assert not first.vehicleNaviForkPreview.distance
  if reverse:
    fork_sample(ev4, 1.4, 15., (0x09A, bytes(stub)))
  for i in range(3):
    ret = fork_sample(ev4, 1.5 + 0.5*i, 15. + 5*i, (0x364, FORK_HDA), segment if reverse else (0x09A, bytes(stub)),
                      fork_guidance(1984 - 5*i, 0x40 + side))
    preview = ret.vehicleNaviForkPreview
    assert preview.guidanceMatches == (i == 2)
    assert preview.side == (side if i == 2 else 3 - side)
    assert ev4[0].ev4_fork_preview.forks[0].side == 3 - side
    assert ret.vehicleNaviTurnInfo == side + 2 and ret.vehicleNaviJunctionType == 0
  # No new 0x2A3 receipt. The arrow must drop the alternate even with fresh road data.
  stale = fork_sample(ev4, 3.06, 30., (0x364, FORK_HDA)).vehicleNaviForkPreview
  assert not stale.guidanceMatches and stale.side == 3 - side
  direct = fork_sample(ev4, 3.1, 31., fork_guidance(1968, 0x43 - side)).vehicleNaviForkPreview
  assert direct.guidanceMatches and direct.side == 3 - side


@pytest.mark.parametrize('fault', ['zero', 'same', 'sharp', 'far', 'conflict', 'reset', 'late', 'frozen', 'gap', 'increase',
                                   'distance', 'competing', 'no_primary', 'projection'])
def test_ev4_alternate_preview_rejects_ambiguous_or_stale_evidence(ev4, fault):
  ev4[0].controls_ready_count = 122
  alt = alternate_stub({'zero': 0, 'same': 3, 'sharp': -32}.get(fault, -4), 1950 if fault == 'far' else 1999)
  fork_sample(ev4, 1., 0., (0x364, FORK_HDA), alt)
  if fault == 'reset':
    fork_sample(ev4, 1.1, 0., (0x099, FORK_RESET))
  if fault == 'conflict':
    fork_sample(ev4, 1.1, 0., alternate_stub(-6))
  start = 3.1 if fault == 'late' else 1.5
  fork_sample(ev4, start - 0.2, 0., (0x364, FORK_HDA), (0x099, FORK_SEGMENT))
  messages = [] if fault == 'no_primary' else [(0x09A, FORK_STUB)]
  if fault == 'competing':
    messages.append((0x09A, fork_offset(FORK_STUB, 1920)))
  for i in range(3):
    meters = 1984 if fault == 'frozen' else 1984 - i*5
    if fault == 'increase' and i == 2:
      meters = 1980
    if fault == 'distance' and i == 1:
      meters = 1700
    sample_time = start + i*(0.6 if fault == 'gap' else 0.5)
    ret = fork_sample(ev4, sample_time, 15. + i*5, (0x364, FORK_HDA), *messages, fork_guidance(meters, 0x95 if fault == 'projection' else 0x41))
    messages = []
    assert not ret.vehicleNaviForkPreview.guidanceMatches
    assert ret.vehicleNaviForkPreview.side == (0 if fault == 'no_primary' else 2)


def test_ev4_projected_alternate_between_distance_updates(ev4):
  # 000003f6: a ~26 m/s approach with an update roughly once per second.
  ev4[0].controls_ready_count = 122
  stub = bytearray(fork_offset(FORK_STUB, 110))
  stub[13] = (-7) & 255
  fork_sample(ev4, 1., 0., (0x364, FORK_HDA), alternate_stub(4, 120), (0x099, fork_offset(FORK_SEGMENT, 120, 16)))
  for i in range(11):
    travel = 10 + 5.2*i
    raw = 115 - 26*(i // 5)
    extra = [(0x09A, bytes(stub))] if not i else []
    ret = fork_sample(ev4, 1.5 + i/5, travel, (0x364, FORK_HDA), *extra, fork_guidance(raw, 0x42, projected=True))
    preview = ret.vehicleNaviForkPreview
    assert preview.guidanceMatches == (i >= 5)
    assert preview.side == (2 if i >= 5 else 1)
    if i in (4, 9):
      assert ret.vehicleNaviTurnDistance - preview.distance > 20
    assert ret.vehicleNaviTurnInfo == 4
  for i in range(1, 8):
    ret = fork_sample(ev4, 3.5 + i/5, 62. + 4*i, (0x364, FORK_HDA), fork_guidance(63, 0x42, projected=True))
  assert not ret.vehicleNaviForkPreview.guidanceMatches


@pytest.mark.parametrize('case', [
  'straight', 'ramp', 'stock', 'frozen', 'too_far', 'early_icon', 'ambiguous', 'gap', 'other_icon', 'long_range', 'leave_mainline', 'reset',
])
def test_ev4_mainline_preview_requires_projected_straight_at_this_fork(ev4, case):
  ev4[0].controls_ready_count = 122
  seg = 1210 if case == 'long_range' else 810
  hda = bytearray(FORK_HDA)
  if case == 'ramp':
    hda[8] = 0x42
  hda_frame = (0x364, bytes(hda))
  fork_sample(ev4, 1., 0., hda_frame, (0x099, fork_offset(FORK_SEGMENT, seg, 16)))
  extra = [(0x09A, fork_offset(FORK_STUB, seg - 10))]
  if case == 'ambiguous':
    extra.append((0x09A, fork_offset(FORK_STUB, seg - 65)))
  for i in range(3):
    meters = seg - 10 - (0 if case == 'frozen' else i*10)
    meters += {'too_far': 21, 'early_icon': -70}.get(case, 0)
    icon = 0x54 if case == 'other_icon' else 0x41
    ret = fork_sample(ev4, 1.5 + i*(0.6 if case == 'gap' else 0.5), 10. + i*10, hda_frame, *extra,
                      fork_guidance(meters, icon, projected=case != 'stock'))
    extra = []
    ok = case in ('straight', 'leave_mainline', 'reset') and i == 2
    assert ret.vehicleNaviForkPreview.guidanceMatches == ok
    assert ret.vehicleNaviForkPreview.side == (3 if ok else 2)
  if case == 'leave_mainline':
    hda[8] = 0x42
    ramp = fork_sample(ev4, 2.6, 32., (0x364, bytes(hda)), fork_guidance(778, projected=True))
    assert not ramp.vehicleNaviForkPreview.guidanceMatches and ramp.vehicleNaviForkPreview.side == 2
  if case == 'reset':
    assert not fork_sample(ev4, 2.6, 32., (0x099, FORK_RESET)).vehicleNaviForkPreview.distance
  if case == 'straight':
    assert ret.vehicleNaviTurnInfo == 9 and ret.vehicleNaviJunctionType == 0
    assert ev4[0].ev4_fork_preview.forks[0].side == 2
    # A new explicit exit replaces the straight badge immediately.
    turn = fork_sample(ev4, 2.6, 32., hda_frame, fork_guidance(778, 0x93, projected=True))
    assert turn.vehicleNaviForkPreview.guidanceMatches and turn.vehicleNaviForkPreview.side == 2
    assert not fork_sample(ev4, 2.7, 33., (0x099, FORK_RESET)).vehicleNaviForkPreview.distance

@pytest.mark.parametrize('kind,limit,link,code,expected', [
  (2, 80, 1, 0, False), (2, 100, 1, 0, False), (0, 80, 1, 0, True), (1, 80, 1, 0, True),
  (2, 40, 1, 0, True), (2, 80, 3, 0, True), (2, 80, 1, 16, True), (2, 80, 1, None, True),
])
def test_ev4_box_preview_requires_warning_on_mainline(ev4, kind, limit, link, code, expected):
  state, parsers, packer = ev4
  state.controls_ready_count = 122
  bus = parsers[Bus.pt].bus
  profile = bytearray.fromhex('000000000000000012010000c2e7080cffffffffffffffff')
  profile[8:12] = (((limit // 5 + 1) << 4) | kind).to_bytes(4, 'little')
  hda = packer.make_can_msg(carstate.CANFD_HDA_INFO_MSG, bus, {'SPEED_LIMIT': limit, 'LinkClass': link, 'MapSource': 1})
  frames = [hda, (0x93, bytes(profile), bus)]
  if code is not None:
    status = bytearray(24)
    status[10], status[12] = code, limit
    frames.append((0x380, bytes(status), parsers[Bus.alt].bus))
  receive(state, parsers, 1., frames)
  ret = SimpleNamespace(speedLimit=float(limit), vEgo=26.)
  assert state._update_vehicle_navi_events(parsers[Bus.pt], ret, False, parsers[Bus.alt]) == expected
  assert state.vehicleNaviCameraTarget == (1986. if expected else None)
  assert ret.vehicleNaviRoadLimit == limit
  if not expected:
    state.totalDistance = 1800.
    receive(state, parsers, 1.2, [_hda_frame(packer, bus, limit, map_source=2)])
    assert state._update_vehicle_navi_events(parsers[Bus.pt], ret, True, parsers[Bus.alt])
    assert state.vehicleNaviCameraTarget == 1986.


def test_ev4_box_limit_transition_does_not_mask_next_fixed_camera(ev4):
  state, parsers, packer = ev4
  state.controls_ready_count = 122
  bus = parsers[Bus.pt].bus
  box = bytes.fromhex('000000000000000012010000c2e7080cffffffffffffffff')
  fixed = bytes.fromhex('000000000000000010010000c8e70814ffffffffffffffff')
  status = bytearray(24)
  status[12] = 100  # cluster still shows 100 for ~100 ms after the mainline changes to 80
  receive(state, parsers, 1., [_hda_frame(packer, bus, 80), (0x93, box, bus), (0x380, bytes(status), parsers[Bus.alt].bus)])
  assert not school_output(state, parsers).vehicleNaviActive
  status[3] = 0x40
  receive(state, parsers, 1.1, [(0x380, bytes(status), parsers[Bus.alt].bus)])
  assert school_output(state, parsers).vehicleNaviActive
  status[3] = 0
  receive(state, parsers, 1.2, [(0x93, fixed, bus), (0x380, bytes(status), parsers[Bus.alt].bus)])
  assert school_output(state, parsers).vehicleNaviActive
  assert state.vehicleNaviCameraTarget == 1992.


@pytest.mark.parametrize('speed,lead', [(60, 459), (80, 608), (90, 689), (100, 757)])
def test_ev4_mobile_warning_uses_stock_lead_without_cancel_settings(ev4, speed, lead):
  state, parsers, packer = ev4
  state.controls_ready_count = 122
  state.speedcamMobileZoneDecel = False
  bus = parsers[Bus.pt].bus
  profile = bytearray.fromhex('000000000000000013010000cde7081cffffffffffffffff')
  profile[8:12] = (((speed // 5 + 1) << 4) | 3).to_bytes(4, 'little')
  receive(state, parsers, 1., [(0x93, bytes(profile), bus)])
  assert not school_output(state, parsers).vehicleNaviActive
  state.totalDistance = 1997. - lead
  receive(state, parsers, 2., [_hda_frame(packer, bus, speed, map_source=2)])
  ret = SimpleNamespace(speedLimit=float(speed), vEgo=25.)
  state._update_vehicle_navi_events(parsers[Bus.pt], ret, True, parsers[Bus.alt])
  assert not state._apply_speedcam_policy(ret, True, True, speed, False)
  assert state.speedcam_policy.warning_class == 1
  state.speedcamMobileZoneDecel = True
  assert state._apply_speedcam_policy(ret, True, True, speed, False)
  state.speedcamMobileZoneDecel = False
  ret.vehicleNaviSectionActive = True
  assert state._apply_speedcam_policy(ret, True, True, speed, False)


@pytest.fixture
def roundabout_frames(ev4):
  state, parsers, packer = ev4
  state.controls_ready_count = 122
  bus = parsers[Bus.pt].bus
  cam = parsers[Bus.cam].bus
  tbt = CANPacker(carstate.CANFD_NAVI_TBT_DBC)

  def step(time_s, icon=None, distance=0, *, link=5, sign=0, carplay=False, odom=0.):
    frames = []
    if link is not None:
      frames.append(_hda_lc_frame(packer, bus, 50, link_class=link))
    if icon is not None:
      frames.append(tbt.make_can_msg(carstate.CANFD_NAVI_TBT_MSG, bus, {
        "TBT_DISPLAY_TYPE": icon, "TBT_SIDE_STREET": 0xFFFF if carplay else 0, "TBT_DISTANCE_TURN_POINT": distance,
      }))
    if sign is not None:
      frames.append(packer.make_can_msg("CCNC_0x162", cam, {"SIGNS": sign}))
    state.totalDistance = odom
    receive(state, parsers, time_s, frames)
    return output(state, parsers[Bus.pt])

  step(0.8)  # Discover the camera message before using its first accepted sample.
  return step


@pytest.mark.parametrize("link", [0, 5])
def test_ev4_carplay_ten_oclock_left_progress_and_handoff(roundabout_frames, link):
  step = roundabout_frames

  def left(sec, meters, odom):
    return step(sec, 0x45, meters, odom=odom, link=link, carplay=True)

  # The first frame copies the previous slight left's last metres. The
  # following long, metre-scale countdown starts with a fresh LinkClass 0.
  assert step(1., 0x47, 0, link=link, carplay=True).vehicleNaviTurnInfo == 1
  assert left(1.1, 0, 0.).vehicleNaviTurnNoticeDistance == -1.
  assert left(1.3, 569, 0.).vehicleNaviTurnNoticeDistance == -1.
  assert left(1.7, 569, 4.).vehicleNaviTurnNoticeDistance == -1.
  notice = left(2.3, 558, 11.)
  assert (notice.vehicleNaviTurnSource, notice.vehicleNaviTurnDisplayType, notice.vehicleNaviTurnInfo) == (1, 0x45, -1)
  assert notice.vehicleNaviTurnNoticeDistance == 558. and notice.vehicleNaviAvailable
  assert notice.vehicleNaviTurnDistance == notice.vehicleNaviTurnNextDistance == 0.
  assert not notice.vehicleNaviTurnDistanceUnconfirmed
  assert left(2.6, 558, 14.).vehicleNaviTurnNoticeDistance == 555.
  for i, distance in enumerate([*range(548, 18, -10), 21, 17, 14]):
    assert left(3.3 + i, distance, 569. - distance).vehicleNaviTurnNoticeDistance >= 0.
  # Repeated live frames while slowing need not blank the notice.
  assert left(60., 14, 560.).vehicleNaviTurnNoticeDistance >= 0.
  assert left(60.3, 5, 564.).vehicleNaviTurnNoticeDistance >= 0.
  assert left(61.3, 2, 567.).vehicleNaviTurnNoticeDistance == 2.
  assert left(61.5, 5, 568.).vehicleNaviTurnNoticeDistance == 1.
  pending = step(61.6, 0x46, 5, link=link, carplay=True, odom=568.)
  assert pending.vehicleNaviTurnInfo == -1 and pending.vehicleNaviTurnNoticeDistance == -1.
  normal = step(61.7, 0x46, 159, link=link, carplay=True, odom=569.)
  assert (normal.vehicleNaviTurnInfo, normal.vehicleNaviTurnDistance) == (1, 159.)
  assert normal.vehicleNaviTurnNoticeDistance == -1.


@pytest.mark.parametrize("change", [
  dict(icon=0x44), dict(carplay=False), dict(link=1), dict(link=2), dict(link=3), dict(link=4), dict(link=7),
  dict(sign=24), dict(sign=None), dict(distance=0), dict(distance=5), dict(distance=9999), dict(distance=85),
  dict(distance=160), dict(distance=142), dict(odom=0.), dict(odom=1.), dict(odom=40.), dict(time_s=3.1),
])
def test_ev4_ten_oclock_left_rejects_unverified_inputs(roundabout_frames, change):
  step = roundabout_frames
  step(1., 0x45, 142, link=0, carplay=True)
  out = step(**(dict(time_s=2., icon=0x45, distance=134, odom=8., carplay=True, link=0) | change))
  assert out.vehicleNaviTurnNoticeDistance == -1. and out.vehicleNaviTurnSource == 1
  assert out.vehicleNaviTurnInfo == -1


@pytest.mark.parametrize("link", [0, 5])
def test_ev4_ten_oclock_speed_needs_a_live_near_countdown(roundabout_frames, link):
  def left(sec, meters, odom):
    out = roundabout_frames(sec, 0x45, meters, link=link, carplay=True, odom=odom)
    assert (out.vehicleNaviTurnInfo, out.vehicleNaviTurnDistance, out.vehicleNaviTurnNextDistance) == (-1, 0., 0.)
    return out.vehicleNaviTurnNoticeDistance, out.vehicleNaviTurnNoticeSpeedValid

  assert left(1., 112, 0.) == (-1., False)
  assert left(2., 101, 11.) == (101., False)
  assert left(2.6, 101, 17.) == (96., False)  # interpolation alone can't enter the approach
  assert left(3., 90, 22.) == (90., True)
  assert left(3.7, 90, 27.) == (85., True)
  assert left(4., 87, 29.) == (85., True)
  assert left(4.2, 90, 30.) == (85., False)  # retained one-step correction
  assert left(5., 80, 36.) == (80., True)
  assert left(6., 80, 40.) == (76., True)
  assert left(7.1, 80, 43.) == (75., False)  # repeated CAN receipt cannot renew speed
  assert left(7.3, 71, 45.) == (71., False)
  assert left(8.3, 63, 53.) == (63., True)
  step = roundabout_frames
  for i, distance in enumerate((54, 47, 37, 30, 21, 14, 5, 2)):
    assert left(9.3 + i, distance, 116. - distance) == (distance, True)
  assert left(16.5, 5, 115.) == (1., False)
  assert left(16.7, 2, 116.) == (0., False)
  assert not step(16.8, 0x46, 2, link=link, carplay=True, odom=117.).vehicleNaviTurnNoticeSpeedValid
  normal = step(16.9, 0x46, 159, link=link, carplay=True, odom=118.)
  assert normal.vehicleNaviTurnInfo == 1 and not normal.vehicleNaviTurnNoticeSpeedValid


@pytest.mark.parametrize("change", [
  dict(link=6), dict(link=1), dict(link=3), dict(sign=24), dict(sign=None), dict(carplay=False),
  dict(icon=0x44), dict(icon=0), dict(distance=0), dict(distance=95), dict(odom=4.),
])
def test_ev4_ten_oclock_speed_resets_with_invalid_context(roundabout_frames, change):
  step = roundabout_frames
  step(1., 0x45, 90, link=0, carplay=True)
  assert step(2., 0x45, 82, link=0, carplay=True, odom=8.).vehicleNaviTurnNoticeSpeedValid
  out = step(3., **(dict(icon=0x45, distance=74, link=0, carplay=True, odom=16.) | change))
  assert not out.vehicleNaviTurnNoticeSpeedValid


def test_ev4_ten_oclock_live_crawl_has_a_bounded_deadline(roundabout_frames):
  def live(sec, meters, odom):
    return roundabout_frames(sec, 0x45, meters, link=0, carplay=True, odom=odom).vehicleNaviTurnNoticeSpeedValid

  assert not live(1., 23, 0.)
  assert live(2., 16, 7.)
  assert live(3., 16, 10.)
  assert live(4.05, 12, 11.4)
  for sec in range(5, 10):
    assert live(sec, 12, 11.4 + (sec - 4) * .8)
  assert live(10., 9, 16.1)
  assert live(11., 9, 19.)
  assert live(12.05, 2, 23.5)
  assert not live(12.2, 5, 24.)
  assert not live(12.3, 2, 24.2)  # returning to an old value cannot rearm it
  assert not live(13., 23, 30.)
  assert live(14., 16, 37.)
  for sec in range(15, 23):
    assert live(sec, 16, 38.)
  assert not live(22.01, 16, 38.)


@pytest.mark.parametrize("steps", [[(3., 81, 10.1)], [(3., 86, 10.1), (4., 82, 10.2), (5., 78, 10.3)]])
def test_ev4_ten_oclock_rejects_mismatched_travel_even_after_speed_confirmation(roundabout_frames, steps):
  def left(sec, meters, odom):
    return roundabout_frames(sec, 0x45, meters, link=0, carplay=True, odom=odom)

  left(1., 100, 0.)
  assert left(2., 90, 10.).vehicleNaviTurnNoticeSpeedValid
  for sec, meters, odom in steps:
    out = left(sec, meters, odom)
  assert out.vehicleNaviTurnNoticeDistance > 0 and not out.vehicleNaviTurnNoticeSpeedValid


def test_ev4_ten_oclock_rejects_stale_or_consumed_approach(roundabout_frames):
  def left(sec, meters, odom):
    return roundabout_frames(sec, 0x45, meters, link=0, carplay=True, odom=odom)

  assert not left(1., 21, 0.).vehicleNaviTurnNoticeSpeedValid
  assert left(2., 14, 7.).vehicleNaviTurnNoticeSpeedValid
  passed = left(3., 14, 21.)
  assert passed.vehicleNaviTurnNoticeDistance > 0 and not passed.vehicleNaviTurnNoticeSpeedValid
  assert not left(3.1, 5, 22.).vehicleNaviTurnNoticeSpeedValid
  assert not left(4., 2, 25.).vehicleNaviTurnNoticeSpeedValid
  assert not left(5., 88, 26.).vehicleNaviTurnNoticeSpeedValid
  assert left(6., 81, 33.).vehicleNaviTurnNoticeSpeedValid
  assert not roundabout_frames(8.1, link=0, odom=39.).vehicleNaviTurnNoticeSpeedValid


def test_ev4_ten_oclock_left_distance_jitter_cannot_restart_a_notice(roundabout_frames):
  step = roundabout_frames

  def left(sec, meters, odom):
    return step(sec, 0x45, meters, link=0, odom=odom, carplay=True)

  assert left(1., 556, 0.).vehicleNaviTurnNoticeDistance == -1.
  assert left(2., 551, 5.5).vehicleNaviTurnNoticeDistance >= 0.
  before = left(2.9, 551, 8.)
  rebound = left(3., 556, 8.1)
  assert rebound.vehicleNaviTurnNoticeDistance >= 0.
  assert 0 < rebound.vehicleNaviTurnNoticeDistance <= before.vehicleNaviTurnNoticeDistance
  assert left(4., 549, 10.7).vehicleNaviTurnNoticeDistance >= 0.
  assert left(5., 555, 13.5).vehicleNaviTurnNoticeDistance == -1.
  assert left(6., 551, 16.5).vehicleNaviTurnNoticeDistance == -1.
  assert left(7., 530, 19.).vehicleNaviTurnNoticeDistance == -1.


def test_ev4_ten_oclock_left_does_not_backtrack_after_interpolation(roundabout_frames):
  step = roundabout_frames

  def distance(sec, meters, odom):
    return step(sec, 0x45, meters, link=0, odom=odom, carplay=True).vehicleNaviTurnNoticeDistance

  assert distance(1., 100, 0.) == -1.
  assert distance(2., 90, 10.) == 90.
  assert distance(2.8, 90, 15.) == 85.
  # A 90 -> 87 m receipt must not turn an interpolated 85 m into 87 m.
  # The display should still track the next reading within one 5 m step.
  assert distance(3., 87, 16.) == 85.
  assert distance(3.1, 86, 17.) == 85.
  assert distance(3.9, 86, 23.) == 81.
  assert distance(4., 76, 24.) == 76.
  assert distance(5., 500, 30.) == -1.
  assert distance(6., 492, 38.) == 492.


def test_ev4_ten_oclock_left_requires_fresh_road_and_receipts(roundabout_frames):
  step = roundabout_frames
  step(1., 0x45, 90, link=0, carplay=True)
  assert step(2., 0x45, 82, link=None, carplay=True, odom=8.).vehicleNaviTurnNoticeDistance >= 0.
  # Missing HDA is not LinkClass 0. Repeated live TBT frames cannot replace it.
  assert step(3.1, 0x45, 74, link=None, carplay=True, odom=16.).vehicleNaviTurnNoticeDistance == -1.
  assert step(4., 0x45, 65, link=0, carplay=True, odom=25.).vehicleNaviTurnNoticeDistance == -1.
  assert step(5., 0x45, 56, link=0, carplay=True, odom=34.).vehicleNaviTurnNoticeDistance >= 0.
  assert step(7.1, link=0, odom=36.).vehicleNaviTurnNoticeDistance == -1.
  assert step(7.2, 0x45, 47, link=0, carplay=True, odom=43.).vehicleNaviTurnNoticeDistance == -1.


def test_ev4_ten_oclock_left_does_not_inherit_another_turn(roundabout_frames):
  step = roundabout_frames
  step(1., 0x44, 94, carplay=True)
  assert step(2., 0x45, 88, carplay=True, odom=6.).vehicleNaviTurnNoticeDistance == -1.
  assert step(3., 0x45, 82, carplay=True, odom=12.).vehicleNaviTurnNoticeDistance >= 0.
  assert step(4., 0x44, 74, carplay=True, odom=20.).vehicleNaviTurnNoticeDistance == -1.
  assert step(5., 0x45, 65, carplay=True, odom=29.).vehicleNaviTurnNoticeDistance == -1.
  assert step(6., 0x45, 56, carplay=True, odom=38.).vehicleNaviTurnNoticeDistance >= 0.
  island = step(6.2, 0x45, 56, link=6, carplay=True, odom=40.)
  assert island.vehicleNaviTurnInfo == 10 and island.vehicleNaviTurnNoticeDistance == -1.
  assert step(7., 0x45, 47, link=0, carplay=True, odom=47.).vehicleNaviTurnNoticeDistance == -1.
  assert step(7.2, 0x45, 47, link=0, carplay=True, odom=48., sign=24).vehicleNaviTurnNoticeDistance == -1.
  assert step(8., 0x45, 37, link=0, carplay=True, odom=57.).vehicleNaviTurnNoticeDistance == -1.
  assert step(9.3, 0x45, 29, link=0, carplay=True, odom=65.).vehicleNaviTurnNoticeDistance == -1.
  assert step(10.3, 0x45, 21, link=0, carplay=True, odom=73.).vehicleNaviTurnNoticeDistance >= 0.
  assert step(11.3, 0x45, 14, link=0, carplay=True, odom=80.).vehicleNaviTurnNoticeDistance >= 0.
  for sec in range(12, 20):
    step(sec, 0x45, 14, link=0, carplay=True, odom=81.)
  assert step(19.4, 0x45, 14, link=0, carplay=True, odom=81.).vehicleNaviTurnNoticeDistance == -1.


def test_ev4_carplay_sharp_right_needs_progress_and_releases_at_next_icon(roundabout_frames):
  step = roundabout_frames
  assert step(1., 0x42, 0, carplay=True).vehicleNaviTurnInfo == 2
  assert step(1.1, 0x44, 0, carplay=True).vehicleNaviTurnInfo == -1
  assert step(1.2, 0x44, 94, carplay=True).vehicleNaviTurnInfo == -1
  assert step(1.5, 0x44, 94, carplay=True, odom=2.).vehicleNaviTurnInfo == -1
  ret = step(2.2, 0x44, 88, carplay=True, odom=7.)
  assert (ret.vehicleNaviTurnSource, ret.vehicleNaviTurnInfo, ret.vehicleNaviTurnDistance) == (1, 12, 88.)
  assert ret.vehicleNaviTurnDisplayType == 0x44 and not ret.vehicleNaviTurnDistanceUnconfirmed
  assert step(2.4, 0x44, 88, carplay=True, odom=9.).vehicleNaviTurnDistance == 86.
  for i, distance in enumerate((80, 70, 63, 53, 42, 32, 22, 12, 7, 2)):
    ret = step(3.2 + i, 0x44, distance, carplay=True, odom=95. - distance)
    assert (ret.vehicleNaviTurnInfo, ret.vehicleNaviTurnDistance) == (12, distance)
  # The last 2 m can jump back to 10. Do not arm another slowdown or extend the distance.
  tail = step(13.2, 0x44, 10, carplay=True, odom=96.)
  assert tail.vehicleNaviTurnInfo == 12 and tail.vehicleNaviTurnDistance == 0. and tail.vehicleNaviTurnDistanceUnconfirmed
  tail = step(14.2, 0x44, 10, link=0, carplay=True, odom=100.)
  assert tail.vehicleNaviTurnInfo == 12 and tail.vehicleNaviTurnDistanceUnconfirmed
  assert step(14.3, 0x42, 10, link=0, carplay=True).vehicleNaviTurnInfo == -1
  nxt = step(14.33, 0x42, 572, link=0, carplay=True)
  assert (nxt.vehicleNaviTurnInfo, nxt.vehicleNaviTurnDistance) == (2, 572.)


@pytest.mark.parametrize('change', [
  dict(link=0), dict(link=1), dict(link=2), dict(link=3), dict(link=4), dict(sign=24), dict(sign=None),
  dict(carplay=False), dict(distance=101), dict(distance=0), dict(distance=3), dict(icon=0x45),
  dict(odom=0.), dict(odom=0.02), dict(odom=50.), dict(odom=-1.), dict(distance=40),
])
def test_ev4_no_unverified_sharp_right(roundabout_frames, change):
  step = roundabout_frames
  step(1., 0x44, 94, carplay=True)
  ret = step(1.8, **(dict(icon=0x44, distance=88, odom=6., carplay=True) | change))
  assert (ret.vehicleNaviTurnSource, ret.vehicleNaviTurnInfo) == (1, -1)


@pytest.mark.parametrize('stop', ['missing_frames', 'time', 'travel', 'reversal'])
def test_ev4_sharp_right_tail_cannot_refresh_itself(roundabout_frames, stop):
  step = roundabout_frames
  step(1., 0x44, 16, carplay=True)
  assert step(2., 0x44, 12, carplay=True, odom=4.).vehicleNaviTurnInfo == 12
  assert step(3., 0x44, 2, carplay=True, odom=14.).vehicleNaviTurnInfo == 12
  if stop == 'missing_frames':
    ret = step(5.1, 0x44, 10, link=0, carplay=True, odom=15.)
  elif stop == 'time':
    for sec in range(4, 12):
      assert step(sec, 0x44, 10, link=0, carplay=True, odom=18.).vehicleNaviTurnInfo == 12
    ret = step(11.1, link=0, odom=18.)
  else:
    ret = step(4., 0x44, 10, link=0, carplay=True, odom=50. if stop == 'travel' else 13.)
  assert ret.vehicleNaviTurnInfo == -1


def test_ev4_sharp_right_reset_and_roundabout_priority(roundabout_frames):
  step = roundabout_frames
  step(1., 0x44, 94, carplay=True)
  assert step(2., 0x44, 88, carplay=True, odom=6.).vehicleNaviTurnInfo == 12
  assert step(2.2, 0x44, 88, link=6, carplay=True, odom=7.).vehicleNaviTurnInfo == 10
  assert step(2.4, 0x44, 86, carplay=True, odom=8.).vehicleNaviTurnInfo == -1
  step(3., 0x09, carplay=True)
  assert step(3.2, 0x44, 80, carplay=True, odom=14.).vehicleNaviTurnInfo == -1
  assert step(5.3, 0x44, 70, carplay=True, odom=24.).vehicleNaviTurnInfo == -1
  assert step(6.3, 0x44, 60, carplay=True, odom=34.).vehicleNaviTurnInfo == 12
  assert step(6.4, 0x44, 60, carplay=True, odom=35., sign=24).vehicleNaviTurnInfo == -1
  assert step(6.8, 0x44, 59, carplay=True, odom=36.).vehicleNaviTurnInfo == -1
  assert step(7.4, 0x44, 54, carplay=True, odom=41.).vehicleNaviTurnInfo == -1


def test_ev4_roundabout_link_can_arrive_after_exit_icon(roundabout_frames):
  step = roundabout_frames
  assert step(1., 0x69, 5, sign=24).vehicleNaviTurnInfo == 10
  pending = step(1.2, 0x43, 50, sign=24)
  assert (pending.vehicleNaviTurnSource, pending.vehicleNaviTurnInfo, pending.vehicleNaviTurnDisplayType) == (1, -1, 0x43)
  assert pending.vehicleNaviStockTbtMonoTime == 0
  # No new TBT packet. The link update alone resolves the wait.
  exit_turn = step(1.226, link=6, sign=24)
  assert exit_turn.vehicleNaviTurnInfo == 10 and exit_turn.vehicleNaviStockTbtMonoTime == 1_200_000_000
  assert step(1.4, 0x43, 30).vehicleNaviTurnInfo == 10
  assert step(1.6, 0x43, 50).vehicleNaviTurnInfo == 2


@pytest.mark.parametrize("reset", ["timeout", "cancel", "jump", "carplay", "sign_lost", "stale_sign", "stale_approach"])
def test_ev4_pending_roundabout_never_reuses_stale_context(roundabout_frames, reset):
  step = roundabout_frames
  assert step(1., 0x69, 5, sign=24).vehicleNaviTurnInfo == 10
  if reset == "stale_approach":
    assert step(3.1, 0x43, 35, link=6, sign=24).vehicleNaviTurnInfo == 2
    return
  assert step(1.2, 0x43, 30, sign=24).vehicleNaviTurnInfo == -1
  if reset == "timeout":
    assert step(1.34, 0x43, 30, sign=24).vehicleNaviTurnInfo == -1
    assert step(1.4, 0x43, 30, sign=24).vehicleNaviTurnInfo == 2
  elif reset == "cancel":
    assert step(1.25, 0x09, sign=24).vehicleNaviTurnInfo == -1
  elif reset == "jump":
    assert step(1.25, 0x43, 50, link=6, sign=24).vehicleNaviTurnInfo == 2
  elif reset == "carplay":
    assert step(1.25, 0x43, 30, carplay=True, sign=24).vehicleNaviTurnInfo == 2
  elif reset == "sign_lost":
    assert step(1.26, sign=0).vehicleNaviTurnInfo == 2
  else:
    assert step(1.36, sign=None).vehicleNaviTurnInfo == 2
  assert step(1.45, 0x43, 25, link=6, sign=24).vehicleNaviTurnInfo == 2


@pytest.mark.parametrize("block", ["none", "stationary", "link", "sign", "missing_sign", "missing_hda"])
def test_ev4_expire_only_a_passed_frozen_carplay_roundabout(roundabout_frames, block):
  step = roundabout_frames
  assert step(1., 0x66, 46, carplay=True, sign=24).vehicleNaviTurnInfo == 10
  for tick in range(45):
    travel = 0 if block == "stationary" else 1.5 * tick
    ret = step(1.2 + tick * .2, 0x66, 46, carplay=True, odom=65 + travel,
               link=6 if block == "link" else None if block == "missing_hda" else 0,
               sign=24 if block == "sign" and tick == 37 else None if block == "missing_sign" else 0)
    assert ret.vehicleNaviTurnSource == 1 and ret.vehicleNaviTurnDisplayType == 0x66
    assert ret.vehicleNaviTurnDistance == 0.
    assert ret.vehicleNaviTurnInfo == (-1 if tick > 40 and block == "none" else 10)
  # New distance is an independent maneuver, even if the icon stays the same.
  assert step(10.2, 0x66, 100, carplay=True, odom=140).vehicleNaviTurnInfo == 10
  assert step(10.4, 0x46, 30, carplay=True, odom=140).vehicleNaviTurnInfo == 1


def test_ev4_sharp_right_frozen_distance_stops_the_slowdown_after_the_turn(roundabout_frames):
  step = roundabout_frames
  for i, distance in enumerate((25, 20, 15, 10)):
    ret = step(1. + i, 0x44, distance, carplay=True, odom=25. - distance)
  assert ret.vehicleNaviTurnInfo == 12 and not ret.vehicleNaviTurnDistanceUnconfirmed
  assert not step(4.5, 0x44, 10, carplay=True, odom=24.).vehicleNaviTurnDistanceUnconfirmed
  # The icon stays for the bounded tail, but the 10 m it last confirmed are behind the car.
  for sec, odom in ((5., 25.), (6., 32.), (8., 47.)):
    ret = step(sec, 0x44, 10, carplay=True, odom=odom)
    assert ret.vehicleNaviTurnInfo == 12 and ret.vehicleNaviTurnDistanceUnconfirmed


def test_ev4_ten_oclock_speed_cannot_restart_from_a_drifted_point(roundabout_frames):
  def left(sec, meters, odom):
    return roundabout_frames(sec, 0x45, meters, link=0, carplay=True, odom=odom).vehicleNaviTurnNoticeSpeedValid

  # 10 m driven for every 6 m counted down.
  assert [left(1. + i, 100 - 6*i, 10.*i) for i in range(9)] == [False, True, True, True, *[False]*5]


def test_ev4_sharp_right_slowdown_does_not_return_with_a_late_countdown_step(roundabout_frames):
  step = roundabout_frames
  for i, distance in enumerate((25, 20, 15, 10)):
    step(1. + i, 0x44, distance, carplay=True, odom=25. - distance)
  assert step(5., 0x44, 10, carplay=True, odom=25.).vehicleNaviTurnDistanceUnconfirmed
  assert step(5.2, 0x44, 5, carplay=True, odom=27.).vehicleNaviTurnDistanceUnconfirmed
  # A longer distance is another turn.
  for i, distance in enumerate((60, 55, 50)):
    ret = step(6. + i, 0x44, distance, carplay=True, odom=30. + 5*i)
  assert ret.vehicleNaviTurnInfo == 12 and not ret.vehicleNaviTurnDistanceUnconfirmed


def test_ev4_ten_oclock_rejected_point_survives_a_correction_at_standstill(roundabout_frames):
  def left(sec, meters, odom):
    return roundabout_frames(sec, 0x45, meters, link=0, carplay=True, odom=odom).vehicleNaviTurnNoticeSpeedValid

  assert not [left(1. + i, 100 - 6*i, 10.*i) for i in range(5)][-1]
  assert not left(6., 75, 39.999)  # the odometer can step back slightly at standstill
  assert not left(7., 70, 45.) and not left(8., 65, 50.)
