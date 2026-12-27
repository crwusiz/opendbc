import math
from dataclasses import dataclass, field

from opendbc.car.hyundai.navi_state import NAVI, NaviState


@dataclass(slots=True)
class SignalTimes:
  ts_nanos: dict[str, dict[str, int]]
  last_update_nanos: int = 0


@dataclass(slots=True, repr=False)
class NavigationOutput:
  """Keep the computed values at Python precision until CAN serialization."""
  speedLimit: float = 0.
  vEgo: float = 0.
  speedLimitDistance: float = field(init=False)
  speedBumpDistance: float = field(init=False)
  schoolZoneActive: bool = field(init=False)
  naviAvailable: bool = field(init=False)
  naviActive: bool = field(init=False)
  naviSectionActive: bool = field(init=False)
  naviSpeed: float = field(init=False)
  naviCurveDistance: float = field(init=False)
  naviCurveSpeed: float = field(init=False)
  naviCurveCurvature: float = field(init=False)
  naviCurveRouteActive: bool = field(init=False)
  naviCurveRouteState: int = field(init=False)


def _navi_state():
  state = NaviState()
  state.school_zone_control = False
  state.position = {"RangeAvgSpeed": 103}
  return state


def _ret(speed_limit=100.0):
  return NavigationOutput(speedLimit=speed_limit)


def test_curve_tuning_defaults():
  state = NaviState(params=object())
  assert state.curve_decel_rate == 2.0
  assert NaviState().curve_decel_rate == 1.2
  assert state.curve_speed_factor == 1.0
  assert state.curve_control_end == 3.0


def test_camera_warning_distance_counts_down_from_its_initial_target():
  state = NaviState()
  ret = NavigationOutput(vEgo=10.0, speedLimit=50.0)
  state.update_speed_limit(ret, True)
  assert ret.speedLimitDistance == 300.0
  for _ in range(100):
    state.update_speed_limit(ret, True)
  assert math.isclose(ret.speedLimitDistance, 290.0)


def test_corrected_camera_offset_reorders_upcoming_cameras():
  state = NaviState()
  state._add_event("camera", 60, 0, 100)
  state._add_event("camera", 40, 0, 110)
  state._add_event("camera", 60, 0, 118)
  ret = _ret()
  assert state._update_events(SignalTimes(ts_nanos={}), ret, False)
  assert (state.camera_target, ret.speedLimit, ret.naviSpeed) == (110, 40, 40)


def test_navi_range_average_holds_section_until_zero():
  state = _navi_state()
  cp = SignalTimes(ts_nanos={"Hud_Navi_V2_POS_PE": {"RangeAvgSpeed": 1_000_000_000}},
                   last_update_nanos=1_100_000_000)
  ret = _ret()

  assert not state._update_events(cp, ret, True)
  assert state.speed_zone_active
  assert ret.naviSectionActive
  assert ret.naviSpeed == 100

  state.position["RangeAvgSpeed"] = 0
  cp.ts_nanos["Hud_Navi_V2_POS_PE"]["RangeAvgSpeed"] = 1_200_000_000
  cp.last_update_nanos = 1_200_000_000
  assert not state._update_events(cp, ret, True)
  assert not state.speed_zone_active
  assert not ret.naviSectionActive


def test_navi_stale_range_average_releases_section():
  state = _navi_state()
  cp = SignalTimes(ts_nanos={"Hud_Navi_V2_POS_PE": {"RangeAvgSpeed": 1_000_000_000}},
                   last_update_nanos=1_000_000_000)
  ret = _ret()

  assert not state._update_events(cp, ret, True)
  cp.last_update_nanos += NAVI.POSITION_TIMEOUT_NS + 1
  assert not state._update_events(cp, ret, True)
  assert not state.speed_zone_active
  assert not ret.naviSectionActive


def test_navi_range_average_does_not_keep_regular_cap_in_school_zone():
  state = _navi_state()
  state.speed_zone_active = True
  state.speed_zone_speed = 100
  state.position["RangeAvgSpeed"] = 25
  cp = SignalTimes(ts_nanos={"Hud_Navi_V2_POS_PE": {"RangeAvgSpeed": 1_000_000_000}},
                   last_update_nanos=1_000_000_000)
  ret = _ret(30.0)

  assert not state._update_events(cp, ret, True)
  assert not state.speed_zone_active
  assert not ret.naviSectionActive


def test_navi_availability_only_requires_receiving_0x4be():
  state = _navi_state()
  cp = SignalTimes(ts_nanos={"Hud_Navi_V2_PROLONG_E": {"Value": 1}})
  ret = _ret(0.0)

  assert not state._update_events(cp, ret, False)
  assert ret.naviAvailable

  cp.ts_nanos["Hud_Navi_V2_PROLONG_E"]["Value"] = 0
  assert not state._update_events(cp, ret, False)
  assert ret.naviAvailable


def test_navi_segment_decodes_functional_road_class():
  raw = (1 << 24) | (1 << 22) | 123
  segment = NaviState._decode_segment({
    f"BYTE_{i + 1}": byte for i, byte in enumerate(raw.to_bytes(8, "little"))
  })

  assert segment == {"offset": 123, "calculated_route": 1, "functional_road_class": 1}


def test_navi_school_zone_is_blocked_by_controlled_access_link_class():
  for link_class in (1, 2, 3):
    state = _navi_state()
    state.school_zone_control = True
    state.hda_info = {"LinkClass": link_class}
    state.profile = {
      "Value": 0x77,
      "Offset": 0,
      "CyclicCounter": 3,
      "Update": 1,
      "ProfileType": 16,
    }
    cp = SignalTimes(ts_nanos={"Hud_Navi_V2_PROLONG_E": {"Value": 1}})
    ret = _ret(30.0)

    assert not state._update_events(cp, ret, True)
    assert not ret.schoolZoneActive
    assert not state.school_zone_active


def test_navi_speed_bump_is_blocked_on_controlled_access_road():
  for road_class in (1, 2):
    state = _navi_state()
    state.road_class = road_class
    state.profile = {
      "Value": 6,
      "Offset": 300,
      "CyclicCounter": 3,
      "Update": 1,
      "ProfileType": 16,
    }
    cp = SignalTimes(ts_nanos={"Hud_Navi_V2_PROLONG_E": {"Value": 1}})
    ret = _ret()

    assert not state._update_events(cp, ret, False)
    assert ret.speedBumpDistance == 0.0
    assert state.events == []


def test_30_kph_camera_distance_is_blocked_on_controlled_access_road():
  for road_class in (1, 2):
    state = NaviState()
    state.road_class = road_class
    ret = NavigationOutput(vEgo=20.0, speedLimit=30.0)

    state.update_speed_limit(ret, speed_limit_cam=True)

    assert ret.speedLimit == 30.0
    assert ret.speedLimitDistance == 0.0


def test_adasis_v2_curvature_decoder():
  cases = (
    (511, 0.0),
    (512, 0.00001),
    (599, 0.00112),
    (656, 0.00260),
    (819, 0.01792),
    (1023, None),
  )
  for raw_value, expected in cases:
    decoded = NaviState._decode_adasis_curvature(raw_value)
    if expected is None:
      assert decoded is None
    else:
      assert math.isclose(decoded, expected)


def test_navi_curve_profile_publishes_reference_speed_and_distance():
  state = _navi_state()
  state.curve_route_active = True
  state.profile_short = {
    "Offset": 313,
    "Distance": 5,
    "Value0": 599,
    "ProfileType": 1,
  }
  cp = SignalTimes(ts_nanos={"Hud_Navi_V2_PROSHORT_E_00": {"Value0": 1}})
  ret = _ret(0.0)

  assert not state._update_events(cp, ret, False)
  assert math.isclose(ret.naviCurveDistance, 313.0)
  assert math.isclose(ret.naviCurveCurvature, 0.00112)
  assert math.isclose(ret.naviCurveSpeed, math.sqrt(1.9 / 0.00112) * 3.6)
  assert ret.naviCurveRouteActive
  assert state.curves[0]["span"] == 10.0


def test_navi_curve_releases_passed_apex_and_uses_following_spot():
  state = _navi_state()
  state.curves = [
    {"target": 100.0, "span": 10.0, "curvature": 0.01, "speed": 50.0},
    {"target": 140.0, "span": 10.0, "curvature": 0.004, "speed": 80.0},
  ]
  ret = NavigationOutput()
  cp = SignalTimes(ts_nanos={})

  state.total_distance = 100.0
  state._update_curve_profile(cp, ret)
  assert ret.naviCurveDistance == 0.0
  assert ret.naviCurveSpeed == 50.0

  state.total_distance = 100.1
  state._update_curve_profile(cp, ret)
  assert math.isclose(ret.naviCurveDistance, 39.9)
  assert ret.naviCurveSpeed == 80.0


def test_navi_curve_without_following_spot_releases_after_apex():
  state = _navi_state()
  state.curves = [{"target": 100.0, "span": 10.0, "curvature": 0.01, "speed": 50.0}]
  ret = NavigationOutput()
  cp = SignalTimes(ts_nanos={})

  state.total_distance = 100.1
  state._update_curve_profile(cp, ret)
  assert ret.naviCurveSpeed == 0.0


def test_navi_curve_skips_only_short_hairpin_speed_spot():
  state = _navi_state()
  state._add_curve({"offset": 100.0, "span": 10.0, "curvature": 0.12288})
  assert state.curves == []

  state._add_curve({"offset": 110.0, "span": 10.0, "curvature": 0.04864})
  assert len(state.curves) == 1
  assert math.isclose(state.curves[0]["speed"], math.sqrt(1.9 / 0.04864) * 3.6)


def test_navi_route_recalculation_clears_curve_profile():
  state = _navi_state()
  state.curves = [{"target": 300.0, "curvature": 0.01, "speed": 50.0}]
  raw = bytes.fromhex("0000b8063110fdff")
  state.segment = {f"BYTE_{i + 1}": byte for i, byte in enumerate(raw)}
  cp = SignalTimes(ts_nanos={"Hud_Navi_V2_SEG_E": {"BYTE_1": 2}})
  ret = _ret(0.0)

  assert not state._update_events(cp, ret, False)
  assert state.curves == []
  assert ret.naviCurveSpeed == 0.0


def test_navi_curve_route_state_tracks_calculated_route():
  state = _navi_state()
  raw = (1 << 22).to_bytes(8, "little")
  state.segment = {f"BYTE_{i + 1}": byte for i, byte in enumerate(raw)}
  cp = SignalTimes(ts_nanos={"Hud_Navi_V2_SEG_E": {"BYTE_1": 1}})
  ret = _ret(0.0)

  assert not state._update_events(cp, ret, False)
  assert state.curve_route_active
  assert ret.naviCurveRouteActive
  assert ret.naviCurveRouteState == 1

  state.segment = {f"BYTE_{i + 1}": 0 for i in range(8)}
  cp.ts_nanos["Hud_Navi_V2_SEG_E"]["BYTE_1"] = 2
  assert not state._update_events(cp, ret, False)
  assert not state.curve_route_active
  assert ret.naviCurveRouteState == 0
