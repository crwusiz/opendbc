import math
from collections.abc import Mapping
from dataclasses import dataclass
from typing import TypedDict

from opendbc.car import DT_CTRL
from opendbc.car.common.conversions import Conversions, UnitConverter


@dataclass(frozen=True, slots=True)
class NaviConfig:
  HDA_MSG: str = "Hud_Navi_ISLW_PE"
  POSITION_MSG: str = "Hud_Navi_V2_POS_PE"
  SEGMENT_MSG: str = "Hud_Navi_V2_SEG_E"
  PROFILE_SHORT_MSG: str = "Hud_Navi_V2_PROSHORT_E_00"
  PROFILE_MSG: str = "Hud_Navi_V2_PROLONG_E"
  WRAPPED_HDA_MSG: str = "CANFD_HDA_INFO_364"
  WRAPPED_PROFILE_MSG: str = "CANFD_NAVI_PROFILE_093"
  STATUS_MSG: str = "CANFD_NAVI_STATUS_380"
  STATUS_TIMEOUT_NS: int = 1_000_000_000
  CAMERA_MATCH_MARGIN: float = 40.0
  CAMERA_DISTANCE_PER_KPH: float = 6.0
  MAX_EVENT_DISTANCE: float = 2500.0
  PASSED_EVENT_DISTANCE: float = 30.0
  MAX_EVENTS: int = 32
  MAX_CURVES: int = 64
  CAMERA_KINDS: tuple[int, ...] = (0, 1, 2)
  CONTROLLED_ACCESS_LINK_CLASSES: tuple[int, ...] = (1, 2, 3)  # Freeway, IC, JC
  CONTROLLED_ACCESS_ROAD_CLASSES: tuple[int, ...] = (1, 2)  # Freeway, arterial/city freeway
  SCHOOL_ZONE_MAX_DISTANCE: float = 1000.0
  POSITION_TIMEOUT_NS: int = 1_000_000_000
  CURVE_MAX_DISTANCE: float = 1500.0
  CURVE_DISTANCE_FACTOR: float = 2.0
  CURVE_SHORT_SPOT_MAX_DISTANCE: float = 10.0
  CURVE_SHORT_SPOT_MAX_SPEED: float = 20.0
  CURVE_TARGET_LAT_ACCEL: float = 1.9
  CURVE_SPEED_FACTOR: int = 100
  CURVE_CONTROL_END: int = 3
  CURVE_LOWER_LIMIT: int = 30
  CURVE_DECEL_RATE: int = 200


NAVI = NaviConfig()


class _NaviEvent(TypedDict):
  type: str
  speed: int
  kind: int
  target: float


class NaviState:
  def __init__(self, params=None, *, wrapped=False):
    self.wrapped = wrapped
    self.profile_message = NAVI.WRAPPED_PROFILE_MSG if wrapped else NAVI.PROFILE_MSG
    self.status = None
    self.cp_alt = None
    self.is_metric = True
    self.section_start_prev = False
    self.completed_camera_speed = 0.0
    self.camera_status_event = None
    self.camera_status_speed = 0.0
    self.camera_status_target = None
    self.total_distance = 0.0
    self.speed_limit_distance = 0.0

    self.speed_camera_distance_time = NAVI.CAMERA_DISTANCE_PER_KPH
    self.can_control = True
    self.school_zone_control = True
    self.curve_speed_factor = min(2.0, max(0.5, NAVI.CURVE_SPEED_FACTOR * 0.01))
    self.curve_lower_limit = max(5.0, NAVI.CURVE_LOWER_LIMIT)
    self.curve_decel_rate = 1.2 if params is None else max(0.01, NAVI.CURVE_DECEL_RATE * 0.01)
    self.curve_control_end = max(0.0, NAVI.CURVE_CONTROL_END)
    self.events: list[_NaviEvent] = []
    self.curves: list[dict[str, float]] = []
    self.segment_timestamp = 0
    self.curve_timestamp = 0
    self.profile_timestamp = 0
    self.available = False
    self.route_reset_timestamp = 0
    self.curve_route_active = False
    self.curve_route_state = 3
    self.road_class = 7
    self.camera_target = None
    self.speed_zone_active = False
    self.speed_zone_speed = 0.0
    self.school_zone_active = False
    self.school_zone_start_distance = 0.0
    self.school_zone_uses_camera_status = False

    self.hda_info = None
    self.position = None
    self.segment = None
    self.profile_short = None
    self.profile = None

  def _clear_events(self):
    self.events = []
    self.camera_target = None

  def _clear_curves(self):
    self.curves = []

  def _clear_school_zone(self):
    self.school_zone_active = False
    self.school_zone_start_distance = self.total_distance
    self.school_zone_uses_camera_status = False

  def _clear_speed_zone(self):
    self.speed_zone_active = False
    self.speed_zone_speed = 0.0

  @staticmethod
  def _message_timestamp(cp, name: str) -> int:
    timestamps: dict[str, int] = cp.ts_nanos.get(name, {})
    return max(timestamps.values(), default=0)

  @staticmethod
  def _timestamp_recent(timestamp: int, now: int, timeout_ns: int) -> bool:
    return timestamp > 0 and 0 <= now - timestamp <= timeout_ns

  @staticmethod
  def _decode_segment(values):
    raw = sum(int(values.get(f"BYTE_{i + 1}", 0)) << (i * 8) for i in range(8))
    return {
      "offset": raw & 0x1fff,
      "calculated_route": (raw >> 22) & 0x3,
      "functional_road_class": (raw >> 24) & 0x7,
    }

  def _is_controlled_access_road(self):
    link_class = int(self.hda_info.get("LinkClass", 0)) if self.hda_info is not None else 0
    return (link_class in NAVI.CONTROLLED_ACCESS_LINK_CLASSES or
            self.road_class in NAVI.CONTROLLED_ACCESS_ROAD_CLASSES)

  @staticmethod
  def _profile_signal(values: Mapping[str, float], name: str, legacy_name: str, default: int, prefix: str = "PROLONG") -> int:
    # The local DBC uses uppercase names; older and wrapped DBCs use aliases.
    for key in (name, f"{prefix}_{name}", legacy_name):
      if key in values:
        return int(values[key])
    return default

  @staticmethod
  def _decode_profile(values):
    return {
      "value": NaviState._profile_signal(values, "VALUE", "Value", 0xffffffff),
      "offset": NaviState._profile_signal(values, "OFFSET", "Offset", 8191),
      "counter": NaviState._profile_signal(values, "CYCLIC_COUNTER", "CyclicCounter", 0),
      "update": NaviState._profile_signal(values, "UPDATE", "Update", 0),
      "profile_type": NaviState._profile_signal(values, "PROFILE_TYPE", "ProfileType", 31),
    }

  @staticmethod
  def _decode_adasis_curvature(value):
    """Decode the standard ADASIS v2 10-bit piecewise curvature profile."""
    value = int(value)
    if not 0 <= value < 1023:
      return None

    coded = value - 511
    magnitude = abs(coded)
    sign = -1 if coded < 0 else 1
    if magnitude <= 64:
      decoded = coded
    elif magnitude <= 128:
      decoded = 2 * (coded - sign * 32)
    elif magnitude <= 192:
      decoded = 4 * (coded - sign * 80)
    elif magnitude <= 256:
      decoded = 8 * (coded - sign * 136)
    elif magnitude <= 320:
      decoded = 16 * (coded - sign * 196)
    elif magnitude <= 384:
      decoded = 32 * (coded - sign * 258)
    elif magnitude <= 448:
      decoded = 64 * (coded - sign * 321)
    else:
      decoded = 128 * (coded - sign * 384)
    return decoded / 100000.0

  @staticmethod
  def _decode_curve(values):
    if NaviState._profile_signal(values, "PROFILE_TYPE", "ProfileType", 0, "PROSHORT") != 1:
      return None

    offset = NaviState._profile_signal(values, "OFFSET", "Offset", 8191, "PROSHORT")
    distance = NaviState._profile_signal(values, "DISTANCE", "Distance", 1023, "PROSHORT")
    raw_curvature = NaviState._profile_signal(values, "VALUE_0", "Value0", 1023, "PROSHORT")
    if not 0 <= offset <= NAVI.CURVE_MAX_DISTANCE or raw_curvature == 1023:
      return None

    curvature = NaviState._decode_adasis_curvature(raw_curvature)
    if curvature is None:
      return None
    return {
      "offset": offset,
      "span": distance * NAVI.CURVE_DISTANCE_FACTOR if 0 <= distance < 1023 else 0.0,
      "curvature": curvature,
      "raw_curvature": raw_curvature,
    }

  @staticmethod
  def _curve_reference_speed(curvature):
    if abs(curvature) < 1e-7:
      return 250.0
    return min(250.0, max(5.0, UnitConverter.ms_to_kph(math.sqrt(NAVI.CURVE_TARGET_LAT_ACCEL / abs(curvature)))))

  def _add_curve(self, curve):
    target = self.total_distance + curve["offset"]
    reference_speed = self._curve_reference_speed(curve["curvature"])
    # A single 10 m map node with a hairpin-level value is commonly a turn-node
    # discontinuity, not a road curve long enough to justify an 18 km/h cap.
    short_spot = 0.0 < curve["span"] <= NAVI.CURVE_SHORT_SPOT_MAX_DISTANCE
    if short_spot and reference_speed <= NAVI.CURVE_SHORT_SPOT_MAX_SPEED:
      return
    nearest = min(self.curves, key=lambda item: abs(item["target"] - target), default=None)
    if nearest is not None and abs(nearest["target"] - target) <= 2.0:
      nearest.update(target=target, span=curve["span"], curvature=curve["curvature"], speed=reference_speed)
    else:
      self.curves.append({"target": target, "span": curve["span"], "curvature": curve["curvature"], "speed": reference_speed})
    self.curves.sort(key=lambda item: item["target"])
    self.curves = self.curves[:NAVI.MAX_CURVES]

  def _update_curve_profile(self, cp, ret):
    ret.naviCurveDistance = 0.0
    ret.naviCurveSpeed = 0.0
    ret.naviCurveCurvature = 0.0
    ret.naviCurveRouteActive = self.curve_route_active
    ret.naviCurveRouteState = self.curve_route_state

    if self.profile_short is not None:
      timestamp = self._message_timestamp(cp, NAVI.PROFILE_SHORT_MSG)
      if timestamp > self.curve_timestamp:
        self.curve_timestamp = timestamp
        curve = self._decode_curve(self.profile_short)
        if curve is not None and timestamp > self.route_reset_timestamp:
          self._add_curve(curve)

    # Release each curvature spot as soon as its apex is passed. The following
    # lower-curvature spots then raise the target speed before the curve exit.
    if self.curves and self.curves[0]["target"] < self.total_distance:
      self.curves = [curve for curve in self.curves if curve["target"] >= self.total_distance]
    best_curve = None
    best_speed_squared = math.inf
    for curve in self.curves:
      if curve["speed"] >= 250:
        continue
      distance = curve["target"] - self.total_distance
      target_speed = max(self.curve_lower_limit, curve["speed"] * self.curve_speed_factor)
      safe_speed = UnitConverter.kph_to_ms(target_speed)
      decel_distance = max(0.0, distance - safe_speed * self.curve_control_end)
      preview_speed_squared = safe_speed ** 2 + 2 * self.curve_decel_rate * decel_distance
      if preview_speed_squared < best_speed_squared:
        best_speed_squared = preview_speed_squared
        best_curve = curve

    if best_curve is not None:
      ret.naviCurveDistance = best_curve["target"] - self.total_distance
      ret.naviCurveSpeed = best_curve["speed"]
      ret.naviCurveCurvature = best_curve["curvature"]

  @staticmethod
  def _classify_profile(profile: Mapping[str, int]) -> tuple[str, int, int] | None:
    if profile["profile_type"] != 16:
      return None

    value = profile["value"]
    if 0 < value <= 0x1ff:
      kind = value & 0xf
      speed_code = value >> 4
      if kind == 7 and profile["offset"] == 0 and 1 < speed_code <= 31:
        return "speed_limit_zone", (speed_code - 1) * 5, kind

    if not 0 < profile["offset"] <= NAVI.MAX_EVENT_DISTANCE:
      return None
    if value == 6:
      return "bump", 0, 6

    if not 0 < value < 0xffffffff:
      return None
    camera_code = value & 0x1ff
    kind = camera_code & 0xf
    speed_code = camera_code >> 4
    if kind not in NAVI.CAMERA_KINDS or not 1 < speed_code <= 31:
      return None
    return "camera", (speed_code - 1) * 5, kind

  def _add_event(self, event_type, speed, kind, offset):
    target = self.total_distance + offset
    for event in self.events:
      if event["type"] == event_type and event["speed"] == speed and event["kind"] == kind and abs(event["target"] - target) < 20:
        event["target"] = target
        break
    else:
      self.events.append({"type": event_type, "speed": speed, "kind": kind, "target": target})
    self.events.sort(key=lambda item: item["target"])
    del self.events[NAVI.MAX_EVENTS:]

  def _update_events(self, cp, ret, speed_limit_cam):
    ret.speedBumpDistance = 0.0
    ret.schoolZoneActive = False
    ret.naviActive = False
    ret.naviSectionActive = False
    ret.naviSpeed = 0.0
    profile_timestamp = self._message_timestamp(cp, self.profile_message)
    if self.wrapped:
      speed_limit_cam = self._update_wrapped_status(cp, ret, profile_timestamp)
    self.available = self.available or profile_timestamp > 0 or self.speed_zone_active
    ret.naviAvailable = self.available
    self.camera_target = None

    # 0x4B4 is periodic while the stock navigation is running. Its range
    # average speed is zero outside a section-camera zone and valid inside it.
    # It is therefore authoritative for the current section state; 0x4BE is
    # sparse future spot data and must not be used alone to hold this state.
    position_timestamp = self._message_timestamp(cp, NAVI.POSITION_MSG)
    position_seen = position_timestamp > 0
    position_recent = self._timestamp_recent(position_timestamp, getattr(cp, "last_update_nanos", position_timestamp),
                                             NAVI.POSITION_TIMEOUT_NS)
    range_avg_speed = (int(self.position.get("RANGE_AVG_SPEED", self.position.get("RangeAvgSpeed", 0)))
                       if position_recent and self.position is not None else 0)
    range_section_active = 0 < range_avg_speed < 511

    if self.segment is not None:
      timestamp = self._message_timestamp(cp, NAVI.SEGMENT_MSG)
      if timestamp > self.segment_timestamp:
        self.segment_timestamp = timestamp
        segment = self._decode_segment(self.segment)
        if segment["functional_road_class"] != 7:
          self.road_class = segment["functional_road_class"]
        if segment["calculated_route"] == 1:
          if self.curve_route_state != 1:
            self._clear_curves()
          self.curve_route_state = 1
          self.curve_route_active = True
        elif segment["calculated_route"] == 0:
          if self.curve_route_state != 0:
            self._clear_curves()
          self.curve_route_state = 0
          self.curve_route_active = False
        if segment["calculated_route"] == 2:
          self.curve_route_state = 2
          self.curve_route_active = False
          self.route_reset_timestamp = timestamp
          self._clear_events()
          self._clear_curves()
          self._clear_speed_zone()
          self._clear_school_zone()

    self._update_curve_profile(cp, ret)
    on_controlled_access_road = self._is_controlled_access_road()
    if on_controlled_access_road:
      self._clear_school_zone()
    if not (self.can_control or self.school_zone_control):
      return False

    if self.profile is not None:
      timestamp = profile_timestamp
      if timestamp > self.profile_timestamp:
        self.profile_timestamp = timestamp
        profile = self._decode_profile(self.profile)
        event = self._classify_profile(profile)
        if event is not None and timestamp > self.route_reset_timestamp:
          if event[0] == "speed_limit_zone" and not self.wrapped:
            if self.can_control and event[1] > 30:
              self.speed_zone_active = True
              self.speed_zone_speed = event[1]
            if self.school_zone_control:
              if event[1] == 30 and not on_controlled_access_road:
                self.school_zone_active = True
                self.school_zone_start_distance = self.total_distance
                self.school_zone_uses_camera_status = speed_limit_cam and ret.speedLimit == 30
              else:
                self._clear_school_zone()
          elif event[0] != "speed_limit_zone" and self.can_control and (not on_controlled_access_road or
                                     (event[0] != "bump" and not (event[0] == "camera" and event[1] == 30))):
            self._add_event(*event, profile["offset"])

    if position_seen and not self.wrapped:
      if not range_section_active or not self.can_control or 0 < ret.speedLimit <= 30:
        self._clear_speed_zone()
      elif 30 < ret.speedLimit < 255:
        self.speed_zone_active = True
        self.speed_zone_speed = ret.speedLimit

    bump = None
    cameras = []
    if self.events:
      self.events = [event for event in self.events
                     if event["target"] >= self.total_distance - NAVI.PASSED_EVENT_DISTANCE and
                     (not on_controlled_access_road or
                      (event["type"] != "bump" and not (event["type"] == "camera" and event["speed"] == 30)))]
      for event in self.events:
        if event["target"] > self.total_distance:
          if event["type"] == "camera":
            cameras.append(event)
          elif event["type"] == "bump" and bump is None:
            bump = event
      if bump is not None:
        ret.speedBumpDistance = bump["target"] - self.total_distance

    if self.speed_zone_active and not self.wrapped and (not position_seen and not speed_limit_cam):
      self._clear_speed_zone()

    if self.school_zone_active:
      camera_status_ended = (self.school_zone_uses_camera_status and
                             (not speed_limit_cam or ret.speedLimit != 30))
      distance_expired = self.total_distance - self.school_zone_start_distance >= NAVI.SCHOOL_ZONE_MAX_DISTANCE
      if camera_status_ended or distance_expired:
        self._clear_school_zone()

    if self.school_zone_control and self.school_zone_active and not on_controlled_access_road:
      ret.schoolZoneActive = True
      ret.speedLimit = 30
      if self.can_control:
        ret.naviActive = True
        ret.naviSpeed = 30
      return False

    if self.can_control and self.speed_zone_active:
      ret.naviActive = True
      ret.naviSectionActive = True
      ret.naviSpeed = self.speed_zone_speed

    if self.wrapped:
      if self.camera_status_event not in cameras:
        self.camera_status_event = None
      if self.camera_status_event is None and speed_limit_cam and self.camera_status_target is not None:
        max_target = self.camera_status_target + NAVI.CAMERA_MATCH_MARGIN
        self.camera_status_event = next((event for event in cameras
                                         if event["speed"] == self.camera_status_speed and
                                         event["target"] <= max_target), None)
      camera = self.camera_status_event
      if speed_limit_cam and self.can_control:
        ret.naviActive = True
        if ret.naviSpeed <= 0:
          ret.naviSpeed = self.camera_status_speed
    else:
      camera = cameras[0] if cameras else None
    if camera is not None:
      self.camera_target = camera["target"]
      ret.speedLimit = camera["speed"]
      ret.naviActive = True
      if ret.naviSpeed <= 0:
        ret.naviSpeed = camera["speed"]

    if bump is not None:
      ret.naviActive = True

    return camera is not None or (self.wrapped and speed_limit_cam)

  def _wrapped_message_fresh(self, cp, parser, name):
    if parser is None:
      return False
    timestamp = self._message_timestamp(parser, name)
    return self._timestamp_recent(timestamp, cp.last_update_nanos, NAVI.STATUS_TIMEOUT_NS) and not parser.bus_timeout

  def _update_wrapped_status(self, cp, ret, profile_timestamp):
    fresh = (self._wrapped_message_fresh(cp, cp, NAVI.WRAPPED_HDA_MSG) and
             self._wrapped_message_fresh(cp, self.cp_alt, NAVI.STATUS_MSG) and
             self.hda_info is not None and self.status is not None)
    raw_speed = int(self.hda_info["SPEED_LIMIT"]) if fresh else 0
    speed = raw_speed * (1.0 if self.is_metric else Conversions.MPH_TO_KPH)
    ret.speedLimit = speed if 0 < raw_speed < 255 else 0.0
    map_warning = fresh and int(self.hda_info["MapSource"]) == 2 and 0 < raw_speed < 255

    # Notification bits pulse. Retain an associated camera until its distance
    # passes, while fresh, unchanged map-warning data continues to authorize it.
    if self.camera_status_event is not None and self.camera_status_event["target"] <= self.total_distance:
      self.completed_camera_speed = self.camera_status_event["speed"]
      self.events = [event for event in self.events if event is not self.camera_status_event]
      self.camera_status_event = None
    previous_speed = self.camera_status_speed or self.completed_camera_speed
    if not map_warning or (previous_speed and speed != previous_speed):
      self.events = [event for event in self.events if event["type"] != "camera"]
      self.camera_status_event = None
      self.camera_status_target = None
      self.camera_status_speed = 0.0
      if self.profile is not None and profile_timestamp > self.profile_timestamp:
        profile_event = self._classify_profile(self._decode_profile(self.profile))
        if profile_event is not None and profile_event[0] == "camera":
          self.profile_timestamp = profile_timestamp
    if not map_warning or speed != self.completed_camera_speed:
      self.completed_camera_speed = 0.0
    warning = map_warning and self.completed_camera_speed == 0
    if warning:
      if self.camera_status_target is None:
        self.camera_status_target = self.total_distance + speed * self.speed_camera_distance_time
      self.camera_status_speed = speed

    if not fresh:
      self._clear_speed_zone()
      self.section_start_prev = True
    else:
      start = bool(self.status["SECTION_ALERT"])
      rising = start and not self.section_start_prev
      self.section_start_prev = start
      section_speed = int(self.status["SPEED_LIMIT"])
      valid_limit = (self.can_control and 30 < section_speed <= 150 and section_speed % 5 == 0 and
                     section_speed == raw_speed and int(self.hda_info["MapSource"]) == 2)
      if not valid_limit or (self.speed_zone_active and self.speed_zone_speed != speed):
        self._clear_speed_zone()
      if valid_limit and rising:
        self.speed_zone_active = True
        self.speed_zone_speed = speed
    return warning

  def update_speed_limit(self, ret, speed_limit_cam, distance_time_changed=None):
    if self._is_controlled_access_road() and ret.speedLimit == 30:
      speed_limit_cam = False
    self.total_distance += ret.vEgo * DT_CTRL
    if ret.speedLimit > 0 and speed_limit_cam and self.can_control and self.camera_target is not None:
      self.speed_limit_distance = self.camera_target
      ret.speedLimitDistance = max(0.0, self.speed_limit_distance - self.total_distance)
    elif ret.speedLimit > 0 and speed_limit_cam:
      if distance_time_changed or self.speed_limit_distance <= self.total_distance:
        self.speed_limit_distance = self.total_distance + ret.speedLimit * self.speed_camera_distance_time
      self.speed_limit_distance = max(self.total_distance + 1, self.speed_limit_distance)
      ret.speedLimitDistance = self.speed_limit_distance - self.total_distance
    else:
      self.speed_limit_distance = self.total_distance
      ret.speedLimitDistance = 0.0

  def update(self, cp, ret, speed_limit_cam, position, segment, profile, profile_short=None, hda_info=None,
             cp_alt=None, status=None, is_metric=True):
    if not self.wrapped and hda_info is not None:
      # The parser retains 0x4A3 after the head unit stops sending it.
      timestamp = self._message_timestamp(cp, NAVI.HDA_MSG)
      if not self._timestamp_recent(timestamp, cp.last_update_nanos, NAVI.STATUS_TIMEOUT_NS):
        hda_info = None
        speed_limit_cam = False
        ret.speedLimit = 0.0
    self.hda_info = hda_info
    self.position = position
    self.segment = segment
    self.profile_short = profile_short
    self.profile = profile
    self.cp_alt = cp_alt
    self.status = status
    self.is_metric = is_metric

    speed_limit_cam = self._update_events(cp, ret, speed_limit_cam) or speed_limit_cam
    self.update_speed_limit(ret, speed_limit_cam)
    return speed_limit_cam
