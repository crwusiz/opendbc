import copy
from collections.abc import Mapping
from dataclasses import dataclass, field
from math import isfinite
from types import MappingProxyType

import numpy as np

from opendbc.car import CanBusBase, DT_CTRL
from opendbc.car.crc import CRC16_XMODEM
from opendbc.car.hyundai.values import CAR, Buttons, HyundaiFlags, HyundaiExFlags
from opendbc.car.hyundai.navi_state import NAVI

from openpilot.cereal import log
from openpilot.common.params import Params
from openpilot.selfdrive.addon.navi_controller import SpeedLimiter

LaneChangeState = log.LaneChangeState
LaneChangeDirection = log.LaneChangeDirection
TurnDirection = log.Desire


@dataclass(frozen=True, slots=True)
class BlinkHoldConfig:
  cross_near_m: float = 1.0
  cross_jump_m: float = 1.5
  release_progress: float = 0.6


BLINK_HOLD = BlinkHoldConfig()


@dataclass(frozen=True, slots=True)
class LaneLineConfig:
  valid_colors: tuple[int, ...] = (1, 2, 3)
  color_factor: int = 10
  dashed_types: tuple[int, ...] = (0, 5)
  hide_frames: int = round(1.0 / DT_CTRL)
  hide_probability: float = float(np.float32(0.08))
  show_probability: float = float(np.float32(0.12))
  clear_frames: int = round(0.7 / DT_CTRL)
  flash_frames: int = 50
  unseen: int = 14  # Ordinary absence, distinct from the off phase of a departure warning.
  departure_off: int = 1
  warning: int = 4
  dashed: int = 8
  dashed_available: int = 10
  solid: int = 2
  solid_available: int = 6
  curvature_step_deg: int = 3
  max_curvature: int = 15


LANE_LINE = LaneLineConfig()


@dataclass(frozen=True, slots=True)
class LanePositionConfig:
  center: int = 15
  span: int = 30
  half_width_m: float = 1.7
  valid_quality: tuple[int, ...] = (2, 3)
  invalid_position_m: float = 2.0248375


LANE_POSITION = LanePositionConfig()


@dataclass(frozen=True, slots=True)
class CcncConfig:
  display_addr: int = 0x161
  radar_addr: int = 0x162
  hdp_icon_cars: tuple[CAR, ...] = (CAR.HYUNDAI_IONIQ5_PE, CAR.HYUNDAI_GRANDEUR_GN7, CAR.KIA_EV4)


CCNC = CcncConfig()


@dataclass(frozen=True, slots=True)
class BackgroundConfig:
  traffic: Mapping[int, int] = field(default_factory=lambda: MappingProxyType({1: 5, 2: 8}))  # Steady red and green observed on the IONIQ 5 PE cluster.
  green_frames: int = round(2.0 / DT_CTRL)
  hazard: int = 6
  turn_signal: int = 4
  enabled: int = 1
  available: int = 3
  off: int = 7


BACKGROUND = BackgroundConfig()


@dataclass(frozen=True, slots=True)
class AlertConfig:
  engage_popup: int = 19
  disengage_popup: int = 21
  popup_frames: int = round(2.0 / DT_CTRL)
  chime_frames: int = round(1.0 / DT_CTRL)
  hands_on_2: tuple[int, ...] = (1, 2)
  hands_on_3: int = 26
  preserve_sounds_2: tuple[int, ...] = (7, 8, 9, 10, 14, 21)
  hide_daw_2: tuple[int, ...] = (1, 2, 5, 6, 10, 21, 22)
  suppress_2: tuple[int, ...] = (5, 6, 22)
  suppress_3: tuple[int, ...] = (3, 4, 17, 19, 20, 27, 28)
  suppress_5: tuple[int, ...] = (1, 3, 4, 5)
  events_4: Mapping[str, int] = field(default_factory=lambda: MappingProxyType({
    "speedTooHigh": 83,
    **dict.fromkeys(("controlsMismatch", "canError", "canBusMissing", "vehicleSensorsInvalid", "relayMalfunction",
                     "locationdPermanentError", "paramsdPermanentError"), 147),
  }))
  check_surroundings: int = 18
  double_chime: int = 2


ALERT = AlertConfig()


@dataclass(frozen=True, slots=True)
class RadarConfig:
  sensors: Mapping[str, str] = field(default_factory=lambda: MappingProxyType({"ff": "FF", "lf": "LF", "rf": "RF", "lr": "LR", "rr": "RR"}))
  blink_pairs: tuple[tuple[str, str], ...] = (("LR_DETECT", "LR_DETECT_DISTANCE"), ("RR_DETECT", "RR_DETECT_DISTANCE"))
  display_distance_m: float = 30.0
  min_distance_m: float = 14.0
  max_interval_frames: int = 100
  gray_car: int = 3
  white_car: int = 4


RADAR = RadarConfig()


class CcncDisplay:
  def __init__(self):
    self.was_enabled: bool | None = None
    self.popup_until = 0
    self.traffic_state = 0
    self.green_until = 0
    self.event = ""
    self.chime_until = 0

  def update(self, frame, enabled, hud):
    # Use the control clock even when a camera display frame is missing.
    if self.was_enabled is not None and enabled != self.was_enabled:
      self.popup_until = frame + ALERT.popup_frames
    self.was_enabled = enabled

    traffic = hud.trafficState
    if traffic == 2 and self.traffic_state != 2:
      self.green_until = frame + BACKGROUND.green_frames
    self.traffic_state = traffic

    event = hud.alertType.partition("/")[0]
    if event == "steerSaturated" and self.event != event:
      self.chime_until = frame + ALERT.chime_frames
    self.event = event

  def background(self, frame, out):
    # Keep the cluster's native hazard and turn signal flashes visible.
    if out.leftBlinker and out.rightBlinker:
      return BACKGROUND.hazard
    if out.leftBlinker or out.rightBlinker:
      return BACKGROUND.turn_signal
    if self.traffic_state == 1 or (self.traffic_state == 2 and frame < self.green_until):
      return BACKGROUND.traffic[self.traffic_state]
    if self.was_enabled:
      return BACKGROUND.enabled
    return BACKGROUND.available if out.cruiseState.available else BACKGROUND.off

  def apply_alerts(self, values, frame):
    # Filter only the outgoing copy. Keep the local hands-on and takeover popups.
    alert2, alert3 = values["ALERTS_2"], values["ALERTS_3"]
    hands_on = alert2 in ALERT.hands_on_2 or alert3 == ALERT.hands_on_3
    preserve_sounds = values["ALERTS_1"] != 0 or alert2 in ALERT.preserve_sounds_2
    if alert2 in ALERT.hide_daw_2:
      values["DAW_ICON"] = 0
    if alert2 in ALERT.suppress_2:
      values["ALERTS_2"] = 0

    # The four sound channels belong to this camera frame. Never latch a previous chime.
    if not preserve_sounds:
      values["SOUNDS_1"] = 0
      values["SOUNDS_4"] = 0

      if hands_on:
        values["SOUNDS_2"] = 0
        if alert2 in ALERT.hands_on_2:
          values["ALERTS_2"] = 0
        if alert3 == ALERT.hands_on_3:
          values["ALERTS_3"] = 0

    if alert3 in ALERT.suppress_3:
      values["ALERTS_3"] = 0
      if not preserve_sounds:
        values["SOUNDS_3"] = 0
    if values["ALERTS_5"] in ALERT.suppress_5:
      values["ALERTS_5"] = 0

    if not values["ALERTS_4"] and self.event in ALERT.events_4:
      values["ALERTS_4"] = ALERT.events_4[self.event]
    if frame < self.popup_until and not values["ALERTS_5"]:
      values["ALERTS_5"] = ALERT.engage_popup if self.was_enabled else ALERT.disengage_popup
    if self.event == "steerSaturated" and not values["ALERTS_3"] and not (preserve_sounds or hands_on):
      values["ALERTS_3"] = ALERT.check_surroundings
      if frame < self.chime_until and not values["SOUNDS_3"]:
        values["SOUNDS_4"] = ALERT.double_chime


class BlinkerHold:
  def __init__(self):
    self.desire = 0
    self.closest_line = float("inf")
    self.crossed = False
    self.released = False

  def update(self, model, desire):
    if desire != self.desire:
      self.desire = desire
      self.closest_line = float("inf")
      self.crossed = False
      self.released = False
    if desire not in (3, 4) or self.released:
      return 0

    lines = model.laneLines
    if len(lines) < 3 or not len(lines[1].y) or not len(lines[2].y):
      return desire
    target, other = (1, 2) if desire == 3 else (2, 1)
    target_distance, other_distance = abs(lines[target].y[0]), abs(lines[other].y[0])
    if not (isfinite(target_distance) and isfinite(other_distance)):
      return desire

    # The model can relabel the crossed line over several frames. Compare
    # with the closest approach to spot that change.
    self.closest_line = min(self.closest_line, target_distance)
    if self.closest_line < BLINK_HOLD.cross_near_m and target_distance - self.closest_line > BLINK_HOLD.cross_jump_m:
      self.crossed = True
    lane_width = target_distance + other_distance
    if self.crossed and lane_width > 0 and other_distance >= (BLINK_HOLD.release_progress - 0.5) * lane_width:
      self.released = True
      return 0
    return desire


class LaneLineVisibility:
  def __init__(self):
    self.hidden = False
    self.low_since: int | None = None

  def update(self, probability, frame, lane_line=0):
    if probability is None:
      return lane_line > 0
    if not isfinite(probability) or not 0.0 <= probability <= 1.0:
      self.hidden, self.low_since = True, None
    elif probability >= LANE_LINE.show_probability:
      self.hidden, self.low_since = False, None
    elif probability < LANE_LINE.hide_probability:
      if self.low_since is None:
        self.low_since = frame
      self.hidden = self.hidden or frame - self.low_since >= LANE_LINE.hide_frames
    else:
      self.low_since = None
    return not self.hidden


class LaneLineWarning:
  def __init__(self):
    self.active = False
    self.clear_start_frame: int | None = None

  def update(self, warning: bool, frame: int) -> bool:
    # Show warnings immediately; release only after continuously clear input.
    if warning:
      self.active = True
      self.clear_start_frame = None
    elif self.active:
      if self.clear_start_frame is None:
        self.clear_start_frame = frame
      if frame - self.clear_start_frame >= LANE_LINE.clear_frames:
        self.active = False
        self.clear_start_frame = None
    return self.active


class CanBus(CanBusBase):
  def __init__(self, CP, fingerprint=None, lka_steering=None) -> None:
    super().__init__(CP, fingerprint)

    if lka_steering is None:
      lka_steering = CP.flags & HyundaiFlags.CANFD_LKA_STEER_MSG.value if CP is not None else False

    # On the CAN-FD platforms, the LKAS camera is on both A-CAN and E-CAN. LKA steering cars
    # have a different harness than the LFA steering variants in order to split
    # a different bus, since the steering is done by different ECUs.
    self._a, self._e = 1, 0
    if lka_steering and not Params().get_bool("CameraSccEnable"):  #배선개조는 무조건 Bus0가 ECAN임.
      self._a, self._e = 0, 1

    self._a += self.offset
    self._e += self.offset
    self._cam = 2 + self.offset

  @property
  def ECAN(self):
    return self._e

  @property
  def ACAN(self):
    return self._a

  @property
  def CAM(self):
    return self._cam


def create_steering_messages(packer, CP, CC, CS, CAN, frame, lat_active, apply_torque, apply_angle, angle_max_torque):
  enabled = CC.enabled
  angle_control = CP.flags & HyundaiFlags.CANFD_ANGLE_STEER_MSG
  camera_scc = CP.flags & HyundaiFlags.CANFD_CAMERA_SCC

  common_values = {
    "LKA_OptUsmSta": 2,
    "LKA_ICON": 2 if enabled else 1,
    "StrTqReqVal": apply_torque,
    "LKA_SysWrn": 0,
    "ActToiSta": 1 if lat_active else 0,
    "LKA_UsmMod": 0,  # hide LKAS settings
    "LKA_RcgSta": 0,
    "Damping_Gain": 100,  # can potentially tune for better perf [3, 200]
  }

  lfa_values = copy.copy(common_values)

  lkas_values = copy.copy(common_values)

  # For cars with an ADAS ECU (commonly HDA2), by sending LKAS actuation messages we're
  # telling the ADAS ECU to forward our steering and disable stock LFA lane centering.
  ret = []

  values = copy.copy(CS.mdps_info)
  if angle_control:
    if CS.lfa_alt_info is not None:
      values["ADAS_ActiveStat_Lv2"] = CS.lfa_alt_info["ADAS_AngleActiveStat_Lv2"]
  else:
    if CS.lfa_info is not None:
      values["LKA_RcgSta"] = 1 if CS.lfa_info["ActToiSta"] == 1 else 0

  if frame % 1000 < 40:
    values["OutTorque"] += 220
  ret.append(packer.make_can_msg("MDPS", CAN.CAM, values))

  if frame % 10 == 0:
    if CP.exFlags & HyundaiExFlags.HOD:
      values = copy.copy(CS.hod_info)
      if frame % 1000 < 40:
        values["TOUCH_DETECT"] = 3
        values["TOUCH1"] = 50
        values["TOUCH2"] = 50
        values["CHECKSUM_"] = 0
        dat = packer.make_can_msg("HANDS_ON_DETECTION", 0, values)[1]
        values["CHECKSUM_"] = hyundai_crc8(dat[1:8])

      ret.append(packer.make_can_msg("HANDS_ON_DETECTION", CAN.CAM, values))

  if angle_control:
    if camera_scc:
      lfa_values |= {
        "LKA_OptUsmSta": 0,  # TODO: not used by the stock system
        "StrTqReqVal": 0,  # we don't use torque
        "ActToiSta": 0,  # we don't use torque
        # this goes 0 when LFA lane changes, 3 when LKA_ICON is >=green
        "LKA_RcgSta": 3 if lat_active else 0,
        #"ADAS_AngleReq": 0,
        #"ADAS_AngleActiveStat_Lv2": 0,
        #"ADAS_AngleTorqueGain": 0,
      }

      values = {
        "ADAS_AngleReq": apply_angle,
        "ADAS_AngleActiveStat_Lv2": 2 if lat_active else 1,
        "ADAS_AngleTorqueGain": angle_max_torque if lat_active else 0,
      }
      ret.append(packer.make_can_msg("LFA_ALT", CAN.ECAN, values))

    else:
      lkas_values |= {
        "LKA_OptUsmSta": 0,  # TODO: not used by the stock system
        "StrTqReqVal": 0,  # we don't use torque
        "ActToiSta": 0,  # we don't use torque
        # this goes 0 when LFA lane changes, 3 when LKA_ICON is >=green
        "LKA_RcgSta": 3 if lat_active else 0,
        "ADAS_AngleReq": apply_angle,
        "ADAS_AngleActiveStat_Lv2": 2 if lat_active else 1,
        "ADAS_AngleTorqueGain": angle_max_torque if lat_active else 0,
      }

    if CP.flags & HyundaiFlags.CANFD_LKA_STEER_MSG:
      lkas_msg = "LKAS_ALT" if CP.flags & HyundaiFlags.CANFD_LKA_STEER_MSG_ALT else "LKAS"
      if CP.openpilotLongitudinalControl:
        ret.append(packer.make_can_msg("LFA", CAN.ECAN, lfa_values))
      if not (CP.flags & HyundaiFlags.CANFD_CAMERA_SCC):
        ret.append(packer.make_can_msg(lkas_msg, CAN.ACAN, lkas_values))
    else:
      ret.append(packer.make_can_msg("LFA", CAN.ECAN, lfa_values))

  return ret


def create_suppress_lfa(packer, CP, CC, CS, CAN):
  enabled = CC.enabled
  #lfa_block_msg = CS.lfa_block_msg
  #lka_steering_alt = CP.flags & HyundaiFlags.CANFD_LKA_STEER_MSG_ALT
  #suppress_msg = "CAM_0x362" if lka_steering_alt else "CAM_0x2a4"
  #msg_bytes = 32 if lka_steering_alt else 24
  #values = {f"BYTE{i}": lfa_block_msg[f"BYTE{i}"] for i in range(3, msg_bytes) if i != 7}

  if CS.msg_0x362 is not None:
    suppress_msg = "CAM_0x362"
    lfa_block_msg = CS.msg_0x362
  elif CS.msg_0x2a4 is not None:
    suppress_msg = "CAM_0x2a4"
    lfa_block_msg = CS.msg_0x2a4
  else:
    return []

  values = copy.copy(lfa_block_msg)
  values["COUNTER"] = lfa_block_msg["COUNTER"]
  values["SET_ME_0"] = 0
  values["SET_ME_0_2"] = 0
  values["LEFT_LANE_LINE"] = 0 if enabled else 3
  values["RIGHT_LANE_LINE"] = 0 if enabled else 3
  return [packer.make_can_msg(suppress_msg, CAN.ACAN, values)]


def create_buttons(packer, CP, CAN, cnt, btn):
  values = {
    "COUNTER": cnt,
    "SET_ME_1": 1,
    "CRUISE_BUTTONS": btn,
  }
  bus = CAN.ECAN if CP.flags & HyundaiFlags.CANFD_LKA_STEER_MSG else CAN.CAM
  return packer.make_can_msg("CRUISE_BUTTONS", bus, values)


def create_buttons_canfd_alt(packer, CP, CAN, cnt, btn):
  values = {
    "COUNTER": cnt % 256,
    "CRUISE_BUTTONS": btn,
  }
  bus = CAN.ECAN if CP.flags & HyundaiFlags.CANFD_LKA_STEER_MSG else CAN.CAM
  return packer.make_can_msg("CRUISE_BUTTONS_ALT", bus, values)


def create_acc_cancel(packer, CP, CS, CAN):
  cruise_info_copy = CS.cruise_info
  camera_scc = CP.flags & HyundaiFlags.CANFD_CAMERA_SCC

  # CAN FD camera-based SCC requires additional signals to be preserved
  # verbatim from the previous SCC_CONTROL frame to avoid checksum or
  # state validation faults. Classic CAN SCC only validates a subset.
  if camera_scc:
    values = {s: cruise_info_copy[s] for s in [
      "COUNTER",
      "CHECKSUM",
      "SysFailStat",
      "MainMode_ACC",
      "ACCMode",
      "TakeoverReq",
      "InfoDisplay",
      "AlertDisplay",
      "DistanceGapSet",
      "VSetDis",
    ]}
  else:
    values = {s: cruise_info_copy[s] for s in [
      "COUNTER",
      "CHECKSUM",
      "ACCMode",
      "VSetDis",
      "InfoDisplay",
    ]}
  values.update({
    "ACCMode": 4,
    "AccelRequestRaw": 0.0,
    "AccelRequest": 0.0,
  })
  return packer.make_can_msg("SCC_CONTROL", CAN.ECAN, values)


def create_lfahda_cluster(packer, CC, CS, CAN):
  stock = CS.lfahda_cluster_info
  if stock is None:
    return []

  # Preserve camera popups and warning sounds. The packer owns the 20 Hz TX counter.
  values = {
    "HDA_CntrlModSta": 2 if CC.longActive else 0,
    "HDA_LFA_SymSta": 2 if CC.latActive else 0,
    "HDA_InfoPUDis": stock.get("HDA_InfoPUDis", 0),
    "HDA_InfoPUDis1": stock.get("HDA_InfoPUDis1", 0),
    "HDA_LFA_WrnSnd": stock.get("HDA_LFA_WrnSnd", 0),
  }
  return [packer.make_can_msg("LFAHDA_CLUSTER", CAN.ECAN, values)]


def create_acc_control(packer, CP, CC, CS, CAN, accel_last, accel, stopping, set_speed, hud):
  enabled = CC.enabled
  gas_override = CC.cruiseControl.override
  camera_scc = CP.flags & HyundaiFlags.CANFD_CAMERA_SCC

  jerk = 5
  jn = jerk / 50
  if not enabled or gas_override:
    a_val, a_raw = 0, 0
  else:
    a_raw = accel
    a_val = np.clip(accel, accel_last - jn, accel_last + jn)

  if camera_scc:
    values = copy.copy(CS.cruise_info)
    values |= {
      "ACCMode": 0 if not enabled else (2 if gas_override else 1),
      "MainMode_ACC": 1,
      "StopReq": 1 if stopping else 0,
      "AccelRequest": a_val,
      "AccelRequestRaw": a_raw,
      "VSetDis": set_speed,
      "JerkUpperLimit": jerk if enabled else 1,
      "JerkLowerLimit": 3.0,

      #"ObjectDistance": 1,
      "NSCC_MainStat": 2,
      "SET_ME_TMP_64": 0x64,
      "DistanceGapSet": hud.leadDistanceBars,
      "InfoDisplay": 4 if stopping and CS.out.aEgo > -0.3 else 0,

      "AlertDisplay": 0,
      "TakeoverReq": 0,
      "AccelLimitBandUpper": 0,
      "AccelLimitBandLower": 0,
      "SysFailStat": 0,
    }

    hud_lead_info = 0
    if hud.leadVisible:
      hud_lead_info = 1 if values["ObjectRelativeSpeed"] > 0 else 2
    values["ObjectStat"] = hud_lead_info

  else:
    values = {
      "ACCMode": 0 if not enabled else (2 if gas_override else 1),
      "MainMode_ACC": 1,
      "StopReq": 1 if stopping else 0,
      "AccelRequest": a_val,
      "AccelRequestRaw": a_raw,
      "VSetDis": set_speed,
      "JerkUpperLimit": jerk if enabled else 1,
      "JerkLowerLimit": 3.0,

      "ObjectStat": 2,
      "NSCC_MainStat": 2,
      "ObjectRelativeSpeed": 0,
      "SET_ME_TMP_64": 0x64,
      "DistanceGapSet": hud.leadDistanceBars,
      "InfoDisplay": 4 if stopping and CS.out.cruiseState.standstill else 0,
    }

    # fixes auto regen stuck on max for hybrids, should probably apply to all cars
    values.update(
      {"ObjectDistance": 1} if CS.cruise_info is None else {s: CS.cruise_info[s] for s in ["ObjectDistance", "ObjectRelativeSpeed"]})

  return packer.make_can_msg("SCC_CONTROL", CAN.ECAN, values)


def create_spas_messages(packer, CC, CAN):
  direction = 3 if CC.leftBlinker else 4 if CC.rightBlinker else 0
  return [
    packer.make_can_msg("SPAS1", CAN.ECAN, {}),
    packer.make_can_msg("SPAS2", CAN.ECAN, {"BLINKER_CONTROL": direction}),
  ]


def create_fca_warning_light(packer, CP, CAN, frame):
  ret = []
  if CP.flags & HyundaiFlags.CANFD_CAMERA_SCC.value:
    return ret
  if frame % 2 == 0:
    values = {
      'AEB_SETTING': 0x1,  # show AEB disabled icon
      'SET_ME_2': 0x2,
      'SET_ME_FF': 0xff,
      'SET_ME_FC': 0xfc,
      'SET_ME_9': 0x9,
    }
    ret.append(packer.make_can_msg("ADRV_0x160", CAN.ECAN, values))
  return ret


def _copy_camera_buttons(CP, CS):
  if CS.cruise_buttons_msg is None:
    return False
  if CS.cruise_btns_msg_canfd != "CRUISE_BUTTONS":
    return True
  # The LKA longitudinal safety configuration does not allow 0x1CF on
  # CAM. The original switch frame already has its own forwarding path.
  # Do not duplicate it or redirect it to another bus.
  if CP.flags & HyundaiFlags.CANFD_LKA_STEER_MSG and CP.openpilotLongitudinalControl:
    return False
  return CS.cruise_buttons_msg.get("CRUISE_BUTTONS", Buttons.NONE) != Buttons.NONE


def create_adrv_messages(packer, CP, CC, CS, md, CAN, frame, set_speed, hud):
  main_enabled = CS.out.cruiseState.available
  cruise_enabled = CC.enabled
  lat_active = CC.latActive
  ccnc = CP.exFlags & HyundaiExFlags.CCNC
  speed_limiter = SpeedLimiter.instance()
  speed_limiter.recv()
  nav_active = speed_limiter.get_active()
  nav_icon_available = bool(nav_active) or getattr(CS.out, "naviAvailable", False)
  hdp_active = cruise_enabled and nav_active
  enable_corner_radar = CP.flags & HyundaiFlags.CANFD_LKA_STEER_MSG
  desire = md.meta.desire.raw if md is not None else 0

  # messages needed to car happy after disabling
  # the ADAS Driving ECU to do longitudinal control

  ret = []
  if CP.flags & HyundaiFlags.CANFD_CAMERA_SCC:
    HDA_CntrlModSta = 0
    if CS.lfahda_cluster_info is not None:
      HDA_CntrlModSta = CS.lfahda_cluster_info["HDA_CntrlModSta"]

    if frame % 2 == 0 and _copy_camera_buttons(CP, CS):
      values = copy.copy(CS.cruise_buttons_msg)
      if CS.lfahda_cluster_info is not None and CS.lfahda_cluster_info["HDA_LFA_SymSta"] == 0 and 0 < frame % 200 < 12:
        values["LDA_BTN"] = 1

      if CC.enabled and not CS.MainMode_ACC and 10 < frame % 200 <= 16 and CS.out.vEgo > 3.:
        values["ADAPTIVE_CRUISE_MAIN_BTN"] = 1
      elif CS.adrv_msg_1ea is not None and CS.adrv_msg_1ea["HDA_MODE2"] == 0:  # if corner radar is disabled, send main btn
        if 10 < frame % 1000 <= 16 and CS.out.vEgo > 3:
          values["ADAPTIVE_CRUISE_MAIN_BTN"] = 1
      else:
        values["ADAPTIVE_CRUISE_MAIN_BTN"] = 0

      ret.append(packer.make_can_msg(CS.cruise_btns_msg_canfd, CAN.CAM, values))

    if frame % 2 == 0 and CS.adrv_msg_160 is not None:
        values = copy.copy(CS.adrv_msg_160)
        ret.append(packer.make_can_msg("ADRV_0x160", CAN.ECAN, values))

    if ccnc and CS.ccnc_msg_161 is not None:
      CS.ccnc_display.update(frame, cruise_enabled, hud)
    if ccnc and CS.ccnc_msg_161 is not None and CCNC.display_addr in CS.ccnc_display_updates:
      lane_highlight = 0
      if lat_active:
        lane_highlight = 4 if hud.leftLaneDepart or hud.rightLaneDepart else 3 if hdp_active else 1

      values = copy.copy(CS.ccnc_msg_161)
      CS.ccnc_display.apply_alerts(values, frame)
      values |= {
        "SETSPEED": 6 if hdp_active else 3 if main_enabled else 0,
        "SETSPEED_HUD": 5 if hdp_active else 2 if cruise_enabled else 1,
        "vSetDis": set_speed,

        "DISTANCE": 4 if hdp_active else hud.leadDistanceBars,
        "DISTANCE_LEAD": 2 if cruise_enabled and hud.leadVisible else 0,
        "DISTANCE_CAR": 3 if hdp_active else 2 if cruise_enabled else 1 if main_enabled else 0,
        "DISTANCE_SPACING": 5 if hdp_active else 1 if cruise_enabled else 0,

        "TARGET": 1 if cruise_enabled else 0,
        "TARGET_DISTANCE": int(hud.leadDistance),

        "BACKGROUND": CS.ccnc_display.background(frame, CS.out),
        "LANE_HIGHLIGHT": lane_highlight,
        "LANE_HIGHLIGHT_DISTANCE": 50.0 if lane_highlight else 0.0,
        "CENTERLINE": 1 if HDA_CntrlModSta > 0 else 0, #lat_active else 0,
        "CAR_CIRCLE": 2 if hdp_active else 1 if lat_active else 0,

        "NAV_ICON": 2 if nav_icon_available and cruise_enabled else 1 if main_enabled and nav_icon_available else 0,
        "HDA_ICON": 5 if hdp_active else 2 if lat_active else 1,
        "LFA_ICON": 5 if hdp_active else 2 if lat_active else 1,
        "LKA_ICON": 4 if lat_active else 3,
        "FCA_ALT_ICON": 0,

        "LCA_LEFT_ARROW": 2 if CS.out.leftBlinker else 0,
        "LCA_RIGHT_ARROW": 2 if CS.out.rightBlinker else 0,

        "LCA_LEFT_ICON": 1 if CS.out.leftBlindspot else 2,
        "LCA_RIGHT_ICON": 1 if CS.out.rightBlindspot else 2,
      }

      if md is not None:
        desire_raw = md.meta.desire.raw
        values["LANE_LEFT"] = 1 if desire_raw in (1, 3) else 0
        values["LANE_RIGHT"] = 1 if desire_raw in (2, 4) else 0

      _make_ccnc_values(
        values, CS, lat_active, frame, hud,
        lane_line=True,
        corner_radar=False,
        desire=0
      )

      # Use the detected marking type regardless of line color. Types 0 and 5 are dashed.
      lane_line_warn_left = CS.out.leftLaneLine > 0 and CS.out.leftLaneLine % LANE_LINE.color_factor not in LANE_LINE.dashed_types
      lane_line_warn_right = CS.out.rightLaneLine > 0 and CS.out.rightLaneLine % LANE_LINE.color_factor not in LANE_LINE.dashed_types

      lane_line_warn_left = CS.left_lane_line_warning.update(lane_line_warn_left or CS.out.leftBlindspot, frame)
      lane_line_warn_right = CS.right_lane_line_warning.update(lane_line_warn_right or CS.out.rightBlindspot, frame)

      lane_line_probs = getattr(md, "laneLineProbs", ()) if md is not None else ()
      left_seen = CS.left_lane_line_visibility.update(
        lane_line_probs[1] if len(lane_line_probs) > 1 else None, frame, CS.out.leftLaneLine)
      right_seen = CS.right_lane_line_visibility.update(
        lane_line_probs[2] if len(lane_line_probs) > 2 else None, frame, CS.out.rightLaneLine)
      values["LANELINE_LEFT"] = _get_lane_value(
        lane_line_warn_left, CS.out.leftBlindspot, hud.leftLaneDepart, hud.leftLaneVisible and left_seen, frame,
        lane_change_available=md is not None and getattr(md.meta, "laneChangeAvailableLeft", False),
        lane_line=CS.out.leftLaneLine,
      )
      values["LANELINE_RIGHT"] = _get_lane_value(
        lane_line_warn_right, CS.out.rightBlindspot, hud.rightLaneDepart, hud.rightLaneVisible and right_seen, frame,
        lane_change_available=md is not None and getattr(md.meta, "laneChangeAvailableRight", False),
        lane_line=CS.out.rightLaneLine,
      )

      if lat_active and (CS.out.leftBlinker or CS.out.rightBlinker):
        _apply_lane_positions(values, CS)

      ret.append(packer.make_can_msg("CCNC_0x161", CAN.ECAN, values))
      CS.ccnc_display_updates.remove(CCNC.display_addr)

    if ccnc and CS.ccnc_msg_162 is not None and CCNC.radar_addr in CS.ccnc_display_updates:
      values = copy.copy(CS.ccnc_msg_162)
      if CP.carFingerprint in CCNC.hdp_icon_cars and (cruise_enabled or lat_active):
        values["HDP_ICON"] = 1

      _make_ccnc_values(
        values, CS, lat_active, frame, hud,
        lane_line=False,
        corner_radar=True,
        desire=0,
        blink_pairs=RADAR.blink_pairs,
      )

      if hud.leftLaneDepart or hud.rightLaneDepart:
        values["VIBRATE"] = 1

      ret.append(packer.make_can_msg("CCNC_0x162", CAN.ECAN, values))
      CS.ccnc_display_updates.remove(CCNC.radar_addr)

    if frame % 5 == 0 and CS.adrv_msg_1ea is not None:
      values = copy.copy(CS.adrv_msg_1ea)
      hold_desire = desire if lat_active and not CC.cruiseControl.cancel else 0
      hold = CS.blinker_hold.update(md, hold_desire)
      if CP.flags & HyundaiFlags.CANFD_SPAS_BLINKERS and hud.suppressBlinkerHold:
        hold = 0
      values['LEFT_BLINK_HOLD'] = int(hold == 3)
      values['RIGHT_BLINK_HOLD'] = int(hold == 4)

      _make_ccnc_values(
        values, CS, lat_active, frame, hud,
        lane_line=True,
        corner_radar=True,
        desire=desire,
        blink_pairs=RADAR.blink_pairs,
      )

      ret.append(packer.make_can_msg("ADRV_0x1ea", CAN.ECAN, values))

    if enable_corner_radar > 0 and HDA_CntrlModSta == 0:
      if frame % 500 in [10, 20, 30]:
        values = {
          'BYTE_1': 0,
          'BYTE_2': 0,
          'BYTE_3': 0x80,
          'BYTE_4': 0x8A,
          'BYTE_5': 0x32,
          'BYTE_6': 0x30,
          'BYTE_7': 0x01,
          'BYTE_8': 0x00,
        }
        ret.append(packer.make_can_msg(NAVI.SEGMENT_MSG, CAN.CAM, values))
      elif frame % 500 in [40, 50, 60]:
        values = {
          'BYTE_1': 0xff,
          'BYTE_2': 0xff,
          'BYTE_3': 0xff,
          'BYTE_4': 0xff,
          'BYTE_5': 0xff,
          'BYTE_6': 0xff,
          'BYTE_7': 0xff,
          'BYTE_8': 0xff,
        }
        ret.append(packer.make_can_msg(NAVI.SEGMENT_MSG, CAN.CAM, values))

    return ret

  else:

    ret.extend(create_fca_warning_light(packer, CP, CAN, frame))
    if frame % 5 == 0:
      values = {
        #'HDA_MODE1': 0x8,
        'HDA_MODE2': 0x1,
        #'SET_ME_FF': 0xff,
      }
      ret.append(packer.make_can_msg("ADRV_0x1ea", CAN.ECAN, values))

      values = {
        'SET_ME_E1': 0xe1,
        #'SET_ME_3A': 0x3a,
      }
      ret.append(packer.make_can_msg("ADRV_0x200", CAN.ECAN, values))

    if frame % 20 == 0:
      values = {
        'SET_ME_15': 0x15,
      }
      ret.append(packer.make_can_msg("ADRV_0x345", CAN.ECAN, values))

    if frame % 100 == 0:
      values = {
        'SET_ME_22': 0x22,
        'SET_ME_41': 0x41,
      }
      ret.append(packer.make_can_msg("ADRV_0x1da", CAN.ECAN, values))

    return ret


def hkg_can_fd_checksum(address: int, sig, d: bytearray) -> int:
  crc = 0
  for i in range(2, len(d)):
    crc = ((crc << 8) ^ CRC16_XMODEM[(crc >> 8) ^ d[i]]) & 0xFFFF
  crc = ((crc << 8) ^ CRC16_XMODEM[(crc >> 8) ^ ((address >> 0) & 0xFF)]) & 0xFFFF
  crc = ((crc << 8) ^ CRC16_XMODEM[(crc >> 8) ^ ((address >> 8) & 0xFF)]) & 0xFFFF
  if len(d) == 8:
    crc ^= 0x5F29
  elif len(d) == 16:
    crc ^= 0x041D
  elif len(d) == 24:
    crc ^= 0x819D
  elif len(d) == 32:
    crc ^= 0x9F5B
  return crc


def hyundai_crc8(data: bytes) -> int:
  poly, crc = 0x2F, 0xFF
  for byte in data:
    crc ^= byte
    for _ in range(8):
      crc = ((crc << 1) ^ poly) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
  return crc ^ 0xFF


def _clip_int(x, lo, hi):
  return lo if x < lo else hi if x > hi else int(x)


def _lane_position_units(position_m: float, quality: int, invalid_m: float) -> int | None:
  # A real line near the car can round to zero. Keep it distinct from missing input.
  if quality not in LANE_POSITION.valid_quality or position_m in (0.0, invalid_m) or not isfinite(position_m):
    return None
  return round(abs(position_m) * (LANE_POSITION.center / LANE_POSITION.half_width_m))


def _apply_lane_positions(values, CS):
  left = _lane_position_units(CS.leftLnPosition, CS.leftLnQualStat, -LANE_POSITION.invalid_position_m)
  right = _lane_position_units(CS.rightLnPosition, CS.rightLnQualStat, LANE_POSITION.invalid_position_m)

  if left is not None and right is not None:
    total = left + right
    if total == 0:
      return
    left = round(left / total * LANE_POSITION.span)
  elif right is not None:
    left = LANE_POSITION.span - right

  # Keep the camera's original pair if neither line gives a usable position.
  if left is None or not 0 <= left <= LANE_POSITION.span:
    return
  values["LANELINE_LEFT_POSITION"] = left
  values["LANELINE_RIGHT_POSITION"] = LANE_POSITION.span - left


def _apply_lane_desire(values, desire):
  if desire == 1:  # 좌회전
    values['LANE_CHANGING'] = 1
    values["LANELINE_CURVATURE"] = LANE_LINE.max_curvature
    values["LANELINE_CURVATURE_DIRECTION"] = 0

  elif desire == 2:  # 우회전
    values['LANE_CHANGING'] = 2
    values["LANELINE_CURVATURE"] = LANE_LINE.max_curvature
    values["LANELINE_CURVATURE_DIRECTION"] = 1

  elif desire == 3:  # 좌차선변경
    values['LANE_CHANGING'] = 3

  elif desire == 4:  # 우차선변경
    values['LANE_CHANGING'] = 4

def _apply_radar_blink(values, radar_pairs, frame, *, disp_dist=RADAR.display_distance_m, min_dist=RADAR.min_distance_m,
                       max_interval=RADAR.max_interval_frames, t=1.0):
  for detect_key, dist_key in radar_pairs:
    if dist_key not in values:
      continue
    dist = values[dist_key]
    if dist <= min_dist:
      continue
    d = min(dist, disp_dist)
    interval = _clip_int(int((1 + (max_interval - 1) * (d / disp_dist)) * t), 1, max_interval)
    # 깜빡임 효과 시 차량 아이콘(4: WHITE CAR / 0: HIDDEN) 토글
    values[detect_key] = RADAR.white_car if (frame // interval) & 1 else 0
    values[dist_key] = min_dist

def _make_ccnc_values(values, CS, lat_active, frame, hud, lane_line=True, corner_radar=True, desire=0, blink_pairs=None, blink_t=1.0):
  # 1. 차선 정보 처리
  if lane_line:
    curvature = round(CS.out.steeringAngleDeg / LANE_LINE.curvature_step_deg)
    values["LANELINE_CURVATURE"] = (min(abs(curvature), LANE_LINE.max_curvature) + (-1 if curvature < 0 else 0)) if lat_active else 0
    values["LANELINE_CURVATURE_DIRECTION"] = (1 if curvature < 0 else 0) if lat_active else 0
    if desire:
      _apply_lane_desire(values, desire)

  # 2. 통합 센서 처리 (코너 레이더)
  if corner_radar:
    for prefix, can_name in RADAR.sensors.items():
      dist = getattr(CS, f"{prefix}_distance", 0)
      detect_key = f"{can_name}_DETECT"
      dist_key = f"{can_name}_DETECT_DISTANCE"

      # 거리 기반 기본 상태 설정 (3: GRAY CAR, 4: WHITE CAR)
      if dist > 0:
        if detect_key in values:
          values[detect_key] = RADAR.gray_car if dist > RADAR.display_distance_m else RADAR.white_car
        if dist_key in values:
          values[dist_key] = dist

    # 3. 깜빡임 효과 적용
    if blink_pairs:
      _apply_radar_blink(values, blink_pairs, frame, t=blink_t)

def _get_lane_value(lane_line_warn, blindspot, depart, visible, frame, lane_change_available=False, lane_line=0):
  if depart:
    return LANE_LINE.warning if (frame // LANE_LINE.flash_frames) % 2 == 0 else LANE_LINE.departure_off

  if lane_line_warn or blindspot:
    return LANE_LINE.warning

  if not visible:
    return LANE_LINE.unseen

  lane_change_available = lane_change_available and lane_line > 0
  # A missing OEM type (0) can still use model visibility, but cannot identify dashes.
  dashed = lane_line > 0 and lane_line % LANE_LINE.color_factor in LANE_LINE.dashed_types
  if dashed:
    return LANE_LINE.dashed_available if lane_change_available else LANE_LINE.dashed
  return LANE_LINE.solid_available if lane_change_available else LANE_LINE.solid
