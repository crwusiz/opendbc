"""Inputs shared by the Hyundai CAN-FD message tests."""
from collections.abc import Mapping
from dataclasses import dataclass, field

from opendbc.car import structs
from opendbc.car.hyundai import hyundaicanfd


@dataclass(frozen=True, slots=True)
class CanBuses:
  ECAN: int = 0
  CAM: int = 2


@dataclass(slots=True)
class SpeedLimiterStub:
  active: bool = False

  def recv(self):
    pass

  def get_active(self) -> bool:
    return self.active


@dataclass(slots=True)
class AdrvState:
  out: structs.CarState
  lfahda_cluster_info: Mapping[str, float] | None = None
  cruise_buttons_msg: Mapping[str, float] | None = None
  adrv_msg_160: dict[str, float] | None = None
  adrv_msg_1ea: Mapping[str, float] | None = None
  ccnc_msg_161: dict[str, float] | None = None
  ccnc_msg_162: dict[str, float] | None = None
  ccnc_display_updates: set[int] = field(default_factory=set)
  ccnc_display: hyundaicanfd.CcncDisplay = field(default_factory=hyundaicanfd.CcncDisplay)
  left_lane_line_warning: hyundaicanfd.LaneLineWarning = field(default_factory=hyundaicanfd.LaneLineWarning)
  right_lane_line_warning: hyundaicanfd.LaneLineWarning = field(default_factory=hyundaicanfd.LaneLineWarning)
  left_lane_line_visibility: hyundaicanfd.LaneLineVisibility = field(default_factory=hyundaicanfd.LaneLineVisibility)
  right_lane_line_visibility: hyundaicanfd.LaneLineVisibility = field(default_factory=hyundaicanfd.LaneLineVisibility)
  blinker_hold: hyundaicanfd.BlinkerHold = field(default_factory=hyundaicanfd.BlinkerHold)
  cruise_btns_msg_canfd: str = "CRUISE_BUTTONS"
  MainMode_ACC: bool = False
  leftLnPosition: float = 0.
  rightLnPosition: float = 0.
  leftLnQualStat: int = 0
  rightLnQualStat: int = 0
