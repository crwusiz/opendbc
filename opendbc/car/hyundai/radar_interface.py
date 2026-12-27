import math
from dataclasses import dataclass

from opendbc.can import CANParser
from opendbc.car import Bus, structs
from opendbc.car.interfaces import RadarInterfaceBase
from opendbc.car.hyundai.values import DBC, HyundaiFlags, HyundaiExFlags

from openpilot.common.params import Params
from opendbc.car.hyundai.hyundaicanfd import CanBus


@dataclass(frozen=True, slots=True)
class RadarLayoutConfig:
  start_addr: int
  msg_count: int


@dataclass(frozen=True, slots=True)
class RadarConfig:
  classic: RadarLayoutConfig = RadarLayoutConfig(start_addr=0x500, msg_count=32)
  canfd_group1: RadarLayoutConfig = RadarLayoutConfig(start_addr=0x210, msg_count=16)  # Two tracks per message.
  canfd_group2: RadarLayoutConfig = RadarLayoutConfig(start_addr=0x3A5, msg_count=32)
  frequency_hz: int = 20
  first_track_id: int = 32
  valid_states: tuple[int, ...] = (3, 4)
  valid_count_threshold: int = 10


RADAR = RadarConfig()


@dataclass(frozen=True, slots=True)
class SccConfig:
  track_id: int = 0
  frequency_hz: int = 50
  max_distance_m: int = 150
  max_distance_jump_m: int = 3
  max_speed_jump_mps: int = 1


SCC = SccConfig()

# POC for parsing corner radars: https://github.com/commaai/openpilot/pull/24221/


def get_radar_can_parser(CP, radar_tracks, msg_start_addr, msg_count):
  if not radar_tracks:
    return None

  print("\nRadarInterface: RadarTracks...\n")

  messages = [(f"RADAR_TRACK_{addr:x}", RADAR.frequency_hz) for addr in range(msg_start_addr, msg_start_addr + msg_count)]
  if CP.flags & HyundaiFlags.CANFD:
    CAN = CanBus(CP)
    return CANParser('hyundai_canfd_radar_generated', messages, CAN.ACAN)
  else:
    return CANParser('hyundai_kia_mando_front_radar_generated', messages, 1)


def get_radar_can_parser_scc(CP):
  CAN = CanBus(CP)
  name = "SCC_CONTROL" if CP.flags & HyundaiFlags.CANFD else "SCC11"
  messages = [(name, SCC.frequency_hz)]
  bus = CAN.CAM if CP.flags & HyundaiFlags.CAMERA_SCC else CAN.ECAN
  return CANParser(DBC[CP.carFingerprint][Bus.pt], messages, bus)


class RadarInterface(RadarInterfaceBase):
  def __init__(self, CP):
    super().__init__(CP)
    self.canfd = bool(CP.flags & HyundaiFlags.CANFD)
    self.radar_group1 = self.canfd and bool(CP.exFlags & HyundaiExFlags.RADAR_GROUP1.value)
    if self.canfd:
      layout = RADAR.canfd_group1 if self.radar_group1 else RADAR.canfd_group2
    else:
      layout = RADAR.classic
    self.radar_start_addr = layout.start_addr
    self.radar_msg_count = layout.msg_count

    self.radar_tracks = Params().get_bool("RadarTrackEnable")
    self.updated_scc = set()
    self.rcp = None if CP.radarUnavailable else get_radar_can_parser(CP, self.radar_tracks, self.radar_start_addr, self.radar_msg_count)
    self.rcp_scc = None if CP.radarUnavailable else get_radar_can_parser_scc(CP)
    self.trigger_msg = self.radar_start_addr + self.radar_msg_count - 1

    self.vRel_last = 0
    self.dRel_last = 0

  def update(self, can_strings):
    if self.rcp_scc is not None:
      vls_s = self.rcp_scc.update(can_strings)
      self.updated_scc.update(vls_s)

    ret = super().update(can_strings)
    if self.rcp is None and self.rcp_scc is not None and ret is not None:
      self._update_scc(self.updated_scc)
      self.updated_scc.clear()
      if not self.rcp_scc.can_valid:
        ret.errors.canError = True
      ret.points = list(self.pts.values())
    return ret

  def _update(self, rcp, updated_messages):
    ret = structs.RadarData()
    if not rcp.can_valid:
      ret.errors.canError = True

    t_id = RADAR.first_track_id
    for addr in range(self.radar_start_addr, self.radar_start_addr + self.radar_msg_count):

      msg = rcp.vl[f"RADAR_TRACK_{addr:x}"]

      if self.radar_group1:
        valid = msg['VALID_CNT1'] > RADAR.valid_count_threshold
      elif self.canfd:
        valid = msg['VALID_CNT'] > RADAR.valid_count_threshold
      else:
        valid = msg['STATE'] in RADAR.valid_states

      if valid:
        if t_id not in self.pts:
          self.pts[t_id] = structs.RadarData.RadarPoint()
          self.pts[t_id].trackId = t_id

        if self.radar_group1:
          self.pts[t_id].dRel = msg['LONG_DIST1']
          self.pts[t_id].yRel = msg['LAT_DIST1']
          self.pts[t_id].vRel = msg['REL_SPEED1']
        elif self.canfd:
          self.pts[t_id].dRel = msg['LONG_DIST']
          self.pts[t_id].yRel = msg['LAT_DIST']
          self.pts[t_id].vRel = msg['REL_SPEED']
        else:
          azimuth = math.radians(msg['AZIMUTH'])
          self.pts[t_id].dRel = math.cos(azimuth) * msg['LONG_DIST']
          self.pts[t_id].yRel = 0.5 * -math.sin(azimuth) * msg['LONG_DIST']
          self.pts[t_id].vRel = msg['REL_SPEED']
      else:
        if t_id in self.pts:
          del self.pts[t_id]

      t_id += 1

    # radar group1은 하나의 msg에 2개의 레이더가 들어있음.
    if self.radar_group1:
      for addr in range(self.radar_start_addr, self.radar_start_addr + self.radar_msg_count):
        msg = rcp.vl[f"RADAR_TRACK_{addr:x}"]

        valid = msg['VALID_CNT2'] > RADAR.valid_count_threshold
        if valid:
          if t_id not in self.pts:
            self.pts[t_id] = structs.RadarData.RadarPoint()
            self.pts[t_id].trackId = t_id

          self.pts[t_id].dRel = msg['LONG_DIST2']
          self.pts[t_id].yRel = msg['LAT_DIST2']
          self.pts[t_id].vRel = msg['REL_SPEED2']
        else:
          if t_id in self.pts:
            del self.pts[t_id]

        t_id += 1

    if self.rcp_scc is not None:
      self._update_scc(self.updated_scc)
      self.updated_scc.clear()
    ret.points = list(self.pts.values())
    return ret

  def _update_scc(self, updated_messages):
    cpt = self.rcp_scc.vl
    t_id = SCC.track_id
    if self.canfd:
      dRel = cpt["SCC_CONTROL"]['ObjectDistance']
      vRel = cpt["SCC_CONTROL"]['ObjectRelativeSpeed']
      new_pts = abs(dRel - self.dRel_last) > SCC.max_distance_jump_m or abs(vRel - self.vRel_last) > SCC.max_speed_jump_mps
      valid = 0 < dRel < SCC.max_distance_m and not new_pts

      if valid:
        if t_id not in self.pts:
          self.pts[t_id] = structs.RadarData.RadarPoint()
          self.pts[t_id].trackId = t_id
        self.pts[t_id].dRel = dRel
        self.pts[t_id].yRel = 0
        self.pts[t_id].vRel = vRel
      else:
        if t_id in self.pts:
          del self.pts[t_id]
    else:
      dRel = cpt["SCC11"]['ACC_ObjDist']
      vRel = cpt["SCC11"]['ACC_ObjRelSpd']
      new_pts = abs(dRel - self.dRel_last) > SCC.max_distance_jump_m or abs(vRel - self.vRel_last) > SCC.max_speed_jump_mps
      valid = cpt["SCC11"]['ACC_ObjStatus'] and dRel < SCC.max_distance_m and not new_pts

      if valid:
        if t_id not in self.pts:
          self.pts[t_id] = structs.RadarData.RadarPoint()
          self.pts[t_id].trackId = t_id
        self.pts[t_id].dRel = dRel
        self.pts[t_id].yRel = -cpt["SCC11"]['ACC_ObjLatPos']  # in car frame's y axis, left is negative
        self.pts[t_id].vRel = vRel
      else:
        if t_id in self.pts:
          del self.pts[t_id]

    self.dRel_last = dRel
    self.vRel_last = vRel
