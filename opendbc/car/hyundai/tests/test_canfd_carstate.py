from pathlib import Path

import pytest

from opendbc import DBC_PATH, get_generated_dbcs
from opendbc.can import CANPacker
from opendbc.car import Bus, structs
from opendbc.car.hyundai import carstate
from opendbc.car.hyundai.values import CAR, HyundaiExFlags, HyundaiFlags


@pytest.mark.parametrize("source", ["hyundai_canfd.dbc", "_hyundai_canfd_common.dbc"])
def test_canfd_source_message_order(source):
  path = Path(DBC_PATH) / "generator" / "hyundai" / source
  ids = [int(line.split()[1]) for line in path.read_text(encoding="utf-8").splitlines() if line.startswith("BO_ ")]
  assert ids == sorted(set(ids))


def test_canfd_source_is_standalone():
  source = Path(DBC_PATH) / "generator" / "hyundai" / "hyundai_canfd.dbc"
  assert 'CM_ "IMPORT ' not in source.read_text(encoding="utf-8")


def test_generated_canfd_message_ids_and_names_are_unique():
  content = get_generated_dbcs()["hyundai_canfd_generated"]
  messages = [line.split() for line in content.splitlines() if line.startswith("BO_ ")]
  assert messages
  assert len({int(fields[1]) for fields in messages}) == len(messages)
  assert len({fields[2].rstrip(":") for fields in messages}) == len(messages)


def test_ccnc_hdp_icon_expires_until_another_valid_camera_frame(monkeypatch):
  car = CAR.KIA_EV6
  cp = structs.CarParams(carFingerprint=str(car), flags=int(car.config.flags), exFlags=int(HyundaiExFlags.CCNC), safetyConfigs=[{}])
  monkeypatch.setattr(carstate, "Params", lambda: {"FingerPrints": "{0: {}, 1: {}, 2: {354: 32}}"})
  state = carstate.CarState(cp)
  parsers = state.get_can_parsers(cp)
  cam = parsers[Bus.cam]
  packer = CANPacker(cam.dbc_name)

  def step(stamp, frames):
    cam.update([(stamp, frames)])
    state.update(parsers)
    assert state.ccnc_msg_162 is not None
    return state.ccnc_msg_162["HDP_ICON"]

  start = 1_000_000_000
  assert step(start - 1, []) == 0
  frame = packer.make_can_msg("CCNC_0x162", cam.bus, {"HDP_ICON": 1, "SPEEDLIMIT": 80})
  assert step(start, [frame]) == 1
  expiry = start + carstate.CLUSTER.icon_max_age_ns
  assert step(expiry, []) == 1
  assert step(expiry + 1, []) == 0
  assert cam.vl["CCNC_0x162"]["HDP_ICON"] == 1
  assert state.ccnc_msg_162 is not None
  assert state.ccnc_msg_162["SPEEDLIMIT"] == 80
  frame = packer.make_can_msg("CCNC_0x162", cam.bus, {"HDP_ICON": 1})
  assert step(start + 1_000_000_000, [frame]) == 1


@pytest.mark.parametrize("camera_hda2", [False, True])
def test_canfd_blindspots_lane_positions_and_speed_limit(monkeypatch, camera_hda2):
  car = CAR.KIA_EV6
  flags = car.config.flags | HyundaiFlags.CANFD_ALT_BUTTONS
  ex_flags = HyundaiExFlags.CCNC | HyundaiExFlags.NAVI
  if camera_hda2:
    flags |= HyundaiFlags.CANFD_CAMERA_SCC
    ex_flags |= HyundaiExFlags.CCNC_HDA2
  cp = structs.CarParams(carFingerprint=str(car), flags=int(flags), exFlags=int(ex_flags), enableBsm=True,
                         safetyConfigs=[{}])
  fingerprint = {0: {0x1B5: 32}, 1: {}, 2: {}}
  monkeypatch.setattr(carstate, "Params", lambda: {"FingerPrints": str(fingerprint)})
  state = carstate.CarState(cp)
  parsers = state.get_can_parsers(cp)
  state.update(parsers)  # Register the dynamically subscribed messages.
  pt, cam = parsers[Bus.pt], parsers[Bus.cam]

  # Signed lane positions -400 and +500, lane qualities 2 and 3.
  lanes = bytes.fromhex("f0830102ce07000000000000833e000000000000000000000000000000000000")
  # Use distinct cluster (80), navigation (140), and camera (90) limits.
  cluster = bytes.fromhex("3ffa0100a0180100000000000000000000000000000000000000000000000000")
  camera = bytes.fromhex("c01701005a000000000000000000000000000000000000000000000000000000")
  # Standard indicators alternate left/right while the CCNC mirror warnings alternate right/left.
  # Set only the high bit of each mirror warning to cover the complete multibit fields.
  blindspots = [
    bytes.fromhex("dc2001800000000000000000000000008000000000000000"),
    bytes.fromhex("460b02000200000000000000000000000200000000000000"),
  ]
  for index, data in enumerate(blindspots):
    frames = [(0x1BA, data, cam.bus if camera_hda2 else pt.bus)]
    if index == 0:
      frames.extend([(0x1B5, lanes, pt.bus), (0x1FA, cluster, pt.bus), (0x162, camera, cam.bus)])
    else:
      # A changed navigation limit with a stale checksum must leave the last good value intact.
      corrupt_limit = bytearray(cluster)
      corrupt_limit[5] ^= 0x40
      frames.append((0x1FA, bytes(corrupt_limit), pt.bus))
    for parser in (pt, cam):
      parser.update([(1_000_000_000 + index * 10_000_000, frames)])
    ret = state.update(parsers)
    left = (index == 1) if camera_hda2 else (index == 0)
    assert (ret.leftBlindspot, ret.rightBlindspot) == (left, not left)
    assert (state.leftLnQualStat, state.rightLnQualStat) == (2, 3)
    assert (state.leftLnPosition, state.rightLnPosition) == pytest.approx((-1.585, 1.98125))
    assert ret.naviLimitSpeed == (90 if camera_hda2 else 140)
