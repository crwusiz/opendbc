from types import SimpleNamespace

import pytest

from opendbc.can import CANPacker
from opendbc.car import Bus, structs
from opendbc.car.hyundai import carstate, hyundaicanfd
from opendbc.car.hyundai.values import CAR, HyundaiFlags


@pytest.mark.parametrize("long_active,lat_active", [(False, False), (False, True), (True, False), (True, True)])
def test_lfahda_cluster_preserves_camera_warnings(long_active, lat_active):
  packer = CANPacker("hyundai_canfd_generated")
  control = structs.CarControl(longActive=long_active, latActive=lat_active)
  state = SimpleNamespace(lfahda_cluster_info=None)
  can = SimpleNamespace(ECAN=0)
  assert hyundaicanfd.create_lfahda_cluster(packer, control, state, can) == []

  # Hands-off, fault, automatic deactivation, independent sound, then clear.
  warnings = [(5, 0, 0), (6, 0, 1), (4, 7, 3), (3, 1, 0), (7, 2, 0), (0, 0, 1), (0, 0, 0)]
  for counter, (popup, secondary, sound) in enumerate(warnings):
    stock = dict(COUNTER=235, HDA_InfoPUDis=popup, HDA_InfoPUDis1=secondary, HDA_LFA_WrnSnd=sound,
                 HDA_CntrlModSta=1, HDA_LFA_SymSta=3, HDA_AutoSetSpdVal=88, HDA_TDMRMDclReq=1)
    state.lfahda_cluster_info = stock.copy()
    [(address, data, bus)] = hyundaicanfd.create_lfahda_cluster(packer, control, state, can)
    assert state.lfahda_cluster_info == stock
    assert (address, bus, len(data), data[2]) == (0x1E0, 0, 16, counter)
    assert int.from_bytes(data[:2], "little") == hyundaicanfd.hkg_can_fd_checksum(address, None, bytearray(data))
    raw = int.from_bytes(data, "little")
    assert ((raw >> 32) & 7, (raw >> 51) & 7, (raw >> 49) & 3) == (popup, secondary, sound)
    assert ((raw >> 30) & 3, (raw >> 47) & 3) == (2 * long_active, 2 * lat_active)
    assert ((raw >> 39) & 255, (raw >> 54) & 3) == (0, 0)


def test_lfahda_warnings_expire_until_a_valid_camera_frame(monkeypatch):
  car = CAR.KIA_EV6
  cp = structs.CarParams(carFingerprint=str(car), flags=int(car.config.flags | HyundaiFlags.CANFD_CAMERA_SCC), safetyConfigs=[{}])
  monkeypatch.setattr(carstate, "Params", lambda: {"FingerPrints": "{0: {}, 1: {}, 2: {480: 16}}"})
  state = carstate.CarState(cp)
  parsers = state.get_can_parsers(cp)
  cam = parsers[Bus.cam]
  rx, tx = CANPacker(cam.dbc_name), CANPacker(cam.dbc_name)
  control = structs.CarControl(longActive=True, latActive=True)

  def step(stamp, frames):
    cam.update([(stamp, frames)])
    state.update(parsers)
    [(_, data, _)] = hyundaicanfd.create_lfahda_cluster(tx, control, state, SimpleNamespace(ECAN=0))
    raw = int.from_bytes(data, "little")
    assert ((raw >> 30) & 3, (raw >> 47) & 3) == (2, 2)
    return (raw >> 32) & 7, (raw >> 51) & 7, (raw >> 49) & 3

  start = 1_000_000_000
  assert step(start - 1, []) == (0, 0, 0)
  stock = {"HDA_InfoPUDis": 6, "HDA_InfoPUDis1": 1, "HDA_LFA_WrnSnd": 1, "HDA_CntrlModSta": 1}
  frame = rx.make_can_msg("LFAHDA_CLUSTER", cam.bus, stock)
  assert step(start, [frame]) == (6, 1, 1)
  assert step(start + 500_000_000, []) == (6, 1, 1)
  assert step(start + 500_000_001, []) == (0, 0, 0)
  assert state.lfahda_cluster_info["HDA_CntrlModSta"] == 1
  assert stock.items() <= cam.vl["LFAHDA_CLUSTER"].items()
  addr, data, bus = rx.make_can_msg("LFAHDA_CLUSTER", cam.bus, {"HDA_InfoPUDis": 4})
  assert step(start + 550_000_000, [(addr, data[:-1] + bytes([data[-1] ^ 1]), bus)]) == (0, 0, 0)
  assert step(start + 600_000_000, [(addr, data, bus)]) == (4, 0, 0)
