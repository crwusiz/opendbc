from types import SimpleNamespace

import pytest

from openpilot.cereal import log
from opendbc.can import CANPacker
from opendbc.car import Bus, structs
from opendbc.car.hyundai import hyundaicanfd
from opendbc.car.hyundai.canfd_signals import BLINKER_MESSAGES, BlinkerStalk
from opendbc.car.hyundai.carstate import CarState
from opendbc.car.hyundai.values import CAR, HyundaiFlags


@pytest.fixture
def blinkers(monkeypatch):
  monkeypatch.setattr(hyundaicanfd, "Params", lambda: SimpleNamespace(get_bool=lambda _: False))
  car = CAR.KIA_EV6
  cp = structs.CarParams(carFingerprint=str(car), flags=int(car.config.flags | HyundaiFlags.CANFD_ALT_BUTTONS))
  state = CarState.__new__(CarState)
  state.blinker_stalk = BlinkerStalk()
  state.left_blinker_cnt = state.right_blinker_cnt = 0
  parsers = state.get_can_parsers_canfd(cp)
  parser = parsers[Bus.pt]
  packer = CANPacker(parser.dbc_name)

  def msg(name, **values):
    return packer.make_can_msg(name, parser.bus, values)

  def step(stamp, *frames):
    parser.update([(stamp, frames)])
    ret = structs.CarState()
    state._update_canfd_blinkers(parser, ret)
    return ret

  return SimpleNamespace(state=state, parser=parser, alt=parsers[Bus.alt], msg=msg, step=step)


def test_lamps_prefer_fresh_standard_frames_and_fall_back_to_alt(blinkers):
  assert all(blinkers.parser.message_states[blinkers.parser.dbc.name_to_msg[name].address].ignore_alive
             for name in BLINKER_MESSAGES)
  ret = blinkers.step(1_000_000_000, blinkers.msg("BLINKERS_ALT", RIGHT_LAMP_ALT=1))
  assert ret.blinkerLamp == 2
  assert ret.rightBlinker and not ret.leftBlinker

  ret = blinkers.step(1_010_000_000, blinkers.msg("BLINKERS", LEFT_LAMP=1, RIGHT_LAMP=1))
  assert ret.blinkerLamp == 3
  assert ret.leftBlinker and ret.rightBlinker

  ret = blinkers.step(1_020_000_000, blinkers.msg("BLINKERS"))
  assert ret.blinkerLamp == 0
  assert ret.leftBlinker and ret.rightBlinker  # preserve the lamp debounce
  assert blinkers.step(1_400_000_000, blinkers.msg("BLINKERS_ALT", LEFT_LAMP_ALT=1)).blinkerLamp == 1
  assert blinkers.step(1_800_000_000).blinkerLamp == 0


def test_stalk_counts_press_edges_without_turning_on_the_lamp_state(blinkers):
  blinkers.state.blinker_stalk.left_count = 255
  left_tap = blinkers.msg("BLINKER_STALKS", LEFT_BLINKER=1, LEFT_BLINKER_TAP=1)
  ret = blinkers.step(1_000_000_000, left_tap)
  assert (ret.leftBlinkerStalkCount, ret.rightBlinkerStalkCount, ret.blinkerLever) == (0, 0, 1)
  assert not (ret.leftBlinker or ret.rightBlinker)
  assert blinkers.step(1_200_000_000, left_tap).leftBlinkerStalkCount == 0
  assert blinkers.step(1_800_000_000).blinkerLever == 0
  assert blinkers.step(1_900_000_000, left_tap).leftBlinkerStalkCount == 0
  blinkers.step(2_000_000_000, blinkers.msg("BLINKER_STALKS"))
  right_latch = blinkers.msg("BLINKER_STALKS", RIGHT_BLINKER=1)
  ret = blinkers.step(2_100_000_000, right_latch)
  assert (ret.leftBlinkerStalkCount, ret.rightBlinkerStalkCount, ret.blinkerLever) == (0, 1, 2)


def test_stalk_alias_and_wrong_payload_size_are_ignored(blinkers):
  address, data, ec_bus = blinkers.msg("BLINKER_STALKS", LEFT_BLINKER=1)
  ret = blinkers.step(1_000_000_000, (address, data, blinkers.alt.bus), (address, data + b"\x00" * 16, ec_bus))
  assert (ret.leftBlinkerStalkCount, ret.blinkerLever) == (0, 0)
  assert blinkers.parser.can_valid


@pytest.mark.parametrize("name,button,lka,longitudinal,expected", [
  ("CRUISE_BUTTONS", 0, False, False, False), ("CRUISE_BUTTONS", 1, False, False, True),
  ("CRUISE_BUTTONS", 2, False, False, True), ("CRUISE_BUTTONS", 4, False, False, True),
  ("CRUISE_BUTTONS_ALT", 0, False, False, True), ("CRUISE_BUTTONS_ALT", 2, True, True, True),
  ("CRUISE_BUTTONS", 2, True, False, True), ("CRUISE_BUTTONS", 2, False, True, True),
  ("CRUISE_BUTTONS", 0, True, True, False), ("CRUISE_BUTTONS", 1, True, True, False),
  ("CRUISE_BUTTONS", 2, True, True, False), ("CRUISE_BUTTONS", 4, True, True, False),
])
def test_adrv_omits_rejected_camera_button_copies(monkeypatch, name, button, lka, longitudinal, expected):
  monkeypatch.setattr(hyundaicanfd.SpeedLimiter, "instance",
                      lambda: SimpleNamespace(recv=lambda: None, get_active=lambda: False))
  packer = CANPacker("hyundai_canfd_generated")
  definition = packer.dbc.name_to_msg[name]
  stock = dict.fromkeys(definition.sigs, 0)
  stock["CRUISE_BUTTONS"] = button
  state = SimpleNamespace(out=structs.CarState(), MainMode_ACC=False, cruise_btns_msg_canfd=name, cruise_buttons_msg=stock,
                          lfahda_cluster_info={"HDA_CntrlModSta": 0, "HDA_LFA_SymSta": 0},
                          adrv_msg_1ea=None, adrv_msg_160=None, ccnc_msg_161=None, ccnc_msg_162=None)
  flags = HyundaiFlags.CANFD_CAMERA_SCC | (HyundaiFlags.CANFD_LKA_STEER_MSG if lka else 0)
  cp = structs.CarParams(flags=int(flags), openpilotLongitudinalControl=longitudinal)
  control = structs.CarControl(enabled=True)
  messages = hyundaicanfd.create_adrv_messages(packer, cp, control, state, None, SimpleNamespace(ECAN=0, CAM=2),
                                               2, 80, control.hudControl)
  assert len(messages) == int(expected)
  if expected:
    [(address, data, bus)] = messages
    assert (address, bus) == (definition.address, 2)
    assert definition.sigs["CRUISE_BUTTONS"].get_raw_value(data) == button
    assert definition.sigs["LDA_BTN"].get_raw_value(data) == 1
  assert stock["LDA_BTN"] == 0


def test_adrv_keeps_signal_until_crossing_and_releases_on_cancel(monkeypatch):
  monkeypatch.setattr(hyundaicanfd.SpeedLimiter, "instance",
                      lambda: SimpleNamespace(recv=lambda: None, get_active=lambda: False))
  packer = CANPacker("hyundai_canfd_generated")
  definition = packer.dbc.name_to_msg["ADRV_0x1ea"]
  stock = dict.fromkeys(definition.sigs, 0)
  state = SimpleNamespace(out=structs.CarState(), blinker_hold=hyundaicanfd.BlinkerHold(),
                          adrv_msg_1ea=stock, lfahda_cluster_info=None, cruise_buttons_msg=None, adrv_msg_160=None,
                          ccnc_msg_161=None, ccnc_msg_162=None)
  cp = structs.CarParams(flags=int(HyundaiFlags.CANFD_CAMERA_SCC))
  control = structs.CarControl(enabled=True, latActive=True)
  model = log.ModelDataV2.new_message()
  lines = model.init("laneLines", 4)

  def emit(desire, left, right):
    model.meta.desire = desire
    lines[1].y, lines[2].y = [left], [right]
    messages = hyundaicanfd.create_adrv_messages(packer, cp, control, state, model,
                                               SimpleNamespace(ECAN=0, CAM=2), 5, 80, control.hudControl)
    [(address, data, bus)] = messages
    assert (address, bus) == (0x1EA, 0)
    assert definition.sigs["CHECKSUM"].get_raw_value(data) == hyundaicanfd.hkg_can_fd_checksum(address, None, bytearray(data))
    return tuple(definition.sigs[name].get_raw_value(data) for name in ("LEFT_BLINK_HOLD", "RIGHT_BLINK_HOLD"))

  assert emit("laneChangeLeft", -1.7, 1.7) == (1, 0)
  assert emit("laneChangeLeft", -0.28, 3.04) == (1, 0)
  assert emit("laneChangeLeft", -3.46, 0.12) == (1, 0)
  assert emit("laneChangeLeft", -2.62, 0.76) == (0, 0)
  assert emit("laneChangeLeft", -1.7, 1.7) == (0, 0)
  assert emit("laneChangeRight", -1.7, 1.7) == (0, 1)
  cp.flags |= HyundaiFlags.CANFD_SPAS_BLINKERS.value
  control.hudControl.suppressBlinkerHold = True
  assert emit("laneChangeRight", -1.7, 1.7) == (0, 0)
  control.hudControl.suppressBlinkerHold = False
  assert emit("laneChangeRight", -1.7, 1.7) == (0, 1)
  control.cruiseControl.cancel = True
  assert emit("laneChangeRight", -1.7, 1.7) == (0, 0)
  assert stock == dict.fromkeys(definition.sigs, 0)


@pytest.mark.parametrize("left,right,direction", [(True, False, 3), (False, True, 4), (False, False, 0)])
def test_existing_spas_encoder_preserves_direction_and_bus(left, right, direction):
  packer = CANPacker("hyundai_canfd_generated")
  control = structs.CarControl(leftBlinker=left, rightBlinker=right)
  spas1, spas2 = hyundaicanfd.create_spas_messages(packer, control, SimpleNamespace(ECAN=1))
  assert (spas1[0], len(spas1[1]), spas1[2]) == (0x165, 24, 1)
  assert (spas2[0], len(spas2[1]), spas2[2]) == (0x16A, 32, 1)
  assert packer.dbc.addr_to_msg[0x16A].sigs["BLINKER_CONTROL"].get_raw_value(spas2[1]) == direction
