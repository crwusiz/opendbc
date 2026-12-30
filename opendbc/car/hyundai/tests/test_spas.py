from dataclasses import FrozenInstanceError, replace
from types import MappingProxyType

import pytest

from opendbc.car.hyundai import spas
from opendbc.car.hyundai.spas import APRK, SPAS


def stock(session, start=10.0, *, direction=None, wrong=None):
  for counter in range(SPAS.stock_ready_count):
    for address in SPAS.sizes:
      offset = 250 if address == 0x165 else 30
      packet = spas.frame(address, (offset + counter) % 256 if wrong != "repeated" else offset, direction, session.bus)
      bus = packet.src if wrong != "bus" else packet.src + 1
      data = packet.dat[:-1] if wrong == "length" else packet.dat
      if wrong == "crc":
        data = bytes([data[0] ^ 1]) + data[1:]
      session.observe(packet.address, bus, data, start + counter * 0.02)
  return start + (SPAS.stock_ready_count - 1) * 0.02


def reply(session, now, response, bus=None):
  session.observe(APRK.response_addr, session.bus if bus is None else bus, bytes([len(response)]) + response.ljust(7, b"\0"), now)


def update(session, now, **kwargs):
  inputs = dict(healthy=True, request="lane-change-1", direction="left")
  return session.update(now, **(inputs | kwargs))


def begin_handoff(session, **kwargs):
  now = stock(session)
  update(session, now, request=None)
  assert update(session, now + 0.01, **kwargs) == [(APRK.request_addr, APRK.extended, session.bus)]
  return now


def become_active(session, **kwargs):
  now = begin_handoff(session, **kwargs)
  reply(session, now + 0.02, b"\x50\x03")
  assert update(session, now + 0.03) == [(APRK.request_addr, APRK.disable, session.bus)]
  reply(session, now + 0.04, b"\x68\x03")
  assert update(session, now + 0.05) == []
  assert update(session, now + 0.12) == []
  frames = update(session, now + 0.16)
  assert frames == [spas.frame(0x165, 4, None, session.bus), spas.frame(0x16A, 40, "left", session.bus)]
  assert session.state == "active"
  return now + 0.16


def test_indicator_address_and_sizes_stay_in_sync():
  alternate = replace(SPAS, indicator_addr=0x16B)
  assert alternate.sizes == {0x165: 24, 0x16B: 32}
  assert SPAS.sizes == {0x165: 24, 0x16A: 32}
  pytest.raises(FrozenInstanceError, setattr, alternate, "indicator_addr", 0x16A)
  assert isinstance(alternate.sizes, MappingProxyType)


def test_wire_layout_and_compatible_fingerprint():
  assert spas.compatible({0: {0x165: 24, 0x16A: 32, 0x3C1: 8}}, 0)
  assert not spas.compatible({1: {0x165: 24, 0x16A: 32, 0x3C1: 8}}, 0)
  assert not spas.compatible({0: {0x165: 24, 0x16A: 32}}, 0)
  assert not spas.compatible({0: {0x165: 24, 0x16A: 32, 0x3C1: 24}}, 0)
  assert spas.frame(0x16A, 0, "left", 0).dat.hex() == "db65000000000000000000000000000060000000000000000000000000000000"
  assert spas.frame(0x16A, 0, "right", 0).dat.hex() == "848c000000000000000000000000000080000000000000000000000000000000"


def test_stalk_decode_rejects_invalid_data():
  idle = bytes.fromhex("12b0000000000000")
  assert spas.stalk_pressed(idle) is False
  pressed = bytes.fromhex("8db0004000000000")
  assert spas.stalk_pressed(pressed) is True
  assert spas.stalk_pressed(pressed[:-1]) is None
  assert spas.stalk_pressed(bytes([idle[0] ^ 1]) + idle[1:]) is None


@pytest.mark.parametrize("wrong", ("bus", "length", "crc", "repeated", "stale", "active"))
def test_invalid_or_active_stock_cannot_begin_a_session(wrong):
  session = spas.Session(0)
  now = stock(session, wrong=wrong, direction="right" if wrong == "active" else None)
  if wrong == "stale":
    now += SPAS.stock_max_age_s
  update(session, now, request=None)
  assert update(session, now + 0.01) == []


def test_wrong_bus_and_expired_ack_cannot_disable_aprk():
  session = spas.Session(0)
  now = begin_handoff(session)
  reply(session, now + 0.02, b"\x50\x03", bus=1)
  assert update(session, now + 0.15) == []
  assert update(session, now + 0.30) == []
  reply(session, now + 0.42, b"\x50\x03")
  assert update(session, now + 0.43) == [(APRK.request_addr, APRK.enable, session.bus)]
  assert session.reason == "session_timeout"


@pytest.mark.parametrize("condition", ["fresh", "stale", "crc", "missing", "disable_timeout", "restored"])
def test_unanswered_session_does_not_repeat_restore_with_verified_stock(condition):
  session = spas.Session(0)
  now = begin_handoff(session)
  if condition == "disable_timeout":
    reply(session, now + 0.02, APRK.extended_ack)
    assert update(session, now + 0.03) == [(APRK.request_addr, APRK.disable, 0)]
  for elapsed in (0.15, 0.30):
    assert update(session, now + elapsed) == []
  assert update(session, now + 0.45) == [(APRK.request_addr, APRK.enable, 0)]
  assert update(session, now + 0.86) == [(APRK.request_addr, APRK.default, 0)]
  if condition == "restored":
    reply(session, now + 0.87, APRK.default_ack)
    assert update(session, now + 0.88) == []
  assert update(session, now + 1.27) == []
  if condition != "missing":
    stock(session, now + 1.30)
    assert update(session, now + 1.49) == []
  if condition == "restored":
    assert session.state == "idle"
    return
  if condition not in ("missing", "stale"):
    stock(session, now + 2.08, wrong=condition)
  sends = update(session, now + 2.28)
  if condition == "fresh":
    assert sends == []
    assert session.state == "failed" and session.reason == "restore_unconfirmed"
    assert update(session, now + 2.29, request="another") == []
  else:
    assert sends == [(APRK.request_addr, APRK.enable, 0)]
    assert session.state == "restore_enable"


def test_stock_must_remain_fresh_until_disable_request():
  session = spas.Session(0)
  now = begin_handoff(session)
  reply(session, now + 0.12, b"\x50\x03")
  assert update(session, now + 0.13) == [(APRK.request_addr, APRK.enable, session.bus)]
  assert session.reason == "stock_lost"


def test_keeps_send_cadence_and_unwinds_after_driver_override():
  session = spas.Session(1)
  now = become_active(session)
  assert update(session, now + 0.01) == []
  assert update(session, now + 0.021) == [spas.frame(0x165, 5, "left", 1), spas.frame(0x16A, 41, "left", 1)]
  assert update(session, now + 0.03, driver_override=True) == [(APRK.request_addr, APRK.enable, 1)]
  reply(session, now + 0.04, b"\x68\x00")
  assert update(session, now + 0.05, healthy=False) == [(APRK.request_addr, APRK.default, 1)]
  reply(session, now + 0.06, b"\x50\x01")
  update(session, now + 0.07, healthy=False)
  assert session.state == "restore_stock"
  now = stock(session, now + 0.08)
  assert update(session, now + 0.01) == []
  assert session.state == "idle"
  assert update(session, now + 0.02) == []  # A held request stays consumed.


def test_stock_conflict_ends_active_output_before_transmitting_any_more_spas():
  session = spas.Session(0)
  now = become_active(session)
  stock_packet = spas.frame(0x16A, 40, None, 0)
  session.observe(stock_packet.address, stock_packet.src, stock_packet.dat, now + 0.01)
  assert update(session, now + 0.021) == [(APRK.request_addr, APRK.enable, 0)]
  assert session.reason == "stock_conflict"


def test_session_lifetime_is_capped_and_failed_restore_is_not_retried_indefinitely():
  session = spas.Session(0)
  now = become_active(session, duration=300.0)
  assert session.duration == SPAS.max_duration_s
  sends = [packet for frame_index in range(1, 1000) for packet in update(session, now + frame_index * 0.01)]
  assert session.state.startswith("restore_")
  for frame_index in range(1000, 1700):
    sends.extend(update(session, now + frame_index * 0.01))
  assert all(packet.dat != APRK.extended for packet in sends)
  assert sum(packet.dat == APRK.enable for packet in sends) == 3
  assert session.state == "failed"
  now = stock(session, now + 18.0)
  assert update(session, now + 0.01, request="lane-change-2") == []


@pytest.mark.parametrize("wrong_byte", [None, 16, 27])
def test_sync_compares_the_whole_echo_against_the_received_stock_frame(wrong_byte):
  session = spas.SyncSession(0)
  now = stock(session)
  update(session, now, request=None)
  assert update(session, now + .005) == [spas.frame(SPAS.indicator_addr, 39, "left", 0)]
  reply(session, now + .006, APRK.extended_ack)
  assert update(session, now + .01) == [] and session.state == "sync_wait"
  data = bytearray(spas.frame(SPAS.indicator_addr, 40, None, 0).dat)
  data[16], data[27] = 0x13, 0xC5
  data[:2] = spas.checksum(SPAS.indicator_addr, data).to_bytes(2, "little")
  session.observe(0x165, 0, spas.frame(0x165, 4, None, 0).dat, now + .02)
  session.observe(SPAS.indicator_addr, 0, bytes(data), now + .02)
  data[16] |= 0x60
  data[2] += 1
  if wrong_byte is not None:
    data[wrong_byte] ^= 1
  data[:2] = spas.checksum(SPAS.indicator_addr, data).to_bytes(2, "little")
  session.observe(SPAS.indicator_addr, 128, bytes(data), now + .021)
  result = update(session, now + .022)
  assert result == [spas.frame(SPAS.indicator_addr, 40, "left" if wrong_byte is None else None, 0)]
  assert session.state == ("active" if wrong_byte is None else "failed")


def test_sync_does_not_retry_after_stock_dropout_until_a_new_request():
  session = spas.SyncSession(0)
  now = stock(session)
  update(session, now, request=None)
  assert update(session, now + .005)
  assert update(session, now + .05) == [spas.frame(SPAS.indicator_addr, 39, None, 0)]
  assert session.state == "idle"
  now = stock(session, now + .06)
  assert update(session, now + .001) == []
  update(session, now + .005, request=None)
  assert update(session, now + .01) == [spas.frame(SPAS.indicator_addr, 39, "left", 0)]
