import pytest

from opendbc.car.hyundai import spas


def stock(session, start=10.0, *, direction=None, wrong=None):
  for counter in range(spas.STOCK_READY_COUNT):
    for address in spas.SPAS:
      offset = 250 if address == 0x165 else 30
      packet = spas.frame(address, (offset + counter) % 256 if wrong != "repeated" else offset, direction, session.bus)
      bus = packet.src if wrong != "bus" else packet.src + 1
      data = packet.dat[:-1] if wrong == "length" else packet.dat
      if wrong == "crc":
        data = bytes([data[0] ^ 1]) + data[1:]
      session.observe(packet.address, bus, data, start + counter * 0.02)
  return start + (spas.STOCK_READY_COUNT - 1) * 0.02


def reply(session, now, response, bus=None):
  session.observe(spas.RESPONSE, session.bus if bus is None else bus, bytes([len(response)]) + response.ljust(7, b"\0"), now)


def update(session, now, **kwargs):
  inputs = dict(healthy=True, request="lane-change-1", direction="left")
  return session.update(now, **(inputs | kwargs))


def begin_handoff(session, **kwargs):
  now = stock(session)
  update(session, now, request=None)
  assert update(session, now + 0.01, **kwargs) == [(spas.APRK, spas.EXTENDED, session.bus)]
  return now


def become_active(session, **kwargs):
  now = begin_handoff(session, **kwargs)
  reply(session, now + 0.02, b"\x50\x03")
  assert update(session, now + 0.03) == [(spas.APRK, spas.DISABLE, session.bus)]
  reply(session, now + 0.04, b"\x68\x03")
  assert update(session, now + 0.05) == []
  assert update(session, now + 0.12) == []
  frames = update(session, now + 0.16)
  assert frames == [spas.frame(0x165, 4, None, session.bus), spas.frame(0x16A, 40, "left", session.bus)]
  assert session.state == "active"
  return now + 0.16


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
    now += spas.STOCK_MAX_AGE
  update(session, now, request=None)
  assert update(session, now + 0.01) == []


def test_wrong_bus_and_expired_ack_cannot_disable_aprk():
  session = spas.Session(0)
  now = begin_handoff(session)
  reply(session, now + 0.02, b"\x50\x03", bus=1)
  assert update(session, now + 0.15) == []
  assert update(session, now + 0.30) == []
  reply(session, now + 0.42, b"\x50\x03")
  assert update(session, now + 0.43) == [(spas.APRK, spas.ENABLE, session.bus)]
  assert session.reason == "session_timeout"


def test_stock_must_remain_fresh_until_disable_request():
  session = spas.Session(0)
  now = begin_handoff(session)
  reply(session, now + 0.12, b"\x50\x03")
  assert update(session, now + 0.13) == [(spas.APRK, spas.ENABLE, session.bus)]
  assert session.reason == "stock_lost"


def test_keeps_send_cadence_and_unwinds_after_driver_override():
  session = spas.Session(1)
  now = become_active(session)
  assert update(session, now + 0.01) == []
  assert update(session, now + 0.021) == [spas.frame(0x165, 5, "left", 1), spas.frame(0x16A, 41, "left", 1)]
  assert update(session, now + 0.03, driver_override=True) == [(spas.APRK, spas.ENABLE, 1)]
  reply(session, now + 0.04, b"\x68\x00")
  assert update(session, now + 0.05, healthy=False) == [(spas.APRK, spas.DEFAULT, 1)]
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
  assert update(session, now + 0.021) == [(spas.APRK, spas.ENABLE, 0)]
  assert session.reason == "stock_conflict"


def test_session_lifetime_is_capped_and_failed_restore_is_not_retried_indefinitely():
  session = spas.Session(0)
  now = become_active(session, duration=300.0)
  assert session.duration == spas.MAX_DURATION
  sends = [packet for frame_index in range(1, 1000) for packet in update(session, now + frame_index * 0.01)]
  assert session.state.startswith("restore_")
  for frame_index in range(1000, 1700):
    sends.extend(update(session, now + frame_index * 0.01))
  assert all(packet.dat != spas.EXTENDED for packet in sends)
  assert sum(packet.dat == spas.ENABLE for packet in sends) == 3
  assert session.state == "failed"
  now = stock(session, now + 18.0)
  assert update(session, now + 0.01, request="lane-change-2") == []
