import unittest

from opendbc.car.crc import CRC8J1850, CRC16_XMODEM, mk_crc8_fun
from opendbc.car.structs import CarParams
from opendbc.safety.tests.libsafety import libsafety_py


APRK = 0x7B1
APRK_REPLY = 0x7B9
SPAS1 = 0x165
SPAS2 = 0x16A
STALK = 0x3C1
SPAS_FLAG = 4096
SYNC_FLAGS = 8192 | 1024 | 128 | 16 | 8 | 4 | 1
EXTENDED = bytes.fromhex("0210030000000000")
DISABLE = bytes.fromhex("0328030100000000")
RESTORE = bytes.fromhex("0328000100000000")
DEFAULT = bytes.fromhex("0210010000000000")
KEEPALIVE = bytes.fromhex("023e800000000000")
CRC8_STALK = mk_crc8_fun(CRC8J1850, init_crc=0x65, xor_out=0x65)


def wire_crc(address, data):
  crc = 0
  for value in data[2:] + address.to_bytes(2, "little"):
    crc = ((crc << 8) ^ CRC16_XMODEM[(crc >> 8) ^ value]) & 0xFFFF
  return crc ^ (0x819D if len(data) == 24 else 0x9F5B)


def spas_frame(address, counter, direction=0, changed_byte=None):
  size = 24 if address == SPAS1 else 32
  data = bytearray(size)
  data[2] = counter
  if address == SPAS2:
    data[16] = direction
  if changed_byte is not None:
    data[changed_byte] = 1
  data[:2] = wire_crc(address, data).to_bytes(2, "little")
  return bytes(data)


class TestHyundaiCanfdSpas(unittest.TestCase):
  def setUp(self):
    self.safety = libsafety_py.libsafety
    self.configure()

  def tearDown(self):
    self.assertFalse(self.safety.safety_redundancy_fault)

  def configure(self, flags=SPAS_FLAG, bus=0, controls_allowed=True):
    self.bus = bus
    self.now = 1_000_000
    self.assertEqual(self.safety.set_safety_hooks(CarParams.SafetyModel.hyundaiCanfd, flags), 0)
    self.safety.init_tests()
    self.safety.set_controls_allowed(controls_allowed)
    self.safety.set_timer(self.now)

  def advance(self, micros):
    self.now += micros
    self.safety.set_timer(self.now)

  def tx(self, addr, data, bus=None):
    return self.safety.safety_tx_hook(libsafety_py.make_CANPacket(addr, self.bus if bus is None else bus, data))

  def rx(self, addr, data, bus=None):
    return self.safety.safety_rx_hook(libsafety_py.make_CANPacket(addr, self.bus if bus is None else bus, data))

  def stalk(self, left_pressed=False, bad_crc=False, bus=None):
    data = bytearray(8)
    if left_pressed:
      data[3] = 0x40
    data[0] = CRC8_STALK(bytes(data[1:])) ^ int(bad_crc)
    self.rx(STALK, data, bus)

  def idle_stalk(self):
    # A real stalk is periodic (5 Hz); repeat during qualification so both
    # the stock SPAS and the stalk are fresh when the session opens.
    for _ in range(2):
      self.stalk()
      self.advance(200_000)
    self.stalk()

  def stock(self, count=10, direction=0, *, corrupt=False, bus=None, spas2_start=0):
    for counter in range(count):
      self.advance(20_000)
      for address in (SPAS1, SPAS2):
        data = spas_frame(address, (counter + (spas2_start if address == SPAS2 else 0)) % 256, direction)
        if corrupt:
          data = bytes([data[0] ^ 1]) + data[1:]
        self.rx(address, data, bus)

  def ack(self, body, bus=None):
    data = bytes([len(body)]) + body + bytes(7 - len(body))
    self.rx(APRK_REPLY, data, bus)

  def open_session(self, spas2_start=0):
    self.idle_stalk()
    self.stock(spas2_start=spas2_start)
    self.stalk()
    self.assertTrue(self.tx(APRK, EXTENDED))
    self.advance(10_000)
    self.ack(b"\x50\x03")
    self.assertTrue(self.tx(APRK, DISABLE))
    self.advance(10_000)
    self.ack(b"\x68\x03")
    self.advance(110_000)

  def test_compatible_pt_bus_after_both_acknowledgements(self):
    for extra_flags, bus in ((0, 0), (16, 1), (16 | 8, 0), (16 | 8 | 4, 0), (4, 0), (16 | 128, 1), (8, 0)):
      with self.subTest(extra_flags=extra_flags, bus=bus):
        self.configure(SPAS_FLAG | extra_flags, bus)
        self.open_session()
        self.assertFalse(self.tx(SPAS1, spas_frame(SPAS1, 10), (bus + 1) % 3))
        self.assertTrue(self.tx(SPAS1, spas_frame(SPAS1, 10)))
        self.assertTrue(self.tx(SPAS2, spas_frame(SPAS2, 10, 0x60)))
        self.assertFalse(self.tx(SPAS2, spas_frame(SPAS2, 11, 0x60)))
        self.advance(20_000)
        self.assertTrue(self.tx(SPAS2, spas_frame(SPAS2, 11, 0x60)))

  def test_each_initial_counter_follows_the_matching_stock_message(self):
    self.open_session(spas2_start=246)
    self.assertFalse(self.tx(SPAS1, spas_frame(SPAS1, 0)))
    self.assertFalse(self.tx(SPAS2, spas_frame(SPAS2, 10, 0x60)))
    self.assertTrue(self.tx(SPAS1, spas_frame(SPAS1, 10)))
    self.assertTrue(self.tx(SPAS2, spas_frame(SPAS2, 0, 0x60)))

  def test_disabled_never_allows_diagnostic_or_indicator_messages(self):
    self.configure(flags=0)
    self.stock()
    self.stalk()
    for command in (EXTENDED, DISABLE, RESTORE, DEFAULT, KEEPALIVE):
      self.assertFalse(self.tx(APRK, command))
    self.assertFalse(self.tx(SPAS1, spas_frame(SPAS1, 10)))
    self.assertFalse(self.tx(SPAS2, spas_frame(SPAS2, 10, 0x80)))

  def test_takeover_requires_controls_and_fresh_idle_stalk(self):
    self.stock()
    self.assertFalse(self.tx(APRK, EXTENDED))
    self.rx(STALK, bytes(24))
    self.assertFalse(self.tx(APRK, EXTENDED))
    self.stalk(bad_crc=True)
    self.assertFalse(self.tx(APRK, EXTENDED))
    self.stalk(left_pressed=True)
    self.assertFalse(self.tx(APRK, EXTENDED))
    self.idle_stalk()
    self.stock()
    self.safety.set_controls_allowed(False)
    self.assertFalse(self.tx(APRK, EXTENDED))
    self.safety.set_controls_allowed(True)
    self.assertTrue(self.tx(APRK, EXTENDED))

  def test_takeover_requires_ten_advancing_idle_stock_frames(self):
    self.idle_stalk()
    self.stock(count=9)
    self.assertFalse(self.tx(APRK, EXTENDED))
    for _ in range(10):
      self.advance(20_000)
      self.rx(SPAS1, spas_frame(SPAS1, 9))
      self.rx(SPAS2, spas_frame(SPAS2, 9))
    self.assertFalse(self.tx(APRK, EXTENDED))
    self.configure()
    self.idle_stalk()
    self.stock(corrupt=True)
    self.assertFalse(self.tx(APRK, EXTENDED))
    self.configure()
    self.idle_stalk()
    self.stock(direction=0x60)
    self.assertFalse(self.tx(APRK, EXTENDED))

  def test_both_acknowledgements_and_quiet_period_are_required(self):
    data = spas_frame(SPAS2, 10, 0x60)
    self.idle_stalk()
    self.stock()
    self.assertTrue(self.tx(APRK, EXTENDED))
    self.assertFalse(self.tx(APRK, DISABLE))
    self.ack(b"\x50\x03", bus=2)
    self.assertFalse(self.tx(APRK, DISABLE))
    self.ack(b"\x50\x01")
    self.assertFalse(self.tx(APRK, DISABLE))
    self.ack(b"\x50\x03")
    self.assertTrue(self.tx(APRK, DISABLE))
    self.advance(110_000)
    self.assertFalse(self.tx(SPAS2, data))
    self.ack(b"\x68\x03")
    self.assertFalse(self.tx(SPAS2, data))
    self.advance(110_000)
    self.assertTrue(self.tx(SPAS2, data))

  def test_late_ack_does_not_allow_communication_disable(self):
    self.idle_stalk()
    self.stock()
    self.assertTrue(self.tx(APRK, EXTENDED))
    self.advance(410_000)
    self.stalk()
    self.ack(b"\x50\x03")
    self.assertFalse(self.tx(APRK, DISABLE))

  def test_dlc_crc_payload_and_rolling_counter(self):
    self.open_session()
    data = spas_frame(SPAS2, 10, 0x60)
    self.assertFalse(self.tx(SPAS2, data[:24]))
    self.assertFalse(self.tx(SPAS2, bytes([data[0] ^ 1]) + data[1:]))
    self.assertFalse(self.tx(SPAS1, spas_frame(SPAS1, 10, changed_byte=3)))
    self.assertFalse(self.tx(SPAS2, spas_frame(SPAS2, 10, 0x60, changed_byte=31)))
    self.assertFalse(self.tx(SPAS2, spas_frame(SPAS2, 10, 0x20)))
    self.assertTrue(self.tx(SPAS2, data))
    self.advance(20_000)
    self.assertFalse(self.tx(SPAS2, data))
    self.assertFalse(self.tx(SPAS2, spas_frame(SPAS2, 11, 0x80)))
    self.assertTrue(self.tx(SPAS2, spas_frame(SPAS2, 11, 0x60)))

  def test_arbitrary_diagnostics_and_parked_replay_are_disallowed(self):
    self.idle_stalk()
    self.stock()
    for command in (RESTORE, DEFAULT, KEEPALIVE, bytes.fromhex("0328830100000000"),
                    bytes.fromhex("0211030000000000"), EXTENDED[:-1] + b"\x01"):
      self.assertFalse(self.tx(APRK, command))
    self.assertFalse(self.tx(SPAS1, spas_frame(SPAS1, 10)))
    self.assertFalse(self.tx(STALK, bytes(8)))

  def test_stock_return_driver_override_and_control_loss_revoke_output(self):
    for reason in ("stock", "driver", "stalk_timeout", "control", "watchdog"):
      with self.subTest(reason=reason):
        self.configure()
        self.open_session()
        self.assertTrue(self.tx(SPAS2, spas_frame(SPAS2, 10, 0x60)))
        if reason == "stock":
          self.rx(SPAS1, spas_frame(SPAS1, 10))
        elif reason == "driver":
          self.stalk(left_pressed=True)
          self.advance(20_000)
          self.stalk()
        elif reason == "stalk_timeout":
          self.advance(510_000)
        elif reason == "control":
          self.safety.set_controls_allowed(False)
        else:
          self.advance(1_600_000)
          self.stalk()
        self.advance(20_000)
        self.assertFalse(self.tx(SPAS2, spas_frame(SPAS2, 11, 0x60)))
        self.assertTrue(self.tx(APRK, RESTORE))
        self.assertFalse(self.tx(APRK, DEFAULT))
        self.ack(b"\x68\x00")
        self.assertTrue(self.tx(APRK, DEFAULT))
        self.assertFalse(self.tx(SPAS2, spas_frame(SPAS2, 11, 0x60)))

  def test_keepalive_cannot_extend_the_ten_second_lease(self):
    self.open_session()
    self.assertTrue(self.tx(SPAS2, spas_frame(SPAS2, 10, 0x60)))
    self.assertFalse(self.tx(APRK, KEEPALIVE))
    for tick in range(1, 494):
      self.advance(20_000)
      if tick % 10 == 0:
        self.stalk()
      if tick % 50 == 0:
        self.assertTrue(self.tx(APRK, KEEPALIVE))
      self.assertTrue(self.tx(SPAS2, spas_frame(SPAS2, (10 + tick) % 256, 0x60)))
    self.advance(20_000)
    self.assertFalse(self.tx(SPAS2, spas_frame(SPAS2, (10 + 494) % 256, 0x60)))
    self.assertTrue(self.tx(APRK, RESTORE))

  def test_recovery_retries_are_delayed_and_bounded(self):
    self.open_session()
    self.assertTrue(self.tx(APRK, RESTORE))
    for _ in range(2):
      self.assertFalse(self.tx(APRK, DEFAULT))
      self.advance(400_000)
      self.assertTrue(self.tx(APRK, DEFAULT))
      self.advance(999_999)
      self.assertFalse(self.tx(APRK, RESTORE))
      self.advance(1)
      self.assertTrue(self.tx(APRK, RESTORE))
    self.advance(400_000)
    self.assertTrue(self.tx(APRK, DEFAULT))
    self.advance(1_000_000)
    self.assertFalse(self.tx(APRK, RESTORE))

  def sync_inputs(self, counter=1, *, gas=False, brake=False, moving=True, torque=0, mdps_fault=None):
    for addr, size in ((0x35, 32), (0x175, 24), (0xA0, 24), (0xEA, 24)):
      data = bytearray(size)
      data[2] = counter
      if addr == 0x35:
        data[5] = int(gas)
      elif addr == 0x175:
        data[10] = 2 if brake else 0
      elif addr == 0xEA:
        data[10:12] = (4095 + torque).to_bytes(2, "little")
        data[6] = 0x40 if mdps_fault == "toi" else 0
        data[18] = 0x10 if mdps_fault == "aci" else 0
      else:
        data[8:16] = b"\x80\x00" * 4 if moving else bytes(8)
      data[:2] = wire_crc(addr, data).to_bytes(2, "little")
      self.assertTrue(self.rx(addr, bytes(data)))

  def sync_ready(self, start=0, count=10, *, flags=SYNC_FLAGS):
    self.configure(flags)
    self.idle_stalk()
    self.stock(count, spas2_start=start)
    self.sync_inputs()
    self.assertTrue(self.safety.get_controls_allowed())

  def defer(self, counter=9, direction=0x80, *, data=None, bus=0, packet_valid=True):
    packet = libsafety_py.make_CANPacket(SPAS2, bus, data if data is not None else spas_frame(SPAS2, counter, direction))
    return self.safety.safety_tx_defer_hook(packet, packet_valid)

  def response(self, counter=10, *, addr=SPAS2, data=None, bus=0, flag=None):
    ffi = libsafety_py.ffi
    packet = libsafety_py.make_CANPacket(addr, bus, data if data is not None else spas_frame(addr, counter))
    packet[0].fd = 1
    if flag:
      setattr(packet[0], flag, 0 if flag == "fd" else 1)
    out, send = ffi.new("CANPacket_t *"), ffi.new("bool *")
    self.assertTrue(self.safety.safety_rx_hook_with_response(packet, out, send))
    if not send[0]:
      return None
    self.assertEqual((out[0].addr, out[0].bus, out[0].fd, out[0].data_len_code), (SPAS2, 0, 1, 13))
    self.assertFalse(out[0].extended or out[0].returned or out[0].rejected)
    return bytes(ffi.buffer(out.data, 32))

  def test_sync_only_in_matched_mode_and_never_raw_tx(self):
    for flags in (0, SPAS_FLAG, SYNC_FLAGS | SPAS_FLAG, *(SYNC_FLAGS ^ bit for bit in (1, 4, 8, 16, 1024, 8192))):
      with self.subTest(flags=flags):
        self.configure(flags)
        self.assertFalse(self.defer())
        self.assertIsNone(self.response())
    self.sync_ready()
    for addr, data in ((APRK, EXTENDED), (APRK, DISABLE), (SPAS1, spas_frame(SPAS1, 10)), (SPAS2, spas_frame(SPAS2, 9, 0x80))):
      self.assertFalse(self.tx(addr, data))
    self.assertFalse(self.defer(bus=1))
    self.assertFalse(self.defer(bus=2))
    self.assertIsNone(self.response())

  def test_sync_preserves_stock_and_consumes_once(self):
    for direction in (0x60, 0x80):
      with self.subTest(direction=direction):
        self.sync_ready(start=245)
        self.assertTrue(self.defer(254, direction))
        self.advance(20_000)
        self.assertIsNone(self.response(10, addr=SPAS1))
        data = spas_frame(SPAS2, 255, 0x1B, changed_byte=27)
        expected = spas_frame(SPAS2, 0, direction | 0x1B, changed_byte=27)
        self.assertEqual(self.response(data=data), expected)
        self.assertFalse(self.tx(SPAS2, expected))
        self.advance(20_000)
        self.assertIsNone(self.response(0))

  def test_sync_invalid_host_cancels_pending(self):
    for data in (spas_frame(SPAS2, 9, 0x61), spas_frame(SPAS2, 9, 0x40), spas_frame(SPAS2, 9, 0x80, 13), bytes(32)):
      with self.subTest(data=data.hex()):
        self.sync_ready()
        self.assertTrue(self.defer())
        self.assertFalse(self.defer(data=data))
        self.assertIsNone(self.response())
    for invalid in ({"data": bytes(24)}, {"packet_valid": False}, {"bus": 1}):
      self.sync_ready()
      self.assertTrue(self.defer())
      self.assertFalse(self.defer(**invalid))
      self.assertIsNone(self.response())

  def test_sync_ignores_other_buses_and_echoes(self):
    self.sync_ready()
    self.assertTrue(self.defer())
    self.advance(20_000)
    for flag in ("returned", "rejected", "extended"):
      self.assertIsNone(self.response(flag=flag))
    self.assertIsNone(self.response(bus=1))
    self.assertIsNone(self.response(bus=2))
    self.assertEqual(self.response(), spas_frame(SPAS2, 11, 0x80))

  def test_sync_rejects_discontinuity_or_active_stock(self):
    for data in (bytes(32), bytes(24), spas_frame(SPAS2, 9), spas_frame(SPAS2, 11), spas_frame(SPAS2, 10, 0x60)):
      with self.subTest(data=data.hex()):
        self.sync_ready()
        self.assertTrue(self.defer())
        self.advance(20_000)
        self.assertIsNone(self.response(data=data))
        self.assertIsNone(self.response())
    self.sync_ready()
    self.assertTrue(self.defer())
    self.assertIsNone(self.response(flag="fd"))

  def test_sync_requires_qualified_both_streams_and_recent_request(self):
    for cause in ("missing_stock", "counter", "stale", "spas1_crc", "spas1_lost", "missing_pedals", "stale_inputs"):
      with self.subTest(cause=cause):
        self.sync_ready(count=9 if cause == "missing_stock" else 10)
        if cause == "missing_stock":
          self.assertTrue(self.defer(8))
          self.assertIsNone(self.response(9))
          continue
        if cause in ("missing_pedals", "stale_inputs"):
          if cause == "missing_pedals":
            self.configure(SYNC_FLAGS)
          self.idle_stalk()
          self.stock()
        self.assertTrue(self.defer(8 if cause == "counter" else 9))
        if cause == "spas1_crc":
          self.rx(SPAS1, bytes(24))
        if cause == "spas1_lost":
          self.advance(20_000)
          self.rx(SPAS2, spas_frame(SPAS2, 10))
          self.assertTrue(self.defer(10))
        self.advance(35_000 if cause == "stale" else 20_000)
        self.assertIsNone(self.response(11 if cause == "spas1_lost" else 10))

  def test_sync_driver_or_vehicle_veto_between_intent_and_stock(self):
    for cause in ("gas", "brake", "standstill", "stalk", "bad_stalk", "disengage", "relay", "neutral", "opposite"):
      with self.subTest(cause=cause):
        self.sync_ready()
        self.assertTrue(self.defer())
        self.advance(10_000)
        if cause in ("gas", "brake", "standstill"):
          self.sync_inputs(2, gas=cause == "gas", brake=cause == "brake", moving=cause != "standstill")
          self.sync_inputs(3)
        elif cause in ("stalk", "bad_stalk"):
          self.stalk(left_pressed=cause == "stalk", bad_crc=cause == "bad_stalk")
          self.stalk()
        elif cause == "disengage":
          self.safety.set_controls_allowed(False)
        elif cause == "relay":
          self.safety.set_relay_malfunction(True)
        else:
          self.assertTrue(self.defer(direction=0 if cause == "neutral" else 0x60))
        self.advance(10_000)
        self.assertIsNone(self.response())

  def test_sync_mdps_veto_and_threshold(self):
    for torque, fault in ((-250, None), (250, None), (-251, None), (251, None), (0, "toi"), (0, "aci")):
      with self.subTest(torque=torque, fault=fault):
        self.sync_ready()
        self.assertTrue(self.defer())
        self.advance(10_000)
        self.sync_inputs(2, torque=torque, mdps_fault=fault)
        self.advance(10_000)
        self.assertEqual(self.response() is not None, abs(torque) <= 250 and not fault)

  def test_sync_rate_and_ten_second_lease(self):
    self.sync_ready()
    for i in range(501):
      self.assertTrue(self.defer((i + 9) % 256))
      self.advance(20_000)
      if i % 10 == 0:
        self.stalk()
      self.sync_inputs((i + 2) % 256)
      self.rx(SPAS1, spas_frame(SPAS1, (i + 10) % 256))
      result = self.response((i + 10) % 256)
      self.assertEqual(result is not None, i < 499)
    self.sync_ready()
    self.assertTrue(self.defer())
    self.advance(20_000)
    self.assertIsNotNone(self.response())
    self.assertTrue(self.defer(10))
    self.advance(14_999)
    self.assertIsNone(self.response(11))
