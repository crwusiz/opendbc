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
EXTENDED = bytes.fromhex("0210030000000000")
DISABLE = bytes.fromhex("0328030100000000")
RESTORE = bytes.fromhex("0328000100000000")
DEFAULT = bytes.fromhex("0210010000000000")
KEEPALIVE = bytes.fromhex("023e800000000000")
CRC8_STALK = mk_crc8_fun(CRC8J1850, init_crc=0x65, xor_out=0x65)


def spas_frame(address, counter, direction=0, changed_byte=None):
  size, final_xor = (24, 0x819D) if address == SPAS1 else (32, 0x9F5B)
  data = bytearray(size)
  data[2] = counter
  if address == SPAS2:
    data[16] = direction
  if changed_byte is not None:
    data[changed_byte] = 1
  crc = 0
  for value in data[2:] + address.to_bytes(2, "little"):
    crc = ((crc << 8) ^ CRC16_XMODEM[(crc >> 8) ^ value]) & 0xFFFF
  data[:2] = (crc ^ final_xor).to_bytes(2, "little")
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
