"""Acknowledged APRK handoff for Hyundai CAN-FD turn signals."""

import math
from dataclasses import dataclass

from opendbc.car import CanData
from opendbc.car.crc import CRC8J1850, CRC16_XMODEM

SPAS = {0x165: 24, 0x16A: 32}
STALK = 0x3C1
APRK, RESPONSE = 0x7B1, 0x7B9
EXTENDED = bytes.fromhex("0210030000000000")
DISABLE = bytes.fromhex("0328030100000000")
ENABLE = bytes.fromhex("0328000100000000")
DEFAULT = bytes.fromhex("0210010000000000")
PRESENT = bytes.fromhex("023e800000000000")

STOCK_MAX_AGE = 0.1
STOCK_READY_COUNT = 10
ACK_TIMEOUT = 0.4
UPDATE_TIMEOUT = 0.2
MAX_DURATION = 10.0
SEND_INTERVAL = 0.02


def compatible(fingerprint, bus: int) -> bool:
  messages = fingerprint.get(bus, {})
  return messages.get(STALK) == 8 and all(messages.get(address) == size for address, size in SPAS.items())


def stalk_pressed(data: bytes) -> bool | None:
  if len(data) != 8:
    return None
  crc = 0
  for byte in data[1:]:
    crc = CRC8J1850[crc ^ byte]
  if data[0] != (crc ^ 0x65):
    return None
  return bool(data[3] & 0x40 or data[4] & 0x51)


def checksum(address: int, data: bytes | bytearray) -> int:
  crc = 0
  for byte in bytes(data[2:]) + address.to_bytes(2, "little"):
    crc = ((crc << 8) ^ CRC16_XMODEM[(crc >> 8) ^ byte]) & 0xFFFF
  return crc ^ {24: 0x819D, 32: 0x9F5B}[len(data)]


def frame(address: int, counter: int, direction: str | None, bus: int) -> CanData:
  data = bytearray(SPAS[address])
  data[2] = counter
  if address == 0x16A:
    data[16] = {None: 0, "left": 0x60, "right": 0x80}[direction]
  data[:2] = checksum(address, data).to_bytes(2, "little")
  return CanData(address, bytes(data), bus)


@dataclass
class Stock:
  stamp: float = -math.inf
  counter: int = -1
  consecutive: int = 0


class Session:
  def __init__(self, bus: int):
    self.bus = bus
    self.stock = {address: Stock() for address in SPAS}
    self.state = "idle"
    self.reason = ""
    self.changed = self.started = self.next_send = self.keepalive = 0.0
    self.request: str | None = None
    self.previous: str | None = None
    self.direction: str | None = None
    self.duration = MAX_DURATION
    self.counters = dict.fromkeys(SPAS, 0)
    self.reply: tuple[float, bytes] | None = None
    self.last_update: float | None = None
    self.restore_attempts = 0
    self.restore_ack = False
    self.stock_resumed = False
    self.stock_direction: int | None = None

  def observe(self, address: int, bus: int, data: bytes, now: float) -> None:
    if bus != self.bus:
      return
    if address in SPAS:
      stock = self.stock[address]
      if len(data) != SPAS[address] or int.from_bytes(data[:2], "little") != checksum(address, data):
        stock.consecutive = 0
        if address == 0x16A:
          self.stock_direction = None
        if self.state in ("extended", "disable", "quiet", "active"):
          self.reason = "stock_contract"
        return
      advancing = 0 <= now - stock.stamp < STOCK_MAX_AGE and data[2] == (stock.counter + 1) % 256
      stock.consecutive = min(20, stock.consecutive + 1) if advancing else 1
      stock.stamp, stock.counter = now, data[2]
      if address == 0x16A:
        self.stock_direction = data[16] >> 5
        if self.stock_direction and self.state in ("extended", "disable", "quiet"):
          self.reason = "stock_indicator"
      if self.state == "active":
        self.reason = "stock_conflict"
    elif address == RESPONSE and len(data) == 8 and 2 <= data[0] <= 7:
      self.reply = (now, data[1:1 + data[0]])

  def stock_ready(self, now: float) -> bool:
    return all(stock.consecutive >= STOCK_READY_COUNT and 0 <= now - stock.stamp < STOCK_MAX_AGE
               for stock in self.stock.values())

  def acknowledged(self, prefix: bytes, now: float) -> bool:
    return (self.reply is not None and self.changed <= self.reply[0] <= now and
            now - self.changed < ACK_TIMEOUT and self.reply[1].startswith(prefix))

  def enter(self, state: str, now: float) -> None:
    self.state, self.changed, self.reply = state, now, None

  def restore(self, now: float, reason: str) -> list[CanData]:
    self.reason = reason
    self.restore_attempts = 1
    self.restore_ack = False
    self.stock_resumed = False
    self.enter("restore_enable", now)
    return [CanData(APRK, ENABLE, self.bus)]

  def update_restore(self, now: float) -> list[CanData]:
    expired = now - self.changed >= ACK_TIMEOUT
    if self.state == "restore_enable":
      self.restore_ack = self.acknowledged(b"\x68\x00", now)
      if self.restore_ack or expired:
        self.enter("restore_default", now)
        return [CanData(APRK, DEFAULT, self.bus)]
    elif self.state == "restore_default":
      default_ack = self.acknowledged(b"\x50\x01", now)
      if default_ack or expired:
        self.restore_ack |= default_ack
        self.enter("restore_stock", now)
    elif self.stock_ready(now) and all(stock.stamp >= self.changed for stock in self.stock.values()):
      self.stock_resumed = True
      if self.restore_ack:
        self.request = self.direction = None
        self.enter("idle", now)
        return []

    if now - self.changed >= 1.0:
      if self.restore_attempts >= 3:
        self.enter("failed", now)
        self.reason = "restore_unconfirmed"
      else:
        self.restore_attempts += 1
        self.enter("restore_enable", now)
        return [CanData(APRK, ENABLE, self.bus)]
    return []

  def update(self, now: float, *, healthy: bool, request: str | None = None, direction: str | None = None,
             duration: float = MAX_DURATION, driver_override: bool = False) -> list[CanData]:
    continuous = self.last_update is not None and 0 <= now - self.last_update < UPDATE_TIMEOUT
    self.last_update = now
    changed_request = request != self.previous
    self.previous = request
    allowed = (healthy and continuous and not driver_override and direction in ("left", "right") and
               isinstance(request, str) and 0 < len(request) <= 100)
    if self.state == "idle":
      if changed_request and allowed and self.stock_direction == 0 and self.stock_ready(now):
        self.request, self.direction, self.started = request, direction, now
        self.duration = min(MAX_DURATION, max(0.1, duration))
        self.reason = ""
        self.enter("extended", now)
        return [CanData(APRK, EXTENDED, self.bus)]
      return []
    if self.state == "failed":
      return []
    if self.state.startswith("restore_"):
      return self.update_restore(now)

    if not allowed or request != self.request or direction != self.direction or now - self.started >= self.duration or self.reason:
      return self.restore(now, "driver_override" if driver_override else self.reason or "request_ended")
    if self.acknowledged(b"\x7f", now):
      return self.restore(now, "ecu_rejected")

    expired = now - self.changed >= ACK_TIMEOUT
    if self.state == "extended":
      if self.acknowledged(b"\x50\x03", now):
        if not self.stock_ready(now):
          return self.restore(now, "stock_lost")
        self.enter("disable", now)
        return [CanData(APRK, DISABLE, self.bus)]
      if expired:
        return self.restore(now, "session_timeout")
    elif self.state == "disable":
      if self.acknowledged(b"\x68\x03", now):
        self.enter("quiet", now)
      elif expired:
        return self.restore(now, "disable_timeout")
    elif self.state == "quiet":
      if expired:
        return self.restore(now, "ecu_not_quiet")
      if now - self.changed >= STOCK_MAX_AGE and all(now - stock.stamp >= STOCK_MAX_AGE for stock in self.stock.values()):
        self.counters = {address: (stock.counter + 1) % 256 for address, stock in self.stock.items()}
        self.enter("active", now)
        self.next_send, self.keepalive = now, now + 1.0

    if self.state != "active":
      return []

    sends = []
    if now >= self.keepalive:
      sends.append(CanData(APRK, PRESENT, self.bus))
      self.keepalive = now + 1.0
    if now >= self.next_send:
      for address, counter in self.counters.items():
        sends.append(frame(address, counter, self.direction, self.bus))
        self.counters[address] = (counter + 1) % 256
      self.next_send = now + SEND_INTERVAL
    return sends
