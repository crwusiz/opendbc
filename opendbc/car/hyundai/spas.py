"""Hyundai CAN-FD indicators via APRK handoff or a stock-synchronized Panda."""

import math
from collections.abc import Mapping
from dataclasses import dataclass, field
from types import MappingProxyType

from opendbc.car import CanData
from opendbc.car.crc import CRC8J1850, CRC16_XMODEM


@dataclass(frozen=True, slots=True)
class StalkConfig:
  addr: int = 0x3C1
  size: int = 8
  crc_xor: int = 0x65


STALK = StalkConfig()


@dataclass(frozen=True, slots=True)
class SpasConfig:
  indicator_addr: int = 0x16A
  direction_values: Mapping[str | None, int] = field(default_factory=lambda: MappingProxyType({None: 0, "left": 0x60, "right": 0x80}))
  crc_xor: Mapping[int, int] = field(default_factory=lambda: MappingProxyType({24: 0x819D, 32: 0x9F5B}))
  counter_modulus: int = 256
  stock_max_age_s: float = 0.1
  stock_ready_count: int = 10
  stock_count_limit: int = 20
  update_timeout_s: float = 0.2
  min_duration_s: float = 0.1
  max_duration_s: float = 10.0
  send_interval_s: float = 0.02
  sync_tx_timeout_s: float = 0.12
  sync_stock_age_s: float = 0.04
  max_request_length: int = 100
  sizes: Mapping[int, int] = field(init=False)

  def __post_init__(self):
    object.__setattr__(self, "sizes", MappingProxyType({0x165: 24, self.indicator_addr: 32}))


SPAS = SpasConfig()


@dataclass(frozen=True, slots=True)
class AprkConfig:
  request_addr: int = 0x7B1
  response_addr: int = 0x7B9
  extended: bytes = bytes.fromhex("0210030000000000")
  disable: bytes = bytes.fromhex("0328030100000000")
  enable: bytes = bytes.fromhex("0328000100000000")
  default: bytes = bytes.fromhex("0210010000000000")
  present: bytes = bytes.fromhex("023e800000000000")
  extended_ack: bytes = b"\x50\x03"
  disable_ack: bytes = b"\x68\x03"
  enable_ack: bytes = b"\x68\x00"
  default_ack: bytes = b"\x50\x01"
  negative_response: bytes = b"\x7f"
  ack_timeout_s: float = 0.4
  keepalive_interval_s: float = 1.0
  restore_timeout_s: float = 1.0
  max_restore_attempts: int = 3


APRK = AprkConfig()


def compatible(fingerprint, bus: int) -> bool:
  messages = fingerprint.get(bus, {})
  return messages.get(STALK.addr) == STALK.size and all(messages.get(address) == size for address, size in SPAS.sizes.items())


def stalk_pressed(data: bytes) -> bool | None:
  if len(data) != STALK.size:
    return None
  crc = 0
  for byte in data[1:]:
    crc = CRC8J1850[crc ^ byte]
  if data[0] != (crc ^ STALK.crc_xor):
    return None
  return bool(data[3] & 0x40 or data[4] & 0x51)


def checksum(address: int, data: bytes | bytearray) -> int:
  crc = 0
  for byte in bytes(data[2:]) + address.to_bytes(2, "little"):
    crc = ((crc << 8) ^ CRC16_XMODEM[(crc >> 8) ^ byte]) & 0xFFFF
  return crc ^ SPAS.crc_xor[len(data)]


def frame(address: int, counter: int, direction: str | None, bus: int) -> CanData:
  data = bytearray(SPAS.sizes[address])
  data[2] = counter
  if address == SPAS.indicator_addr:
    data[16] = SPAS.direction_values[direction]
  data[:2] = checksum(address, data).to_bytes(2, "little")
  return CanData(address, bytes(data), bus)


@dataclass
class Stock:
  stamp: float = -math.inf
  counter: int = -1
  consecutive: int = 0
  data: bytes = b""


class _StockSession:
  def __init__(self, bus: int):
    self.bus = bus
    self.stock = {address: Stock() for address in SPAS.sizes}
    self.state = "idle"
    self.reason = ""
    self.started = 0.0
    self.request: str | None = None
    self.previous: str | None = None
    self.direction: str | None = None
    self.duration = SPAS.max_duration_s
    self.last_update: float | None = None
    self.stock_direction: int | None = None

  def observe(self, address: int, bus: int, data: bytes, now: float) -> None:
    if bus != self.bus:
      return
    if address in SPAS.sizes:
      stock = self.stock[address]
      if len(data) != SPAS.sizes[address] or int.from_bytes(data[:2], "little") != checksum(address, data):
        stock.consecutive = 0
        if address == SPAS.indicator_addr:
          self.stock_direction = None
        if self.state in ("extended", "disable", "quiet", "sync_wait", "active"):
          self.reason = "stock_contract"
        return
      advancing = 0 <= now - stock.stamp < SPAS.stock_max_age_s and data[2] == (stock.counter + 1) % SPAS.counter_modulus
      stock.consecutive = min(SPAS.stock_count_limit, stock.consecutive + 1) if advancing else 1
      stock.stamp, stock.counter, stock.data = now, data[2], data
      if address == SPAS.indicator_addr:
        self.stock_direction = data[16] >> 5
        if self.stock_direction and self.state in ("extended", "disable", "quiet", "sync_wait", "active"):
          self.reason = "stock_indicator"

  def stock_ready(self, now: float) -> bool:
    return all(stock.consecutive >= SPAS.stock_ready_count and 0 <= now - stock.stamp < SPAS.stock_max_age_s
               for stock in self.stock.values())

  def _request(self, now: float, healthy: bool, request: str | None, direction: str | None,
               driver_override: bool) -> tuple[bool, bool]:
    continuous = self.last_update is not None and 0 <= now - self.last_update < SPAS.update_timeout_s
    self.last_update = now
    changed = request != self.previous
    self.previous = request
    allowed = (healthy and continuous and not driver_override and direction in ("left", "right") and
               isinstance(request, str) and 0 < len(request) <= SPAS.max_request_length)
    return changed, allowed


class Session(_StockSession):
  def __init__(self, bus: int):
    super().__init__(bus)
    self.changed = self.next_send = self.keepalive = 0.0
    self.counters = dict.fromkeys(SPAS.sizes, 0)
    self.reply: tuple[float, bytes] | None = None
    self.restore_attempts = 0
    self.restore_ack = False
    self.stock_resumed = False

  def observe(self, address: int, bus: int, data: bytes, now: float) -> None:
    super().observe(address, bus, data, now)
    if bus == self.bus:
      if address in SPAS.sizes and self.state == "active" and self.reason != "stock_contract":
        self.reason = "stock_conflict"
      elif address == APRK.response_addr and len(data) == 8 and 2 <= data[0] <= 7:
        self.reply = (now, data[1:1 + data[0]])

  def acknowledged(self, prefix: bytes, now: float) -> bool:
    return (self.reply is not None and self.changed <= self.reply[0] <= now and
            now - self.changed < APRK.ack_timeout_s and self.reply[1].startswith(prefix))

  def enter(self, state: str, now: float) -> None:
    self.state, self.changed, self.reply = state, now, None

  def restore(self, now: float, reason: str) -> list[CanData]:
    self.reason = reason
    self.restore_attempts = 1
    self.restore_ack = False
    self.stock_resumed = False
    self.enter("restore_enable", now)
    return [CanData(APRK.request_addr, APRK.enable, self.bus)]

  def update_restore(self, now: float) -> list[CanData]:
    expired = now - self.changed >= APRK.ack_timeout_s
    if self.state == "restore_enable":
      self.restore_ack = self.acknowledged(APRK.enable_ack, now)
      if self.restore_ack or expired:
        self.enter("restore_default", now)
        return [CanData(APRK.request_addr, APRK.default, self.bus)]
    elif self.state == "restore_default":
      default_ack = self.acknowledged(APRK.default_ack, now)
      if default_ack or expired:
        self.restore_ack |= default_ack
        self.enter("restore_stock", now)
    elif self.stock_ready(now) and all(stock.stamp >= self.changed for stock in self.stock.values()):
      self.stock_resumed = True
      if self.restore_ack:
        self.request = self.direction = None
        self.enter("idle", now)
        return []

    if now - self.changed >= APRK.restore_timeout_s:
      # An unanswered initial session never sent disable. If both stock streams
      # are still healthy, end the retries after one full restore, but never
      # rearm without an ECU acknowledgement.
      no_handoff = self.reason == "session_timeout" and self.stock_resumed and self.stock_ready(now)
      if no_handoff or self.restore_attempts >= APRK.max_restore_attempts:
        self.enter("failed", now)
        self.reason = "restore_unconfirmed"
      else:
        self.restore_attempts += 1
        self.enter("restore_enable", now)
        return [CanData(APRK.request_addr, APRK.enable, self.bus)]
    return []

  def update(self, now: float, *, healthy: bool, request: str | None = None, direction: str | None = None,
             duration: float = SPAS.max_duration_s, driver_override: bool = False) -> list[CanData]:
    changed_request, allowed = self._request(now, healthy, request, direction, driver_override)
    if self.state == "idle":
      if changed_request and allowed and self.stock_direction == 0 and self.stock_ready(now):
        self.request, self.direction, self.started = request, direction, now
        self.duration = min(SPAS.max_duration_s, max(SPAS.min_duration_s, duration))
        self.reason = ""
        self.enter("extended", now)
        return [CanData(APRK.request_addr, APRK.extended, self.bus)]
      return []
    if self.state == "failed":
      return []
    if self.state.startswith("restore_"):
      return self.update_restore(now)

    if not allowed or request != self.request or direction != self.direction or now - self.started >= self.duration or self.reason:
      return self.restore(now, "driver_override" if driver_override else self.reason or "request_ended")
    if self.acknowledged(APRK.negative_response, now):
      return self.restore(now, "ecu_rejected")

    expired = now - self.changed >= APRK.ack_timeout_s
    if self.state == "extended":
      if self.acknowledged(APRK.extended_ack, now):
        if not self.stock_ready(now):
          return self.restore(now, "stock_lost")
        self.enter("disable", now)
        return [CanData(APRK.request_addr, APRK.disable, self.bus)]
      if expired:
        return self.restore(now, "session_timeout")
    elif self.state == "disable":
      if self.acknowledged(APRK.disable_ack, now):
        self.enter("quiet", now)
      elif expired:
        return self.restore(now, "disable_timeout")
    elif self.state == "quiet":
      if expired:
        return self.restore(now, "ecu_not_quiet")
      if now - self.changed >= SPAS.stock_max_age_s and all(now - stock.stamp >= SPAS.stock_max_age_s for stock in self.stock.values()):
        self.counters = {address: (stock.counter + 1) % SPAS.counter_modulus for address, stock in self.stock.items()}
        self.enter("active", now)
        self.next_send, self.keepalive = now, now + APRK.keepalive_interval_s

    if self.state != "active":
      return []

    sends = []
    if now >= self.keepalive:
      sends.append(CanData(APRK.request_addr, APRK.present, self.bus))
      self.keepalive = now + APRK.keepalive_interval_s
    if now >= self.next_send:
      for address, counter in self.counters.items():
        sends.append(frame(address, counter, self.direction, self.bus))
        self.counters[address] = (counter + 1) % SPAS.counter_modulus
      self.next_send = now + SPAS.send_interval_s
    return sends


class SyncSession(_StockSession):
  """Submit one local intent per stock counter. Only Panda constructs a bus frame."""

  def __init__(self, bus: int):
    super().__init__(bus)
    self.last_counter = -1
    self.tx_at = -math.inf

  def observe(self, address: int, bus: int, data: bytes, now: float) -> None:
    super().observe(address, bus, data, now)
    if self.state not in ("sync_wait", "active") or address != SPAS.indicator_addr:
      return
    if bus == self.bus + 192:
      self.reason = "panda_rejected"
    elif bus == self.bus + 128:
      # The board queues the original RX before its TX echo. An echo confirms
      # submission to the CAN controller only. ATC still checks the actual lamp.
      if not 0 <= now - self.tx_at < SPAS.sync_tx_timeout_s:
        self.reason = "panda_timeout"
        return
      stock = self.stock[address]
      if (self.started <= stock.stamp <= now and now - stock.stamp < SPAS.sync_stock_age_s and
          stock.counter == (self.last_counter + 1) % SPAS.counter_modulus and self.stock_direction == 0):
        expected = bytearray(stock.data)
        expected[2] = (stock.counter + 1) % SPAS.counter_modulus
        expected[16] |= SPAS.direction_values[self.direction]
        expected[:2] = checksum(address, expected).to_bytes(2, "little")
        if data == expected:
          self.tx_at = now
          self.state = "active"
          return
      self.reason = "panda_mismatch"

  def update(self, now: float, *, healthy: bool, request: str | None = None, direction: str | None = None,
             duration: float = SPAS.max_duration_s, driver_override: bool = False) -> list[CanData]:
    changed, allowed = self._request(now, healthy, request, direction, driver_override)
    stock = self.stock[SPAS.indicator_addr]
    ready = (self.stock_ready(now) and self.stock_direction == 0 and
             all(now - s.stamp < SPAS.sync_stock_age_s for s in self.stock.values()))
    if self.state == "failed":
      return []
    if self.state == "idle":
      if not (changed and allowed and ready):
        return []
      self.request, self.direction, self.started = request, direction, now
      self.duration = min(SPAS.max_duration_s, max(SPAS.min_duration_s, duration))
      self.state, self.reason = "sync_wait", ""
      self.last_counter, self.tx_at = -1, now

    if not self.reason and now - self.tx_at >= SPAS.sync_tx_timeout_s:
      self.reason = "panda_timeout"
    if (self.reason or not allowed or not ready or request != self.request or direction != self.direction or
        now - self.started >= self.duration):
      self.state = "failed" if self.reason.startswith("panda_") else "idle"
      self.request = self.direction = None
      # A neutral intent only clears the pending request in Panda. It never goes on the wire.
      return [frame(SPAS.indicator_addr, stock.counter, None, self.bus)]
    if stock.counter == self.last_counter:
      return []
    self.last_counter = stock.counter
    return [frame(SPAS.indicator_addr, stock.counter, direction, self.bus)]
