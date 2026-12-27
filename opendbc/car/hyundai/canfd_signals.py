from types import SimpleNamespace

from opendbc.can.parser import CANParser

BLINKER = SimpleNamespace(
  lamp_msg="BLINKERS",
  alt_lamp_msg="BLINKERS_ALT",
  stalk_msg="BLINKER_STALKS",
  lamp_fields=("LEFT_LAMP", "RIGHT_LAMP", "LEFT_LAMP_ALT", "RIGHT_LAMP_ALT"),
  stalk_fields=("LEFT_BLINKER", "RIGHT_BLINKER", "LEFT_BLINKER_TAP", "RIGHT_BLINKER_TAP"),
  lamp_max_age_ns=300_000_000,
  stalk_max_age_ns=500_000_000,
  counter_modulus=256,
)
BLINKER.messages = (BLINKER.lamp_msg, BLINKER.alt_lamp_msg, BLINKER.stalk_msg)


def fresh_values(parser: CANParser, name: str, signal: str, max_age_ns: int) -> dict[str, float] | None:
  stamp = parser.ts_nanos[name][signal]
  if stamp > 0 and 0 <= parser._last_update_nanos - stamp <= max_age_ns:
    return parser.vl[name]
  return None


def blinker_lamps(parser: CANParser) -> tuple[bool, bool]:
  lamps = fresh_values(parser, BLINKER.lamp_msg, "LEFT_LAMP", BLINKER.lamp_max_age_ns)
  if lamps is None:
    lamps = fresh_values(parser, BLINKER.alt_lamp_msg, "LEFT_LAMP", BLINKER.lamp_max_age_ns)
  if lamps is None:
    return False, False
  return bool(lamps["LEFT_LAMP"] or lamps["LEFT_LAMP_ALT"]), bool(lamps["RIGHT_LAMP"] or lamps["RIGHT_LAMP_ALT"])


class BlinkerStalk:
  def __init__(self):
    self.left_pressed = self.right_pressed = False
    self.left_count = self.right_count = 0

  def update(self, parser: CANParser) -> tuple[int, int, int]:
    stalk = fresh_values(parser, BLINKER.stalk_msg, "LEFT_BLINKER", BLINKER.stalk_max_age_ns)
    lever = 0
    if stalk is not None:
      left = bool(stalk["LEFT_BLINKER"])
      right = bool(stalk["RIGHT_BLINKER"])
      if left and not self.left_pressed:
        self.left_count = (self.left_count + 1) % BLINKER.counter_modulus
      if right and not self.right_pressed:
        self.right_count = (self.right_count + 1) % BLINKER.counter_modulus
      self.left_pressed, self.right_pressed = left, right
      tap = stalk["LEFT_BLINKER_TAP"] or stalk["RIGHT_BLINKER_TAP"]
      lever = 1 if tap else 2 if left or right else 0
    return self.left_count, self.right_count, lever
