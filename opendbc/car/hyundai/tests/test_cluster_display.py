from types import SimpleNamespace

import pytest

from opendbc.can import CANPacker, CANParser
from opendbc.car import Bus, structs
from opendbc.car.hyundai import carstate, hyundaicanfd
from opendbc.car.hyundai.values import CAR, HyundaiFlags, HyundaiExFlags


@pytest.fixture
def cluster(monkeypatch):
  navigation = SimpleNamespace(active=False)
  monkeypatch.setattr(hyundaicanfd.SpeedLimiter, 'instance',
                      lambda: SimpleNamespace(recv=lambda: None, get_active=lambda: navigation.active))

  packer = CANPacker('hyundai_canfd_generated')
  definition = packer.dbc.name_to_msg['CCNC_0x161']
  stock: dict[str, float] = {key: 0 for key in definition.sigs}
  stock.update(ALERTS_1=11, ALERTS_3=18, LANE_HIGHLIGHT=5, LANE_HIGHLIGHT_DISTANCE=123.4)
  out = structs.CarState()
  out.cruiseState.available = True
  state = SimpleNamespace(out=out, ccnc_msg_161=stock, ccnc_msg_162=None, ccnc_display_updates=set(), adrv_msg_160=None,
                          ccnc_display=hyundaicanfd.CcncDisplay(),
                          adrv_msg_1ea=None, lfahda_cluster_info=None, cruise_buttons_msg=None,
                          leftLnPosition=1.7, rightLnPosition=1.7, leftLnQualStat=2, rightLnQualStat=2,
                          left_lane_line_warning=hyundaicanfd.LaneLineWarning(),
                          right_lane_line_warning=hyundaicanfd.LaneLineWarning(),
                          left_lane_line_visibility=hyundaicanfd.LaneLineVisibility(),
                          right_lane_line_visibility=hyundaicanfd.LaneLineVisibility())
  control = structs.CarControl(enabled=True)
  cp = structs.CarParams(flags=int(HyundaiFlags.CANFD_CAMERA_SCC), exFlags=int(HyundaiExFlags.CCNC))

  def emit_messages(frame):
    return hyundaicanfd.create_adrv_messages(packer, cp, control, state, None,
                                            SimpleNamespace(ECAN=0, CAM=2), frame, 80, control.hudControl)

  def emit(frame=5, expected_alerts=(11, 18)):
    original = stock.copy()
    state.ccnc_display_updates = {0x161}
    messages = emit_messages(frame)
    assert len(messages) == 1
    address, data, bus = messages[0]
    assert (address, bus) == (0x161, 0)
    assert stock == original
    values = {key: sig.get_raw_value(data) * sig.factor + sig.offset for key, sig in definition.sigs.items()}
    assert values['CHECKSUM'] == hyundaicanfd.hkg_can_fd_checksum(address, None, bytearray(data))
    assert (values['ALERTS_1'], values['ALERTS_3']) == expected_alerts
    return values

  return SimpleNamespace(emit=emit, emit_messages=emit_messages, navigation=navigation, control=control, state=state, cp=cp)


def test_ccnc_162_preserves_stock_hdp_icon(cluster):
  parser = CANParser('hyundai_canfd_generated', [('CCNC_0x162', 20)], 2)
  cluster.cp.carFingerprint = CAR.KIA_EV9
  cluster.state.ccnc_msg_161 = None
  cluster.control.latActive = True
  cluster.navigation.active = True
  assert cluster.emit_messages(0) == []

  for counter, (icon, fault) in enumerate([(0, 2), (1, 0), (0, 1)], start=1):
    stock = bytearray(32)
    stock[2] = counter
    stock[23] = 0x28 | (icon << 4)  # Set adjacent input bits to catch an off-by-one mapping.
    stock[30] = fault << 3
    stock[:2] = hyundaicanfd.hkg_can_fd_checksum(0x162, None, stock).to_bytes(2, 'little')
    assert parser.update([(counter * 50_000_000, [(0x162, bytes(stock), 2)])]) == {0x162}
    cluster.state.ccnc_msg_162 = parser.vl['CCNC_0x162']
    cluster.state.ccnc_display_updates = {0x162}
    assert cluster.state.ccnc_msg_162['HDP_ICON'] == icon
    [(address, data, bus)] = cluster.emit_messages(counter * 5)
    assert (address, bus) == (0x162, 0)
    assert (data[23] >> 4) & 1 == icon
    assert (data[30] >> 3) & 7 == fault
    assert int.from_bytes(data[:2], 'little') == hyundaicanfd.hkg_can_fd_checksum(address, None, bytearray(data))


def test_ccnc_replaces_each_fresh_camera_display_frame_once(cluster, monkeypatch):
  cp = structs.CarParams(carFingerprint=CAR.HYUNDAI_IONIQ5_PE, flags=int(CAR.HYUNDAI_IONIQ5_PE.config.flags | HyundaiFlags.CANFD_CAMERA_SCC),
                         exFlags=int(HyundaiExFlags.CCNC), safetyConfigs=[{}])
  monkeypatch.setattr(carstate, 'Params', lambda: {'FingerPrints': '{0: {}, 1: {}, 2: {353: 32, 354: 32}}'})
  state = carstate.CarState(cp)
  parsers = state.get_can_parsers(cp)
  cam = parsers[Bus.cam]
  packer = CANPacker(cam.dbc_name)
  can = SimpleNamespace(ECAN=0, CAM=cam.bus)

  def emit(frame):
    return hyundaicanfd.create_adrv_messages(packer, cp, cluster.control, state, None, can, frame, 80, cluster.control.hudControl)

  def step(frame, inputs):
    cam.update([(1_000_000_000 + frame * 10_000_000, inputs)])
    state.update(parsers)
    output = emit(frame)
    assert not emit(frame)
    for address, data, bus in output:
      assert bus == can.ECAN
      assert int.from_bytes(data[:2], 'little') == hyundaicanfd.hkg_can_fd_checksum(address, None, bytearray(data))
    return [(address, data[2]) for address, data, _ in output]

  def camera(address, counter):
    return packer.make_can_msg(address, cam.bus, {'COUNTER': counter})

  assert step(0, []) == []
  assert step(2, [camera(0x161, 70), camera(0x162, 255)]) == [(0x161, 70), (0x162, 255)]
  assert step(5, []) == []
  assert step(6, [camera(0x162, 0)]) == [(0x162, 0)]
  assert step(7, [camera(0x161, 71)]) == [(0x161, 71)]
  address, data, bus = camera(0x162, 1)
  assert step(10, [(address, data[:-1] + bytes([data[-1] ^ 1]), bus)]) == []
  assert step(900, []) == []
  assert step(902, [camera(0x162, 2)]) == [(0x162, 2)]


def test_ccnc_lane_position_recovers_after_missing_right_line(cluster):
  # IONIQ 5 PE, 2026-12-24. The left line reached the limit before the right line returned.
  cluster.control.latActive = True
  cluster.state.out.rightBlinker = True
  cluster.state.ccnc_msg_161.update(LANELINE_LEFT_POSITION=15, LANELINE_RIGHT_POSITION=15)
  samples = [
    (0.0, 0, 0.0, 0, (15, 15)),
    *[(-2.0248375, 3, 0.0, 0, (15, 15))] * 5,
    (-2.0169125, 3, 0.0, 0, (18, 12)),
    (-1.8980375, 3, 1.22045, 3, (18, 12)),
  ]
  for i, (left, left_quality, right, right_quality, expected) in enumerate(samples):
    cluster.state.leftLnPosition, cluster.state.leftLnQualStat = left, left_quality
    cluster.state.rightLnPosition, cluster.state.rightLnQualStat = right, right_quality
    values = cluster.emit(frame=i * 5)
    assert (values['LANELINE_LEFT_POSITION'], values['LANELINE_RIGHT_POSITION']) == expected


@pytest.mark.parametrize('left,right,expected', [
  ((-2.0248375, 3), (1.1, 1), (14, 16)),
  ((0.0, 0), (2.0248375, 3), (14, 16)),
  ((-2.0248375, 3), (2.0248375, 3), (14, 16)),
  ((-1.4, 0), (1.3, 1), (14, 16)),
  ((0.0, 0), (0.0, 0), (14, 16)),
  ((-0.01, 3), (0.01, 3), (14, 16)),
  ((-4.0, 3), (0.0, 0), (14, 16)),
  ((float('nan'), 3), (float('inf'), 3), (14, 16)),
  ((-1.7, 1), (1.98125, 3), (13, 17)),
  ((-2.0248375, 3), (0.832125, 3), (23, 7)),
  ((0.0277375, 3), (2.0248375, 3), (0, 30)),
  ((-1.7553875, 3), (1.164975, 2), (18, 12)),
])
def test_ccnc_lane_positions_use_only_reliable_lines(cluster, left, right, expected):
  cluster.control.latActive = True
  cluster.state.out.leftBlinker = True
  cluster.state.ccnc_msg_161.update(LANELINE_LEFT_POSITION=14, LANELINE_RIGHT_POSITION=16)
  cluster.state.leftLnPosition, cluster.state.leftLnQualStat = left
  cluster.state.rightLnPosition, cluster.state.rightLnQualStat = right
  values = cluster.emit()
  assert (values['LANELINE_LEFT_POSITION'], values['LANELINE_RIGHT_POSITION']) == expected


@pytest.mark.parametrize('alert2,alert3', [(1, 0), (2, 0), (0, 26)])
def test_stock_hands_on_warning_and_chime_remain_together(cluster, alert2, alert3):
  cluster.state.ccnc_msg_161.update(ALERTS_2=alert2, ALERTS_3=alert3, SOUNDS_2=3)
  cluster.state.ccnc_display_updates = {0x161}
  [(_, data, _)] = cluster.emit_messages(2)
  raw = int.from_bytes(data, 'little')
  assert ((raw >> 134) & 31, (raw >> 139) & 31, (raw >> 164) & 15) == (alert2, alert3, 3)


def test_stock_hands_on_stages_keep_counter_and_chime_until_clear(cluster):
  for frame, (alert, sound) in enumerate(((1, 0), (2, 3), (2, 0), (0, 0)), start=1):
    counter = (253 + frame) % 256
    stock = cluster.state.ccnc_msg_161
    stock.update(COUNTER=counter, ALERTS_2=alert, ALERTS_3=0, SOUNDS_2=sound)
    original = stock.copy()
    cluster.state.ccnc_display_updates = {0x161}
    [(address, data, bus)] = cluster.emit_messages(frame)
    raw = int.from_bytes(data, 'little')
    assert (address, bus, data[2]) == (0x161, 0, counter)
    assert ((raw >> 134) & 31, (raw >> 164) & 15) == (alert, sound)
    assert int.from_bytes(data[:2], 'little') == hyundaicanfd.hkg_can_fd_checksum(address, None, bytearray(data))
    assert stock == original and not cluster.emit_messages(frame)


@pytest.mark.parametrize('alert2', [0, 1, 2, 5, 6, 7, 8, 9, 10, 12, 14, 21, 22])
def test_ccnc_sounds_and_daw_follow_camera_alerts(cluster, alert2):
  stock = cluster.state.ccnc_msg_161
  stock.update(ALERTS_1=0, ALERTS_2=alert2, ALERTS_3=17, DAW_ICON=1, SOUNDS_1=6, SOUNDS_2=3, SOUNDS_3=5, SOUNDS_4=2)
  values = cluster.emit(expected_alerts=(0, 0))
  assert values['ALERTS_2'] == (0 if alert2 in (5, 6, 22) else alert2)
  assert values['DAW_ICON'] == (0 if alert2 in (1, 2, 5, 6, 10, 21, 22) else 1)
  sounds = tuple(values[f'SOUNDS_{i}'] for i in range(1, 5))
  if alert2 in (7, 8, 9, 10, 14, 21):
    assert sounds == (6, 3, 5, 2)
  elif alert2 in (1, 2):
    assert sounds == (0, 3, 0, 0)
  else:
    assert sounds == (0, 0, 0, 0)


@pytest.mark.parametrize('alert3', [0, 3, 4, 7, 10, 13, 14, 17, 18, 19, 20, 26, 27, 28])
def test_ccnc_sound_3_tracks_the_local_popup_filter(cluster, alert3):
  cluster.state.ccnc_msg_161.update(ALERTS_1=0, ALERTS_3=alert3, SOUNDS_2=3, SOUNDS_3=5)
  filtered = alert3 in (3, 4, 17, 19, 20, 27, 28)
  values = cluster.emit(expected_alerts=(0, 0 if filtered else alert3))
  assert values['SOUNDS_3'] == (0 if filtered else 5)
  assert values['SOUNDS_2'] == (3 if alert3 == 26 else 0)


def test_ccnc_emergency_keeps_camera_sound_requests(cluster):
  cluster.state.ccnc_msg_161.update(SOUNDS_1=6, SOUNDS_2=3, SOUNDS_3=5, SOUNDS_4=2)
  values = cluster.emit()
  assert tuple(values[f'SOUNDS_{i}'] for i in range(1, 5)) == (6, 3, 5, 2)


@pytest.mark.parametrize('event,expected', [
  ('speedTooHigh/warning', 83), ('canError/immediateDisable', 147), ('canBusMissing/noEntry', 147),
  ('controlsMismatch/immediateDisable', 147), ('vehicleSensorsInvalid/noEntry', 147),
  ('relayMalfunction/permanent', 147), ('locationdPermanentError', 147), ('paramsdPermanentError', 147),
  ('reverseGear/userDisable', 0), ('', 0),
])
def test_ccnc_alerts_4_use_only_empty_stock_field_and_clear(cluster, event, expected):
  cluster.control.hudControl.alertType = event
  assert cluster.emit(5)['ALERTS_4'] == expected
  cluster.state.ccnc_msg_161['ALERTS_4'] = 176
  assert cluster.emit(10)['ALERTS_4'] == 176
  cluster.state.ccnc_msg_161['ALERTS_4'] = 0
  cluster.control.hudControl.alertType = ''
  assert cluster.emit(15)['ALERTS_4'] == 0


def test_ccnc_engage_popup_is_timed_from_transition_and_preserves_stock(cluster):
  cluster.control.enabled = False
  assert cluster.emit(0)['ALERTS_5'] == 0
  cluster.control.enabled = True
  assert cluster.emit_messages(10) == []  # No fresh camera frame.
  assert cluster.emit(15)['ALERTS_5'] == 19
  cluster.state.ccnc_msg_161['ALERTS_5'] = 11
  assert cluster.emit(20)['ALERTS_5'] == 11
  cluster.state.ccnc_msg_161['ALERTS_5'] = 0
  assert cluster.emit(209)['ALERTS_5'] == 19
  assert cluster.emit(210)['ALERTS_5'] == 0
  cluster.control.enabled = False
  assert cluster.emit(215)['ALERTS_5'] == 21
  assert cluster.emit(414)['ALERTS_5'] == 21
  assert cluster.emit(415)['ALERTS_5'] == 0
  cluster.control.enabled = True
  assert cluster.emit(420)['ALERTS_5'] == 19
  cluster.control.enabled = False
  assert cluster.emit(425)['ALERTS_5'] == 21
  cluster.state.ccnc_display = hyundaicanfd.CcncDisplay()
  assert cluster.emit(0)['ALERTS_5'] == 0


def test_ccnc_steer_saturated_chime_expires_and_respects_stock_warnings(cluster):
  stock = cluster.state.ccnc_msg_161
  stock.update(ALERTS_1=0, ALERTS_3=0)
  cluster.control.hudControl.alertType = 'steerSaturated/warning'
  assert cluster.emit(5, (0, 18))['SOUNDS_4'] == 2
  assert cluster.emit(104, (0, 18))['SOUNDS_4'] == 2
  assert cluster.emit(105, (0, 18))['SOUNDS_4'] == 0
  cluster.control.hudControl.alertType = ''
  assert cluster.emit(110, (0, 0))['SOUNDS_4'] == 0
  cluster.control.hudControl.alertType = 'steerSaturated/warning'
  stock['ALERTS_2'] = 1
  assert cluster.emit(115, (0, 0))['SOUNDS_4'] == 0
  stock.update(ALERTS_2=0, ALERTS_3=26, SOUNDS_2=3)
  values = cluster.emit(120, (0, 26))
  assert (values['SOUNDS_2'], values['SOUNDS_4']) == (3, 0)
  stock.update(ALERTS_3=0, SOUNDS_2=0, SOUNDS_3=5)
  assert cluster.emit(125, (0, 18))['SOUNDS_4'] == 0
  stock.update(ALERTS_1=11, SOUNDS_3=0)
  assert cluster.emit(130, (11, 0))['SOUNDS_4'] == 0


def test_ccnc_traffic_background_applies_from_first_frame_and_uses_control_clock(cluster):
  hud = cluster.control.hudControl
  hud.trafficState = 1
  assert cluster.emit(0)['BACKGROUND'] == 5
  assert cluster.emit(100)['BACKGROUND'] == 5
  assert cluster.emit(405)['BACKGROUND'] == 5
  hud.trafficState = 2
  assert cluster.emit_messages(410) == []
  assert cluster.emit(415)['BACKGROUND'] == 8
  assert cluster.emit(609)['BACKGROUND'] == 8
  assert cluster.emit(610)['BACKGROUND'] == 1
  hud.trafficState = 0
  assert cluster.emit(615)['BACKGROUND'] == 1
  hud.trafficState = 2
  assert cluster.emit(620)['BACKGROUND'] == 8
  cluster.state.out.leftBlinker = True
  assert cluster.emit(625)['BACKGROUND'] == 4
  cluster.state.out.rightBlinker = True
  assert cluster.emit(630)['BACKGROUND'] == 6
  cluster.state.out.leftBlinker = cluster.state.out.rightBlinker = False
  hud.trafficState = 99
  assert cluster.emit(635)['BACKGROUND'] == 1
  hud.trafficState = 1
  assert cluster.emit(640)['BACKGROUND'] == 5
  hud.trafficState = 0
  assert cluster.emit(740)['BACKGROUND'] == 1


@pytest.mark.parametrize('car', [CAR.HYUNDAI_IONIQ5_PE, CAR.HYUNDAI_GRANDEUR_GN7, CAR.KIA_EV4])
def test_ccnc_162_hdp_icon_tracks_engagement(cluster, car):
  cluster.cp.carFingerprint = car
  cluster.state.ccnc_msg_161 = None
  stock = {"HDP_ICON": 0, "FAULT_HDP": 2, "FAULT_FCA": 3, "FAULT_LSS": 2, "FAULT_DAS": 4, "FAULT_LFA": 1}
  cluster.state.ccnc_msg_162 = stock
  for frame, (cruise, lateral, icon) in enumerate((
    (False, False, 0), (True, False, 1), (True, True, 1), (False, True, 1), (False, False, 0),
  ), start=1):
    cluster.control.enabled = cruise
    cluster.control.latActive = lateral
    assert cluster.emit_messages(frame * 5 - 1) == []
    cluster.state.ccnc_display_updates = {0x162}
    [(address, data, bus)] = cluster.emit_messages(frame * 5)
    assert (address, bus) == (0x162, 0)
    assert data[23] & 0x10 == icon << 4
    assert (data[30] >> 3) & 7 == 2
    raw = int.from_bytes(data, 'little')
    assert tuple((raw >> bit) & 7 for bit in (216, 219, 246, 234)) == (3, 2, 4, 1)
    assert int.from_bytes(data[:2], 'little') == hyundaicanfd.hkg_can_fd_checksum(address, None, bytearray(data))
    assert stock["HDP_ICON"] == 0

  stock["HDP_ICON"] = 1
  cluster.state.ccnc_display_updates = {0x162}
  [(_, data, _)] = cluster.emit_messages(30)
  assert data[23] & 0x10


@pytest.mark.parametrize('main,enabled,normal', [(True, True, 1), (True, False, 3), (False, False, 7), (False, True, 1)])
@pytest.mark.parametrize('left,right,flashing', [(False, False, None), (True, False, 4), (False, True, 4), (True, True, 6)])
def test_background_uses_native_flashing_for_turn_signals_and_hazards(cluster, main, enabled, normal, left, right, flashing):
  cluster.state.out.cruiseState.available = main
  cluster.control.enabled = enabled
  cluster.state.out.leftBlinker = left
  cluster.state.out.rightBlinker = right
  for frame in (5, 10, 55, 100, 105):
    assert cluster.emit(frame)['BACKGROUND'] == (normal if flashing is None else flashing)


@pytest.mark.parametrize('enabled,lateral,navigation,left_depart,right_depart,expected', [
  (True, False, False, False, False, 0),
  (True, False, True, False, False, 0),
  (True, False, True, True, False, 0),
  (True, True, False, False, False, 1),
  (False, True, True, False, False, 1),
  (True, True, True, False, False, 3),
  (True, True, False, True, False, 4),
  (True, True, False, False, True, 4),
  (True, True, True, True, False, 4),
  (True, True, True, False, True, 4),
  (True, True, True, True, True, 4),
])
def test_lane_highlight_follows_lateral_hdp_and_departure_state(
  cluster, enabled, lateral, navigation, left_depart, right_depart, expected,
):
  cluster.control.enabled = enabled
  cluster.control.latActive = lateral
  cluster.navigation.active = navigation
  cluster.control.hudControl.leftLaneDepart = left_depart
  cluster.control.hudControl.rightLaneDepart = right_depart
  values = cluster.emit()
  assert values['LANE_HIGHLIGHT'] == expected
  assert values['LANE_HIGHLIGHT_DISTANCE'] == (50.0 if expected else 0.0)


def test_background_and_highlight_return_to_normal_after_signals_and_warning_clear(cluster):
  cluster.control.latActive = True
  cluster.navigation.active = True
  for frame, left, right, departure, background, highlight in (
    (5, True, False, False, 4, 3),
    (10, True, True, True, 6, 4),
    (15, False, True, False, 4, 3),
    (20, False, False, False, 1, 3),
  ):
    cluster.state.out.leftBlinker = left
    cluster.state.out.rightBlinker = right
    cluster.control.hudControl.leftLaneDepart = departure
    values = cluster.emit(frame)
    assert (values['BACKGROUND'], values['LANE_HIGHLIGHT'], values['LANE_HIGHLIGHT_DISTANCE']) == (background, highlight, 50.0)

  cluster.control.latActive = False
  values = cluster.emit(25)
  assert (values['LANE_HIGHLIGHT'], values['LANE_HIGHLIGHT_DISTANCE']) == (0, 0.0)
