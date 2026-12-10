from types import SimpleNamespace

import pytest

from opendbc.can import CANPacker, CANParser
from opendbc.car import structs
from opendbc.car.hyundai import hyundaicanfd
from opendbc.car.hyundai.values import CAR, HyundaiFlags, HyundaiExFlags


@pytest.fixture
def cluster(monkeypatch):
  navigation = SimpleNamespace(active=False)
  monkeypatch.setattr(hyundaicanfd.SpeedLimiter, 'instance',
                      lambda: SimpleNamespace(recv=lambda: None, get_active=lambda: navigation.active))
  monkeypatch.setattr(hyundaicanfd, 'Params', lambda: SimpleNamespace(get=lambda *args, **kwargs: 0))
  for name in ('_gap_bars', '_gap_popup_until', '_lane_line_check'):
    monkeypatch.setattr(hyundaicanfd.create_adrv_messages, name, None, raising=False)
    monkeypatch.delattr(hyundaicanfd.create_adrv_messages, name)

  packer = CANPacker('hyundai_canfd_generated')
  definition = packer.dbc.name_to_msg['CCNC_0x161']
  stock = {key: 0 for key in definition.sigs}
  stock.update(ALERTS_1=11, ALERTS_3=18, LANE_HIGHLIGHT=5, LANE_HIGHLIGHT_DISTANCE=123.4)
  out = structs.CarState()
  out.cruiseState.available = True
  state = SimpleNamespace(out=out, ccnc_msg_161=stock, ccnc_msg_162=None, adrv_msg_160=None,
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

  def emit(frame=5):
    original = stock.copy()
    messages = emit_messages(frame)
    assert len(messages) == 1
    address, data, bus = messages[0]
    assert (address, bus) == (0x161, 0)
    assert stock == original
    values = {key: sig.get_raw_value(data) * sig.factor + sig.offset for key, sig in definition.sigs.items()}
    assert values['CHECKSUM'] == hyundaicanfd.hkg_can_fd_checksum(address, None, bytearray(data))
    assert (values['ALERTS_1'], values['ALERTS_3']) == (11, 18)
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
    assert cluster.state.ccnc_msg_162['HDP_ICON'] == icon
    [(address, data, bus)] = cluster.emit_messages(counter * 5)
    assert (address, bus) == (0x162, 0)
    assert (data[23] >> 4) & 1 == icon
    assert (data[30] >> 3) & 7 == fault
    assert int.from_bytes(data[:2], 'little') == hyundaicanfd.hkg_can_fd_checksum(address, None, bytearray(data))


@pytest.mark.parametrize('car', [CAR.HYUNDAI_IONIQ5_PE, CAR.HYUNDAI_GRANDEUR_GN7, CAR.KIA_EV4])
def test_ccnc_162_hdp_icon_tracks_engagement(cluster, car):
  cluster.cp.carFingerprint = car
  cluster.state.ccnc_msg_161 = None
  stock = {"HDP_ICON": 0, "FAULT_HDP": 2}
  cluster.state.ccnc_msg_162 = stock
  for frame, (cruise, lateral, icon) in enumerate((
    (False, False, 0), (True, False, 1), (True, True, 1), (False, True, 1), (False, False, 0),
  ), start=1):
    cluster.control.enabled = cruise
    cluster.control.latActive = lateral
    assert cluster.emit_messages(frame * 5 - 1) == []
    [(address, data, bus)] = cluster.emit_messages(frame * 5)
    assert (address, bus) == (0x162, 0)
    assert data[23] & 0x10 == icon << 4
    assert (data[30] >> 3) & 7 == 2
    assert int.from_bytes(data[:2], 'little') == hyundaicanfd.hkg_can_fd_checksum(address, None, bytearray(data))
    assert stock["HDP_ICON"] == 0

  stock["HDP_ICON"] = 1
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
