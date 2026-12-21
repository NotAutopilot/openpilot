"""Drive production CAN parsers and check every emitted angle with Panda."""
from types import SimpleNamespace

import pytest

from opendbc.can import CANPacker
from opendbc.car import CanData, structs
from opendbc.car.crc import CRC8J1850, mk_crc8_fun
from opendbc.car.tesla.interface import CarInterface
from opendbc.car.tesla.preap.sp.platform import PREAP_FLAG_COOPERATIVE_STEERING, PREAP_PLATFORM
from opendbc.car.tesla.values import CruiseButtons
from opendbc.safety.tests.libsafety import libsafety_py


@pytest.fixture(autouse=True)
def stock_config(monkeypatch):
  monkeypatch.setattr('opendbc.car.tesla.preap.carstate.nap_conf', SimpleNamespace(use_pedal=False, pedal_factor=1.0, pedal_can_zero=False))


class SteeringRig:
  def __init__(self, speed=10, *, cooperative=True):
    cp = CarInterface.get_non_essential_params(PREAP_PLATFORM)
    cp.openpilotLongitudinalControl = False
    cp.safetyConfigs[0].safetyParam = PREAP_FLAG_COOPERATIVE_STEERING if cooperative else 0
    self.ci = CarInterface(cp, CarInterface.get_non_essential_params_sp(cp, PREAP_PLATFORM))
    self.cc = structs.CarControl(latActive=True)
    self.safety = libsafety_py.libsafety
    self.safety.set_safety_hooks(cp.safetyConfigs[0].safetyModel.raw, cp.safetyConfigs[0].safetyParam)
    self.safety.init_tests()
    self.safety.set_mads_params(True, False, False)
    self.packer = CANPacker('tesla_preap')
    self.crc = mk_crc8_fun(CRC8J1850, xor_out=0xff)
    self.speed = speed
    self.epas_counter = 0

  def frame(self, name, **values):
    addr, data, bus = self.packer.make_can_msg(name, 0, values)
    if addr == 0x370:
      data = data[:7] + bytes([(0x73 + sum(data[:7])) & 255])
    if addr == 0x0e:
      data = data[:7] + bytes([self.crc(data[:7])])
    return CanData(addr, data, bus)

  def tick(self, torque=0., hands=0, grant=True, epas=True, di_state=1, rate=0., main=None):
    i = self.ci.CC.frame
    now = 1_000_000_000 + 10_000_000 * i
    self.safety.set_timer(now // 1000)
    frames = [self.frame('DI_torque2', DI_gear=4), self.frame('SDM1', SDM_bcklDrivStatus=1), self.frame('GTW_carState'),
              self.frame('ESP_B', ESP_vehicleSpeed=self.speed * 3.6),
              self.frame('DI_state', DI_cruiseState=di_state),
              self.frame('STW_ANGLHP_STAT', StW_AnglHP=0, StW_AnglHP_Spd=rate, MC_STW_ANGLHP_STAT=i % 16)]
    if epas:
      frames.append(self.frame('EPAS_sysStatus', EPAS_internalSAS=0, EPAS_torsionBarTorque=-torque, EPAS_handsOnLevel=hands,
                               EPAS_eacStatus=2, EPAS_sysStatusCounter=self.epas_counter % 16))
      self.epas_counter += 1
    pull = i == 0 if main is None else main
    frames.append(self.frame('STW_ACTN_RQ', SpdCtrlLvr_Stat=CruiseButtons.MAIN if pull else 0, MC_STW_ACTN_RQ=i % 16))
    for addr, data, bus in frames:
      self.safety.safety_rx_hook(libsafety_py.make_CANPacket(addr, bus, data))
    self.ci.update([(now, frames)])
    self.ci.CC.set_panda_steer_allowed(grant)
    output, commands = self.ci.apply(self.cc.as_reader(), structs.CarControlSP(), now)
    self.stalk = []
    for addr, data, bus in commands:
      if addr == 0x45:
        assert self.safety.safety_tx_hook(libsafety_py.make_CANPacket(addr, bus, data))
        self.stalk.append(data[0] & 0x3f)
    steer = [data for addr, data, bus in commands if addr == 0x488 and bus == 0]
    assert len(steer) == 1 - i % 2
    if steer:
      data, = steer
      assert self.safety.safety_tx_hook(libsafety_py.make_CANPacket(0x488, 0, data))
      assert data[3] == (0x8c + sum(data[:3])) & 255
      # Decode the DBC's half-count bias. Panda separately checks integer
      # tenths against its zero code of 16384, not this physical offset.
      angle = 1638.35 - (((data[0] & 127) << 8) | data[1]) * 0.1
      assert angle == pytest.approx(output.steeringAngleDeg, abs=0.051)
      return output, data[2] >> 6
    return output, None


@pytest.mark.parametrize('sign', [-1, 1])
def test_angle_tx_yield_release_and_active_lane_change(sign):
  rig = SteeringRig()
  rig.cc.actuators.steeringAngleDeg = 4 * sign
  for i in range(360):
    output, mode = rig.tick(torque=-2 * sign if i < 28 else 0, epas=i % 4 == 0)
    if i % 2 == 0:
      assert mode == 1
    if i in (26, 27):
      assert output.steeringAngleDeg * sign < -2
      assert output.steeringAngleDeg - output.cooperativeOffsetDeg == pytest.approx(4 * sign)
  assert output.cooperativeOffsetDeg == pytest.approx(0, abs=1e-5)
  assert output.steeringAngleDeg == pytest.approx(4 * sign)
  rig.cc.laneChangeActive = True
  rig.cc.leftBlinker = sign < 0
  rig.cc.rightBlinker = sign > 0
  output, mode = rig.tick(torque=-2 * sign)
  assert mode == 1 and output.cooperativeOffsetDeg == 0
  rig.cc.leftBlinker = sign > 0
  rig.cc.rightBlinker = sign < 0
  for _ in range(11):
    output, _ = rig.tick(torque=-2 * sign)
    assert output.cooperativeOffsetDeg == 0
  output, mode = rig.tick(torque=-2 * sign)
  assert mode == 1 and output.cooperativeOffsetDeg * sign < 0


@pytest.mark.parametrize('takeover', [{'torque': 3.0}, {'torque': -3.0}, {'hands': 2}, {'hands': 3}, {'grant': False}])
@pytest.mark.parametrize('confirmed', [False, True])
def test_takeover_between_sends_prevents_silent_rearm(takeover, confirmed):
  rig = SteeringRig(speed=0)
  rig.cc.actuators.steeringAngleDeg = 3
  assert rig.tick(torque=-2)[1] == 1
  if confirmed:
    for i in range(40):
      output, mode = rig.tick(torque=-2, epas=i % 4 == 3)
    assert mode == 1 and output.cooperativeOffsetDeg < -14
  rig.tick(**takeover)
  output, mode = rig.tick()
  assert mode == 0 and output.cooperativeOffsetDeg == 0
  assert abs(output.steeringAngleDeg) < 0.01


def test_standard_takeover_blocks_held_main_and_stale_lateral_request():
  rig = SteeringRig(cooperative=False)
  rig.ci.CS.engagement.enableDoublePull = False
  assert rig.tick(hands=1)[1] == 1
  assert rig.stalk == [CruiseButtons.SET_ACCEL]
  rig.tick(hands=2)
  assert rig.stalk == [CruiseButtons.CANCEL]
  assert rig.tick()[1] == 0
  rig.tick(hands=2, main=True)
  assert rig.stalk == [CruiseButtons.CANCEL]
  assert rig.tick(main=True)[1] == 0
  assert not rig.ci.CS.cruiseEnabled
  rig.cc.latActive = False
  rig.tick()
  rig.cc.latActive = True
  assert rig.tick(main=True)[1] == 1


@pytest.fixture
def stock_rig():
  rig = SteeringRig()
  rig.ci.CS.engagement.enableDoublePull = False
  return rig


@pytest.mark.parametrize('di_state', [1, 2, 4])
@pytest.mark.parametrize('takeover', [{'torque': -3.0}, {'hands': 2}, {'grant': False}])
def test_stock_cruise_abort_beats_retries_and_late_di_enable(stock_rig, di_state, takeover):
  rig = stock_rig
  rig.tick()
  assert rig.stalk == [CruiseButtons.SET_ACCEL]
  for _ in range(10):
    rig.tick(di_state=di_state)
  # Odd tick: abort without waiting for either a steering or stalk slot.
  rig.tick(di_state=di_state, **takeover)
  assert rig.stalk == [CruiseButtons.CANCEL]
  rig.cc.latActive = False
  for i in range(1, 61):
    rig.tick(di_state=2 if 5 <= i <= 20 else 1)
    assert rig.stalk == ([CruiseButtons.CANCEL] if i in (10, 20) else [])
  rig.tick(main=True)
  for _ in range(8):
    rig.tick()
  assert rig.stalk == [CruiseButtons.SET_ACCEL]


def test_pending_double_pull_takeover_beats_delayed_first_cancel(stock_rig, monkeypatch):
  rig = stock_rig
  rig.ci.CS.engagement.enableDoublePull = True
  rig.ci.CS.engagement.double_pull_window_ms = 750
  monkeypatch.setattr('opendbc.car.tesla.preap.carstate._current_time_millis', lambda: 5000 + 10 * rig.ci.CC.frame)
  rig.tick()
  rig.tick()
  rig.tick(main=True)
  assert rig.ci.CS.enableLongControl
  rig.tick(hands=2)
  assert rig.stalk == [CruiseButtons.CANCEL]
  rig.cc.latActive = False
  for _ in range(60):
    rig.tick()
    assert not rig.stalk


@pytest.mark.parametrize('rate', [-40, 40])
def test_rejected_physical_main_still_cancels_di(stock_rig, rate):
  rig = stock_rig
  rig.cc.latActive = False
  rig.tick(rate=rate, grant=False)
  assert rig.stalk == [CruiseButtons.CANCEL]
  for _ in range(10):
    rig.tick(di_state=2, grant=False, main=True)
  assert rig.stalk == [CruiseButtons.CANCEL]
  assert not rig.ci.CS.cruiseEnabled


def test_highway_rate_limited_turn_progresses_then_stale_epas_disables():
  rig = SteeringRig(speed=30)
  rig.cc.actuators.steeringAngleDeg = 5
  for i in range(80):
    output, mode = rig.tick(torque=-1.5, epas=i % 4 == 0)
    if mode is not None:
      assert mode == 1
  assert 0.0 < output.steeringAngleDeg < 4.0
  assert output.steeringAngleDeg - output.cooperativeOffsetDeg == pytest.approx(5.0)
  for _ in range(9):
    output, mode = rig.tick(epas=False)
  assert mode == 0 and output.cooperativeOffsetDeg == 0
