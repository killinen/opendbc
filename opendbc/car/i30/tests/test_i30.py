import unittest

from opendbc.car import Bus, CanData, structs
from opendbc.car.car_helpers import can_fingerprint
from opendbc.car.i30.carstate import CarState
from opendbc.car.i30.fingerprints import GD
from opendbc.car.i30.gear import Transmission
from opendbc.car.i30.interface import CarInterface
from opendbc.car.i30.values import CAR

PLATFORM = CAR.HYUNDAI_I30_GD_2014


def frame(address, payload, bus=1):
  return CanData(address, bytes.fromhex(payload), bus)


# Synthetic wire fixtures, including checksums independent of the decoder.
PT = [
  frame(0x081, "8000000000000071", 0), frame(0x165, "4447810000000183", 0),
  frame(0x260, "0000000600000019", 0), frame(0x2b0, "85ff0507e1", 0),
  frame(0x1f1, "0000200112200112", 0),  # four 12-bit wheel speeds at 36 km/h
  *[CanData(a, bytes(8), 0) for a in (0x080, 0x220, 0x316, 0x329, 0x4f0, 0x690)],
]
AUX = [
  frame(0x201, "0250013001cb"), frame(0x240, "0000000000000050"), frame(0x241, "0000000000100012"),
  frame(0x242, "8a0000000002013a"), frame(0x243, "00000000000001b0"), frame(0x245, "34030000010001b6"),
]
IDENTITY = frame(0x639, "010151525400020a")


class TestI30(unittest.TestCase):
  def setUp(self):
    self.reset_interface()

  def reset_interface(self):
    self.ci = CarInterface(CarInterface.get_params(PLATFORM, {}, [], True, True, False))
    assert isinstance(self.ci.CS, CarState)
    self.cs = self.ci.CS
    self.t = 10**9

  def tick(self, frames, dt=10**7):
    self.t += dt
    return self.ci.update([(self.t, frames)])

  def test_passive(self):
    cp = self.ci.CP
    self.assertTrue(cp.dashcamOnly and cp.passive)
    self.assertFalse(cp.openpilotLongitudinalControl)
    self.assertEqual([s.safetyModel for s in cp.safetyConfigs], [structs.CarParams.SafetyModel.noOutput])
    self.assertEqual(cp.transmissionType, "manual")
    self.assertAlmostEqual(cp.centerToFront, 1.06, places=5)
    cc = structs.CarControl(enabled=True, latActive=True, longActive=True)
    cc.actuators.torque, cc.actuators.accel = 1., 1.
    for frames in ([], PT + AUX, []):
      self.tick(frames)
      output, sent = self.ci.apply(cc.as_reader(), self.t)
      self.assertEqual(sent, [])
      self.assertEqual((output.torque, output.accel), (0., 0.))

  def test_fingerprint(self):
    def identify(frames):
      return can_fingerprint(lambda wait_for_one=False: [frames])[0]

    vehicle = [CanData(a, bytes(n), 0) for a, n in GD.items()]
    board = [IDENTITY, AUX[0]]
    self.assertEqual(identify(vehicle + board), PLATFORM)
    for frames in (vehicle, board, vehicle[:-1] + board, vehicle + AUX, vehicle + [IDENTITY],
                   vehicle + [IDENTITY._replace(src=0), AUX[0]], vehicle + board + [CanData(0x639, bytes(8), 1)],
                   vehicle + [CanData(0x639, bytes(8), 1), AUX[0]], vehicle + board + [CanData(0x2b0, bytes(8), 0)]):
      self.assertIsNone(identify(frames))

  def test_units_and_override(self):
    s = self.tick(PT + AUX + [IDENTITY])
    self.assertTrue(s.canValid)
    self.assertAlmostEqual(s.steeringAngleDeg, -12.3, places=5)
    self.assertEqual(s.steeringRateDeg, 20)
    self.assertAlmostEqual(s.steeringTorque, 1.88, places=5)
    self.assertAlmostEqual(s.steeringTorqueEps, 2.)
    self.assertEqual(s.vEgoRaw, 10.)
    self.assertTrue(s.brakePressed and s.cruiseState.enabled and s.cruiseState.available)
    self.assertTrue(self.cs.trqi_snr_passthrough_requested and self.cs.trqi_snr_passthrough_pending)
    self.assertFalse(s.steeringPressed)
    self.assertFalse(s.gasPressed)  # tracks 592 and 304 average exactly 5
    s = self.tick([frame(0x201, "0251013002cf"), frame(0x240, "0000000000000020")])
    self.assertTrue(s.gasPressed and s.steeringPressed)

  def test_fault_precedence_and_temperature(self):
    s = self.tick(PT + AUX)
    self.assertTrue(self.cs.trqi_non_immediate_disengage_pending)
    self.assertTrue(self.cs.trqi_limit and self.cs.trqi_host_command_limited)
    self.assertFalse(s.steerFaultTemporary)
    self.assertTrue(self.cs.trqi_mcu_temp_high)
    s = self.tick([frame(0x242, "800000000000024a"), frame(0x245, "2a0300000100024a")])
    self.assertTrue(s.steerFaultTemporary and self.cs.trqi_mcu_temp_high)
    s = self.tick([frame(0x242, "09000000000003f2"), frame(0x245, "200300000100031e")])
    self.assertTrue(s.steerFaultTemporary)
    self.assertFalse(self.cs.trqi_mcu_temp_high)

  def test_buttons_never_enable(self):
    for button, expected in ((2, [("decelCruise", True)]), (1, [("decelCruise", False), ("accelCruise", True)]),
                             (0, [("accelCruise", False)]), (4, [("cancel", True)])):
      s = self.tick([CanData(0x4f0, bytes([button]) + bytes(7), 0)])
      self.assertEqual([(str(e.type), e.pressed) for e in s.buttonEvents], expected)
      self.assertFalse(s.buttonEnable)

  def test_integrity(self):
    for msg in PT[:4] + [AUX[i] for i in (0, 2, 3, 4, 5)]:
      for bad in (msg.dat[:-1], bytes([msg.dat[0] ^ 1]) + msg.dat[1:]):
        with self.subTest(address=hex(msg.address), length=len(bad)):
          self.assertTrue(self.tick(PT + AUX).canValid)
          parser = self.ci.can_parsers[Bus.alt if msg.src else Bus.pt]
          last = self.t
          self.assertFalse(self.tick([msg._replace(dat=bad)]).canValid)
          self.assertEqual(set(parser.ts_nanos[msg.address].values()), {last})
          self.reset_interface()

  def test_missing_stale_and_frozen(self):
    self.assertFalse(self.tick(PT + AUX[1:]).canValid)
    self.assertTrue(self.tick(AUX[:1]).canValid)
    for _ in range(5):
      s = self.tick([AUX[2]])
    self.assertFalse(s.canValid)  # repeated IO counter
    self.reset_interface()
    self.assertTrue(self.tick(PT + AUX).canValid)
    self.assertTrue(self.tick([], 201_000_000).canTimeout)
    for _ in range(4):
      s = self.tick([])
    self.assertFalse(s.canValid)

  def test_missing_heartbeat_with_busy_bus(self):
    self.assertTrue(self.tick(PT + AUX).canValid)
    aux = self.ci.can_parsers[Bus.alt]
    # Keep pedal and other required status messages fresh across the IO deadline.
    for _ in range(4):
      self.tick([AUX[0]], 200_000_000)
    self.tick([AUX[1], AUX[3], AUX[4]], 100_000_000)
    self.tick([frame(0x201, "0251013002cf")], 100_000_000)
    self.assertTrue(aux.can_valid)
    for _ in range(4):
      self.tick([AUX[1]])
      self.assertTrue(aux.can_valid)
    self.tick([AUX[1]])
    self.assertFalse(aux.can_valid)
    self.assertFalse(aux.bus_timeout)
    self.tick([AUX[2]])
    self.assertTrue(aux.can_valid)

  def test_clutch_and_fresh_gear_samples(self):
    m = Transmission()
    for _ in range(5):
      self.assertEqual(m.update(10, 1734, 1, True), 0)
    for t in (2, 3, 4):
      self.assertEqual(m.update(10, 1734, t, True), 3 if t == 4 else 0)
    self.assertEqual(m.update(10, 1734, 5, False), 0)
    for t in (6, 7):
      m.update(10, 2500, t, True)
      self.assertEqual(m.clutch, t == 7)
    m.update(0, 800, 8, True)
    self.assertTrue(m.clutch)
    for t in range(9, 13):
      m.update(10, 1306, t, True)
      self.assertEqual(m.clutch, t < 12)
