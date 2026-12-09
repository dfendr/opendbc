#!/usr/bin/env python3
import enum
import unittest

from opendbc.car.subaru.values import SubaruSafetyFlags
from opendbc.sunnypilot.car.subaru.values_ext import SubaruSafetyFlagsSP
from opendbc.car.structs import CarParams
import opendbc.safety.tests.common as common
from functools import partial
class SubaruMsg(enum.IntEnum):
  Brake_Status      = 0x13c
  CruiseControl     = 0x240
  Throttle          = 0x40
  Brake_Pedal       = 0x139
  Steering_Torque   = 0x119
  Wheel_Speeds      = 0x13a
  ES_LKAS           = 0x122
  ES_Distance       = 0x221
  ES_DashStatus     = 0x321
  ES_LKAS_State     = 0x322
  ES_Infotainment   = 0x323
  Brake_Pedal_Hybrid = 0x147
  BodyInfo          = 0x3ac


SUBARU_MAIN_BUS = 0
SUBARU_ALT_BUS  = 1
SUBARU_CAM_BUS  = 2


def lkas_tx_msgs(alt_bus):
  return [[SubaruMsg.ES_LKAS,           SUBARU_MAIN_BUS],
          [SubaruMsg.ES_Distance,       alt_bus],
          [SubaruMsg.ES_DashStatus,     SUBARU_MAIN_BUS],
          [SubaruMsg.ES_LKAS_State,     SUBARU_MAIN_BUS],
          [SubaruMsg.ES_Infotainment,   SUBARU_MAIN_BUS]]


def fwd_blacklisted_addr():
  return {SUBARU_CAM_BUS: [SubaruMsg.ES_LKAS, SubaruMsg.ES_DashStatus, SubaruMsg.ES_LKAS_State, SubaruMsg.ES_Infotainment]}


class TestSubaruSafetyBase(common.CarSafetyTest):
  DBC = "subaru_global_2017_generated"
  SAFETY_MODEL = CarParams.SafetyModel.subaru

  RELAY_MALFUNCTION_ADDRS = {SUBARU_MAIN_BUS: (SubaruMsg.ES_LKAS, SubaruMsg.ES_DashStatus, SubaruMsg.ES_LKAS_State,
                                               SubaruMsg.ES_Infotainment)}
  FWD_BLACKLISTED_ADDRS = fwd_blacklisted_addr()

  MAX_RT_DELTA = 940

  DRIVER_TORQUE_ALLOWANCE = 60
  DRIVER_TORQUE_FACTOR = 50

  ALT_MAIN_BUS = SUBARU_MAIN_BUS

  INACTIVE_GAS = 1818

  def _torque_driver_msg(self, torque):
    values = {"Steer_Torque_Sensor": torque}
    return self.packer.make_can_msg_safety("Steering_Torque", 0, values)

  def _speed_msg(self, speed):
    values = {s: speed for s in ["FR", "FL", "RR", "RL"]}
    return self.packer.make_can_msg_safety("Wheel_Speeds", self.ALT_MAIN_BUS, values)

  def _user_brake_msg(self, brake):
    values = {"Brake": brake}
    return self.packer.make_can_msg_safety("Brake_Status", self.ALT_MAIN_BUS, values)

  def _user_gas_msg(self, gas):
    values = {"Throttle_Pedal": gas}
    return self.packer.make_can_msg_safety("Throttle", 0, values)

  def _pcm_status_msg(self, enable):
    values = {"Cruise_Activated": enable}
    return self.packer.make_can_msg_safety("CruiseControl", self.ALT_MAIN_BUS, values)

  def _lkas_button_msg(self, lkas_pressed=False, lkas_hud=0):
    values = {"LKAS_Dash_State": 2 if lkas_pressed else lkas_hud}
    return self.packer.make_can_msg_safety("ES_LKAS_State", SUBARU_CAM_BUS, values)

  def test_enable_control_allowed_with_mads_button(self):
    for enable_mads in (True, False):
      with self.subTest("enable_mads", mads_enabled=enable_mads):
        for mads_button_press in range(4):
          with self.subTest("mads_button_press", button_state=mads_button_press):
            self.safety.set_mads_params(enable_mads, False, False)

            self._rx(self._lkas_button_msg(False, mads_button_press))
            self.assertEqual(enable_mads and mads_button_press in range(1, 4),
                             self.safety.get_controls_allowed_lateral())
class TestSubaruStockLongitudinalSafetyBase(TestSubaruSafetyBase):
  def _cancel_msg(self, cancel, cruise_throttle=0):
    values = {"Cruise_Cancel": cancel, "Cruise_Throttle": cruise_throttle}
    return self.packer.make_can_msg_safety("ES_Distance", self.ALT_MAIN_BUS, values)

  def test_cancel_message(self):
    # test that we can only send the cancel message (ES_Distance) with inactive throttle (1818) and Cruise_Cancel=1
    for cancel in [True, False]:
      self._generic_limit_safety_check(partial(self._cancel_msg, cancel), self.INACTIVE_GAS, self.INACTIVE_GAS, 0, 2**12, 1, self.INACTIVE_GAS, cancel)
class TestSubaruTorqueSafetyBase(TestSubaruSafetyBase, common.DriverTorqueSteeringSafetyTest, common.SteerRequestCutSafetyTest):
  MAX_RATE_UP = 50
  MAX_RATE_DOWN = 70
  MAX_TORQUE_LOOKUP = [0], [2047]

  # Safety around steering req bit
  MIN_VALID_STEERING_FRAMES = 7
  MAX_INVALID_STEERING_FRAMES = 1
  STEER_STEP = 2

  def _torque_cmd_msg(self, torque, steer_req=1):
    values = {"LKAS_Output": torque, "LKAS_Request": steer_req}
    return self.packer.make_can_msg_safety("ES_LKAS", SUBARU_MAIN_BUS, values)
class TestSubaruGen1TorqueStockLongitudinalSafety(TestSubaruStockLongitudinalSafetyBase, TestSubaruTorqueSafetyBase):
  TX_MSGS = lkas_tx_msgs(SUBARU_MAIN_BUS)
class TestSubaruGen1TorqueStopAndGoSafety(TestSubaruGen1TorqueStockLongitudinalSafety):
  _safety_param_sp = SubaruSafetyFlagsSP.STOP_AND_GO

  TX_MSGS = lkas_tx_msgs(SUBARU_MAIN_BUS) + [[SubaruMsg.Throttle, SUBARU_CAM_BUS], [SubaruMsg.Brake_Pedal, SUBARU_CAM_BUS]]
  RELAY_MALFUNCTION_ADDRS = {**TestSubaruSafetyBase.RELAY_MALFUNCTION_ADDRS, SUBARU_CAM_BUS: (SubaruMsg.Throttle, SubaruMsg.Brake_Pedal)}
  FWD_BLACKLISTED_ADDRS = {**fwd_blacklisted_addr(), SUBARU_MAIN_BUS: [SubaruMsg.Throttle, SubaruMsg.Brake_Pedal]}


class TestSubaruGen1HybridTorqueSafety(TestSubaruTorqueSafetyBase):
  DBC = "subaru_global_2020_hybrid_generated"
  SAFETY_PARAM = SubaruSafetyFlags.HYBRID
  MAX_TORQUE_LOOKUP = [0], [3200]

  # no ES_Distance: the car's brake frames are blocked from EyeSight and resent,
  # brake bits set to cancel cruise
  RESENT = (SubaruMsg.Brake_Pedal_Hybrid, SubaruMsg.BodyInfo)
  TX_MSGS = [m for m in lkas_tx_msgs(SUBARU_MAIN_BUS) if m[0] != SubaruMsg.ES_Distance] + \
            [[m, SUBARU_CAM_BUS] for m in RESENT]
  RELAY_MALFUNCTION_ADDRS = {**TestSubaruSafetyBase.RELAY_MALFUNCTION_ADDRS, SUBARU_CAM_BUS: RESENT}
  FWD_BLACKLISTED_ADDRS = {**fwd_blacklisted_addr(), SUBARU_MAIN_BUS: list(RESENT)}

  # (name, length, brake byte, brake mask, car signal values)
  RESENT_MSGS = (
    ("Brake_Pedal_Hybrid", 3, 1, 0x30, {"Signal1": 0x2aa}),
    ("BodyInfo", 8, 6, 0x40, {"Signal1": 0xa5a5a, "DOOR_OPEN_FR": 1, "Signal2": 0x15555, "LOWBEAM": 1, "WIPERS": 1}),
  )

  def setUp(self):
    self._brake = False
    self._gas = 0
    super().setUp()

  def _car_frames(self):
    # car frames with the brake off and on, a few counters
    for name, length, brake_byte, brake_mask, values in self.RESENT_MSGS:
      brake_sigs = ("Brake_Pressed", "Brake_Switch") if name == "Brake_Pedal_Hybrid" else ("BRAKE",)
      for counter in (0, 5, 15):
        for car_brake in (False, True):
          _, dat, _ = self.packer.make_can_msg(name, SUBARU_MAIN_BUS, {**values, "COUNTER": counter, **dict.fromkeys(brake_sigs, car_brake)})
          self.assertEqual(length, len(dat))
          yield SubaruMsg[name], bytearray(dat), brake_byte, brake_mask

  @staticmethod
  def _checksum(addr, dat):
    return (sum(dat[1:]) + (addr & 0xFF) + (addr >> 8)) & 0xFF

  def _resend(self, addr, dat, fix_checksum=True):
    dat = bytearray(dat)
    if fix_checksum:
      dat[0] = self._checksum(addr, dat)
    return self._tx(common.make_msg(SUBARU_CAM_BUS, addr, len(dat), bytes(dat)))

  def _rx_car(self, addr, dat, moving=True, reset=True):
    if reset:
      self._reset_safety_hooks()
    self._rx(self._speed_msg(1 if moving else 0))
    self.assertTrue(self._rx(common.make_msg(SUBARU_MAIN_BUS, addr, len(dat), bytes(dat))))

  def test_resend_previous_frame(self):
    # a copy of the latest or previous car frame passes, older ones don't
    for addr, dat, _, _ in self._car_frames():
      frames = []
      for counter in range(3):
        frame = bytearray(dat)
        frame[1] = (frame[1] & 0xF0) | counter
        frame[0] = self._checksum(addr, frame)
        frames.append(frame)
      self._rx_car(addr, frames[0])
      self._rx_car(addr, frames[1], reset=False)
      self.assertTrue(self._resend(addr, frames[0]))
      self.assertTrue(self._resend(addr, frames[1]))
      self._rx_car(addr, frames[2], reset=False)
      self.assertFalse(self._resend(addr, frames[0]))
      self.assertTrue(self._resend(addr, frames[1]))
      self.assertTrue(self._resend(addr, frames[2]))

  def test_resend_needs_car_frame(self):
    for addr, dat, _, _ in self._car_frames():
      self._reset_safety_hooks()
      self.assertFalse(self._resend(addr, dat))
      self._rx_car(addr, dat)
      self.assertTrue(self._resend(addr, dat))

  def test_resend_brake_bits(self):
    # brake bits may be set to cancel, engaged or not, only while moving; never cleared
    for addr, dat, brake_byte, brake_mask in self._car_frames():
      for moving in (True, False):
        for controls_allowed in (True, False):
          self._rx_car(addr, dat, moving)
          self.safety.set_controls_allowed(controls_allowed)
          car_brake = (dat[brake_byte] & brake_mask) == brake_mask
          pressed, released = bytearray(dat), bytearray(dat)
          pressed[brake_byte] |= brake_mask
          released[brake_byte] &= ~brake_mask & 0xFF
          self.assertEqual(moving or car_brake, self._resend(addr, pressed))
          self.assertEqual(not car_brake and not (dat[brake_byte] & brake_mask), self._resend(addr, released))

  def test_resend_other_bits(self):
    # every other bit must match the car's frame, counter included
    for addr, dat, brake_byte, brake_mask in self._car_frames():
      self._rx_car(addr, dat)
      for bit in range(8, len(dat) * 8):
        byte, mask = bit // 8, 1 << (bit % 8)
        if byte == brake_byte and mask & brake_mask:
          continue
        changed = bytearray(dat)
        changed[byte] ^= mask
        self.assertFalse(self._resend(addr, changed), (hex(addr), bit))
      self.assertTrue(self._resend(addr, dat))

  def test_resend_checksum(self):
    for addr, dat, _, _ in self._car_frames():
      self._rx_car(addr, dat)
      dat[0] = self._checksum(addr, dat)
      for checksum in range(256):
        changed = bytearray(dat)
        changed[0] = checksum
        self.assertEqual(checksum == dat[0], self._resend(addr, changed, fix_checksum=False))

  def test_resend_car_frame_bus(self):
    # car frames only count from the main bus
    for addr, dat, _, _ in self._car_frames():
      self._reset_safety_hooks()
      for bus in (SUBARU_ALT_BUS, SUBARU_CAM_BUS):
        self._rx(common.make_msg(bus, addr, len(dat), bytes(dat)))
      self.safety.set_relay_malfunction(False)
      self.assertFalse(self._resend(addr, dat))

  # driver gas and the brake pedal switch share Throttle_Hybrid
  def _throttle_hybrid_msg(self):
    values = {"Brake": 3 if self._brake else 0, "Throttle_Pedal": self._gas}
    return self.packer.make_can_msg_safety("Throttle_Hybrid", SUBARU_ALT_BUS, values)

  def _user_brake_msg(self, brake):
    self._brake = brake
    return self._throttle_hybrid_msg()

  def _user_gas_msg(self, gas):
    self._gas = gas
    return self._throttle_hybrid_msg()

  def _pcm_status_msg(self, enable):
    values = {"Cruise_Activated": enable}
    return self.packer.make_can_msg_safety("Cruise_Status_2", SUBARU_ALT_BUS, values)

  def test_brake_switch_values(self):
    # any switch value is a press; Brake_Hybrid is ignored
    self._rx(self.packer.make_can_msg_safety("Brake_Hybrid", SUBARU_ALT_BUS, {"Brake": 1}))
    self.assertFalse(self.safety.get_brake_pressed_prev())
    for value in (1, 2, 3):
      self._rx(self.packer.make_can_msg_safety("Throttle_Hybrid", SUBARU_ALT_BUS, {"Brake": value}))
      self.assertTrue(self.safety.get_brake_pressed_prev())
      self._rx(self.packer.make_can_msg_safety("Throttle_Hybrid", SUBARU_ALT_BUS, {"Brake": 0}))
      self.assertFalse(self.safety.get_brake_pressed_prev())

  def test_acc_main_from_dash(self):
    # cruise main comes from EyeSight's dash message
    for cruise_on in (True, False):
      self._rx(self.packer.make_can_msg_safety("ES_DashStatus", SUBARU_CAM_BUS, {"Cruise_On": cruise_on}))
      self.assertEqual(cruise_on, self.safety.get_acc_main_on())


class TestSubaruGen2TorqueSafetyBase(TestSubaruTorqueSafetyBase):
  ALT_MAIN_BUS = SUBARU_ALT_BUS

  MAX_RATE_UP = 35
  MAX_RATE_DOWN = 50
  MAX_TORQUE_LOOKUP = [0], [1500]
class TestSubaruGen2TorqueStockLongitudinalSafety(TestSubaruStockLongitudinalSafetyBase, TestSubaruGen2TorqueSafetyBase):
  SAFETY_PARAM = SubaruSafetyFlags.GEN2

  TX_MSGS = lkas_tx_msgs(SUBARU_ALT_BUS)
if __name__ == "__main__":
  unittest.main()
