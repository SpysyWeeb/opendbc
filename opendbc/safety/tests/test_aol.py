#!/usr/bin/env python3
"""Steering without cruise control (SOL), see opendbc/safety/aol.h"""
import unittest

from opendbc.car.hyundai.values import HyundaiSafetyFlags
from opendbc.car.structs import CarParams
from opendbc.safety import ALTERNATIVE_EXPERIENCE
from opendbc.safety.tests import test_hyundai
from opendbc.safety.tests.libsafety import libsafety_py


class AolBase:
  """Drives the safety code with the messages of a car from test_hyundai"""
  CAR: type[test_hyundai.TestHyundaiSafety] = test_hyundai.TestHyundaiSafety

  def setUp(self):
    self.car = self.CAR()
    self.car.setUp()
    self.safety = self.car.safety
    self.safety.set_alternative_experience(ALTERNATIVE_EXPERIENCE.AOL_ENABLE)
    self.now = 0

  def rx(self, msg):
    ok = self.car._rx(msg)
    self.assertFalse(libsafety_py.libsafety.safety_redundancy_fault)
    return ok

  def main_button(self, pressed):
    self.assertTrue(self.rx(self.car._button_msg(0, main_button=pressed)))

  def main_switch(self, on):
    self.assertTrue(self.rx(self.car.packer.make_can_msg_safety("SCC11", self.CAR.SCC_BUS, {"MainMode_ACC": on})))

  def lane_button(self, pressed, bus=0):
    self.rx(self.car.packer.make_can_msg_safety("BCM_PO_11", bus, {"LDA_BTN": pressed}))

  def heartbeat(self, on):
    self.safety.safety_heartbeat_aol(on)

  def other_msg(self):
    self.rx(libsafety_py.make_CANPacket(0x123, 0, bytes(8)))

  def wait(self, us):
    self.now += us
    self.safety.set_timer(self.now)

  def torque_ok(self):
    self.safety.set_desired_torque_last(0)
    self.safety.set_rt_torque_last(0)
    self.safety.set_torque_driver(0, 0)
    return self.car._tx(self.car._torque_cmd_msg(1))

  def turn_on(self, how="button"):
    if how == "button":
      self.lane_button(0)
      self.lane_button(1)
      self.lane_button(0)
    else:
      self.main_switch(0)
      self.press_main(1)
    self.heartbeat(True)
    self.other_msg()
    self.assertTrue(self.safety.get_lateral_allowed())
    self.assertTrue(self.torque_ok())

  def press_main(self, on):
    self.main_button(1)
    self.main_switch(on)
    self.main_button(0)

  def assert_off(self):
    self.assertFalse(self.safety.get_lateral_allowed())
    self.assertFalse(self.torque_ok())


class TestAol(AolBase, unittest.TestCase):
  def test_both_sides_are_needed(self):
    for how in ("button", "main"):
      with self.subTest(how=how):
        self.setUp()
        self.assert_off()
        # openpilot alone
        self.heartbeat(True)
        for _ in range(5):
          self.other_msg()
          self.lane_button(0)
        self.assert_off()
        # the driver alone, also with heartbeats that say off
        self.setUp()
        self.main_switch(0)
        if how == "button":
          self.lane_button(1)
          self.lane_button(0)
        else:
          self.press_main(1)
        self.assert_off()
        self.heartbeat(False)
        self.other_msg()
        self.assert_off()
        # openpilot confirms the press a moment later
        self.heartbeat(True)
        self.other_msg()
        self.assertTrue(self.safety.get_lateral_allowed())
        self.assertTrue(self.torque_ok())
        self.assertFalse(self.safety.get_controls_allowed())

  def test_a_press_waits_for_a_second_only(self):
    for late in (False, True):
      with self.subTest(late=late):
        self.setUp()
        self.lane_button(1)
        self.wait(1_000_001 if late else 1_000_000)
        self.heartbeat(True)
        self.other_msg()
        self.assertEqual(self.safety.get_lateral_allowed(), not late)

  def test_main_switch_that_was_already_on(self):
    # after a restart of the comma with the switch on
    self.heartbeat(True)
    for _ in range(5):
      self.main_switch(1)
    self.assert_off()
    self.press_main(0)
    self.assert_off()
    self.press_main(1)
    self.assertTrue(self.safety.get_lateral_allowed())

  def test_main_switch_without_its_button(self):
    """the car turns its switch on by itself, for example when it starts"""
    self.heartbeat(True)
    for _ in range(3):
      self.main_switch(0)
      self.main_switch(1)
    self.assert_off()
    # the button counts for a second
    for late in (True, False):
      self.main_switch(0)
      self.main_button(1)
      self.main_button(0)
      self.wait(1_000_001 if late else 1_000_000)
      self.other_msg()
      self.main_switch(1)
      self.assertEqual(self.safety.get_lateral_allowed(), not late)

  def test_main_switch_off(self):
    for how in ("button", "main"):
      with self.subTest(how=how):
        self.setUp()
        self.main_switch(1)
        self.turn_on(how)
        self.main_switch(1)
        self.assertTrue(self.safety.get_lateral_allowed())
        # at once, also when openpilot has not noticed it yet
        self.main_switch(0)
        self.assert_off()
        for _ in range(5):
          self.other_msg()
        self.assert_off()
    # a press just before it does not survive it
    self.setUp()
    self.main_switch(1)
    self.lane_button(1)
    self.main_switch(0)
    self.heartbeat(True)
    self.other_msg()
    self.assert_off()

  def test_lane_button_without_the_main_switch(self):
    self.main_switch(0)
    self.turn_on("button")
    self.main_switch(0)
    self.assertTrue(self.safety.get_lateral_allowed())

  def test_lane_button_turns_it_off_through_openpilot(self):
    self.turn_on()
    self.lane_button(1)
    self.lane_button(0)
    self.heartbeat(False)
    self.assert_off()
    # the press that turned it off can't turn it on again
    self.heartbeat(True)
    self.other_msg()
    self.assert_off()

  def test_held_or_foreign_button(self):
    self.heartbeat(True)
    for bus in (1, 2):
      self.lane_button(1, bus=bus)
      self.lane_button(0, bus=bus)
    self.assert_off()
    self.lane_button(1)
    self.heartbeat(False)
    self.heartbeat(True)
    for _ in range(5):
      self.lane_button(1)
    self.assert_off()

  def test_heartbeat_off_is_immediate(self):
    self.turn_on()
    self.heartbeat(False)
    self.assert_off()

  def test_pedals_and_cruise(self):
    for full in (False, True):
      with self.subTest(full=full):
        self.setUp()
        self.turn_on()
        self.rx(self.car._speed_msg(10))
        self.safety.set_controls_allowed(full)
        self.rx(self.car._user_brake_msg(True))
        self.rx(self.car._user_gas_msg(1))
        self.rx(self.car._pcm_status_msg(False))
        self.assertFalse(self.safety.get_controls_allowed())
        self.assertTrue(self.safety.get_lateral_allowed())
        self.assertTrue(self.torque_ok())
        # nothing but steering: no button that speeds up
        for button in (1, 2):
          self.assertFalse(self.car._tx(self.car._button_msg(button)))

  def test_cruise_control_is_no_permission(self):
    self.heartbeat(True)
    self.safety.set_controls_allowed(True)
    self.other_msg()
    # the cruise control alone does not allow steering, also not after the lane button turned it off
    self.assert_off()
    self.turn_on()
    self.heartbeat(False)
    self.assertTrue(self.safety.get_controls_allowed())
    self.assert_off()

  def test_same_limits(self):
    self.turn_on()
    self.safety.set_desired_torque_last(0)
    self.assertTrue(self.car._tx(self.car._torque_cmd_msg(self.car.MAX_RATE_UP)))
    self.safety.set_desired_torque_last(0)
    self.assertFalse(self.car._tx(self.car._torque_cmd_msg(self.car.MAX_RATE_UP + 1)))
    limit = self.car.MAX_TORQUE_LOOKUP[1][0]
    for torque, ok in ((limit, True), (limit + 1, False)):
      self.safety.set_desired_torque_last(limit)
      self.safety.set_rt_torque_last(limit)
      self.assertEqual(self.car._tx(self.car._torque_cmd_msg(torque)), ok)
    # the driver steers against it
    self.safety.set_desired_torque_last(0)
    self.safety.set_torque_driver(-1000, -1000)
    self.assertFalse(self.car._tx(self.car._torque_cmd_msg(1)))

  def test_lost_message(self):
    for pending in (False, True):
      with self.subTest(pending=pending):
        self.setUp()
        if pending:
          self.lane_button(1)
        else:
          self.turn_on()
        self.safety.set_rx_checks_received(-1, 0)
        self.safety.safety_tick()
        self.assertEqual(self.safety.get_lateral_allowed(), not pending)
        self.wait(1_000_001)
        self.safety.safety_tick()
        self.heartbeat(True)
        self.other_msg()
        self.assert_off()
        # and it can't be turned on while messages are missing
        self.lane_button(0)
        self.lane_button(1)
        self.assert_off()

  def test_invalid_message(self):
    self.turn_on()
    msg = self.car._speed_msg(10)
    msg[0].data[0] ^= 1
    self.assertFalse(self.rx(msg))
    self.assert_off()

  def test_flag_and_mode(self):
    self.turn_on()
    self.safety.set_alternative_experience(ALTERNATIVE_EXPERIENCE.DEFAULT)
    self.other_msg()
    self.assert_off()
    self.safety.set_alternative_experience(ALTERNATIVE_EXPERIENCE.AOL_ENABLE)
    self.other_msg()
    self.assert_off()
    # a mode change needs a new press and a new heartbeat
    self.turn_on()
    self.safety.set_safety_hooks(self.CAR.SAFETY_MODEL, self.CAR.SAFETY_PARAM)
    self.other_msg()
    self.assert_off()
    self.lane_button(1)
    self.assert_off()
    self.heartbeat(True)
    self.other_msg()
    self.assertTrue(self.safety.get_lateral_allowed())

  def test_off_without_the_flag(self):
    for alt_exp in (ALTERNATIVE_EXPERIENCE.DEFAULT, ALTERNATIVE_EXPERIENCE.RAISE_LONGITUDINAL_LIMITS_TO_ISO_MAX, ALTERNATIVE_EXPERIENCE.ALLOW_AEB, 1023):
      self.setUp()
      self.safety.set_alternative_experience(alt_exp)
      self.heartbeat(True)
      self.main_switch(0)
      self.press_main(1)
      self.lane_button(1)
      self.other_msg()
      self.assert_off()
      # there the permission of openpilot counts, as before
      self.safety.set_controls_allowed(True)
      self.assertTrue(self.torque_ok())


class TestAolCameraSCC(AolBase, unittest.TestCase):
  CAR = test_hyundai.TestHyundaiSafetyCameraSCC

  def test_main_switch(self):
    self.turn_on("main")
    self.main_switch(0)
    self.assert_off()


class TestAolOtherModes(unittest.TestCase):
  def test_never_allowed(self):
    modes = [(m, 0) for m in (CarParams.SafetyModel.silent, CarParams.SafetyModel.noOutput, CarParams.SafetyModel.hyundaiLegacy,
                              CarParams.SafetyModel.hyundaiCanfd, CarParams.SafetyModel.toyota, CarParams.SafetyModel.hondaNidec,
                              CarParams.SafetyModel.volkswagen, CarParams.SafetyModel.tesla)]
    modes.append((CarParams.SafetyModel.hyundai, HyundaiSafetyFlags.LONG))
    safety = libsafety_py.libsafety
    for model, param in modes:
      with self.subTest(model=model, param=param):
        self.assertEqual(safety.set_safety_hooks(model, param), 0)
        safety.init_tests()
        safety.set_alternative_experience(ALTERNATIVE_EXPERIENCE.AOL_ENABLE)
        safety.safety_heartbeat_aol(True)
        safety.set_controls_allowed(True)
        for pressed in (0, 1, 0, 1):
          safety.safety_rx_hook(libsafety_py.make_CANPacket(0x391, 0, bytes([pressed << 4]) + bytes(7)))
          safety.safety_rx_hook(libsafety_py.make_CANPacket(0x4F1, 0, bytes([pressed << 3]) + bytes(3)))
          safety.safety_rx_hook(libsafety_py.make_CANPacket(0x420, 0, bytes([pressed]) + bytes(7)))
          self.assertFalse(safety.get_lateral_allowed())


if __name__ == "__main__":
  unittest.main()
