#!/usr/bin/env python3
import random
import unittest

from opendbc.car.hyundai.values import HyundaiSafetyFlags
from opendbc.car.structs import CarParams
import opendbc.safety.tests.common as common
import opendbc.safety.tests.hyundai_common as hyundai_common


class TestStingerMadsSafety(common.SafetyTestBase):
  DBC = "hyundai_can_generated"
  SAFETY_MODEL = CarParams.SafetyModel.hyundai
  SAFETY_PARAM = HyundaiSafetyFlags.STINGER_MADS
  SCC_BUS = 0

  def setUp(self):
    super().setUp()
    self.counters = {}
    self.safety.set_timer(1_000_000)
    self.buttons()

  def message(self, name, bus, **values):
    return self.packer.make_can_msg_safety(name, bus, values)

  def receive(self, name, bus, counter, modulo, **values):
    count = self.counters.get(name, 0)
    self.counters[name] = (count + 1) % modulo
    self.assertTrue(self._rx(self.message(name, bus, **{counter: count}, **values)))

  def buttons(self, main=0, button=0, *, limiter=0):
    self.receive("CLU11", 0, "CF_Clu_AliveCnt1", 16, CF_Clu_CruiseSwMain=main, CF_Clu_SldMainSW=limiter, CF_Clu_CruiseSwState=button)

  def brake(self, pressed=False):
    self.receive("TCS13", 0, "AliveCounterTCS", 8, DriverOverride=2 if pressed else 0)

  def mode(self, ready, display=0, bus=None):
    self.receive("SCC11", self.SCC_BUS if bus is None else bus, "AliveCounterACC", 16,
                 MainMode_ACC=int(ready), SCCInfoDisplay=display)

  def stock_acc(self, active=False):
    self.receive("SCC12", self.SCC_BUS, "CR_VSM_Alive", 16, ACCMode=int(active))

  def steer(self):
    return self._tx(self.message("LKAS11", 0, CR_Lkas_StrToqReq=1, CF_Lkas_ActToi=1))

  def enable_mads(self, stock_scc=True):
    self.receive("WHL_SPD11", 0, "WHL_SPD_AliveCounter_LSB", 4, WHL_SPD_FL=32, WHL_SPD_RR=32)
    self.brake()
    if stock_scc:
      self.mode(False)
    self.buttons(main=1)
    self.buttons()
    if stock_scc:
      self.stock_acc()
      self.mode(True)
    self.assertTrue(self.safety.get_controls_allowed())

  def test_main_engages_only_lateral(self):
    self.enable_mads()
    self.assertTrue(self.steer())
    self.assertFalse(self._tx(self.message("SCC12", 0, ACCMode=1, aReqRaw=0.3, aReqValue=0.3)))
    self.assertFalse(self._tx(self.message("CLU11", self.SCC_BUS, CF_Clu_CruiseSwState=1)))

  def set_longitudinal_mads(self):
    param = self.SAFETY_PARAM | HyundaiSafetyFlags.LONG
    self.assertEqual(self.safety.set_safety_hooks(self.SAFETY_MODEL, param), 0)
    self.safety.init_tests()
    self.counters.clear()
    self.safety.set_timer(1_000_000)
    self.buttons()

  def test_longitudinal_mads_main_allows_steering_but_set_allows_acceleration(self):
    self.set_longitudinal_mads()
    stock_scc = self.SCC_BUS == 2
    self.enable_mads(stock_scc)
    self.assertTrue(self.steer())
    active_accel = self.message("SCC12", 0, ACCMode=1, aReqRaw=0.3, aReqValue=0.3)
    neutral = {"aReqRaw": 0, "aReqValue": 0}
    self.assertFalse(self._tx(active_accel))
    for accel in (-0.3, 0.3):
      self.assertFalse(self._tx(self.message("SCC12", 0, aReqRaw=accel, aReqValue=accel)))
    self.assertFalse(self._tx(self.message("SCC12", 0, ACCMode=1, **neutral)))
    self.assertFalse(self._tx(self.message("SCC12", 0, StopReq=1, **neutral)))
    self.assertFalse(self._tx(self.message("SCC14", 0, ACCMode=1)))
    self.assertTrue(self._tx(self.message("SCC12", 0, **neutral)))
    self.assertTrue(self._tx(self.message("SCC14", 0, ACCMode=4)))

    self.buttons(button=2)
    self.assertFalse(self._tx(active_accel))
    self.buttons()
    if stock_scc:
      self.assertTrue(self.steer())
      self.assertFalse(self._tx(active_accel))
      self.buttons(button=4)
      self.buttons()
      self.buttons(button=2)
      self.buttons()
    self.assertTrue(self.safety.get_controls_allowed())
    self.assertTrue(self._tx(active_accel))
    self.buttons(button=2)
    self.assertTrue(self._tx(active_accel))
    self.buttons(button=4)
    self.assertFalse(self._tx(active_accel))

    self.enable_mads(stock_scc)
    self.assertTrue(self.steer())
    self.assertFalse(self._tx(active_accel))
    self.brake(pressed=True)
    self.assertTrue(self.steer())
    self.assertFalse(self._tx(active_accel))

  def test_braking_disengages_active_longitudinal(self):
    self.set_longitudinal_mads()
    self.enable_mads(self.SCC_BUS == 2)
    if self.SCC_BUS == 2:
      self.buttons(button=4)
      self.buttons()
    self.buttons(button=2)
    self.buttons()
    active_accel = self.message("SCC12", 0, ACCMode=1, aReqRaw=0.3, aReqValue=0.3)
    self.assertTrue(self._tx(active_accel))
    self.brake(pressed=True)
    self.assertFalse(self.safety.get_controls_allowed())
    self.assertFalse(self._tx(active_accel))
    self.assertFalse(self.steer())

  def test_longitudinal_mads_set_while_braking_cannot_enable(self):
    self.set_longitudinal_mads()
    self.brake(pressed=True)
    if self.SCC_BUS == 2:
      self.stock_acc()
      self.mode(True)
    self.buttons(button=2)
    self.buttons()
    self.assertFalse(self.safety.get_controls_allowed())
    self.brake()
    self.assertFalse(self.safety.get_controls_allowed())

  def test_no_activation_without_main_request(self):
    self.brake(pressed=True)
    self.stock_acc()
    self.mode(True)
    self.assertFalse(self.safety.get_controls_allowed())
    self.assertFalse(self.steer())
    self.brake()
    self.assertFalse(self.safety.get_controls_allowed())

  def test_brake_held_at_main_allows_mads_steering_once_moving(self):
    for longitudinal in (False, True):
      with self.subTest(longitudinal=longitudinal):
        self.setUp()
        if longitudinal:
          self.set_longitudinal_mads()
        stock_scc = not longitudinal or self.SCC_BUS == 2
        self.receive("WHL_SPD11", 0, "WHL_SPD_AliveCounter_LSB", 4, WHL_SPD_FL=0, WHL_SPD_RR=0)
        self.brake(pressed=True)
        self.buttons(main=1)
        self.buttons()
        if stock_scc:
          self.stock_acc()
          self.mode(True)
        self.assertTrue(self.safety.get_controls_allowed())
        self.assertFalse(self.steer())
        self.receive("WHL_SPD11", 0, "WHL_SPD_AliveCounter_LSB", 4, WHL_SPD_FL=3, WHL_SPD_RR=3)
        self.assertTrue(self.steer())
        self.assertFalse(self._tx(self.message("SCC12", 0, aReqRaw=0.3, aReqValue=0)))
        self.assertFalse(self._tx(self.message("SCC12", 0, aReqRaw=0, aReqValue=-0.3)))
        self.brake()
        self.assertTrue(self.steer())

  def test_main_request_survives_inactive_commands_during_scc_transition(self):
    longitudinal_options = (False, True) if self.SCC_BUS == 2 else (False,)
    for longitudinal in longitudinal_options:
      for delay_us, late_scc12 in ((40_000, False), (1_060_000, False), (40_000, True)):
        with self.subTest(longitudinal=longitudinal, delay_us=delay_us, late_scc12=late_scc12):
          self.setUp()
          if longitudinal:
            self.set_longitudinal_mads()
          self.receive("WHL_SPD11", 0, "WHL_SPD_AliveCounter_LSB", 4, WHL_SPD_FL=32, WHL_SPD_RR=32)
          self.mode(False)
          self.brake()
          self.buttons(main=1)
          self.buttons()
          inactive_steering = self.message("LKAS11", 0, CR_Lkas_StrToqReq=0, CF_Lkas_ActToi=0)
          for elapsed_us in range(20_000, delay_us, 20_000):
            self.safety.set_timer(1_000_000 + elapsed_us)
            self.buttons()
            self.brake()
            if not late_scc12:
              self.stock_acc()
            self.mode(True, display=1)
            self.assertTrue(self._tx(inactive_steering))
            self.assertFalse(self.steer())
            if longitudinal:
              self.assertTrue(self._tx(self.message("SCC12", 0, aReqRaw=0, aReqValue=0)))
              self.assertTrue(self._tx(self.message("SCC14", 0, ACCMode=4)))

          self.safety.set_timer(1_000_000 + delay_us)
          self.buttons()
          self.brake()
          self.mode(True)
          if late_scc12:
            self.assertFalse(self.safety.get_controls_allowed())
            self.assertTrue(self._tx(inactive_steering))
            self.stock_acc()
            self.mode(True)
          self.assertTrue(self.safety.get_controls_allowed())
          self.assertTrue(self.steer())
          self.assertFalse(self._tx(self.message("SCC12", 0, ACCMode=1, aReqRaw=0.3, aReqValue=0.3)))

  def test_aborted_main_request_cannot_activate_on_later_scc_standby(self):
    for reason in ("cancel", "timeout"):
      with self.subTest(reason=reason):
        self.setUp()
        self.mode(False)
        self.brake()
        self.stock_acc()
        self.buttons(main=1)
        self.buttons()
        if reason == "cancel":
          self.buttons(button=4)
          self.buttons()
        else:
          self.safety.set_timer(2_501_000)
        self.brake()
        self.stock_acc()
        self.mode(True)
        self.assertFalse(self.safety.get_controls_allowed())

  def test_stock_standby_can_precede_main_button(self):
    self.receive("WHL_SPD11", 0, "WHL_SPD_AliveCounter_LSB", 4, WHL_SPD_FL=32, WHL_SPD_RR=32)
    self.brake()
    self.stock_acc()
    self.mode(False)
    self.safety.set_timer(1_020_000)
    self.mode(True)
    self.assertFalse(self.safety.get_controls_allowed())

    self.safety.set_timer(1_025_000)
    self.buttons(main=1)
    self.mode(True)
    self.assertFalse(self.safety.get_controls_allowed())
    self.buttons()
    self.mode(True)
    self.assertTrue(self.safety.get_controls_allowed())
    self.assertTrue(self.steer())

  def test_main_press_in_existing_stock_standby_cannot_engage(self):
    self.brake()
    self.stock_acc()
    self.mode(False)
    self.mode(True)
    self.safety.set_timer(1_150_000)
    self.buttons(main=1)
    self.buttons()
    self.mode(True)
    self.assertFalse(self.safety.get_controls_allowed())

  def test_main_off_during_reordered_confirmation_cancels_request(self):
    self.brake()
    self.stock_acc()
    self.mode(False)
    self.safety.set_timer(1_020_000)
    self.mode(True)
    self.buttons(main=1)
    self.mode(True)
    self.assertFalse(self.safety.get_controls_allowed())
    self.mode(False)
    self.buttons()
    self.mode(True)
    self.assertFalse(self.safety.get_controls_allowed())

  def test_scc_display_status_does_not_end_steering_only(self):
    longitudinal_options = (False, True) if self.SCC_BUS == 2 else (False,)
    for longitudinal in longitudinal_options:
      for display in (1, 3):
        with self.subTest(longitudinal=longitudinal, display=display):
          self.setUp()
          if longitudinal:
            self.set_longitudinal_mads()
          self.enable_mads()
          for elapsed in range(20_000, 4_040_000, 20_000):
            self.safety.set_timer(1_000_000 + elapsed)
            self.buttons()
            self.brake()
            self.stock_acc()
            self.mode(True, display=display)
            self.assertTrue(self.safety.get_controls_allowed())
          self.assertTrue(self.steer())
          self.assertFalse(self._tx(self.message("SCC12", 0, ACCMode=1, aReqRaw=0.3, aReqValue=0.3)))
          self.mode(True, display=4)
          self.receive("WHL_SPD11", 0, "WHL_SPD_AliveCounter_LSB", 4, WHL_SPD_FL=0, WHL_SPD_RR=0)
          self.assertTrue(self.safety.get_controls_allowed())
          self.assertFalse(self.steer())

  def test_main_cycles_from_off_through_cruise_and_limit_back_to_off(self):
    longitudinal_options = (False, True) if self.SCC_BUS == 2 else (False,)
    for longitudinal in longitudinal_options:
      for scc_before_button in (False, True):
        with self.subTest(longitudinal=longitudinal, scc_before_button=scc_before_button):
          self.setUp()
          if longitudinal:
            self.set_longitudinal_mads()
          for cycle in range(2):
            self.safety.set_timer(1_000_000 + cycle * 500_000)
            self.buttons()
            self.enable_mads()
            if scc_before_button:
              self.mode(False)
            self.buttons(main=1)
            self.buttons(main=1)  # Holding the switch must not advance another step.
            self.buttons()
            if not scc_before_button:
              self.mode(False)
            self.safety.set_timer(1_120_000 + cycle * 500_000)
            self.buttons(button=2)
            self.buttons()
            self.brake()
            self.stock_acc(active=True)
            self.mode(False)
            self.assertTrue(self.steer())
            self.assertFalse(self._tx(self.message("SCC12", 0, ACCMode=1, aReqRaw=0.3, aReqValue=0.3)))
            self.assertFalse(self._tx(self.message("SCC12", 0, StopReq=1, aReqRaw=0, aReqValue=0)))

            self.buttons(main=1)
            self.assertFalse(self.safety.get_controls_allowed())
            self.assertFalse(self.steer())
            self.buttons()
            self.mode(True, display=2)
            self.assertFalse(self.steer())

  def test_main_can_confirm_nonadaptive_standby(self):
    self.receive("WHL_SPD11", 0, "WHL_SPD_AliveCounter_LSB", 4, WHL_SPD_FL=32, WHL_SPD_RR=32)
    self.brake()
    self.stock_acc()
    self.mode(False)
    self.buttons(main=1)
    self.mode(True, display=2)
    self.assertFalse(self.steer())
    self.buttons()
    self.mode(True, display=2)
    self.assertTrue(self.steer())

  def test_limiter_switch_keeps_lateral_until_the_next_press(self):
    longitudinal_options = (False, True) if self.SCC_BUS == 2 else (False,)
    for longitudinal in longitudinal_options:
      for mode_before_switch in (False, True):
        with self.subTest(longitudinal=longitudinal, mode_before_switch=mode_before_switch):
          self.setUp()
          if longitudinal:
            self.set_longitudinal_mads()
          self.enable_mads()
          if mode_before_switch:
            self.mode(False)
          self.buttons(limiter=1)
          if not mode_before_switch:
            self.mode(False)
          self.buttons(main=1, limiter=1)

          for elapsed in range(20_000, 160_000, 20_000):
            self.safety.set_timer(1_000_000 + elapsed)
            self.buttons(limiter=1)
            self.brake(pressed=True)
            self.stock_acc()
            self.mode(False)
          self.buttons()
          self.assertTrue(self.steer())
          self.assertFalse(self._tx(self.message("SCC12", 0, ACCMode=1, aReqRaw=0.3, aReqValue=0.3)))
          self.receive("WHL_SPD11", 0, "WHL_SPD_AliveCounter_LSB", 4, WHL_SPD_FL=0, WHL_SPD_RR=0)
          self.assertTrue(self.safety.get_controls_allowed())
          self.assertFalse(self.steer())

          self.buttons(main=1)
          self.assertFalse(self.safety.get_controls_allowed())
          self.assertFalse(self.steer())

  def test_limiter_switch_does_not_arm_mads_from_off(self):
    self.brake()
    self.stock_acc()
    self.mode(False)
    self.buttons(limiter=1)
    self.buttons()
    self.mode(True)
    self.assertFalse(self.safety.get_controls_allowed())

  def test_unexplained_scc_main_loss_ends_lateral(self):
    self.enable_mads()
    self.mode(False)
    self.safety.set_timer(1_101_000)
    self.buttons()
    self.brake()
    self.stock_acc()
    self.mode(False)
    self.assertFalse(self.steer())

  def test_missing_main_button_frame_ends_lateral_in_limit(self):
    self.enable_mads()
    self.buttons(main=1)
    self.buttons()
    self.mode(False)
    self.assertTrue(self.steer())
    self.counters["CLU11"] = (self.counters["CLU11"] + 1) % 16
    self.buttons()
    self.assertFalse(self.steer())

  def test_stock_acc_engages_after_set_and_disengages_on_cancel(self):
    self.receive("WHL_SPD11", 0, "WHL_SPD_AliveCounter_LSB", 4, WHL_SPD_FL=32, WHL_SPD_RR=32)
    self.brake()
    self.mode(True)
    self.stock_acc(active=True)
    self.assertFalse(self.safety.get_controls_allowed())
    self.stock_acc()

    self.buttons(button=2)
    self.stock_acc(active=True)
    self.assertTrue(self.steer())
    self.assertFalse(self._tx(self.message("SCC12", 0, ACCMode=1, aReqRaw=0.3, aReqValue=0.3)))

    self.buttons(button=4)
    self.stock_acc()
    self.stock_acc(active=True)
    self.assertFalse(self.steer())

  def test_mads_remains_selected_when_stock_acc_starts_or_stops(self):
    self.enable_mads()
    self.buttons(button=2)
    self.assertTrue(self.steer())
    self.stock_acc(active=True)
    self.assertTrue(self.steer())
    self.stock_acc()
    self.assertTrue(self.steer())
    self.buttons(button=4)
    self.assertFalse(self.steer())

  def test_brake_release_does_not_resume_canceled_lateral(self):
    self.enable_mads()
    self.brake(pressed=True)
    self.buttons(button=4)
    self.brake()
    self.mode(True)
    self.assertFalse(self.safety.get_controls_allowed())

  def test_wrong_mode_or_wrong_bus_does_not_engage(self):
    self.brake()
    self.mode(False)
    self.buttons(main=1)
    self.stock_acc()
    self.mode(True, bus=2 if self.SCC_BUS == 0 else 0)
    self.mode(True, display=4)
    self.assertFalse(self.safety.get_controls_allowed())
    self.buttons()
    self.mode(True)
    self.assertFalse(self.safety.get_controls_allowed())

  def test_stale_scc_does_not_allow_steering(self):
    self.enable_mads()
    self.safety.set_timer(1_201_000)
    self.brake()
    self.stock_acc()
    self.assertFalse(self.steer())
    self.assertFalse(self.safety.get_controls_allowed())

  def test_standard_hyundai_mode_restores_stock_cruise_engagement(self):
    self.enable_mads()
    param = int(self.SAFETY_PARAM) & ~HyundaiSafetyFlags.STINGER_MADS
    self.assertEqual(self.safety.set_safety_hooks(self.SAFETY_MODEL, param), 0)
    self.safety.init_tests()
    self.counters.clear()
    self.buttons(main=1)
    self.stock_acc(active=True)
    self.assertTrue(self.safety.get_controls_allowed())


class TestStingerMadsCameraSccSafety(TestStingerMadsSafety):
  SAFETY_PARAM = HyundaiSafetyFlags.STINGER_MADS | HyundaiSafetyFlags.CAMERA_SCC
  SCC_BUS = 2

  def test_oem_acc_cancels_active_openpilot_longitudinal(self):
    self.set_longitudinal_mads()
    self.brake()
    self.mode(True)
    self.stock_acc()
    self.buttons(button=2)
    self.buttons()
    active_accel = self.message("SCC12", 0, ACCMode=1, aReqRaw=0.3, aReqValue=0.3)
    self.assertTrue(self._tx(active_accel))
    self.stock_acc(active=True)
    self.assertFalse(self.safety.get_controls_allowed())
    self.assertFalse(self._tx(active_accel))

  def test_nonadaptive_standby_blocks_longitudinal_after_set_or_resume(self):
    for button in (1, 2):
      with self.subTest(button=button):
        self.setUp()
        self.set_longitudinal_mads()
        self.enable_mads()
        self.mode(True, display=2)
        self.assertTrue(self.steer())
        self.buttons(button=button)
        self.buttons()
        self.assertTrue(self.steer())
        self.assertFalse(self._tx(self.message("SCC12", 0, ACCMode=1, aReqRaw=-0.3, aReqValue=-0.3)))
        self.buttons(button=4)
        self.buttons(button=button)
        self.buttons()
        self.assertFalse(self.safety.get_controls_allowed())

  def test_main_press_ends_active_longitudinal_before_stock_mode_changes(self):
    self.set_longitudinal_mads()
    self.enable_mads()
    self.buttons(button=4)
    self.buttons()
    self.buttons(button=2)
    self.buttons()
    accel = self.message("SCC12", 0, ACCMode=1, aReqRaw=0.3, aReqValue=0.3)
    self.assertTrue(self._tx(accel))
    self.buttons(main=1)
    self.assertFalse(self._tx(accel))
    self.assertFalse(self.steer())


class TestHyundaiSafety(hyundai_common.HyundaiButtonBase, common.CarSafetyTest, common.DriverTorqueSteeringSafetyTest, common.SteerRequestCutSafetyTest):
  DBC = "hyundai_can_generated"
  SAFETY_MODEL = CarParams.SafetyModel.hyundai

  TX_MSGS = [[0x340, 0], [0x4F1, 0], [0x485, 0]]
  STANDSTILL_THRESHOLD = 12  # 0.375 kph
  RELAY_MALFUNCTION_ADDRS = {0: (0x340, 0x485)}  # LKAS11
  FWD_BLACKLISTED_ADDRS = {2: [0x340, 0x485]}

  MAX_RATE_UP = 3
  MAX_RATE_DOWN = 7
  MAX_TORQUE_LOOKUP = [0], [384]
  MAX_RT_DELTA = 112
  DRIVER_TORQUE_ALLOWANCE = 50
  DRIVER_TORQUE_FACTOR = 2

  # Safety around steering req bit
  MIN_VALID_STEERING_FRAMES = 89
  MAX_INVALID_STEERING_FRAMES = 2

  def _button_msg(self, buttons, main_button=0, bus=0):
    values = {"CF_Clu_CruiseSwState": buttons, "CF_Clu_CruiseSwMain": main_button}
    return self.packer.make_can_msg_safety("CLU11", bus, values)

  def _user_gas_msg(self, gas):
    values = {"CF_Ems_AclAct": gas}
    return self.packer.make_can_msg_safety("EMS16", 0, values)

  def _user_brake_msg(self, brake):
    values = {"DriverOverride": 2 if brake else random.choice((0, 1, 3))}
    return self.packer.make_can_msg_safety("TCS13", 0, values)

  def _speed_msg(self, speed):
    # safety doesn't scale, so undo the scaling. It only reads two wheels
    values = {"WHL_SPD_%s" % s: speed * 0.03125 for s in ("FL", "RR")}
    return self.packer.make_can_msg_safety("WHL_SPD11", 0, values)

  def _pcm_status_msg(self, enable):
    values = {"ACCMode": enable}
    return self.packer.make_can_msg_safety("SCC12", self.SCC_BUS, values)

  def _torque_driver_msg(self, torque):
    values = {"CR_Mdps_StrColTq": torque}
    return self.packer.make_can_msg_safety("MDPS12", 0, values)

  def _torque_cmd_msg(self, torque, steer_req=1):
    values = {"CR_Lkas_StrToqReq": torque, "CF_Lkas_ActToi": steer_req}
    return self.packer.make_can_msg_safety("LKAS11", 0, values)

  def test_other_gas_msgs_ignored(self):
    # E_EMS11 shares the gas RX slot, but is only parsed with the EV or hybrid gas flags
    if self.SAFETY_PARAM & (HyundaiSafetyFlags.EV_GAS | HyundaiSafetyFlags.HYBRID_GAS):
      raise unittest.SkipTest
    self.assertTrue(self._rx(self.packer.make_can_msg_safety("E_EMS11", 0, {"Accel_Pedal_Pos": 1, "CR_Vcu_AccPedDep_Pos": 1})))
    self.assertFalse(self.safety.get_gas_pressed_prev())


class TestHyundaiSafetyAltLimits(TestHyundaiSafety):
  SAFETY_PARAM = HyundaiSafetyFlags.ALT_LIMITS

  MAX_RATE_UP = 2
  MAX_RATE_DOWN = 3
  MAX_TORQUE_LOOKUP = [0], [270]

class TestHyundaiSafetyAltLimits2(TestHyundaiSafety):
  SAFETY_PARAM = HyundaiSafetyFlags.ALT_LIMITS_2

  MAX_RATE_UP = 2
  MAX_RATE_DOWN = 3
  MAX_TORQUE_LOOKUP = [0], [170]

class TestHyundaiSafetyCameraSCC(TestHyundaiSafety):
  SAFETY_PARAM = HyundaiSafetyFlags.CAMERA_SCC

  BUTTONS_TX_BUS = 2  # tx on 2, rx on 0
  SCC_BUS = 2  # rx on 2

class TestHyundaiSafetyFCEV(TestHyundaiSafety):
  SAFETY_PARAM = HyundaiSafetyFlags.FCEV_GAS

  def _user_gas_msg(self, gas):
    values = {"ACCELERATOR_PEDAL": gas}
    return self.packer.make_can_msg_safety("FCEV_ACCELERATOR", 0, values)


class TestHyundaiLegacySafety(TestHyundaiSafety):
  SAFETY_MODEL = CarParams.SafetyModel.hyundaiLegacy

class TestHyundaiLegacySafetyEV(TestHyundaiSafety):
  SAFETY_MODEL = CarParams.SafetyModel.hyundaiLegacy
  SAFETY_PARAM = HyundaiSafetyFlags.EV_GAS

  def _user_gas_msg(self, gas):
    values = {"Accel_Pedal_Pos": gas}
    return self.packer.make_can_msg_safety("E_EMS11", 0, values)


class TestHyundaiLegacySafetyHEV(TestHyundaiSafety):
  SAFETY_MODEL = CarParams.SafetyModel.hyundaiLegacy
  SAFETY_PARAM = HyundaiSafetyFlags.HYBRID_GAS

  def _user_gas_msg(self, gas):
    values = {"CR_Vcu_AccPedDep_Pos": gas}
    return self.packer.make_can_msg_safety("E_EMS11", 0, values)


class TestHyundaiLongitudinalSafety(hyundai_common.HyundaiLongitudinalBase, TestHyundaiSafety):
  SAFETY_PARAM = HyundaiSafetyFlags.LONG

  TX_MSGS = [[0x340, 0], [0x4F1, 0], [0x485, 0], [0x420, 0], [0x421, 0], [0x50A, 0], [0x389, 0], [0x4A2, 0], [0x38D, 0], [0x483, 0], [0x7D0, 0]]

  FWD_BLACKLISTED_ADDRS = {2: [0x340, 0x485, 0x421, 0x420, 0x50A, 0x389]}

  RELAY_MALFUNCTION_ADDRS = {0: (0x340, 0x485, 0x421, 0x420, 0x50A, 0x389)}  # LKAS11, LFAHDA_MFC, SCC12, SCC11, SCC13, SCC14

  DISABLED_ECU_UDS_MSG = (0x7D0, 0)

  def test_button_sends(self):
    # buttons aren't restricted with openpilot longitudinal
    for btn in range(8):
      self.assertTrue(self._tx(self._button_msg(btn)))

  def _accel_msg(self, accel, aeb_req=False, aeb_decel=0, aeb_stop_req=False, accel_value=None):
    values = {
      "aReqRaw": accel,
      "aReqValue": accel if accel_value is None else accel_value,
      "AEB_CmdAct": int(aeb_req),
      "AEB_StopReq": int(aeb_stop_req),
      "CR_VSM_DecCmd": aeb_decel,
    }
    return self.packer.make_can_msg_safety("SCC12", self.SCC_BUS, values)

  def _fca11_msg(self, idx=0, vsm_aeb_req=False, fca_aeb_req=False, aeb_decel=0):
    values = {
      "CR_FCA_Alive": idx % 0xF,
      "FCA_Status": 2,
      "CR_VSM_DecCmd": aeb_decel,
      "CF_VSM_DecCmdAct": int(vsm_aeb_req),
      "FCA_CmdAct": int(fca_aeb_req),
    }
    return self.packer.make_can_msg_safety("FCA11", 0, values)

  def test_no_aeb_fca11(self):
    self.assertTrue(self._tx(self._fca11_msg()))
    self.assertFalse(self._tx(self._fca11_msg(vsm_aeb_req=True)))
    self.assertFalse(self._tx(self._fca11_msg(fca_aeb_req=True)))
    self.assertFalse(self._tx(self._fca11_msg(aeb_decel=1.0)))

  def test_no_aeb_scc12(self):
    self.assertTrue(self._tx(self._accel_msg(0)))
    self.assertFalse(self._tx(self._accel_msg(0, aeb_req=True)))
    self.assertFalse(self._tx(self._accel_msg(0, aeb_decel=1.0)))
    self.assertFalse(self._tx(self._accel_msg(0, aeb_stop_req=True)))

  def test_accel_signals_checked_independently(self):
    self.safety.set_controls_allowed(True)
    self.assertTrue(self._tx(self._accel_msg(0, accel_value=0)))
    self.assertFalse(self._tx(self._accel_msg(0, accel_value=5.0)))
    self.assertFalse(self._tx(self._accel_msg(5.0, accel_value=0)))


class TestHyundaiLongitudinalSafetyCameraSCC(hyundai_common.HyundaiLongitudinalBase, TestHyundaiSafety):
  SAFETY_PARAM = HyundaiSafetyFlags.LONG | HyundaiSafetyFlags.CAMERA_SCC

  TX_MSGS = [[0x340, 0], [0x4F1, 2], [0x485, 0], [0x420, 0], [0x421, 0], [0x50A, 0], [0x389, 0], [0x4A2, 0]]

  FWD_BLACKLISTED_ADDRS = {2: [0x340, 0x485, 0x420, 0x421, 0x50A, 0x389]}
  RELAY_MALFUNCTION_ADDRS = {0: (0x340, 0x485, 0x421, 0x420, 0x50A, 0x389)}  # LKAS11, LFAHDA_MFC, SCC12, SCC11, SCC13, SCC14

  def _accel_msg(self, accel, aeb_req=False, aeb_decel=0, aeb_stop_req=False, accel_value=None):
    values = {
      "aReqRaw": accel,
      "aReqValue": accel if accel_value is None else accel_value,
      "AEB_CmdAct": int(aeb_req),
      "AEB_StopReq": int(aeb_stop_req),
      "CR_VSM_DecCmd": aeb_decel,
    }
    return self.packer.make_can_msg_safety("SCC12", self.SCC_BUS, values)

  def test_no_aeb_scc12(self):
    self.assertTrue(self._tx(self._accel_msg(0)))
    self.assertFalse(self._tx(self._accel_msg(0, aeb_req=True)))
    self.assertFalse(self._tx(self._accel_msg(0, aeb_decel=1.0)))
    self.assertFalse(self._tx(self._accel_msg(0, aeb_stop_req=True)))

  def test_accel_signals_checked_independently(self):
    self.safety.set_controls_allowed(True)
    self.assertTrue(self._tx(self._accel_msg(0, accel_value=0)))
    self.assertFalse(self._tx(self._accel_msg(0, accel_value=5.0)))
    self.assertFalse(self._tx(self._accel_msg(5.0, accel_value=0)))

  def test_tester_present_allowed(self):
    pass


class TestHyundaiSafetyFCEVLong(TestHyundaiLongitudinalSafety, TestHyundaiSafetyFCEV):
  SAFETY_PARAM = HyundaiSafetyFlags.FCEV_GAS | HyundaiSafetyFlags.LONG


if __name__ == "__main__":
  unittest.main()
