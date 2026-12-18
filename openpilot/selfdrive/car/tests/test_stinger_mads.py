import unittest
from collections import defaultdict
from types import SimpleNamespace

from opendbc.can import CANPacker
from opendbc.car import Bus
from opendbc.car.hyundai.carcontroller import CarController
from opendbc.car.hyundai.carstate import CarState as HyundaiCarState
from opendbc.car.hyundai.values import CAR, DBC, HyundaiFlags, HyundaiSafetyFlags
from opendbc.car.structs import CarControl, CarParams, CarState
from openpilot.selfdrive.car.stinger_mads import ENABLE_FRAMES, StingerMads, stinger_mads_panda_allowed, stinger_mads_ready, uses_stinger_mads


def stinger_params(*, longitudinal=False, camera_scc=False):
  safety_param = HyundaiSafetyFlags.STINGER_MADS
  if longitudinal:
    safety_param |= HyundaiSafetyFlags.LONG
  if camera_scc:
    safety_param |= HyundaiSafetyFlags.CAMERA_SCC
  return CarParams.new_message(carFingerprint=CAR.KIA_STINGER, openpilotLongitudinalControl=longitudinal,
                               flags=HyundaiFlags.CAMERA_SCC.value if camera_scc else 0,
                               safetyConfigs=[{"safetyModel": CarParams.SafetyModel.hyundai, "safetyParam": int(safety_param)}])


class TestStingerMads(unittest.TestCase):
  def setUp(self):
    self.mads = StingerMads(stinger_params())
    self.off = CarState.new_message(canValid=True, gearShifter=CarState.GearShifter.drive)
    self.ready = self.off.copy()
    self.ready.cruiseState.available = True

  @staticmethod
  def press(state, button=CarState.ButtonEvent.Type.mainCruise):
    state = state.copy()
    ev = state.init("buttonEvents", 1)[0]
    ev.type = button
    ev.pressed = True
    return state

  def test_waits_for_panda_and_requires_new_main_press(self):
    self.assertEqual(self.mads.update(0, self.ready, self.off, False, False, True), (False, False))
    self.assertEqual(self.mads.update(1, self.press(self.off), self.off, False, False, False), (False, False))
    self.assertEqual(self.mads.update(2, self.ready, self.off, False, False, False), (False, False))
    self.assertEqual(self.mads.update(3, self.ready, self.ready, False, False, True), (True, False))
    self.assertEqual(self.mads.update(4, self.ready, self.ready, False, False, True), (False, False))

  def test_expired_button_request_cannot_enable(self):
    self.mads.update(0, self.press(self.off), self.off, False, False, False)
    self.assertEqual(self.mads.update(ENABLE_FRAMES + 1, self.ready, self.ready, False, False, True), (False, False))

  def test_stock_confirmation_can_arrive_just_before_the_button(self):
    for longitudinal in (False, True):
      with self.subTest(longitudinal=longitudinal):
        mads = StingerMads(stinger_params(longitudinal=longitudinal, camera_scc=True))
        self.assertEqual(mads.update(1, self.ready, self.off, False, False, False), (False, False))
        self.assertEqual(mads.update(2, self.press(self.ready), self.ready, False, False, False), (False, False))
        self.assertEqual(mads.update(10, self.ready, self.ready, False, False, True), (True, False))

  def test_main_press_in_existing_scc_standby_is_not_an_enable_request(self):
    self.mads.update(1, self.ready, self.off, False, False, False)
    self.assertEqual(self.mads.update(100, self.press(self.ready), self.ready, False, False, False), (False, False))
    self.assertEqual(self.mads.update(110, self.ready, self.ready, False, False, True), (False, False))

  def test_waits_for_stock_transition_and_panda_status(self):
    for longitudinal in (False, True):
      with self.subTest(longitudinal=longitudinal):
        mads = StingerMads(stinger_params(longitudinal=longitudinal, camera_scc=True))
        self.assertEqual(mads.update(0, self.press(self.off), self.off, False, False, False), (False, False))
        self.assertEqual(mads.update(106, self.ready, self.off, False, False, False), (False, False))
        self.assertEqual(mads.update(116, self.ready, self.ready, False, False, True), (True, False))
        self.assertEqual(mads.update(117, self.ready, self.ready, False, False, True), (False, False))

  def test_main_cycles_through_limit_and_disengages_on_off_press(self):
    limit = self.off.copy()
    limit.cruiseState.nonAdaptive = True
    for longitudinal in (False, True):
      with self.subTest(longitudinal=longitudinal):
        mads = StingerMads(stinger_params(longitudinal=longitudinal, camera_scc=longitudinal))
        for start in (0, 150):
          self.assertEqual(mads.update(start, self.press(self.off), self.off, False, False, False), (False, False))
          self.assertEqual(mads.update(start + 6, self.ready, self.off, False, False, True), (True, False))
          self.assertEqual(mads.update(start + 29, limit, self.ready, True, True, True), (False, False))
          self.assertEqual(mads.update(start + 30, self.press(limit), limit, True, True, True), (False, False))
          self.assertEqual(mads.update(start + 90, limit, limit, True, True, True), (False, False))
          self.assertEqual(mads.update(start + 100, self.press(limit), limit, True, True, True), (False, True))
          self.assertEqual(mads.update(start + 102, self.ready, limit, False, False, True), (False, False))

  def test_unexplained_loss_of_scc_main_ends_mads(self):
    self.assertEqual(self.mads.update(0, self.off, self.ready, True, True, True), (False, False))
    self.assertEqual(self.mads.update(11, self.off, self.off, True, True, True), (False, True))

  def test_limiter_switch_reaches_mads_via_the_can_parser(self):
    cp = stinger_params()
    state = HyundaiCarState(cp)
    parsers = state.get_can_parsers(cp)
    state.update(parsers)
    packer = CANPacker(DBC[cp.carFingerprint][Bus.pt])

    def switch(frame, cruise, limiter):
      can = packer.make_can_msg("CLU11", 0, {"CF_Clu_CruiseSwMain": cruise, "CF_Clu_SldMainSW": limiter})
      parsers[Bus.pt].update([(frame * 10_000_000, [can])])
      return list(state.update(parsers).buttonEvents)

    limit_press = self.off.copy()
    limit_press.buttonEvents = switch(1, 0, 1)
    self.assertEqual([(str(button.type), button.pressed) for button in limit_press.buttonEvents], [("speedLimiter", True)])
    self.assertFalse(switch(2, 0, 1))
    self.assertFalse(switch(3, 1, 1))
    self.assertFalse(switch(4, 1, 0))

    self.assertEqual(self.mads.update(0, limit_press, self.off, False, False, True), (False, False))
    self.assertEqual(self.mads.update(1, self.ready, self.off, False, False, True), (False, False))
    self.assertEqual(self.mads.update(5, limit_press, self.ready, True, True, True), (False, False))
    self.assertEqual(self.mads.update(100, self.off, self.off, True, True, True), (False, False))
    self.assertEqual(switch(101, 0, 0)[0].pressed, False)
    off_press = self.off.copy()
    off_press.buttonEvents = switch(102, 1, 0)
    self.assertEqual(self.mads.update(102, off_press, self.off, True, True, True), (False, True))

  def test_two_main_edges_in_one_update_end_mads(self):
    state = self.ready.copy()
    for event in state.init("buttonEvents", 2):
      event.type = CarState.ButtonEvent.Type.mainCruise
      event.pressed = True
    self.assertEqual(self.mads.update(0, state, self.ready, True, True, True), (False, True))

  def test_main_can_confirm_nonadaptive_standby(self):
    non_adaptive = self.ready.copy()
    non_adaptive.cruiseState.nonAdaptive = True
    self.assertEqual(self.mads.update(0, non_adaptive, self.off, False, False, True), (False, False))
    self.assertEqual(self.mads.update(1, self.press(non_adaptive), non_adaptive, False, False, False), (False, False))
    self.assertEqual(self.mads.update(6, non_adaptive, non_adaptive, False, False, True), (True, False))

  def test_manual_pedals_keep_steering_only_engaged(self):
    self.ready.gasPressed = True
    self.assertEqual(self.mads.update(0, self.ready, self.off, True, True, True), (False, False))
    self.ready.gasPressed = False
    self.ready.brakePressed = True
    self.assertEqual(self.mads.update(1, self.ready, self.ready, True, True, True), (False, False))

  def test_stock_set_and_resume_do_not_cancel_steering_before_cruise_engages(self):
    for button in (CarState.ButtonEvent.Type.accelCruise, CarState.ButtonEvent.Type.decelCruise):
      with self.subTest(button=button):
        self.assertEqual(self.mads.update(0, self.press(self.ready, button), self.ready, True, True, True), (False, False))
    cancel = self.press(self.ready, CarState.ButtonEvent.Type.cancel)
    self.assertEqual(self.mads.update(1, cancel, self.ready, True, True, True), (False, True))

  def test_engage_while_brake_is_held_in_drive(self):
    for longitudinal, camera_scc in ((False, False), (True, True), (True, False)):
      with self.subTest(longitudinal=longitudinal, camera_scc=camera_scc):
        mads = StingerMads(stinger_params(longitudinal=longitudinal, camera_scc=camera_scc))
        self.off.brakePressed = self.ready.brakePressed = True
        self.off.standstill = self.ready.standstill = True
        self.assertEqual(mads.update(0, self.press(self.off), self.off, False, False, False), (False, False))
        self.assertEqual(mads.update(1, self.ready, self.off, False, False, True), (True, False))
        self.assertEqual(mads.update(2, self.ready, self.ready, True, True, True), (False, False))

  def test_main_pressed_in_park_does_not_engage_when_shifting_to_drive(self):
    parked = self.off.copy()
    parked.gearShifter = CarState.GearShifter.park
    self.assertEqual(self.mads.update(0, self.press(parked), parked, False, False, True), (False, False))
    self.assertEqual(self.mads.update(1, self.ready, parked, False, False, True), (False, False))

  def test_standstill_auto_hold_pauses_steering_without_losing_mads(self):
    for longitudinal, camera_scc in ((False, False), (False, True), (True, True), (True, False)):
      with self.subTest(longitudinal=longitudinal, camera_scc=camera_scc):
        mads = StingerMads(stinger_params(longitudinal=longitudinal, camera_scc=camera_scc))
        held = self.ready.copy()
        held.brakeHoldActive = True
        held.standstill = True
        self.assertFalse(stinger_mads_ready(held))
        mads.update(10, self.press(self.off), self.off, False, False, False)
        self.assertEqual(mads.update(11, held, self.off, False, False, True), (True, False))
        self.assertEqual(mads.update(511, held, held, True, True, True), (False, False))
        self.assertEqual(mads.update(512, self.ready, held, True, True, True), (False, False))
        self.assertEqual(mads.update(513, held, held, True, True, False), (False, True))

  def test_vehicle_fault_or_unsafe_state_disengages_mads(self):
    for change in (
      {"canValid": False},
      {"brakeHoldActive": True},
      {"parkingBrake": True},
      {"gearShifter": CarState.GearShifter.reverse},
      {"steerFaultTemporary": True},
    ):
      with self.subTest(change=change):
        state = self.ready.copy()
        for key, value in change.items():
          setattr(state, key, value)
        self.assertEqual(self.mads.update(0, state, self.ready, True, True, True), (False, True))
    self.ready.cruiseState.enabled = True
    self.assertEqual(self.mads.update(0, self.ready, self.ready, True, True, True), (False, False))

  def test_panda_config_must_match_longitudinal_setting(self):
    cp = stinger_params(longitudinal=True)
    param = cp.safetyConfigs[0].safetyParam
    panda = SimpleNamespace(controlsAllowed=True, safetyRxChecksInvalid=False,
                            safetyModel=cp.safetyConfigs[0].safetyModel, safetyParam=param)
    self.assertTrue(uses_stinger_mads(cp))
    self.assertTrue(stinger_mads_panda_allowed(cp, [panda]))
    panda.safetyParam = 0
    self.assertFalse(stinger_mads_panda_allowed(cp, [panda]))
    cp.openpilotLongitudinalControl = False
    self.assertFalse(uses_stinger_mads(cp))

  def test_longitudinal_main_then_normal_cruise(self):
    for camera_scc in (False, True):
      with self.subTest(camera_scc=camera_scc):
        mads = StingerMads(stinger_params(longitudinal=True, camera_scc=camera_scc))
        prior = self.off if camera_scc else self.ready
        self.assertEqual(mads.update(0, self.press(prior), prior, False, False, False), (False, False))
        self.assertEqual(mads.update(1, self.ready, prior, False, False, True), (True, False))
        set_pressed = self.press(self.ready, CarState.ButtonEvent.Type.decelCruise)
        self.assertEqual(mads.update(2, set_pressed, self.ready, True, True, True), (False, not camera_scc))
        set_released = self.ready.copy()
        set_released.buttonEnable = True
        if camera_scc:
          self.assertEqual(mads.update(3, set_released, set_pressed, True, True, True), (False, False))
        cruising = self.ready.copy()
        cruising.cruiseState.enabled = True
        self.assertEqual(mads.update(3, cruising, set_pressed, True, False, True), (False, False))
        self.assertEqual(mads.update(4, self.press(cruising), cruising, True, False, True), (False, True))

  def test_controller_sends_neutral_acc_commands_while_steering_only(self):
    cp = stinger_params(longitudinal=True, camera_scc=True)
    state = SimpleNamespace(out=self.ready, is_metric=True, lkas11=defaultdict(float), stinger_scc_mode=None)
    for long_active, override, expected_mode in ((False, False, 0), (True, False, 1), (False, True, 2)):
      with self.subTest(long_active=long_active, override=override):
        controller = CarController({Bus.pt: DBC[CAR.KIA_STINGER][Bus.pt]}, cp)
        cc = CarControl.new_message(enabled=True, latActive=True, longActive=long_active)
        cc.cruiseControl.override = override
        cc.actuators.accel = 0.0 if override else 0.3
        cc.actuators.longControlState = CarControl.Actuators.LongControlState.stopping
        output, sends = controller.update(cc.as_reader(), state, 0)
        scc12 = next(data for addr, data, bus in sends if addr == 0x421 and bus == 0)
        self.assertEqual((scc12[1] >> 5) & 3, expected_mode)
        if expected_mode == 0:
          self.assertEqual(output.accel, 0.0)
          self.assertEqual(scc12[1] >> 7, 0)
          self.assertEqual(int.from_bytes(scc12[3:5], "little") & 0x7FF, 1023)
          self.assertEqual(int.from_bytes(scc12[4:6], "little") >> 5, 1023)
