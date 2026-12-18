import unittest
from types import SimpleNamespace

from opendbc.car.hyundai.values import CAR, HyundaiSafetyFlags
from opendbc.car.structs import CarParams, CarState
from openpilot.selfdrive.car.stinger_mads import ENABLE_FRAMES, StingerMads, stinger_mads_panda_allowed, uses_stinger_mads


class TestStingerMads(unittest.TestCase):
  def setUp(self):
    self.mads = StingerMads()
    self.off = CarState.new_message(canValid=True)
    self.ready = CarState.new_message(canValid=True)
    self.ready.cruiseState.available = True

  @staticmethod
  def main_pressed(state):
    state = state.copy()
    ev = state.init("buttonEvents", 1)[0]
    ev.type = CarState.ButtonEvent.Type.mainCruise
    ev.pressed = True
    return state

  def test_waits_for_panda_and_requires_new_main_press(self):
    self.assertEqual(self.mads.update(0, self.ready, self.off, False, True), (False, False))
    self.assertEqual(self.mads.update(1, self.main_pressed(self.off), self.off, False, False), (False, False))
    self.assertEqual(self.mads.update(2, self.ready, self.off, False, False), (False, False))
    self.assertEqual(self.mads.update(3, self.ready, self.ready, False, True), (True, False))
    self.assertEqual(self.mads.update(4, self.ready, self.ready, False, True), (False, False))

  def test_expired_button_request_cannot_enable(self):
    self.mads.update(0, self.main_pressed(self.off), self.off, False, False)
    self.assertEqual(self.mads.update(ENABLE_FRAMES + 1, self.ready, self.ready, False, True), (False, False))

  def test_manual_accelerator_and_brake_disengagement(self):
    self.ready.gasPressed = True
    self.assertEqual(self.mads.update(0, self.ready, self.off, True, True), (False, False))
    self.ready.brakePressed = True
    self.assertEqual(self.mads.update(1, self.ready, self.ready, True, True), (False, True))

  def test_mode_fault_or_cruise_control_disengages(self):
    for change in (
      {"canValid": False},
      {"brakeHoldActive": True},
      {"steerFaultTemporary": True},
    ):
      with self.subTest(change=change):
        state = self.ready.copy()
        for key, value in change.items():
          setattr(state, key, value)
        self.assertEqual(self.mads.update(0, state, self.ready, True, True), (False, True))
    self.ready.cruiseState.enabled = True
    self.assertEqual(self.mads.update(0, self.ready, self.ready, True, True), (False, True))

  def test_rejects_wrong_panda_config_or_longitudinal_mode(self):
    param = HyundaiSafetyFlags.STINGER_MADS.value
    cp = CarParams.new_message(carFingerprint=CAR.KIA_STINGER,
                               safetyConfigs=[{"safetyModel": CarParams.SafetyModel.hyundai, "safetyParam": param}])
    panda = SimpleNamespace(controlsAllowed=True, safetyRxChecksInvalid=False,
                            safetyModel=cp.safetyConfigs[0].safetyModel, safetyParam=param)
    self.assertTrue(uses_stinger_mads(cp))
    self.assertTrue(stinger_mads_panda_allowed(cp, [panda]))
    panda.safetyParam = 0
    self.assertFalse(stinger_mads_panda_allowed(cp, [panda]))
    cp.openpilotLongitudinalControl = True
    self.assertFalse(uses_stinger_mads(cp))
