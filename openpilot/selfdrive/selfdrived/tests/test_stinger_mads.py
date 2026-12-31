import unittest
from types import SimpleNamespace

from opendbc.car.hyundai.values import CAR
from opendbc.car.structs import car
from openpilot.cereal import log
from openpilot.selfdrive.car.car_events import CarEvents
from openpilot.selfdrive.selfdrived.events import Events
from openpilot.selfdrive.selfdrived.state import StateMachine
from openpilot.sunnypilot.mads.events import EventsSP, EventNameSP
from openpilot.sunnypilot.mads.mads import ModularAssistiveDrivingSystem, State


class TestStingerMads(unittest.TestCase):
  def start(self, longitudinal=False, brake_mode=0):
    params = SimpleNamespace(get_bool=lambda key: key in ("Mads", "MadsUnifiedEngagementMode"),
                             get=lambda key, return_default: brake_mode)
    cp = car.CarParams.new_message(brand="hyundai", carFingerprint=CAR.KIA_STINGER, pcmCruise=not longitudinal,
                                   openpilotLongitudinalControl=longitudinal)
    self.car_events = CarEvents(cp)
    self.sd = SimpleNamespace(CP=cp, CS_prev=car.CarState.new_message(), params=params, initialized=True, enabled=False,
                              events=Events(), events_sp=EventsSP(), state_machine=StateMachine(), sm={"pandaStates": []})
    self.mads = ModularAssistiveDrivingSystem(self.sd)

  def step(self, mode, gear="drive", **kwargs):
    sd = self.sd
    cs = car.CarState.new_message(gearShifter=gear, standstill=True, **kwargs)
    cs.cruiseState.available = sd.CP.openpilotLongitudinalControl or mode == "cruise"
    cs.cruiseState.madsAvailable = mode != "off"
    original = cs.cruiseState.to_dict()
    sd.events.clear()
    sd.events.add_from_msg(self.car_events.update(cs, sd.CS_prev, car.CarControl.new_message()).to_msg())
    if cs.brakePressed and not sd.CS_prev.brakePressed:
      sd.events.add(log.OnroadEvent.EventName.pedalPressed)
    sd.enabled, _ = sd.state_machine.update(sd.events)
    sd.events_sp.clear()
    self.mads.update(cs.as_reader())
    self.assertFalse(sd.enabled)
    self.assertEqual(cs.cruiseState.to_dict(), original)
    sd.CS_prev = cs.as_reader()
    return self.mads.state_machine.state

  def test_factory_modes_and_park(self):
    for longitudinal in (False, True):
      self.start(longitudinal)
      for mode, gear, expected in (("off", "drive", State.disabled), ("cruise", "drive", State.enabled),
                                   ("limit", "drive", State.enabled), ("limit", "park", State.paused),
                                   ("limit", "drive", State.enabled), ("limit", "park", State.paused),
                                   ("off", "park", State.disabled)):
        with self.subTest(longitudinal=longitudinal, mode=mode, gear=gear):
          self.assertEqual(self.step(mode, gear), expected)
          self.assertEqual(self.mads.active, expected == State.enabled)

  def test_off_with_park_and_parking_brake(self):
    self.start()
    self.assertEqual(self.step("limit"), State.enabled)
    self.assertEqual(self.step("off", "park", parkingBrake=True), State.disabled)
    self.assertFalse(self.sd.events_sp.has(EventNameSP.silentLkasDisable))

  def test_pause_once_for_multiple_reasons(self):
    self.start()
    self.step("cruise")
    self.assertEqual(self.step("cruise", "park", parkingBrake=True), State.paused)
    self.assertEqual(self.sd.events_sp.names.count(EventNameSP.silentLkasDisable), 1)
    self.step("cruise", "park", parkingBrake=True)
    self.assertFalse(self.sd.events_sp.has(EventNameSP.silentLkasDisable))

  def test_brake_disengage_during_cruise_request(self):
    self.start(brake_mode=2)
    self.assertEqual(self.step("cruise", brakePressed=True), State.disabled)
    self.assertTrue(self.sd.events_sp.has(EventNameSP.pedalPressedAlertOnly))
    self.assertFalse(self.sd.events_sp.has(EventNameSP.lkasEnable))
