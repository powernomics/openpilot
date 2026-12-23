"""Offline reference for the 2018 Kia Stinger MADS state transitions.

Inputs represent already validated vehicle and Panda messages. This module
models the steering-assist indicator state and has no vehicle I/O.
"""

from dataclasses import dataclass, replace
from enum import Enum, auto
import unittest


class DriveMode(Enum):
  OFF = auto()
  CRUISE = auto()
  LIMIT = auto()
  UNKNOWN = auto()


class LateralPermission(Enum):
  UNAVAILABLE = auto()
  DENIED = auto()
  ALLOWED = auto()


class AssistState(Enum):
  DISARMED = auto()
  WAITING = auto()
  PAUSED = auto()
  ACTIVE = auto()


@dataclass(frozen=True)
class Inputs:
  identified_stinger: bool
  mode: DriveMode
  vehicle_safe: bool
  panda_lateral: LateralPermission
  brake_pressed: bool = False
  standstill: bool = False
  driver_steering: bool = False
  driver_enable: bool = False
  driver_disable: bool = False


def next_assist_state(previous: AssistState, inputs: Inputs) -> AssistState:
  """Advance the bench state once using the latest confirmed inputs."""
  if (not inputs.identified_stinger or not inputs.vehicle_safe or inputs.driver_disable
      or inputs.mode in (DriveMode.OFF, DriveMode.UNKNOWN)
      or inputs.panda_lateral is LateralPermission.UNAVAILABLE):
    return AssistState.DISARMED

  if previous is AssistState.DISARMED and not inputs.driver_enable:
    return AssistState.DISARMED

  if inputs.brake_pressed or inputs.standstill or inputs.driver_steering:
    return AssistState.PAUSED

  if inputs.panda_lateral is LateralPermission.ALLOWED:
    return AssistState.ACTIVE

  if previous is AssistState.ACTIVE:
    return AssistState.DISARMED

  return AssistState.WAITING


class TestStingerMads(unittest.TestCase):
  def setUp(self):
    self.cruise = Inputs(True, DriveMode.CRUISE, True, LateralPermission.ALLOWED)

  def test_requires_explicit_driver_enable(self):
    self.assertIs(next_assist_state(AssistState.DISARMED, self.cruise), AssistState.DISARMED)
    requested = replace(self.cruise, driver_enable=True)
    self.assertIs(next_assist_state(AssistState.DISARMED, requested), AssistState.ACTIVE)

  def test_keeps_confirmed_limit_independent_of_adaptive_cruise(self):
    limit = replace(self.cruise, mode=DriveMode.LIMIT)
    self.assertIs(next_assist_state(AssistState.ACTIVE, limit), AssistState.ACTIVE)

  def test_unknown_mode_clears_request(self):
    unknown = replace(self.cruise, mode=DriveMode.UNKNOWN)
    cleared = next_assist_state(AssistState.ACTIVE, unknown)
    self.assertIs(cleared, AssistState.DISARMED)
    self.assertIs(next_assist_state(cleared, self.cruise), AssistState.DISARMED)

  def test_main_off_and_driver_off_disarm(self):
    for inputs in (replace(self.cruise, mode=DriveMode.OFF), replace(self.cruise, driver_disable=True)):
      with self.subTest(inputs=inputs):
        self.assertIs(next_assist_state(AssistState.ACTIVE, inputs), AssistState.DISARMED)

  def test_already_held_brake_pauses_on_enable(self):
    held = replace(self.cruise, brake_pressed=True, driver_enable=True)
    self.assertIs(next_assist_state(AssistState.DISARMED, held), AssistState.PAUSED)
    self.assertIs(next_assist_state(AssistState.PAUSED, held), AssistState.PAUSED)

  def test_brake_release_at_standstill_stays_paused(self):
    stopped = replace(self.cruise, standstill=True)
    self.assertIs(next_assist_state(AssistState.PAUSED, stopped), AssistState.PAUSED)

  def test_rolling_resume_waits_for_lateral_permission(self):
    denied = replace(self.cruise, panda_lateral=LateralPermission.DENIED)
    waiting = next_assist_state(AssistState.PAUSED, denied)
    self.assertIs(waiting, AssistState.WAITING)
    self.assertIs(next_assist_state(waiting, self.cruise), AssistState.ACTIVE)

  def test_unexpected_panda_denial_disarms_active_state(self):
    denied = replace(self.cruise, panda_lateral=LateralPermission.DENIED)
    state = next_assist_state(AssistState.ACTIVE, denied)
    self.assertIs(state, AssistState.DISARMED)
    self.assertIs(next_assist_state(state, self.cruise), AssistState.DISARMED)

  def test_incompatible_panda_stays_disarmed(self):
    missing = replace(self.cruise, panda_lateral=LateralPermission.UNAVAILABLE, driver_enable=True)
    self.assertIs(next_assist_state(AssistState.DISARMED, missing), AssistState.DISARMED)

  def test_driver_steering_takes_priority(self):
    override = replace(self.cruise, driver_steering=True)
    self.assertIs(next_assist_state(AssistState.ACTIVE, override), AssistState.PAUSED)

  def test_vehicle_fault_disarms_before_lateral_permission_is_used(self):
    unsafe = replace(self.cruise, vehicle_safe=False)
    self.assertIs(next_assist_state(AssistState.ACTIVE, unsafe), AssistState.DISARMED)

  def test_unverified_vehicle_does_not_arm(self):
    other = replace(self.cruise, identified_stinger=False, driver_enable=True)
    self.assertIs(next_assist_state(AssistState.DISARMED, other), AssistState.DISARMED)


if __name__ == "__main__":
  unittest.main(verbosity=2)
