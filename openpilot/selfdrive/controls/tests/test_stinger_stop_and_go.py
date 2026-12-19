import unittest
from collections import deque

from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.values import CAR
from opendbc.car.structs import CarState
from openpilot.cereal import log
from openpilot.common.realtime import DT_CTRL, DT_MDL
from openpilot.selfdrive.controls.lib.longcontrol import LongControl
from openpilot.selfdrive.controls.lib.stinger_stop_and_go import MAX_CREEP_ACCEL, MIN_GAP, StingerStopAndGo


def make_lead(distance, relative_speed=0.0, radar=True):
  return log.RadarState.LeadData.new_message(dRel=distance, vRel=relative_speed, radar=radar, present=True)


class TestStingerStopAndGo(unittest.TestCase):
  def setUp(self):
    self.CP = CarInterface.get_params(CAR.KIA_STINGER, {0: {}, 1: {}, 2: {}}, [], True, False, docs=False)
    self.guard = StingerStopAndGo(self.CP, prefer_scc=True)
    self.CS = CarState.new_message(canValid=True, standstill=True, gearShifter=CarState.GearShifter.drive)
    self.now_ns = 1_000_000_000

  def step(self, lead, *, active=True, age_ns=0):
    self.now_ns += round(DT_MDL * 1e9)
    return self.guard.update(self.CS, active, lead, self.now_ns - age_ns, self.now_ns)

  def test_slight_departure_cannot_release_a_close_stop(self):
    self.assertEqual(self.step(make_lead(2.1)), (0.0, True))
    for _ in range(8):
      self.assertEqual(self.step(make_lead(2.7, 0.1)), (0.0, True))
      self.assertEqual(self.step(make_lead(4.0, 0.6, radar=False)), (0.0, True))

    for _ in range(5):
      self.assertEqual(self.step(make_lead(2.9, 0.6)), (0.0, True))
    self.assertEqual(self.step(make_lead(3.1, 0.6)), (MAX_CREEP_ACCEL, False))

  def test_close_stop_survives_missing_and_stale_lead_data(self):
    self.assertEqual(self.step(make_lead(1.5)), (0.0, True))
    for _ in range(20):
      self.assertEqual(self.step(None), (0.0, True))
      self.assertEqual(self.step(make_lead(3.0, 0.6), age_ns=500_000_000), (0.0, True))
    self.assertEqual(self.step(None, active=False), (None, False))
    self.assertEqual(self.step(None), (None, False))

  def test_launch_uses_measured_opening_speed_and_has_an_acceleration_limit(self):
    self.assertEqual(self.step(make_lead(5.5, 0.1)), (0.0, True))
    self.assertEqual(self.step(make_lead(5.5, 0.25)), (0.25, False))
    self.assertEqual(self.step(make_lead(5.5, 1.5)), (MAX_CREEP_ACCEL, False))
    self.assertEqual(self.step(None), (0.0, True))
    self.assertEqual(self.step(make_lead(12.0, 1.5, radar=False)), (0.0, True))
    self.assertEqual(self.step(make_lead(12.0, 1.5)), (None, False))

  def test_vision_only_can_use_a_valid_vision_lead(self):
    self.guard = StingerStopAndGo(self.CP, prefer_scc=False)
    self.assertEqual(self.step(make_lead(4.2, 0.4, radar=False))[1], False)
    self.assertAlmostEqual(self.step(make_lead(4.2, 0.4, radar=False))[0], 0.4)

  def test_guard_does_not_apply_during_manual_override_or_at_road_speed(self):
    lead = make_lead(1.9)
    self.assertEqual(self.step(lead, active=False), (None, False))
    self.CS.gasPressed = True
    self.assertEqual(self.step(lead), (None, False))
    self.CS.gasPressed = False
    self.CS.vEgo = 5.0
    self.assertEqual(self.step(lead), (None, False))

  def test_braking_starts_before_the_minimum_gap(self):
    self.CS.standstill = False
    self.CS.vEgo = 1.8
    limit, stop = self.step(make_lead(4.2, -1.8))
    self.assertLess(limit, -1.0)
    self.assertFalse(stop)

  def test_two_short_departures_with_delayed_brakes(self):
    control = LongControl(self.CP)
    delayed_commands = deque([0.0] * round(self.CP.longitudinalActuatorDelay / DT_CTRL))
    speed, accel, lead_position, position = 0.0, 0.0, 2.2, 0.0
    closest_gap = lead_position
    max_accel = 0.0
    frames_per_lead = round(DT_MDL / DT_CTRL)
    lead = make_lead(lead_position)
    lead_time = self.now_ns

    for frame in range(round(5.0 / DT_CTRL)):
      t = frame * DT_CTRL
      lead_speed = 0.35 if 0.35 <= t < 0.8 else 0.55 if 1.3 <= t < 4.0 else 0.0
      self.now_ns += round(DT_CTRL * 1e9)
      if frame % frames_per_lead == 0:
        lead = make_lead(round(lead_position - position, 1), lead_speed - speed)
        lead_time = self.now_ns
      self.CS.vEgo, self.CS.aEgo, self.CS.standstill = speed, accel, speed < 0.07
      cap, hold = self.guard.update(self.CS, True, lead, lead_time, self.now_ns)

      # Stress the guard with a planner that keeps requesting acceleration.
      target = 1.8 if cap is None else min(1.8, cap)
      accel_limit = 2.0 if cap is None else max(-3.5, min(2.0, cap))
      command = float(control.update(True, self.CS, target, hold, (-3.5, accel_limit)))
      max_accel = max(max_accel, command)

      delayed_commands.append(command)
      desired_accel = delayed_commands.popleft()
      accel += max(-5.0 * DT_CTRL, min(3.0 * DT_CTRL, desired_accel - accel))
      next_speed = max(0.0, speed + accel * DT_CTRL)
      position += (speed + next_speed) * 0.5 * DT_CTRL
      lead_position += lead_speed * DT_CTRL
      speed = next_speed
      closest_gap = min(closest_gap, lead_position - position)

    self.assertGreater(position, 0.0)
    self.assertLessEqual(max_accel, MAX_CREEP_ACCEL)
    self.assertGreaterEqual(closest_gap, MIN_GAP)
