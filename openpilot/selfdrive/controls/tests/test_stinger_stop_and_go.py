import unittest
from types import SimpleNamespace

from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.values import CAR
from opendbc.car.structs import CarControl, CarState
from openpilot.cereal import log
from openpilot.common.constants import CV
from openpilot.selfdrive.controls.lib.longcontrol import LongControl
from openpilot.selfdrive.controls.lib.stinger_stop_and_go import (MAX_LEAD_AGE_NS, MIN_GAP, STOP_GAP, scc_queue_blend,
                                                                 stinger_scc_approach_accel_cap, stinger_scc_control_lead)


def make_lead(distance, relative_speed=0.0, *, radar=True, lead_speed=0.0):
  return log.RadarState.LeadData.new_message(dRel=distance, vRel=relative_speed, vLead=lead_speed,
                                            radar=radar, present=True, radarTrackId=0)


class TestStingerStopAndGo(unittest.TestCase):
  def setUp(self):
    self.CP = CarInterface.get_params(CAR.KIA_STINGER, {0: {}, 1: {}, 2: {}}, [], True, False, docs=False)
    self.CS = CarState.new_message(canValid=True, standstill=True, gearShifter=CarState.GearShifter.drive)

  def test_control_lead_uses_fresh_raw_scc_while_radar_state_is_between_frames(self):
    point = SimpleNamespace(trackId=7, dRel=2.5, yRel=0.2, vRel=0.5)
    radar = SimpleNamespace(points=[point], errors=SimpleNamespace(canError=False, radarFault=False,
                                                                 wrongConfig=False, radarUnavailableTemporary=False))

    class Messages(dict):
      logMonoTime = {'radarTracks': 1_000_000_000}

      def all_checks(self, names):
        return names == ['radarTracks']

    sm = Messages(radarTracks=radar)
    raw_time_ns = sm.logMonoTime['radarTracks']
    lead, time_ns = stinger_scc_control_lead(sm, 0.5, raw_time_ns + MAX_LEAD_AGE_NS)
    self.assertEqual((lead.radarTrackId, lead.dRel, lead.vRel, lead.vLead, time_ns), (7, 2.5, 0.5, 1.0, raw_time_ns))
    self.assertAlmostEqual(lead.yRel, 0.2)
    self.assertIsNone(stinger_scc_control_lead(sm, 0.5, raw_time_ns + MAX_LEAD_AGE_NS + 1)[0])
    self.assertIsNone(stinger_scc_control_lead(sm, 0.5, raw_time_ns - 1)[0])
    radar.errors.radarFault = True
    self.assertIsNone(stinger_scc_control_lead(sm, 0.5, raw_time_ns)[0])
    radar.errors.radarFault = False
    radar.points = []
    self.assertIsNone(stinger_scc_control_lead(sm, 0.5, raw_time_ns)[0])

  def test_queue_distance_blend(self):
    self.assertEqual((MIN_GAP, STOP_GAP), (2.2, 2.7))
    for kph, blend in ((5, 1.0), (10, 0.5), (15, 0.0)):
      with self.subTest(kph=kph):
        self.assertAlmostEqual(scc_queue_blend(kph * CV.KPH_TO_MS, make_lead(3.0)), blend)
    self.assertEqual(scc_queue_blend(0.0, make_lead(5.0, lead_speed=5.0)), 0.0)
    self.assertEqual(scc_queue_blend(0.0, make_lead(5.0, radar=False)), 0.0)
    self.assertEqual(scc_queue_blend(0.0, make_lead(float('nan'))), 0.0)

  def test_rolling_scc_braking_increases_as_gap_closes(self):
    self.CS.standstill = False
    self.CS.vEgo = 0.6
    farther_cap = stinger_scc_approach_accel_cap(self.CS, self.CP, make_lead(STOP_GAP + 1.4, -0.6), 0)
    near_cap = stinger_scc_approach_accel_cap(self.CS, self.CP, make_lead(STOP_GAP + 0.9, -0.6), 0)
    inside_cap = stinger_scc_approach_accel_cap(self.CS, self.CP, make_lead(STOP_GAP - 0.05, -0.6), 0)
    self.assertLess(farther_cap, 0.0)
    self.assertEqual(inside_cap, self.CP.stopAccel)
    self.assertLess(inside_cap, near_cap)
    self.assertLess(near_cap, farther_cap)

  def test_approach_cap_does_not_persist_after_lead_loss(self):
    self.CS.standstill = False
    self.CS.vEgo = 0.4
    short_gap = STOP_GAP - 0.05
    lead = make_lead(short_gap, -0.4)
    self.assertEqual(stinger_scc_approach_accel_cap(self.CS, self.CP, lead, MAX_LEAD_AGE_NS), self.CP.stopAccel)
    for sample, age_ns in ((None, 0), (lead, MAX_LEAD_AGE_NS + 1), (lead, -1), (make_lead(short_gap, radar=False), 0)):
      with self.subTest(sample=sample, age_ns=age_ns):
        self.assertIsNone(stinger_scc_approach_accel_cap(self.CS, self.CP, sample, age_ns))

  def test_approach_cap_does_not_authorize_departure(self):
    for lead in (make_lead(STOP_GAP - 0.05), make_lead(STOP_GAP + 0.5, 0.4, lead_speed=0.4), None):
      with self.subTest(lead=lead):
        self.assertIsNone(stinger_scc_approach_accel_cap(self.CS, self.CP, lead, 0))

  def test_stock_controller_leaves_stopping_on_first_clear_plan(self):
    control = LongControl(self.CP)
    limits = (-3.5, 2.0)
    control.update(True, self.CS, -0.2, True, limits)
    self.assertEqual(control.long_control_state, CarControl.Actuators.LongControlState.stopping)
    cap = stinger_scc_approach_accel_cap(self.CS, self.CP, None, 0)
    self.assertGreater(control.update(True, self.CS, 0.3, False, limits, accel_cap=cap), 0.0)
    self.assertEqual(control.long_control_state, CarControl.Actuators.LongControlState.pid)

  def test_stock_stop_brake_and_cruise_standstill_keep_control_stopping(self):
    limits = (-3.5, 2.0)
    for should_stop, brake_pressed, cruise_standstill in ((True, False, False), (False, True, False), (False, False, True)):
      with self.subTest(should_stop=should_stop, brake_pressed=brake_pressed, cruise_standstill=cruise_standstill):
        control = LongControl(self.CP)
        control.update(True, self.CS, -0.2, True, limits)
        self.CS.brakePressed = brake_pressed
        self.CS.cruiseState.standstill = cruise_standstill
        self.assertLess(control.update(True, self.CS, 0.3, should_stop, limits), 0.0)
        self.assertEqual(control.long_control_state, CarControl.Actuators.LongControlState.stopping)
