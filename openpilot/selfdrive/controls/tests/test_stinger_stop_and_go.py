import unittest
from types import SimpleNamespace
from unittest.mock import patch

from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.values import CAR, HyundaiFlags
from opendbc.car.structs import CarControl, CarState
from openpilot.cereal import log
from openpilot.common.constants import CV
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.car.stinger_scc import DecelSetting
from openpilot.selfdrive.controls.lib.longcontrol import LongControl
from openpilot.selfdrive.controls.lib.longitudinal_planner import (SCHOOL_ZONE, SPEED_BUMP, STOP_DISTANCE, LongitudinalPlanner,
                                                                  get_cruise_accel, stinger_stopped_lead_accel)
from openpilot.selfdrive.controls.lib.stinger_stop_and_go import (CRAWL_STOP_DECEL, MIN_GAP, STOP_GAP, scc_queue_blend,
                                                                 stinger_rolling_brake, stinger_scc_approach_brake,
                                                                 stinger_scc_control_lead, stopping_brake)


def make_lead(distance, relative_speed=0.0, *, radar=True, lead_speed=0.0):
  return log.RadarState.LeadData.new_message(dRel=distance, vRel=relative_speed, vLead=lead_speed,
                                            radar=radar, present=True, radarTrackId=0)


class TestStingerRoadWarnings(unittest.TestCase):
  def test_smooth_approach_by_estimated_distance(self):
    # Flat road, synthetic 0.5 s actuator delay. The warning alone cannot demand
    # stronger braking when there is too little distance to reach the target.
    for zone, expected in ((SCHOOL_ZONE, (30, 30, 30, 30, 45.3)), (SPEED_BUMP, (25, 25, 25, 26, 46.5))):
      target = zone.target_kph * CV.KPH_TO_MS
      for entry, speed_at_distance in zip((40, 50, 60, 70, 80), expected, strict=True):
        v, travel, a = entry * CV.KPH_TO_MS, 0.0, 0.0
        delay = [0.0] * round(0.5 / DT_MDL)
        for _ in range(round(30 / DT_MDL)):
          previous = a
          decel, jerk = zone.limits(entry * CV.KPH_TO_MS, 0.5, v, target, travel)
          a = get_cruise_accel(target, v, previous, previous, DT_MDL, -decel, brake_jerk=jerk)
          self.assertGreaterEqual(a, -zone.max_decel)
          self.assertLessEqual(abs(a - previous), 1.6 * DT_MDL + 1e-6)
          delay.append(a)
          next_v = v + delay.pop(0) * DT_MDL
          next_travel = travel + (v + next_v) * DT_MDL / 2
          if travel < zone.initial_distance <= next_travel:
            self.assertAlmostEqual(next_v * CV.MS_TO_KPH, speed_at_distance, delta=0.5)
          travel, v = next_travel, next_v
        self.assertGreater(travel, zone.initial_distance)
        self.assertAlmostEqual(v * CV.MS_TO_KPH, zone.target_kph, delta=0.1)

  def test_warning_uses_remaining_distance_and_holds_target(self):
    for zone in (SPEED_BUMP, SCHOOL_ZONE):
      target = zone.target_kph * CV.KPH_TO_MS
      v = 40 * CV.KPH_TO_MS
      def decel(speed, travel):
        return zone.limits(v, 0.5, speed, target, travel)[0]

      self.assertLess(decel(v, 0), decel(v, 50))
      self.assertEqual(decel(v, 200), zone.base_decel)
      self.assertEqual(decel(target, 200), 0.0)
      self.assertEqual(decel(target - 1, 200), 0.0)

  def test_entry_speed_ramp_and_ceiling(self):
    for zone in (SPEED_BUMP, SCHOOL_ZONE):
      def limits(kph):
        return zone.limits(kph * CV.KPH_TO_MS, 0.5, 25.0, zone.target_kph * CV.KPH_TO_MS, 200)

      self.assertEqual(limits(35), limits(50))
      self.assertAlmostEqual(limits(50)[0], zone.base_decel)
      self.assertAlmostEqual(limits(60)[0], (zone.base_decel + zone.max_decel) / 2)
      self.assertAlmostEqual(limits(70)[0], zone.max_decel)
      self.assertAlmostEqual(limits(70)[1], zone.max_jerk)
      self.assertEqual(limits(70), limits(150))

  def test_cruise_and_braking_priorities(self):
    class Messages(dict):
      logMonoTime = {'carState': 1_000_000_000, 'modelV2': 1_000_000_000}

      def all_checks(self, names):
        return True

    cp = CarInterface.get_params(CAR.KIA_STINGER, {0: {}, 1: {}, 2: {}}, [], True, False, docs=False)
    cp.flags |= int(HyundaiFlags.CAMERA_SCC)
    cs = CarState.new_message(canValid=True, vEgo=12, vEgoCluster=12, vCruise=80, gearShifter='drive')
    cs.cruiseState.available = cs.cruiseState.navSpeedBump = True
    model = log.ModelDataV2.new_message()
    model.init("leadsV3", 2)
    controls = SimpleNamespace(longControlState=CarControl.Actuators.LongControlState.pid, forceDecel=False)
    sm = Messages(carState=cs, modelV2=model, radarState=log.RadarState.new_message(), controlsState=controls,
                  carControl=SimpleNamespace(longActive=True), vehicleParameters=SimpleNamespace(roll=0.0),
                  selfdriveState=SimpleNamespace(personality=log.LongitudinalPersonality.standard))

    def plan(bump=True, camera=False, school=False):
      planner = LongitudinalPlanner(cp, init_v=cs.vEgo)
      settings = {DecelSetting.CAMERA: camera, DecelSetting.SPEED_BUMP: bump, DecelSetting.SCHOOL_ZONE: school}
      with patch.object(DecelSetting, 'enabled', lambda setting, params: settings[setting]):
        planner.update(sm)
      return planner

    notice = log.LongitudinalPlan.StingerDecelNotice
    self.assertGreater(plan(False).a_cruise, 0.0)
    self.assertEqual(plan(False).stinger_decel_notice, notice.none)
    self.assertLess(plan().a_cruise, 0.0)
    self.assertEqual(plan().stinger_decel_notice, notice.speedBump)
    planner = plan()
    for _ in range(30):
      planner.update(sm)
    self.assertLess(planner.a_cruise, -0.5)
    cs.cruiseState.navWarningPedalOverride = True
    planner.update(sm)
    self.assertEqual(planner.stinger_decel_notice, notice.none)
    self.assertEqual(planner.a_cruise, 0.0)
    self.assertEqual(plan().a_cruise, plan(False).a_cruise)
    cs.cruiseState.hdaCameraLimitKph = 30
    self.assertLess(plan(camera=True).a_cruise, 0.0)
    model.action.desiredAcceleration = -2.5
    self.assertLessEqual(plan().output_a_target, -2.5)
    model.action.desiredAcceleration = 0.0
    cs.cruiseState.navWarningPedalOverride = False
    cs.cruiseState.hdaCameraLimitKph = 60
    planner = plan(camera=True)
    self.assertLess(planner.a_cruise, 0.0)
    self.assertEqual((planner.stinger_target.camera_limit, cs.vCruise), (60, 80))
    model.action.desiredAcceleration = -2.5
    self.assertLessEqual(plan().output_a_target, -2.5)
    self.assertEqual(plan().stinger_decel_notice, notice.none)
    cs.gasPressed = True
    self.assertGreater(plan().a_cruise, 0.0)
    self.assertEqual(plan().stinger_decel_notice, notice.none)
    cs.gasPressed = False
    cs.cruiseState.navSpeedBump = False
    self.assertGreater(plan().a_cruise, 0.0)
    cs.cruiseState.navSchoolZone = True
    self.assertGreater(plan().a_cruise, 0.0)
    planner = plan(bump=False, school=True)
    self.assertLess(planner.a_cruise, 0.0)
    self.assertLessEqual(planner.output_a_target, -2.5)
    self.assertEqual(planner.stinger_decel_notice, notice.none)
    model.action.desiredAcceleration = 1.0
    planner = plan(school=True)
    self.assertEqual(planner.stinger_decel_notice, notice.schoolZone)
    cs.vEgo = cs.vEgoCluster = 30 * CV.KPH_TO_MS
    planner.update(sm)
    self.assertEqual(planner.stinger_decel_notice, notice.schoolZone)
    self.assertEqual(plan(school=True).stinger_decel_notice, notice.none)
    cs.cruiseState.navWarningPedalOverride = True
    planner.update(sm)
    self.assertEqual(planner.stinger_decel_notice, notice.none)
    cs.cruiseState.navWarningPedalOverride = False
    self.assertAlmostEqual(plan(school=True).a_cruise, 0.0, places=5)
    cs.cruiseState.navSchoolZone = False
    cs.cruiseState.navSpeedBump = True
    self.assertGreater(plan(bump=False, school=True).a_cruise, 0.0)
    self.assertLess(plan().a_cruise, 0.0)
    cs.vCruise = 10
    cs.vEgo = cs.vEgoCluster = 4
    self.assertEqual(plan().a_cruise, plan(False).a_cruise)


class TestStingerStoppedLead(unittest.TestCase):
  def setUp(self):
    self.cs = CarState.new_message(vEgo=15.0, aEgo=0.0, standstill=False)
    self.lead = make_lead(115.0, -15.0)

  def request(self, previous_accel, previous_gap=115.75):
    return stinger_stopped_lead_accel(self.cs, self.lead, previous_accel, 0.55, STOP_DISTANCE, DT_MDL, previous_gap)

  def test_braking_continues_across_camera_to_scc(self):
    self.lead.radar = False
    self.assertIsNone(self.request(0.2))
    camera = self.request(-1.5)
    self.assertLess(camera, 0.0)
    self.lead.radar = True
    self.lead.dRel -= self.cs.vEgo * DT_MDL
    measured = self.request(camera, 115.0)
    self.assertLess(measured, 0.0)
    self.assertLess(abs(measured - camera), 0.1)

  def test_first_scc_sample_can_interrupt_acceleration(self):
    for previous in (0.0, 0.21, 1.0):
      with self.subTest(previous=previous):
        self.assertLess(self.request(previous, None), 0.0)

  def test_farther_target_does_not_inherit_previous_braking(self):
    required, _ = stopping_brake(self.cs.vEgo, self.cs.aEgo, 0.55, self.lead.dRel, STOP_DISTANCE)
    self.assertAlmostEqual(self.request(-3.5, 25.0), -required)

  def test_departure_loss_and_invalid_data(self):
    for field, value in (('vLead', 1.0), ('vRel', 0.0), ('present', False), ('dRel', 0.0),
                         ('dRel', float('nan')), ('vLead', float('inf')), ('yRel', float('nan'))):
      with self.subTest(field=field):
        self.lead = make_lead(115.0, -15.0)
        setattr(self.lead, field, value)
        self.assertIsNone(self.request(-1.5))

  def test_camera_outside_path_and_low_speed_use_existing_control(self):
    self.lead.radar = False
    self.lead.yRel = 2.5
    self.assertIsNone(self.request(-1.0))
    self.lead = make_lead(6.0, -2.0)
    self.cs.vEgo = 2.0
    self.assertIsNone(self.request(-1.0))
    self.cs.standstill = True
    self.cs.vEgo = 0.0
    self.assertIsNone(self.request(-1.0))


class TestStingerStopAndGo(unittest.TestCase):
  def setUp(self):
    self.CP = CarInterface.get_params(CAR.KIA_STINGER, {0: {}, 1: {}, 2: {}}, [], True, False, docs=False)
    self.CS = CarState.new_message(canValid=True, standstill=True, gearShifter=CarState.GearShifter.drive)

  def test_control_lead_uses_radar_tracks_validity(self):
    point = SimpleNamespace(trackId=7, dRel=2.5, yRel=0.2, vRel=0.5)
    radar = SimpleNamespace(points=[point], errors=SimpleNamespace(canError=False, radarFault=False,
                                                                 wrongConfig=False, radarUnavailableTemporary=False))

    class Messages(dict):
      logMonoTime = {'radarTracks': 1_000_000_000}
      valid = True

      def all_checks(self, names):
        return self.valid and names == ['radarTracks']

    sm = Messages(radarTracks=radar)
    raw_time_ns = sm.logMonoTime['radarTracks']
    lead, time_ns = stinger_scc_control_lead(sm, 0.5)
    self.assertEqual((lead.radarTrackId, lead.dRel, lead.vRel, lead.vLead, time_ns), (7, 2.5, 0.5, 1.0, raw_time_ns))
    self.assertAlmostEqual(lead.yRel, 0.2)
    sm.valid = False
    self.assertIsNone(stinger_scc_control_lead(sm, 0.5)[0])
    sm.valid = True
    sm.logMonoTime['radarTracks'] = 0
    self.assertIsNone(stinger_scc_control_lead(sm, 0.5)[0])
    sm.logMonoTime['radarTracks'] = raw_time_ns
    radar.errors.radarFault = True
    self.assertIsNone(stinger_scc_control_lead(sm, 0.5)[0])
    radar.errors.radarFault = False
    radar.points = []
    self.assertIsNone(stinger_scc_control_lead(sm, 0.5)[0])

  def test_queue_distance_blend(self):
    self.assertEqual((MIN_GAP, STOP_GAP), (2.5, 3.0))
    for kph, blend in ((5, 1.0), (10, 0.5), (15, 0.0)):
      with self.subTest(kph=kph):
        self.assertAlmostEqual(scc_queue_blend(kph * CV.KPH_TO_MS, make_lead(3.0)), blend)
    self.assertEqual(scc_queue_blend(0.0, make_lead(5.0, lead_speed=5.0)), 0.0)
    self.assertEqual(scc_queue_blend(0.0, make_lead(5.0, radar=False)), 0.0)
    self.assertEqual(scc_queue_blend(0.0, make_lead(float('nan'))), 0.0)

  def test_rolling_scc_braking_increases_as_gap_closes(self):
    self.CS.standstill = False
    self.CS.vEgo = 0.6
    farther_brake = stinger_scc_approach_brake(self.CS, self.CP, make_lead(STOP_GAP + 1.4, -0.6), 0)
    near_brake = stinger_scc_approach_brake(self.CS, self.CP, make_lead(STOP_GAP + 0.9, -0.6), 0)
    inside_brake = stinger_scc_approach_brake(self.CS, self.CP, make_lead(STOP_GAP - 0.05, -0.6), 0)
    self.assertLess(farther_brake, 0.0)
    self.assertEqual(inside_brake, self.CP.stopAccel)
    self.assertLess(inside_brake, near_brake)
    self.assertLess(near_brake, farther_brake)

  def test_final_approach_requires_a_live_stopped_scc_lead(self):
    self.CS.standstill = False
    self.CS.vEgo = 0.25
    lead = make_lead(4.0, -0.25)
    self.assertLess(stinger_rolling_brake(self.CS, self.CP, lead, 0), CRAWL_STOP_DECEL)
    self.assertGreater(stinger_rolling_brake(self.CS, self.CP, lead, 151_000_000),
                       stinger_rolling_brake(self.CS, self.CP, lead, 0))
    for sample, age in ((None, 0), (lead, -1), (make_lead(4.0, -0.25, radar=False), 0),
                        (make_lead(4.0, 0.5, lead_speed=0.75), 0), (make_lead(float('nan'), -0.25), 0),
                        (make_lead(STOP_GAP, -0.25), 0), (make_lead(STOP_GAP + 0.1, -0.25), 0)):
      self.assertIsNone(stinger_rolling_brake(self.CS, self.CP, sample, age))
    self.CS.standstill = True
    self.assertIsNone(stinger_rolling_brake(self.CS, self.CP, lead, 0))
    self.CS.standstill = False
    self.CS.cruiseState.standstill = True
    self.assertIsNone(stinger_rolling_brake(self.CS, self.CP, lead, 0))

  def test_final_approach_respects_other_stops(self):
    class Messages(dict):
      logMonoTime = {'carState': 1_000_000_000, 'modelV2': 1_000_000_000}

      def all_checks(self, names):
        return True

    self.CP.openpilotLongitudinalControl = True
    self.CP.flags |= int(HyundaiFlags.CAMERA_SCC)
    self.CS.standstill = False
    self.CS.cruiseState.available = True
    self.CS.vEgo = 0.25
    self.CS.vCruise = 40.0
    model = log.ModelDataV2.new_message()
    radar = log.RadarState.new_message(leadOne=make_lead(4.0, -0.25), mdMonoTime=Messages.logMonoTime['modelV2'])
    controls = SimpleNamespace(longControlState=CarControl.Actuators.LongControlState.pid, forceDecel=False)
    sm = Messages(carState=self.CS, modelV2=model, radarState=radar, carControl=SimpleNamespace(longActive=True), controlsState=controls,
                  selfdriveState=SimpleNamespace(personality=log.LongitudinalPersonality.standard), vehicleParameters=SimpleNamespace(roll=0.0))

    def plan(cruise_accel=0.5):
      planner = LongitudinalPlanner(self.CP, init_v=self.CS.vEgo, init_a=-0.05)
      planner.a_cruise = cruise_accel
      planner.update(sm)
      return planner

    # Vary the timestamp and fault status with zero model acceleration.
    radar.mdMonoTime -= 151_000_000
    self.assertFalse(plan().output_should_stop)
    radar.radarErrors.radarFault = True
    self.assertTrue(plan().output_should_stop)
    radar.radarErrors.radarFault = False
    radar.mdMonoTime = sm.logMonoTime['modelV2']
    model.action.desiredAcceleration = 1.0
    self.assertFalse(plan().output_should_stop)
    # The dev2 rolling flag alone must not clamp a positive MPC output to zero.
    with patch('openpilot.selfdrive.controls.lib.longitudinal_planner.get_accel_from_plan', return_value=0.2):
      self.assertGreater(plan().output_a_target, 0.0)
    # The cruise controller can request a separate stop even with a clear model.
    self.assertTrue(plan(cruise_accel=-0.05).output_should_stop)
    model.action.shouldStop = True
    self.assertTrue(plan().output_should_stop)
    model.action.shouldStop = False
    radar.leadTwo = make_lead(2.0, -0.25)
    self.assertTrue(plan().output_should_stop)
    radar.leadTwo.present = False
    self.CS.brakePressed = True
    self.assertTrue(plan().output_should_stop)
    self.CS.brakePressed = False
    radar.leadOne.dRel = STOP_GAP
    self.assertTrue(plan().output_should_stop)

  def test_opening_lead_has_no_creep_acceleration_cap(self):
    self.CS.standstill = False
    self.CS.vEgo = 0.4
    lead = make_lead(5.0, relative_speed=0.6, lead_speed=1.0)
    for bars in (1, 2, 3, 4):
      self.CS.cruiseState.leadDistanceBars = bars
      self.assertIsNone(stinger_scc_approach_brake(self.CS, self.CP, lead, 0))

  def test_approach_brake_does_not_persist_after_lead_loss(self):
    self.CS.standstill = False
    self.CS.vEgo = 0.4
    short_gap = STOP_GAP - 0.05
    lead = make_lead(short_gap, -0.4)
    self.assertEqual(stinger_scc_approach_brake(self.CS, self.CP, lead, 151_000_000), self.CP.stopAccel)
    for sample, age_ns in ((None, 0), (lead, -1), (make_lead(short_gap, radar=False), 0)):
      with self.subTest(sample=sample, age_ns=age_ns):
        self.assertIsNone(stinger_scc_approach_brake(self.CS, self.CP, sample, age_ns))

  def test_approach_brake_does_not_authorize_departure(self):
    for lead in (make_lead(STOP_GAP - 0.05), make_lead(STOP_GAP + 0.5, 0.4, lead_speed=0.4), None):
      with self.subTest(lead=lead):
        self.assertIsNone(stinger_scc_approach_brake(self.CS, self.CP, lead, 0))

  def test_stock_controller_leaves_stopping_on_first_clear_plan(self):
    control = LongControl(self.CP)
    limits = (-3.5, 2.0)
    control.update(True, self.CS, -0.2, True, limits)
    self.assertEqual(control.long_control_state, CarControl.Actuators.LongControlState.stopping)
    brake = stinger_scc_approach_brake(self.CS, self.CP, None, 0)
    self.assertGreater(control.update(True, self.CS, 0.3, False, limits, brake_request=brake), 0.0)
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
