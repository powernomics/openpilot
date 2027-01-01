import unittest
from types import SimpleNamespace
from unittest.mock import patch

from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.values import CAR, HyundaiFlags
from opendbc.car.structs import CarControl, CarState
from openpilot.cereal import log
from openpilot.common.constants import CV
from openpilot.common.realtime import DT_CTRL, DT_MDL
from openpilot.selfdrive.controls.lib.longcontrol import LongControl
from openpilot.selfdrive.controls.lib.longitudinal_planner import (STOP_DISTANCE, LeadApproach, LongitudinalPlanner, blend_approach,
                                                                  camera_obstacle_accel, stinger_approach)
from openpilot.selfdrive.controls.lib.stinger_stop_and_go import (CRAWL_STOP_DECEL, MIN_GAP, STOP_GAP, STOP_GAP_MAX, scc_queue_blend,
                                                                 stinger_stop_gap, stinger_scc_approach_brake,
                                                                 stinger_scc_control_lead, stopping_brake)
from openpilot.selfdrive.controls.radard import get_stinger_camera_leads


def make_lead(distance, relative_speed=0.0, *, radar=True, lead_speed=0.0):
  return log.RadarState.LeadData.new_message(dRel=distance, vRel=relative_speed, vLead=lead_speed,
                                            radar=radar, present=True, radarTrackId=0)


class Messages(dict):
  logMonoTime = {'carState': 1_000_000_000, 'modelV2': 1_000_000_000}

  def all_checks(self, names):
    return True


class TestStingerApproach(unittest.TestCase):
  def setUp(self):
    self.cs = CarState.new_message(vEgo=15.0, aEgo=0.0, standstill=False)
    self.lead = make_lead(115.0, -15.0)
    self.lead.modelProb = 0.95

  def request(self, previous_accel=None, track_id=0):
    previous = None
    if previous_accel is not None:
      previous = LeadApproach(track_id, 950_000_000, self.lead.dRel - self.lead.vRel * DT_MDL, 0., self.lead.vLead, self.lead.vRel, previous_accel)
    result = stinger_approach(self.cs, self.lead, 0.55, STOP_DISTANCE, DT_MDL, previous, 1_000_000_000)
    return result.accel if result else None

  def test_same_and_changed_leads_across_sensor_handoffs(self):
    for old_id, new_id in ((0, -1), (-1, 0), (-1, -1)):
      with self.subTest(old_id=old_id, new_id=new_id):
        previous = LeadApproach(None if old_id == -1 else old_id, 950_000_000, 115.75, 0., 0., -15., -1.)
        lead = make_lead(115., -15., radar=new_id != -1)
        lead.radarTrackId, lead.modelProb = new_id, 0.95
        same = stinger_approach(self.cs, lead, 0.55, STOP_DISTANCE, DT_MDL, previous, 1_000_000_000)
        self.assertAlmostEqual(same.accel, -1., delta=0.1)
        lead.dRel = 70.
        other = stinger_approach(self.cs, lead, 0.55, STOP_DISTANCE, DT_MDL, previous, 1_000_000_000)
        fresh = stinger_approach(self.cs, lead, 0.55, STOP_DISTANCE, DT_MDL, None, 1_000_000_000)
        self.assertEqual(other, fresh)
        self.assertLess(other.accel, 0.)

  def test_camera_continuity_requires_consistent_motion_and_position(self):
    previous = LeadApproach(None, 900_000_000, 116.5, -1., 0., -15., -1.)
    self.lead.radar = False
    self.assertTrue(previous.matches(self.lead, 1_000_000_000))
    self.lead.yRel = 1.
    self.assertFalse(previous.matches(self.lead, 1_000_000_000))
    self.lead.yRel = 0.
    self.lead.vLead, self.lead.vRel = 5., -10.
    self.assertFalse(previous.matches(self.lead, 1_000_000_000))

  def test_new_track_starts_with_its_own_request(self):
    first = self.request()
    self.assertLess(first, 0.0)
    self.lead.radarTrackId = 1
    self.assertEqual(self.request(-3.0), first)

  def test_closing_speed_replaces_stopped_speed_cutoff(self):
    for radar in (True, False):
      self.lead.radar = radar
      requests = []
      for speed in (0., 0.29, 0.31, 3 / 3.6, 4.9 / 3.6, 5.1 / 3.6, 14.9):
        self.lead.vLead = speed
        self.lead.vRel = speed - self.cs.vEgo
        accel = self.request(-1.5)
        requests.append(blend_approach(self.cs.vEgo, self.lead, accel, 0.0))
      self.assertEqual(requests, sorted(requests))
      self.assertLess(abs(requests[1] - requests[2]), 0.01)
      self.assertLess(requests[3], -0.9)
      self.assertAlmostEqual(requests[-1], 0.0, places=5)

  def test_farther_target_does_not_inherit_previous_braking(self):
    required, _ = stopping_brake(self.cs.vEgo, self.cs.aEgo, 0.55, self.lead.dRel, STOP_DISTANCE)
    self.assertAlmostEqual(self.request(-3.5), -required)

  def test_moving_camera_obstacle_keeps_braking_across_creep_speed_without_hold(self):
    for speed, expected in ((2.80, -1.577), (2.76, -1.554), (2.72, -1.446)):
      self.cs.vEgo = speed
      lead = make_lead(8., 0.83 - speed, radar=False, lead_speed=0.83)
      accel, hold = camera_obstacle_accel(self.cs, lead, 0.55, -2., 0.)
      self.assertFalse(hold)
      self.assertAlmostEqual(accel, expected, places=3)
    self.cs.vEgo = 0.
    self.assertIsNone(camera_obstacle_accel(self.cs, make_lead(4., 0.83, radar=False, lead_speed=0.83), 0.55, -2., 0.))
    self.assertEqual(camera_obstacle_accel(self.cs, make_lead(4., radar=False), 0.55, -2., 0.), (0., True))

  def test_distinct_camera_lead_stays_in_mpc_during_slow_approach(self):
    model = log.ModelDataV2.new_message()
    model.velocity.x = [1.5]
    lead = model.init('leadsV3', 1)[0]
    lead.x, lead.y, lead.v, lead.a, lead.prob = [8.52], [0.], [0.83], [0.], 0.95
    scc = make_lead(22., 0., lead_speed=1.5)
    _, obstacle = get_stinger_camera_leads(1.5, model, scc)
    self.assertAlmostEqual(obstacle['dRel'], 7., places=5)
    lead.v = [2.]
    self.assertIsNone(get_stinger_camera_leads(1.5, model, scc)[1])

  def test_departure_loss_and_invalid_data(self):
    for field, value in (('vRel', 1.0), ('vRel', 0.0), ('present', False), ('dRel', 0.0),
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

  def approach_messages(self):
    self.CP.openpilotLongitudinalControl = True
    self.CP.flags |= int(HyundaiFlags.CAMERA_SCC)
    self.CS.standstill = False
    self.CS.cruiseState.available = True
    self.CS.vEgo, self.CS.vCruise = 15., 70.
    planner = LongitudinalPlanner(self.CP, init_v=15.)
    model = log.ModelDataV2.new_message()
    model.init('leadsV3', 2)
    model.velocity.x = [15.]
    lead = model.leadsV3[0]
    lead.x, lead.y, lead.v, lead.a, lead.prob = [116.52], [0.], [0.], [0.], 0.95
    radar = log.RadarState.new_message(leadOne=make_lead(115., -15.), mdMonoTime=Messages.logMonoTime['modelV2'])
    controls = SimpleNamespace(longControlState=CarControl.Actuators.LongControlState.pid, forceDecel=False)
    sm = Messages(carState=self.CS, modelV2=model, radarState=radar, carControl=SimpleNamespace(longActive=True), controlsState=controls,
                  selfdriveState=SimpleNamespace(personality=log.LongitudinalPersonality.standard), vehicleParameters=SimpleNamespace(roll=0.0))
    return planner, sm

  def test_vision_start_is_independent_of_the_previous_plan(self):
    for prior in (0.2, 0., -0.01, -3.):
      with self.subTest(prior=prior):
        planner, sm = self.approach_messages()
        sm['radarState'].leadOne.radar = False
        sm['radarState'].leadOne.radarTrackId = -1
        planner.output_a_target = prior
        planner.update(sm)
        self.assertAlmostEqual(planner.stinger_approach.accel, -0.05333, places=4)

  def test_weak_vision_can_only_continue_a_corresponding_target(self):
    planner, sm = self.approach_messages()
    sm['radarState'].leadOne.radar = False
    sm['radarState'].leadOne.radarTrackId = -1
    lead = sm['modelV2'].leadsV3[0]
    lead.prob = 0.4
    planner.output_a_target = -1.
    planner.update(sm)
    self.assertIsNone(planner.stinger_approach)
    lead.prob = 0.95
    planner.update(sm)
    lead.prob = 0.4
    planner.update(sm)
    self.assertIsNotNone(planner.stinger_approach)
    # radarState still has the old range when a different object appears.
    lead.x = [71.52]
    planner.update(sm)
    self.assertIsNone(planner.stinger_approach)
    lead.prob = 0.95
    planner.update(sm)
    self.assertAlmostEqual(planner.stinger_approach.distance, 70., places=4)
    lead.prob = 0.
    planner.update(sm)
    self.assertIsNone(planner.stinger_approach)

  def test_planner_selects_stronger_braking_without_copying_it_to_the_assist(self):
    planner, sm = self.approach_messages()
    model, radar = sm['modelV2'], sm['radarState']

    with patch('openpilot.selfdrive.controls.lib.longitudinal_planner.get_accel_from_plan', return_value=0.5):
      planner.output_a_target = 0.2
      planner.update(sm)
      self.assertLess(planner.output_a_target, 0.)
      model.action.desiredAcceleration = -3.
      planner.update(sm)
      self.assertEqual(planner.output_a_target, -3.)
      model.action.desiredAcceleration = 0.
      planner.update(sm)
      self.assertGreater(planner.output_a_target, -0.2)
      self.assertLess(planner.output_a_target, 0.)
      for pedal in ('brakePressed', 'gasPressed', 'regenBraking'):
        setattr(self.CS, pedal, True)
        planner.update(sm)
        self.assertIsNone(planner.stinger_approach)
        setattr(self.CS, pedal, False)
        planner.update(sm)
        self.assertIsNotNone(planner.stinger_approach)
      radar.leadOne.present = False
      planner.update(sm)
      self.assertIsNone(planner.stinger_approach)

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
    self.assertEqual((MIN_GAP, STOP_GAP, STOP_GAP_MAX), (2.5, 3.0, 3.5))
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

  def test_response_delay_does_not_reduce_required_hard_braking(self):
    self.CS.standstill = False
    for speed, distance in ((0.8, 3.8), (2.7, 8.), (0.5, 3.5), (0.25, 3.2)):
      self.CS.vEgo, self.CS.aEgo = speed, -CRAWL_STOP_DECEL
      lead = make_lead(distance, -speed)
      required, _ = stopping_brake(self.CS.vEgo, self.CS.aEgo, 0.8, lead.dRel, STOP_GAP)
      with self.subTest(speed=speed, distance=distance):
        self.assertIsNone(stinger_stop_gap(self.CS, self.CP, lead, 0))
        self.assertAlmostEqual(stinger_scc_approach_brake(self.CS, self.CP, lead, 0), max(-required, self.CP.stopAccel))

  def test_early_braking_margin_fades_as_brakes_respond(self):
    self.CS.standstill = False
    self.CS.vEgo = 1.0
    lead = make_lead(4.8, -1.0)
    waiting = stinger_scc_approach_brake(self.CS, self.CP, lead, 0)
    self.CS.aEgo = -CRAWL_STOP_DECEL
    braking = stinger_scc_approach_brake(self.CS, self.CP, lead, 0)
    self.assertLess(waiting, braking)
    self.assertLess(braking, 0.0)

  def test_final_approach_requires_a_live_stopped_scc_lead(self):
    self.CS.standstill = False
    self.CS.vEgo = 0.25
    lead = make_lead(4.0, -0.25)
    self.assertGreater(stinger_stop_gap(self.CS, self.CP, lead, 0), STOP_GAP_MAX)
    self.assertLess(stinger_stop_gap(self.CS, self.CP, lead, 151_000_000), stinger_stop_gap(self.CS, self.CP, lead, 0))
    for sample, age in ((None, 0), (lead, -1), (make_lead(4.0, -0.25, radar=False), 0),
                        (make_lead(4.0, 0.5, lead_speed=0.75), 0), (make_lead(float('nan'), -0.25), 0),
                        (make_lead(STOP_GAP, -0.25), 0), (make_lead(STOP_GAP + 0.1, -0.25), 0)):
      self.assertIsNone(stinger_stop_gap(self.CS, self.CP, sample, age))
    self.CS.standstill = True
    self.assertIsNone(stinger_stop_gap(self.CS, self.CP, lead, 0))
    self.CS.standstill = False
    self.CS.cruiseState.standstill = True
    self.assertIsNone(stinger_stop_gap(self.CS, self.CP, lead, 0))

  def test_natural_stop_uses_predicted_gap_and_respects_other_stops(self):
    planner, sm = self.approach_messages()
    self.CS.vEgo = 0.25
    sm['modelV2'].leadsV3[0].prob = 0.0
    sm['radarState'].leadOne = make_lead(3.9, -0.25)
    planner.a_cruise = 0.5
    with patch('openpilot.selfdrive.controls.lib.longitudinal_planner.get_accel_from_plan', return_value=-0.1):
      planner.update(sm)
      self.assertFalse(planner.output_should_stop)
      sm['radarState'].leadOne.dRel = 3.7
      planner.update(sm)
      self.assertTrue(planner.output_should_stop)
      self.assertTrue(planner.soft_stop)
      sm['controlsState'].longControlState = CarControl.Actuators.LongControlState.stopping
      planner.update(sm)
      self.assertTrue(planner.soft_stop)
      sm['modelV2'].action.shouldStop = True
      planner.update(sm)
      self.assertTrue(planner.output_should_stop)
      self.assertFalse(planner.soft_stop)
      sm['modelV2'].action.shouldStop = False
      sm['radarState'].leadTwo = make_lead(3.4, -0.25)
      planner.update(sm)
      self.assertFalse(planner.soft_stop)
      sm['radarState'].leadTwo.present = False
      sm['controlsState'].longControlState = CarControl.Actuators.LongControlState.pid
      sm['radarState'].leadOne.dRel = 3.2
      planner.update(sm)
      self.assertTrue(planner.output_should_stop)
      self.assertFalse(planner.soft_stop)

  def test_soft_stop_only_changes_buildup_and_keeps_live_braking(self):
    control = LongControl(self.CP)
    self.CS.standstill = False
    limits = (-3.5, 2.0)
    self.assertAlmostEqual(control.update(True, self.CS, -0.1, True, limits, soft_stop=True), -0.25 * DT_CTRL)
    self.assertEqual(control.update(True, self.CS, -1.5, True, limits, brake_request=-1.5, soft_stop=True), -1.5)
    self.CS.standstill = True
    self.assertAlmostEqual(control.update(True, self.CS, -0.1, True, limits), -1.5 - DT_CTRL)
    self.assertGreater(control.update(True, self.CS, 0.3, False, limits), 0.0)

  def test_final_approach_respects_other_stops(self):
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

  def test_creep_does_not_brake_for_a_moving_lead_pulling_away(self):
    self.CS.standstill = False
    for speed, relative_speed, distance in ((2., 1., 5.), (1., 0.5, 4.), (1., 0., 4.)):
      self.CS.vEgo = speed
      lead = make_lead(distance, relative_speed, lead_speed=speed + relative_speed)
      self.assertIsNone(stinger_scc_approach_brake(self.CS, self.CP, lead, 0))
      lead.dRel = STOP_GAP
      self.assertEqual(stinger_scc_approach_brake(self.CS, self.CP, lead, 0), self.CP.stopAccel)

  def test_creep_preserves_stationary_gap_correction_at_speed_resolution(self):
    self.CS.standstill = False
    self.CS.vEgo = 0.04
    lead = make_lead(STOP_GAP + 0.1, 0., lead_speed=0.04)
    self.assertLess(stinger_scc_approach_brake(self.CS, self.CP, lead, 0), 0.)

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
