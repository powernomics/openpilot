import unittest
from collections import deque
from types import SimpleNamespace

from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.values import CAR
from opendbc.car.structs import CarState
from openpilot.cereal import log
from openpilot.common.constants import CV
from openpilot.common.realtime import DT_CTRL, DT_MDL
from openpilot.selfdrive.controls.lib.longcontrol import LongControl
from openpilot.selfdrive.controls.lib.stinger_stop_and_go import (CRAWL_STOP_DECEL, GAP_CORRECTION_SPEED, MAX_CREEP_ACCEL, MIN_GAP,
                                                                 StingerStopAndGo, scc_queue_blend, stinger_scc_control_lead,
                                                                 stinger_scc_confirmed_restart)


def make_lead(distance, relative_speed=0.0, radar=True, track_id=0, lead_speed=0.0, lateral=0.0):
  return log.RadarState.LeadData.new_message(dRel=distance, yRel=lateral, vRel=relative_speed, vLead=lead_speed,
                                            radar=radar, present=True, radarTrackId=track_id)


def make_action(acceleration, stop=False):
  return log.ModelDataV2.Action.new_message(desiredAcceleration=acceleration, shouldStop=stop)


class TestStingerStopAndGo(unittest.TestCase):
  def setUp(self):
    self.CP = CarInterface.get_params(CAR.KIA_STINGER, {0: {}, 1: {}, 2: {}}, [], True, False, docs=False)
    self.guard = StingerStopAndGo(self.CP, prefer_scc=True)
    self.CS = CarState.new_message(canValid=True, standstill=True, gearShifter=CarState.GearShifter.drive)
    self.now_ns = 1_000_000_000

  def step(self, lead, *, active=True, age_ns=0, action=None, model_age_ns=0, resume=False, plan_permits_restart=True,
           model_creep_ok=False):
    self.now_ns += round(DT_MDL * 1e9)
    return self.guard.update(self.CS, active, lead, self.now_ns - age_ns, self.now_ns,
                             model_action=action, model_time_ns=self.now_ns - model_age_ns,
                             resume_requested=resume, plan_permits_restart=plan_permits_restart, model_creep_ok=model_creep_ok)

  def test_small_range_steps_cannot_release_a_close_stop(self):
    self.assertEqual(self.step(make_lead(2.1)), (0.0, True))
    for frame in range(1, 25):
      distance = round(2.1 + frame * DT_MDL * 0.2, 1)
      self.assertEqual(self.step(make_lead(distance, 0.2)), (0.0, True))
    self.assertEqual(self.step(make_lead(4.0, 0.6, radar=False)), (0.0, True))

  def test_scc_departure_releases_after_a_short_measured_travel(self):
    for speed in (0.1, 0.5):
      with self.subTest(speed=speed):
        self.guard.reset()
        self.assertEqual(self.step(make_lead(2.1)), (0.0, True))
        for frame in range(1, 81):
          distance = round(2.1 + frame * DT_MDL * speed, 1)
          cap, stop = self.step(make_lead(distance, speed))
          if not stop:
            break
        self.assertFalse(stop)
        self.assertAlmostEqual(distance, 2.4, delta=0.11)
        self.assertGreater(cap, 0.0)
        self.assertLessEqual(cap, MAX_CREEP_ACCEL)

  def test_opening_speed_without_measured_distance_does_not_release(self):
    self.assertEqual(self.step(make_lead(2.0)), (0.0, True))
    for frame in range(1, 30):
      self.assertEqual(self.step(make_lead(2.0 + (frame % 2) * 0.1, 0.3)), (0.0, True))

  def test_close_stop_departure_needs_a_fresh_sample_after_reaching_clearance(self):
    self.assertEqual(self.step(make_lead(1.8)), (0.0, True))
    for frame in range(1, 10):
      lead = make_lead(round(1.8 + frame * DT_MDL, 2), 1.0)
      self.assertEqual(self.step(lead), (0.0, True))
    self.assertEqual(self.step(lead, age_ns=round(DT_MDL * 1e9)), (0.0, True))
    cap, stop = self.step(make_lead(2.35, 1.0))
    self.assertFalse(stop)
    self.assertGreater(cap, 0.0)

    self.guard.reset()
    self.assertEqual(self.step(make_lead(2.1)), (0.0, True))
    for frame in range(1, 9):
      lead = make_lead(round(2.1 + frame * DT_MDL, 2), 1.0)
      self.assertEqual(self.step(lead), (0.0, True))
    self.assertFalse(self.step(make_lead(2.55, 1.0))[1])

  def test_scc_departure_tolerates_zero_speed_samples_during_continuous_opening(self):
    self.assertEqual(self.step(make_lead(2.1)), (0.0, True))
    for frame in range(1, 70):
      distance = round(2.1 + frame * DT_MDL * 0.15, 1)
      cap, stop = self.step(make_lead(distance, 0.2 if frame % 2 else 0.0))
      if not stop:
        break
    self.assertFalse(stop)
    self.assertGreater(cap, 0.0)

  def test_scc_departure_uses_supported_forward_gears(self):
    for gear in (CarState.GearShifter.sport, CarState.GearShifter.manumatic, CarState.GearShifter.reverse):
      with self.subTest(gear=gear):
        self.guard.reset()
        self.CS.gearShifter = gear
        self.assertEqual(self.step(make_lead(2.1)), (0.0, True))
        for frame in range(1, 60):
          distance = round(2.1 + frame * DT_MDL * 0.5, 1)
          _, stop = self.step(make_lead(distance, 0.5))
          if not stop:
            break
        self.assertEqual(stop, gear == CarState.GearShifter.reverse)

  def test_control_lead_uses_fresh_raw_scc_while_radar_state_is_between_frames(self):
    raw = SimpleNamespace(trackId=7, dRel=2.5, yRel=0.2, vRel=0.5)
    radar = SimpleNamespace(points=[raw], errors=SimpleNamespace(canError=False, radarFault=False,
                                                               wrongConfig=False, radarUnavailableTemporary=False))

    class Messages(dict):
      logMonoTime = {'radarTracks': 1_000_000_000}
      valid = True

      def all_checks(self, names):
        return self.valid and names == ['radarTracks']

    sm = Messages(radarTracks=radar)
    lead, time_ns = stinger_scc_control_lead(sm, 0.0, 1_050_000_000)
    self.assertEqual((lead.radarTrackId, lead.dRel, lead.vRel, time_ns), (7, 2.5, 0.5, 1_000_000_000))
    self.assertAlmostEqual(lead.yRel, 0.2)
    self.assertIsNone(stinger_scc_control_lead(sm, 0.0, 1_200_000_000)[0])
    radar.errors.radarFault = True
    self.assertIsNone(stinger_scc_control_lead(sm, 0.0, 1_050_000_000)[0])
    radar.errors.radarFault = False
    radar.points = []
    self.assertIsNone(stinger_scc_control_lead(sm, 0.0, 1_050_000_000)[0])

  def test_track_jump_or_replacement_does_not_count_as_departure(self):
    for track_id in (0, 1):
      with self.subTest(track_id=track_id):
        self.guard.reset()
        self.assertEqual(self.step(make_lead(2.1)), (0.0, True))
        for _ in range(12):
          self.assertEqual(self.step(make_lead(3.6, 0.4, track_id=track_id)), (0.0, True))

  def test_short_queue_departure_can_close_the_new_gap_after_lead_stops(self):
    self.assertEqual(self.step(make_lead(2.1)), (0.0, True))
    for frame in range(1, 81):
      distance = round(2.1 + frame * DT_MDL * 0.25, 1)
      self.step(make_lead(distance, 0.25))
    for _ in range(7):
      cap, stop = self.step(make_lead(3.1))
    self.assertFalse(stop)
    self.assertEqual(cap, MAX_CREEP_ACCEL)
    # Wheel-speed quantization can leave the standstill bit true at the start of creep.
    self.CS.vEgo = 0.1
    _, stop = self.step(make_lead(3.0, -0.1))
    self.assertFalse(stop)
    self.assertEqual(self.step(make_lead(3.0, -0.3)), (0.0, True))

  def test_close_stop_survives_missing_and_stale_lead_data(self):
    self.assertEqual(self.step(make_lead(1.5)), (0.0, True))
    for _ in range(20):
      self.assertEqual(self.step(None), (0.0, True))
      self.assertEqual(self.step(make_lead(3.0, 0.6), age_ns=500_000_000), (0.0, True))
    self.assertEqual(self.step(None, active=False), (None, False))
    self.assertEqual(self.step(None), (None, False))

  def test_stationary_scc_lead_allows_correction_after_a_wide_stop(self):
    lead = make_lead(5.0)
    for _ in range(15):
      self.assertEqual(self.step(lead, plan_permits_restart=False), (0.0, True))
    for _ in range(5):
      self.assertEqual(self.step(lead), (0.0, True))
    self.assertEqual(self.step(lead), (GAP_CORRECTION_SPEED, False))

  def test_stationary_correction_requires_a_stable_gap_and_matching_lead(self):
    for distance, track_id in ((2.1, 0), (4.0, 0), (4.0, 1)):
      with self.subTest(distance=distance, track_id=track_id):
        self.guard.reset()
        self.assertEqual(self.step(make_lead(2.0)), (0.0, True))
        for _ in range(12):
          self.assertEqual(self.step(make_lead(distance, track_id=track_id)), (0.0, True))

  def test_camera_stop_still_blocks_stationary_scc_correction(self):
    lead = make_lead(4.5)
    for _ in range(20):
      self.assertEqual(self.step(lead, action=make_action(-0.25, stop=True)), (0.0, True))
    for _ in range(10):
      self.assertEqual(self.step(lead, action=make_action(0.5)), (0.0, True))
    self.assertEqual(self.step(lead, action=make_action(0.5)), (GAP_CORRECTION_SPEED, False))

  def test_stationary_correction_brakes_after_loss_jump_or_replacement(self):
    for lost_lead in (None, make_lead(4.8, -0.2, radar=False), make_lead(4.8, -0.2, track_id=1), make_lead(5.6, -0.2)):
      with self.subTest(lead=lost_lead):
        self.guard.reset()
        self.CS.vEgo, self.CS.standstill = 0.0, True
        for _ in range(6):
          cap, stop = self.step(make_lead(5.0))
        self.assertEqual((cap, stop), (GAP_CORRECTION_SPEED, False))
        self.CS.vEgo, self.CS.standstill = 0.2, False
        self.assertEqual(self.step(lost_lead), (self.CP.stopAccel, True))
        self.CS.vEgo, self.CS.standstill = 0.0, True
        for _ in range(12):
          self.assertEqual(self.step(make_lead(4.8)), (0.0, True))

  def test_confirmed_departure_leaves_gap_correction_before_ego_rolls(self):
    stop_action = make_action(-0.25, stop=True)
    go_action = make_action(0.5)
    for _ in range(20):
      self.assertEqual(self.step(make_lead(4.5), action=stop_action), (0.0, True))
    for _ in range(11):
      self.step(make_lead(4.5), action=go_action)
    self.assertTrue(self.guard.correcting_gap)

    for frame in range(1, 12):
      distance = round(4.5 + frame * DT_MDL, 1)
      lead = make_lead(distance, 1.0)
      self.step(lead, action=go_action, plan_permits_restart=False)
      self.assertTrue(self.guard.correcting_gap)
      if self.guard.scc_restart_lead_id == lead.radarTrackId:
        break
    self.assertEqual(self.guard.scc_restart_lead_id, lead.radarTrackId)
    cap, stop = self.step(lead, action=go_action)
    self.assertFalse(stop or self.guard.correcting_gap)
    self.assertEqual(cap, MAX_CREEP_ACCEL)
    self.assertEqual(self.step(lead, action=stop_action), (0.0, True))

  def test_stationary_correction_can_resume_after_a_matching_brief_scc_loss(self):
    for _ in range(6):
      self.step(make_lead(4.5))
    self.assertTrue(self.guard.correcting_gap)
    self.CS.vEgo, self.CS.standstill = 0.2, False
    self.step(make_lead(4.5, -0.2))
    self.assertEqual(self.step(None), (self.CP.stopAccel, True))
    self.CS.vEgo, self.CS.standstill = 0.0, True
    recovered = make_lead(4.5, track_id=1, lateral=0.1)
    for _ in range(6):
      self.assertEqual(self.step(recovered, plan_permits_restart=False), (0.0, True))
    for _ in range(6):
      cap, stop = self.step(recovered)
    self.assertFalse(stop)
    self.assertEqual(cap, GAP_CORRECTION_SPEED)

  def test_rolling_scc_can_close_an_excess_gap_at_matching_speed(self):
    self.CS.standstill = False
    self.CS.vEgo = 1.0
    self.CS.cruiseState.leadDistanceBars = 1
    self.assertEqual(self.step(make_lead(5.5, lead_speed=1.0)), (MAX_CREEP_ACCEL, False))
    close_cap, stop = self.step(make_lead(3.9, lead_speed=1.0))
    self.assertFalse(stop)
    self.assertGreater(close_cap, 0.0)
    self.assertLess(close_cap, MAX_CREEP_ACCEL)
    self.assertEqual(self.step(None), (0.0, False))
    self.CS.vEgo = 0.0
    self.CS.standstill = True
    self.assertEqual(self.step(make_lead(5.5)), (0.0, True))
    self.assertEqual(self.step(None), (0.0, True))
    self.assertEqual(self.step(make_lead(12.0, 1.5, radar=False)), (0.0, True))

  def test_rolling_approach_and_near_scc_dropout(self):
    self.CS.standstill = False
    self.CS.vEgo = 0.2
    far, stop_far = self.step(make_lead(5.0, -0.2))
    near, stop_near = self.step(make_lead(2.4, -0.2))
    self.assertFalse(stop_far or stop_near)
    self.assertTrue(near < 0.0 < far <= MAX_CREEP_ACCEL)
    self.assertEqual(self.step(None), (self.CP.stopAccel, True))

  def test_losing_a_stopped_scc_lead_outside_the_restart_gap_keeps_braking(self):
    self.CS.standstill, self.CS.vEgo = False, 0.5
    self.step(make_lead(2.6, -0.5))
    for _ in range(20):
      self.assertEqual(self.step(None), (self.CP.stopAccel, False))
    self.CS.standstill, self.CS.vEgo = True, 0.0
    self.assertEqual(self.step(make_lead(6.5, radar=False), resume=True), (0.0, True))

  def test_lost_stopped_scc_lead_beyond_queue_blend_never_permits_acceleration(self):
    self.CS.standstill, self.CS.vEgo = False, 0.55
    self.step(make_lead(6.4, -0.55))
    for _ in range(25):
      cap, stop = self.step(None)
      self.assertLess(cap, 0.0)
      self.assertFalse(stop)
    self.CS.standstill, self.CS.vEgo = True, 0.0
    self.assertEqual(self.step(None), (0.0, True))

  def test_queue_distance_blend(self):
    for kph, blend in ((5, 1.0), (10, 0.5), (15, 0.0)):
      with self.subTest(kph=kph):
        self.assertAlmostEqual(scc_queue_blend(kph * CV.KPH_TO_MS, make_lead(3.0)), blend)
    self.assertEqual(scc_queue_blend(0.0, make_lead(5.0, lead_speed=5.0)), 0.0)
    self.assertEqual(scc_queue_blend(0.0, make_lead(5.0, radar=False)), 0.0)
    self.assertEqual(scc_queue_blend(0.0, make_lead(float('nan'))), 0.0)

  def test_model_stop_holds_during_creep_and_until_driver_confirms(self):
    self.CS.standstill = False
    self.CS.vEgo = 0.4
    stop_action = make_action(-0.25)
    go_action = make_action(0.5)
    self.assertEqual(self.step(None, action=stop_action), (self.CP.stopAccel, True))
    self.CS.standstill = True
    self.CS.vEgo = 0.0
    for _ in range(20):
      self.assertEqual(self.step(None, action=go_action, model_age_ns=300_000_000, resume=True), (0.0, True))
    for _ in range(20):
      self.assertEqual(self.step(None, action=go_action), (0.0, True))
    self.assertEqual(self.step(None, action=go_action, resume=True, plan_permits_restart=False), (0.0, True))
    self.assertEqual(self.step(None, action=go_action, resume=True), (None, False))

  def test_departing_lead_resumes_only_after_model_stop_clears(self):
    stop_action = make_action(-0.25, stop=True)
    go_action = make_action(0.5)
    self.assertEqual(self.step(make_lead(2.1), action=stop_action), (0.0, True))
    for frame in range(1, 100):
      distance = round(2.1 + frame * DT_MDL * 0.3, 1)
      self.assertEqual(self.step(make_lead(distance, 0.3), action=stop_action), (0.0, True))
    for frame in range(100, 112):
      distance = round(2.1 + frame * DT_MDL * 0.3, 1)
      cap, stop = self.step(make_lead(distance, 0.3), action=go_action)
      if not stop:
        break
    self.assertEqual((cap, stop), (MAX_CREEP_ACCEL, False))

  def test_model_clear_confirmation_overlaps_same_lead_departure(self):
    self.assertEqual(self.step(make_lead(2.1), action=make_action(-0.25, stop=True)), (0.0, True))
    weak_clear = make_action(-0.05)
    for _ in range(12):
      self.assertEqual(self.step(make_lead(2.1), action=weak_clear), (0.0, True))

    for frame in range(1, 40):
      lead = make_lead(round(2.1 + frame * DT_MDL * 0.5, 1), 0.5)
      self.assertEqual(self.step(lead, action=weak_clear, plan_permits_restart=False), (0.0, True))
      if self.guard.scc_restart_lead_id == lead.radarTrackId:
        break
    self.assertEqual(self.guard.scc_restart_lead_id, lead.radarTrackId)
    self.assertEqual(self.step(lead, action=weak_clear), (MAX_CREEP_ACCEL, False))

  def test_creep_permission_releases_only_a_confirmed_departure(self):
    stop_action = make_action(-0.25, stop=True)
    low_speed_action = log.ModelDataV2.Action.new_message(desiredAcceleration=0.08, shouldStop=True,
                                                         stopWithPositiveAcceleration=True)
    self.assertEqual(self.step(make_lead(2.1), action=stop_action), (0.0, True))
    for _ in range(16):
      self.assertEqual(self.step(make_lead(2.1), action=low_speed_action, model_creep_ok=True), (0.0, True))

    for frame in range(1, 32):
      lead = make_lead(round(2.1 + frame * DT_MDL * 0.5, 1), 0.5)
      self.assertEqual(self.step(lead, action=low_speed_action), (0.0, True))
      if self.guard.scc_restart_lead_id == lead.radarTrackId:
        break
    self.assertEqual(self.guard.scc_restart_lead_id, lead.radarTrackId)
    for _ in range(12):
      cap, stop = self.step(lead, action=low_speed_action, model_creep_ok=True)
    self.assertEqual((cap, stop), (MAX_CREEP_ACCEL, False))
    while lead.dRel < 6.25:
      lead = make_lead(lead.dRel + 0.05, 1.0)
      self.assertEqual(self.step(lead, action=low_speed_action, model_creep_ok=True), (MAX_CREEP_ACCEL, False))
    self.assertEqual(self.step(lead, action=stop_action), (0.0, True))

  def test_new_lead_cannot_release_an_unaccompanied_model_stop(self):
    self.assertEqual(self.step(None, action=make_action(-0.25, stop=True)), (0.0, True))
    for frame in range(100):
      distance = round(2.1 + frame * DT_MDL * 0.3, 1)
      self.assertEqual(self.step(make_lead(distance, 0.3), action=make_action(0.5)), (0.0, True))

  def test_stationary_lead_recovers_the_initial_stop_only_within_the_same_stop_window(self):
    stop_action = make_action(-0.25, stop=True)
    go_action = make_action(0.5)
    for missing_samples, expected_to_resume in ((5, True), (13, False)):
      with self.subTest(missing_samples=missing_samples):
        self.guard.reset()
        for _ in range(missing_samples):
          self.assertEqual(self.step(None, action=stop_action), (0.0, True))
        for _ in range(9):
          self.assertEqual(self.step(make_lead(2.1, track_id=7), action=stop_action), (0.0, True))
        self.assertEqual(self.guard.model_stop.stopped_lead_id, 7 if expected_to_resume else None)
        for frame in range(1, 20):
          distance = round(2.1 + frame * DT_MDL * 0.5, 1)
          self.assertEqual(self.step(make_lead(distance, 0.5, track_id=7), action=stop_action), (0.0, True))
        for frame in range(20, 70):
          distance = round(2.1 + frame * DT_MDL * 0.5, 1)
          cap, stop = self.step(make_lead(distance, 0.5, track_id=7), action=go_action)
          if not stop:
            break
        self.assertEqual(not stop, expected_to_resume)
        if expected_to_resume:
          self.assertGreater(cap, 0.0)
        else:
          self.assertEqual(cap, 0.0)

  def test_planner_requires_a_fresh_matching_scc_restart_signal(self):
    class Messages(dict):
      logMonoTime = {'controlsState': 1_000_000_000}
      valid = True

      def all_checks(self, names):
        return self.valid and names == ['controlsState']

    control_state = log.ControlsState.new_message()
    sm = Messages(controlsState=control_state, carState=self.CS)
    same = make_lead(2.6, track_id=7)
    self.assertFalse(stinger_scc_confirmed_restart(sm, same, 1_020_000_000))
    control_state.stingerSccRestartLeadId = 7
    self.assertTrue(stinger_scc_confirmed_restart(sm, same, 1_020_000_000))
    self.assertFalse(stinger_scc_confirmed_restart(sm, make_lead(2.6, track_id=8), 1_020_000_000))
    self.assertFalse(stinger_scc_confirmed_restart(sm, make_lead(2.0, track_id=7), 1_020_000_000))
    self.assertFalse(stinger_scc_confirmed_restart(sm, make_lead(2.6, -0.2, track_id=7), 1_020_000_000))
    self.assertFalse(stinger_scc_confirmed_restart(sm, same, 1_200_000_000))
    sm.valid = False
    self.assertFalse(stinger_scc_confirmed_restart(sm, same, 1_020_000_000))

  def test_confirmed_scc_departure_can_release_weak_model_deceleration(self):
    stop_action = make_action(0.0, stop=True)
    self.assertEqual(self.step(make_lead(2.1), action=stop_action), (0.0, True))
    for frame in range(1, 41):
      distance = round(2.1 + frame * DT_MDL * 0.5, 1)
      self.assertEqual(self.step(make_lead(distance, 0.5), action=stop_action), (0.0, True))

    for frame in range(41, 55):
      distance = round(2.1 + frame * DT_MDL * 0.5, 1)
      self.assertEqual(self.step(make_lead(distance, 0.5), action=make_action(-0.2)), (0.0, True))
    for frame in range(55, 66):
      distance = round(2.1 + frame * DT_MDL * 0.5, 1)
      cap, stop = self.step(make_lead(distance, 0.5), action=make_action(-0.05))
      if not stop:
        break
    self.assertEqual((cap, stop), (MAX_CREEP_ACCEL, False))

  def test_model_stop_rechecks_a_matching_scc_lead_after_brief_loss(self):
    stop_action = make_action(0.0, stop=True)
    neutral = make_action(0.0)
    for track_id in (0, 1):
      with self.subTest(track_id=track_id):
        self.guard.reset()
        self.assertEqual(self.step(make_lead(2.1), action=stop_action), (0.0, True))
        for _ in range(2):
          self.assertEqual(self.step(None, action=neutral), (0.0, True))
        for frame in range(80):
          distance = round(2.1 + frame * DT_MDL * 0.5, 1)
          cap, stop = self.step(make_lead(distance, 0.5, track_id=track_id, lateral=0.1), action=neutral)
          if not stop:
            break
        self.assertFalse(stop)
        self.assertGreaterEqual(distance, 2.4)
        self.assertGreater(cap, 0.0)

  def test_model_stop_recovers_a_matching_stationary_lead_before_counting_departure(self):
    stop_action = make_action(0.0, stop=True)
    self.step(make_lead(2.1), action=stop_action)
    for _ in range(11):
      self.step(None, action=stop_action)
    for _ in range(8):
      self.assertEqual(self.step(make_lead(2.1, track_id=4), action=stop_action), (0.0, True))
    self.assertEqual(self.guard.model_stop.stopped_lead_id, 4)
    for frame in range(80):
      distance = round(2.1 + frame * DT_MDL * 0.5, 1)
      cap, stop = self.step(make_lead(distance, 0.5, track_id=4), action=make_action(-0.05))
      if not stop:
        break
    self.assertGreaterEqual(distance, 2.4)
    self.assertFalse(stop)
    self.assertGreater(cap, 0.0)

  def test_confirmed_opening_reacquires_stop_identity_but_requires_new_motion(self):
    stop_action = make_action(0.0, stop=True)
    self.step(make_lead(2.1), action=stop_action)
    for _ in range(11):
      self.step(None, action=stop_action)
    self.assertEqual(self.step(make_lead(2.3, 0.5, track_id=4), action=make_action(-0.05)), (0.0, True))
    self.assertEqual(self.guard.model_stop.stopped_lead_id, 4)
    for frame in range(1, 80):
      distance = round(2.3 + frame * DT_MDL * 0.5, 1)
      cap, stop = self.step(make_lead(distance, 0.5, track_id=4), action=make_action(-0.05))
      if not stop:
        break
    self.assertGreaterEqual(distance, 2.6)
    self.assertFalse(stop)
    self.assertGreater(cap, 0.0)

  def test_reacquired_departure_survives_speed_and_range_quantization(self):
    for previous_gap, previous_speed, missing_ticks, new_gap, new_speed in (
        (3.1, 0.0, 14, 3.1, 0.1),
        (2.3, 0.5, 7, 2.6, 1.1),
    ):
      with self.subTest(new_speed=new_speed):
        self.guard.reset()
        stop_action = make_action(0.0, stop=True)
        self.step(make_lead(previous_gap, previous_speed), action=stop_action)
        for _ in range(missing_ticks):
          self.step(None, action=stop_action)
        opening = make_action(0.65)
        self.assertEqual(self.step(make_lead(new_gap, new_speed, track_id=17), action=opening), (0.0, True))
        self.assertEqual(self.guard.model_stop.stopped_lead_id, 17)
        for frame in range(1, 100):
          distance = round(new_gap + frame * DT_MDL * new_speed, 1)
          self.assertEqual(self.step(make_lead(distance, new_speed, track_id=17), action=stop_action), (0.0, True))
        for frame in range(100, 125):
          distance = round(new_gap + frame * DT_MDL * new_speed, 1)
          cap, stopped = self.step(make_lead(distance, new_speed, track_id=17), action=opening)
          if not stopped:
            break
        self.assertFalse(stopped)
        self.assertGreater(cap, 0.0)

  def test_model_stop_rejects_an_unconfirmed_scc_reacquisition(self):
    stop_action = make_action(-0.25, stop=True)
    go_action = make_action(0.5)
    for missing, start, lateral, initial_speed in ((0, 2.1, 0.0, 0.5), (5, 2.1, 0.0, 0.5), (2, 3.0, 0.0, 0.5),
                                                   (2, 2.1, 0.8, 0.5), (2, 2.1, 0.0, -0.2)):
      with self.subTest(missing=missing, start=start, lateral=lateral, initial_speed=initial_speed):
        self.guard.reset()
        self.assertEqual(self.step(make_lead(2.1), action=stop_action), (0.0, True))
        for _ in range(missing):
          self.assertEqual(self.step(None, action=go_action), (0.0, True))
        self.assertEqual(self.step(make_lead(start, initial_speed, track_id=1, lateral=lateral), action=go_action), (0.0, True))
        for frame in range(80):
          distance = round(start + frame * DT_MDL * 0.5, 1)
          self.assertEqual(self.step(make_lead(distance, 0.5, track_id=1, lateral=lateral), action=go_action), (0.0, True))

  def test_short_scc_departure_can_close_the_gap_after_a_delayed_model_release(self):
    stop_action = make_action(-0.25, stop=True)
    go_action = make_action(0.25)
    self.assertEqual(self.step(make_lead(2.1), action=stop_action), (0.0, True))
    for frame in range(1, 21):
      distance = round(2.1 + frame * DT_MDL * 0.5, 1)
      self.assertEqual(self.step(make_lead(distance, 0.5), action=stop_action), (0.0, True))
    self.assertEqual(self.guard.released_lead_id, 0)
    stopped_lead = make_lead(2.6)
    for _ in range(20):
      self.assertEqual(self.step(stopped_lead, action=stop_action), (0.0, True))
    self.assertEqual(self.guard.scc_restart_lead_id, -1)
    for _ in range(12):
      self.assertEqual(self.step(stopped_lead, action=make_action(0.0), plan_permits_restart=False), (0.0, True))
    cap, stop = self.step(stopped_lead, action=go_action)
    self.assertFalse(stop)
    self.assertTrue(self.guard.correcting_gap)
    self.assertEqual(self.guard.scc_restart_lead_id, -1)
    self.assertTrue(0.0 < cap < GAP_CORRECTION_SPEED)

    # If the lead takes off again while we creep, resume ordinary SCC following.
    self.CS.standstill, self.CS.vEgo = False, 0.25
    for frame in range(20):
      reopened_gap = round(2.6 + frame * DT_MDL * 0.5, 1)
      cap, stop = self.step(make_lead(reopened_gap, 0.5, lead_speed=0.75), action=go_action)
      if not self.guard.correcting_gap:
        break
    self.assertFalse(stop or self.guard.correcting_gap)
    self.assertEqual(cap, MAX_CREEP_ACCEL)

    cap, _ = self.step(make_lead(2.0, -0.25), action=go_action)
    self.assertLess(cap, 0.0)

  def test_confirmed_scc_departure_survives_range_steps_until_the_model_clears(self):
    self.assertEqual(self.step(make_lead(2.1), action=make_action(0.0, stop=True)), (0.0, True))
    for frame in range(1, 44):
      distance = round(2.1 + frame * DT_MDL * 0.3, 1)
      cap, stop = self.step(make_lead(distance, 0.4 if frame % 2 else 0.0), action=make_action(0.0))
      if not stop:
        break
    self.assertFalse(stop)
    self.assertGreater(cap, 0.0)

  def test_vision_only_can_use_a_valid_vision_lead(self):
    self.guard = StingerStopAndGo(self.CP, prefer_scc=False)
    self.assertEqual(self.step(make_lead(4.2, 0.4, radar=False))[1], False)
    self.assertAlmostEqual(self.step(make_lead(4.2, 0.4, radar=False))[0], 0.4)

  def test_scc_stop_guard_ignores_camera_distance_before_and_after_lead_loss(self):
    self.assertEqual(self.step(make_lead(1.0, radar=False)), (None, False))
    self.assertEqual(self.step(make_lead(2.0)), (0.0, True))
    for _ in range(12):
      self.assertEqual(self.step(make_lead(5.0, radar=False)), (0.0, True))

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

  def test_stopped_scc_lead_gets_progressive_braking_before_close_hold(self):
    self.CS.standstill = False
    self.CS.vEgo = 0.6
    far, far_stop = self.step(make_lead(4.0, -0.6))
    early, early_stop = self.step(make_lead(3.4, -0.6))
    closer, closer_stop = self.step(make_lead(2.9, -0.6))
    self.assertFalse(far_stop or early_stop or closer_stop)
    self.assertGreaterEqual(far, 0.0)
    self.assertTrue(-CRAWL_STOP_DECEL < early < -0.15)
    self.assertLess(closer, early)
    self.assertGreater(closer, self.CP.stopAccel)

  def test_early_braking_uses_only_a_valid_nearly_stopped_scc_lead(self):
    self.CS.standstill = False
    self.CS.vEgo = 0.6
    cap, stop = self.step(make_lead(2.9, -0.3, lead_speed=0.3))
    self.assertFalse(stop)
    self.assertGreaterEqual(cap, 0.0)
    self.step(make_lead(2.9, -0.6))
    self.assertEqual(self.step(make_lead(2.9, -0.6), age_ns=500_000_000), (self.CP.stopAccel, False))
    self.CS.brakePressed = True
    self.assertEqual(self.step(make_lead(2.9, -0.6)), (None, False))

  def test_crawl_settles_before_the_close_range_brake(self):
    self.CS.vEgo, self.CS.standstill = 0.1, False
    cap, stop = self.step(make_lead(2.1, -0.1))
    self.assertEqual((cap, stop), (-CRAWL_STOP_DECEL, True))
    control = LongControl(self.CP)
    self.assertAlmostEqual(control.update(True, self.CS, cap, stop, (-3.5, 2.0), accel_cap=cap), -CRAWL_STOP_DECEL)
    self.CS.vEgo, self.CS.standstill = 0.0, True
    for _ in range(6):
      self.assertEqual(self.step(make_lead(2.1)), (0.0, True))

  def test_crawl_settling_waits_while_the_lead_is_still_moving_forward(self):
    self.CS.vEgo, self.CS.standstill = 0.1, False
    _, stop = self.step(make_lead(2.1, 0.1, lead_speed=0.2))
    self.assertFalse(stop)

  def test_creeping_within_the_target_gap_requests_braking_immediately(self):
    self.CS.vEgo = 0.2
    self.CS.standstill = False
    cap, stop = self.step(make_lead(2.2, -0.2))
    self.assertLess(cap, 0.0)
    self.assertGreater(cap, self.CP.stopAccel)
    self.assertFalse(stop)

    self.CS.vEgo = 0.04
    self.CS.standstill = True
    cap, stop = self.step(make_lead(1.9))
    self.assertEqual((cap, stop), (self.CP.stopAccel, True))
    control = LongControl(self.CP)
    self.assertAlmostEqual(control.update(True, self.CS, cap, stop, (-3.5, 2.0), accel_cap=cap), self.CP.stopAccel)

  def test_scc_braking_cap_does_not_add_braking_to_the_integrator(self):
    self.CS.vEgo, self.CS.standstill = 0.4, False
    control = LongControl(self.CP)
    limits = (-3.5, 2.0)
    for cap in (-0.15, -0.40, -0.25):
      self.assertAlmostEqual(control.update(True, self.CS, cap, False, limits, accel_cap=cap), cap)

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
      command = float(control.update(True, self.CS, target, hold, (-3.5, 2.0), accel_cap=cap))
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
