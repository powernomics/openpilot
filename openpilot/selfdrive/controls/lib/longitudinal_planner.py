#!/usr/bin/env python3
import math
from typing import NamedTuple
import numpy as np

import openpilot.cereal.messaging as messaging
from opendbc.car.hyundai.radar_interface import uses_stinger_scc
from opendbc.car.interfaces import ACCEL_MIN, ACCEL_MAX
from openpilot.cereal import log
from openpilot.common.constants import CV
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.common.params import Params
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.selfdrive.controls.lib.accel_boost import AccelBoost
from openpilot.selfdrive.controls.lib.curve_speed import CurveSpeed
from openpilot.selfdrive.controls.lib.longcontrol import LongCtrlState
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import LongitudinalMpc, LongitudinalPlanSource
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import LEAD_DANGER_FACTOR, STOP_DISTANCE, T_IDXS as T_IDXS_MPC
from openpilot.selfdrive.controls.lib.drive_helpers import CONTROL_N, get_accel_from_plan, should_stop
from openpilot.selfdrive.controls.lib.stinger_stop_and_go import (CRAWL_STOP_DECEL, MAX_CREEP_SPEED, STOP_GAP,
                                                                 scc_queue_blend, stinger_radar_is_valid, stinger_rolling_brake, stopping_brake,
                                                                 stinger_long_control_ready)
from openpilot.selfdrive.controls.radard import STINGER_VISION_STOP_SPEED, get_stinger_camera_leads
from openpilot.selfdrive.car.cruise import StingerCruiseTarget, V_CRUISE_MAX, V_CRUISE_UNSET
from openpilot.selfdrive.car.stinger_scc import DecelSetting
from openpilot.common.swaglog import cloudlog

J_CRUISE_VALS = [1.6, 1.2, 0.8, 0.6]
J_CRUISE_BP = [0., 10.0, 25., 40.]
A_CRUISE_MIN = -0.5
A_FORCE_DECEL_MIN = -1.2  # unresponsive driver, soft disable
CONTROL_N_T_IDX = ModelConstants.T_IDXS[:CONTROL_N]


DecelNotice = log.LongitudinalPlan.StingerDecelNotice


def cruise_jerk(v_ego):
  return float(np.interp(v_ego, J_CRUISE_BP, J_CRUISE_VALS))


class StingerWarning(NamedTuple):
  notice: int
  target_kph: float
  initial_distance: float  # assumed metres at first indication
  margin: float
  base_decel: float
  max_decel: float
  max_jerk: float

  def limits(self, entry_speed, delay, v_ego, target, travel):
    # Freeze the slope at the first warning. Only the tuning speed is capped.
    entry = min(entry_speed, 70.0 * CV.KPH_TO_MS)
    weight = min(1.0, max(0.0, (entry * CV.MS_TO_KPH - 50.0) / 20.0))
    cap = self.base_decel + weight * (self.max_decel - self.base_decel)
    distance = self.initial_distance - self.margin
    initial = min(cap, max(0.0, entry**2 - (self.target_kph * CV.KPH_TO_MS)**2) / (2.0 * distance))
    # Account for actuator delay and half the time spent building brake force.
    distance -= entry * (delay + 0.5 * initial / cruise_jerk(entry))
    required = max(0.0, v_ego**2 - target**2) / (2.0 * max(1.0, distance - travel))

    # Ease off early enough for the simulated 0.8 s delay and normal cruise release rate.
    jerk = cruise_jerk(v_ego)
    release = math.sqrt((0.8 * jerk)**2 + 2.0 * jerk * max(0.0, v_ego - target)) - 0.8 * jerk
    return min(cap, required, release), jerk + weight * max(0.0, self.max_jerk - jerk)


SPEED_BUMP = StingerWarning(DecelNotice.speedBump, target_kph=25.0, initial_distance=100.0, margin=12.0,
                            base_decel=1.20, max_decel=2.20, max_jerk=1.6)
SCHOOL_ZONE = StingerWarning(DecelNotice.schoolZone, target_kph=30.0, initial_distance=150.0, margin=15.0,
                             base_decel=0.55, max_decel=1.30, max_jerk=1.4)


def get_cruise_accel(v_cruise, v_ego, a_cruise_prev, a_target_prev, dt, a_min=A_CRUISE_MIN, *, brake_jerk=None):
  target_accel = np.clip(v_cruise - v_ego, a_min, ACCEL_MAX)
  j_cruise = cruise_jerk(v_ego)
  j_brake = j_cruise if brake_jerk is None else brake_jerk
  return float(np.clip(target_accel, min(a_cruise_prev, a_target_prev) - j_brake * dt, a_cruise_prev + j_cruise * dt))


def stinger_stopped_lead_accel(cs, lead, a_prev, action_t, stop_distance, dt, previous_gap):
  """Continue braking for the live stopped lead, using SCC distance when available."""
  if cs.standstill or cs.vEgo <= MAX_CREEP_SPEED or not lead.present:
    return None
  if not all(math.isfinite(x) for x in (lead.dRel, lead.yRel, lead.vLead, lead.vRel, cs.vEgo, cs.aEgo, a_prev)):
    return None
  if lead.dRel <= 0.0 or lead.vRel >= 0.0 or abs(lead.vLead) > STINGER_VISION_STOP_SPEED:
    return None

  # For a camera-only lead use the same lateral range as get_stinger_camera_leads.
  # A measured SCC lead can start braking even when the model is accelerating.
  if not lead.radar and (a_prev >= 0.0 or abs(lead.yRel) > 1.5):
    return None
  required, _ = stopping_brake(cs.vEgo, cs.aEgo, action_t, lead.dRel, stop_distance)
  # Drop a positive target immediately. Smooth only this additional request
  # with the existing cruise jerk schedule. Stronger braking still wins.
  step = cruise_jerk(cs.vEgo) * dt
  # Never carry excess braking from a closer vehicle to a more distant one.
  target = min(-required, a_prev + step) if previous_gap is not None and lead.dRel <= previous_gap else -required
  return max(min(a_prev, 0.0) - step, target)


class LongitudinalPlanner:
  def __init__(self, CP, init_v=0.0, init_a=0.0, dt=DT_MDL):
    self.CP = CP
    self.mpc = LongitudinalMpc(dt=dt)
    self.fcw = False
    self.dt = dt
    self.accel_boost = AccelBoost()
    self.curve_speed = CurveSpeed(dt)

    self.v_desired_filter = FirstOrderFilter(init_v, 2.0, self.dt)
    self.use_stinger_scc = uses_stinger_scc(CP)
    self.stinger_decel_notice = DecelNotice.none
    self.stinger_decel: set[DecelSetting] = set()
    self.stinger_long_active = False
    self.stinger_target = StingerCruiseTarget(dt) if self.use_stinger_scc else None
    self.stinger_params = Params() if self.stinger_target is not None else None
    self.stinger_stop_gap: float | None = None
    self.a_cruise = init_a
    self.output_a_target = init_a
    self.output_should_stop = False

    self.v_desired_trajectory = np.zeros(CONTROL_N)
    self.a_desired_trajectory = np.zeros(CONTROL_N)
    self.j_desired_trajectory = np.zeros(CONTROL_N)

  def update(self, sm):
    car_state = sm['carState']
    v_ego = car_state.vEgo
    personality = sm['selfdriveState'].personality
    v_cruise_kph = min(sm['carState'].vCruise, V_CRUISE_MAX)
    if self.stinger_target is not None:
      active = sm['carControl'].longActive
      if active and not self.stinger_long_active:
        self.stinger_decel = {setting for setting in DecelSetting if setting.enabled(self.stinger_params)}
      self.stinger_long_active = active
      v_cruise_kph = self.stinger_target.update(car_state, v_cruise_kph, active, DecelSetting.CAMERA in self.stinger_decel)
    v_cruise = v_cruise_kph * CV.KPH_TO_MS
    a_cruise_min = A_CRUISE_MIN
    if sm['controlsState'].forceDecel:
      v_cruise = 0.0
      a_cruise_min = A_FORCE_DECEL_MIN

    long_control_off = sm['controlsState'].longControlState == LongCtrlState.off

    # Reset current state when not engaged, or user is controlling the speed
    reset_state = long_control_off if self.CP.openpilotLongitudinalControl else not sm['selfdriveState'].enabled
    # PCM cruise speed may be updated a few cycles later, check if initialized
    v_cruise_initialized = sm['carState'].vCruise != V_CRUISE_UNSET
    reset_state = reset_state or not v_cruise_initialized

    if reset_state:
      self.v_desired_filter.x = v_ego
      self.output_a_target = np.clip(sm['carState'].aEgo, ACCEL_MIN, ACCEL_MAX)
      self.a_cruise = self.output_a_target
      self.accel_boost.reset()
      self.curve_speed.reset()

    # Prevent divergence, smooth in current v_ego
    self.v_desired_filter.x = max(0.0, self.v_desired_filter.update(v_ego))

    # No change cost when user is controlling the speed, or when standstill
    prev_accel_constraint = not (reset_state or sm['carState'].standstill)

    radar_state = sm['radarState']
    stopped_lead_accel = None
    rolling_brake = None
    queue_blend = 0.0
    vision_stop_distance = None
    action_t = self.CP.longitudinalActuatorDelay + DT_MDL
    stinger_active = (self.stinger_target is not None and not reset_state and self.stinger_long_active and stinger_long_control_ready(car_state)
                      and not (car_state.gasPressed or car_state.brakePressed or car_state.regenBraking or sm['controlsState'].forceDecel))
    if self.CP.openpilotLongitudinalControl:
      # SCC provides a measured lead with its own speed and acceleration estimate.
      scc_lead = self.use_stinger_scc and radar_state.leadOne.present and radar_state.leadOne.radar
      scc_model_lead = None
      now_ns = max(sm.logMonoTime['carState'], sm.logMonoTime['modelV2'])
      lead_valid = (self.use_stinger_scc and radar_state.leadOne.present and stinger_radar_is_valid(sm)
                    and 0 < radar_state.mdMonoTime <= now_ns)
      if scc_lead and not radar_state.leadTwo.present and sm.all_checks(['modelV2']):
        scc_model_lead, obstacle = get_stinger_camera_leads(v_ego, sm['modelV2'], radar_state.leadOne)
        if not lead_valid:
          scc_model_lead = None
        if obstacle is not None:
          if obstacle["vLead"] <= STINGER_VISION_STOP_SPEED:
            vision_stop_distance = obstacle["dRel"]
          radar_state = log.RadarState.new_message(leadOne=radar_state.leadOne, leadTwo=obstacle,
                                                   mdMonoTime=radar_state.mdMonoTime, radarErrors=radar_state.radarErrors)
      approach_active = lead_valid and stinger_active
      if scc_lead and approach_active and not radar_state.leadTwo.present:
        queue_blend = scc_queue_blend(v_ego, radar_state.leadOne)
        if (queue_blend > 0.0 and sm['controlsState'].longControlState == LongCtrlState.pid
            and sm.all_checks(['modelV2']) and not sm['modelV2'].action.shouldStop):
          rolling_brake = stinger_rolling_brake(car_state, self.CP, radar_state.leadOne, now_ns - radar_state.mdMonoTime)
      stop_distance = STOP_DISTANCE - queue_blend * (STOP_DISTANCE - STOP_GAP)
      if approach_active:
        # radarState can briefly retain a camera lead after the model drops it.
        camera_leads = sm['modelV2'].leadsV3
        if scc_lead or (sm.all_checks(['modelV2']) and len(camera_leads) and camera_leads[0].prob > 0.0):
          stopped_lead_accel = stinger_stopped_lead_accel(car_state, radar_state.leadOne, self.output_a_target, action_t, stop_distance,
                                                          self.dt, self.stinger_stop_gap)
      danger_factor = LEAD_DANGER_FACTOR + queue_blend * (1.0 - LEAD_DANGER_FACTOR)
      # Use measured speed without tracking the earlier, stronger braking trajectory during the final approach.
      track_previous = prev_accel_constraint and (rolling_brake is None or self.output_a_target >= 0.0)
      self.mpc.set_weights(track_previous, personality=personality)
      self.mpc.set_cur_state(v_ego if rolling_brake is not None else self.v_desired_filter.x, self.output_a_target)
      self.mpc.update(None if scc_lead else sm['modelV2'], radar_state, personality=personality,
                      lead0_stop_distance=stop_distance, lead0_danger_factor=danger_factor, scc_model_lead=scc_model_lead)
    else:
      self.mpc.set_weights(prev_accel_constraint, personality=personality)
      self.mpc.set_cur_state(v_ego, sm['carState'].aEgo)
      self.mpc.update(None, radar_state, personality=personality)

    self.v_desired_trajectory = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC, self.mpc.v_solution)
    self.a_desired_trajectory = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC, self.mpc.a_solution)
    self.j_desired_trajectory = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC[:-1], self.mpc.j_solution)

    # TODO counter is only needed because radar is glitchy, remove once radar is gone
    self.fcw = self.mpc.crash_cnt > 2 and not sm['carState'].standstill
    if self.fcw:
      cloudlog.info("FCW triggered")

    # Save starting point for next iteration
    a_prev = self.output_a_target

    output_a_target_mpc = get_accel_from_plan(self.v_desired_trajectory, self.a_desired_trajectory, CONTROL_N_T_IDX,
                                              action_t=action_t)
    output_should_stop_mpc = should_stop(v_ego, output_a_target_mpc)
    # Defer only the MPC's low-speed stop flag while gentle braking suffices.
    if rolling_brake is not None and rolling_brake < CRAWL_STOP_DECEL and output_a_target_mpc > -CRAWL_STOP_DECEL:
      output_should_stop_mpc = False
    if vision_stop_distance is not None:
      # Keep a confirmed, distinct stopped obstacle in the braking calculation
      # through standstill. Use the regular stopped gap for camera-only distance.
      required_brake, _ = stopping_brake(v_ego, car_state.aEgo, action_t, vision_stop_distance, STOP_DISTANCE)
      if vision_stop_distance <= STOP_DISTANCE or required_brake >= CRAWL_STOP_DECEL:
        vision_accel = -min(-self.CP.stopAccel, max(required_brake, CRAWL_STOP_DECEL)) if v_ego > 0.0 else 0.0
        output_a_target_mpc = min(output_a_target_mpc, vision_accel)
        output_should_stop_mpc |= should_stop(v_ego, vision_accel)
    curve_offset = self.curve_speed.update(sm['modelV2'], sm['vehicleParameters'].roll)
    model_action = sm['modelV2'].action
    output_a_target_e2e = model_action.desiredAcceleration + curve_offset
    output_should_stop_e2e = model_action.shouldStop

    nav = car_state.cruiseState
    # Even a pedal tap between plan updates cancels the AVN braking history.
    # Recalculate ordinary cruise independently. Never clear lead or camera requests.
    takeover = nav.navWarningPedalOverride and self.stinger_decel_notice != DecelNotice.none and not reset_state
    cruise_prev = 0.0 if takeover else self.a_cruise
    cruise_accel = get_cruise_accel(v_cruise, self.v_desired_filter.x, cruise_prev, a_prev, self.dt, a_cruise_min)
    if takeover:
      cruise_accel = min(0.0, cruise_accel)

    zone = None
    if self.stinger_target is not None and not nav.navWarningPedalOverride:
      if nav.navSchoolZone and DecelSetting.SCHOOL_ZONE in self.stinger_decel:
        zone, travel = SCHOOL_ZONE, nav.navSchoolZoneTravel
      elif nav.navSpeedBump and DecelSetting.SPEED_BUMP in self.stinger_decel:
        zone, travel = SPEED_BUMP, nav.navSpeedBumpTravel

    # Keep the notice latched through speed corrections until the AVN warning changes.
    if zone is None or self.stinger_decel_notice != zone.notice:
      self.stinger_decel_notice = DecelNotice.none
    zone_braking = False
    if zone is not None and stinger_active and sm.all_checks(['carState']):
      target = self.stinger_target.to_actual_kph(zone.target_kph) * CV.KPH_TO_MS
      decel, brake_jerk = zone.limits(nav.navWarningEntrySpeed, self.CP.longitudinalActuatorDelay, v_ego, target, travel)
      zone_accel = get_cruise_accel(target, v_ego, self.a_cruise, a_prev, self.dt, -decel, brake_jerk=brake_jerk)
      zone_braking = decel > 0 and zone_accel < min(0.0, cruise_accel)
      cruise_accel = min(cruise_accel, zone_accel)
    self.a_cruise = cruise_accel
    cruise_should_stop = should_stop(v_ego, self.a_cruise)

    output_a_target_e2e = self.accel_boost.update(sm, output_a_target_e2e, curve_offset)

    candidates = [(output_a_target_mpc, self.mpc.source, output_should_stop_mpc),
                  (self.a_cruise, LongitudinalPlanSource.cruise, cruise_should_stop),
                  (output_a_target_e2e, LongitudinalPlanSource.e2e, output_should_stop_e2e)]

    self.stinger_stop_gap = radar_state.leadOne.dRel if stopped_lead_accel is not None else None
    if stopped_lead_accel is not None:
      candidates.append((stopped_lead_accel, LongitudinalPlanSource.lead0, False))

    output_a_target, self.mpc.source, _ = min(candidates, key=lambda c: c[0])
    if zone is not None and zone_braking and output_a_target == cruise_accel:
      self.stinger_decel_notice = zone.notice
    self.output_should_stop = any(should_stop for _, _, should_stop in candidates)
    self.output_a_target = np.clip(output_a_target, ACCEL_MIN, ACCEL_MAX)

    self.v_desired_filter.x = self.v_desired_filter.x + self.dt * (self.output_a_target + a_prev) / 2.0

  def publish(self, sm, pm):
    plan_send = messaging.new_message('longitudinalPlan')

    plan_send.valid = sm.all_checks()

    longitudinalPlan = plan_send.longitudinalPlan
    longitudinalPlan.modelMonoTime = sm.logMonoTime['modelV2']
    longitudinalPlan.processingDelay = (plan_send.logMonoTime - sm.logMonoTime['modelV2']) / 1e9
    longitudinalPlan.solverExecutionTime = self.mpc.solve_time

    longitudinalPlan.speeds = self.v_desired_trajectory.tolist()
    longitudinalPlan.accels = self.a_desired_trajectory.tolist()
    longitudinalPlan.jerks = self.j_desired_trajectory.tolist()

    longitudinalPlan.hasLead = sm['radarState'].leadOne.present or sm['radarState'].leadTwo.present
    longitudinalPlan.longitudinalPlanSource = self.mpc.source
    longitudinalPlan.fcw = self.fcw

    longitudinalPlan.aTarget = float(self.output_a_target)
    longitudinalPlan.shouldStop = bool(self.output_should_stop)
    longitudinalPlan.allowBrake = True
    # The zone cap remains in effect even when the driver selects a lower cruise speed.
    if self.stinger_target is not None:
      longitudinalPlan.stingerCameraLimitKph = self.stinger_target.camera_limit
      longitudinalPlan.stingerDecelNotice = self.stinger_decel_notice

    pm.send('longitudinalPlan', plan_send)
