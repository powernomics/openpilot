#!/usr/bin/env python3
import numpy as np

import openpilot.cereal.messaging as messaging
from opendbc.car.interfaces import ACCEL_MIN, ACCEL_MAX
from openpilot.cereal import log
from openpilot.common.constants import CV
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.selfdrive.controls.lib.accel_boost import AccelBoost
from openpilot.selfdrive.controls.lib.curve_speed import CurveSpeed
from openpilot.selfdrive.controls.lib.longcontrol import LongCtrlState
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import LongitudinalMpc, LongitudinalPlanSource
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import LEAD_DANGER_FACTOR, STOP_DISTANCE, T_IDXS as T_IDXS_MPC
from openpilot.selfdrive.controls.lib.drive_helpers import CONTROL_N, get_accel_from_plan, should_stop
from openpilot.selfdrive.controls.lib.stinger_stop_and_go import (CRAWL_STOP_DECEL, MAX_CREEP_ACCEL, MAX_LEAD_AGE_NS,
                                                                 MIN_SCC_OPENING_SPEED, MIN_RESTART_MODEL_ACCEL,
                                                                 MODEL_STOP_CAPTURE_SPEED, SCC_DEPARTURE_GAP, STOP_GAP, stopping_brake,
                                                                 scc_queue_blend, stinger_radar_is_valid, stinger_scc_confirmed_restart)
from openpilot.selfdrive.controls.radard import STINGER_VISION_STOP_SPEED, get_stinger_vision_obstacle, stinger_model_supports_scc_creep
from openpilot.selfdrive.car.cruise import V_CRUISE_MAX, V_CRUISE_UNSET
from openpilot.selfdrive.car.scc_following import scc_following_time, stinger_long_control_ready, uses_scc_following
from openpilot.common.swaglog import cloudlog

J_CRUISE_VALS = [1.6, 1.2, 0.8, 0.6]
J_CRUISE_BP = [0., 10.0, 25., 40.]
A_CRUISE_MIN = -0.5
A_FORCE_DECEL_MIN = -1.2  # unresponsive driver, soft disable
CONTROL_N_T_IDX = ModelConstants.T_IDXS[:CONTROL_N]


def get_cruise_accel(v_cruise, v_ego, a_cruise_prev, a_target_prev, dt, a_min=A_CRUISE_MIN):
  target_accel = np.clip(v_cruise - v_ego, a_min, ACCEL_MAX)
  j_cruise = np.interp(v_ego, J_CRUISE_BP, J_CRUISE_VALS)
  target_accel = float(np.clip(target_accel, min(a_cruise_prev, a_target_prev) - j_cruise * dt, a_cruise_prev + j_cruise * dt))

  return target_accel


class LongitudinalPlanner:
  def __init__(self, CP, init_v=0.0, init_a=0.0, dt=DT_MDL):
    self.CP = CP
    self.mpc = LongitudinalMpc(dt=dt)
    self.fcw = False
    self.dt = dt
    self.accel_boost = AccelBoost()
    self.curve_speed = CurveSpeed(dt)

    self.v_desired_filter = FirstOrderFilter(init_v, 2.0, self.dt)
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
    queue_blend = 0.0
    confirmed_scc_restart = False
    vision_stop_distance = None
    self.mpc.set_weights(prev_accel_constraint, personality=personality)
    if self.CP.openpilotLongitudinalControl:
      self.mpc.set_cur_state(self.v_desired_filter.x, self.output_a_target)
      use_scc = uses_scc_following(self.CP)
      t_follow = scc_following_time(car_state.cruiseState.leadDistanceBars) if use_scc else None
      # SCC provides a measured lead with its own speed and acceleration estimate.
      scc_lead = use_scc and radar_state.leadOne.present and radar_state.leadOne.radar
      if scc_lead and not radar_state.leadTwo.present and sm.all_checks(['modelV2']):
        obstacle = get_stinger_vision_obstacle(v_ego, sm['modelV2'], radar_state.leadOne)
        if obstacle is not None:
          if obstacle["vLead"] <= STINGER_VISION_STOP_SPEED:
            vision_stop_distance = obstacle["dRel"]
          radar_state = log.RadarState.new_message(leadOne=radar_state.leadOne, leadTwo=obstacle,
                                                   mdMonoTime=radar_state.mdMonoTime, radarErrors=radar_state.radarErrors)
      if (scc_lead and not radar_state.leadTwo.present and not reset_state and sm['carControl'].longActive
          and stinger_long_control_ready(car_state) and stinger_radar_is_valid(sm)
          and not (car_state.gasPressed or car_state.brakePressed or car_state.regenBraking or sm['controlsState'].forceDecel)):
        now_ns = max(sm.logMonoTime['carState'], sm.logMonoTime['modelV2'])
        lead_time_ns = radar_state.mdMonoTime
        if lead_time_ns > 0 and 0 <= now_ns - lead_time_ns <= MAX_LEAD_AGE_NS:
          queue_blend = scc_queue_blend(v_ego, radar_state.leadOne)
          confirmed_scc_restart = stinger_scc_confirmed_restart(sm, radar_state.leadOne, now_ns)
      stop_distance = STOP_DISTANCE - queue_blend * (STOP_DISTANCE - STOP_GAP)
      danger_factor = LEAD_DANGER_FACTOR + queue_blend * (1.0 - LEAD_DANGER_FACTOR)
      self.mpc.update(None if scc_lead else sm['modelV2'], radar_state, personality=personality, t_follow=t_follow,
                      lead0_stop_distance=stop_distance, lead0_danger_factor=danger_factor)
    else:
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

    action_t =  self.CP.longitudinalActuatorDelay + DT_MDL
    output_a_target_mpc = get_accel_from_plan(self.v_desired_trajectory, self.a_desired_trajectory, CONTROL_N_T_IDX,
                                              action_t=action_t)
    output_should_stop_mpc = should_stop(v_ego, output_a_target_mpc)
    if (queue_blend > 0.0 and radar_state.leadOne.dRel > STOP_GAP
        and (not car_state.standstill or output_a_target_mpc > 0.0)):
      # Let the PID finish the rolling approach with the MPC's deceleration.
      # The confirmed SCC stop and model stop are still enforced in controlsd.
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

    self.a_cruise = get_cruise_accel(v_cruise, self.v_desired_filter.x, self.a_cruise, self.output_a_target, self.dt, a_cruise_min)
    cruise_should_stop = should_stop(v_ego, self.a_cruise)

    output_a_target_e2e = self.accel_boost.update(sm, output_a_target_e2e, curve_offset)
    if (confirmed_scc_restart and output_should_stop_e2e and v_ego <= MODEL_STOP_CAPTURE_SPEED
        and not output_should_stop_mpc and not cruise_should_stop and output_a_target_mpc > 0.0
        and curve_offset == 0.0 and sm.all_checks(['modelV2'])
        and stinger_model_supports_scc_creep(sm['modelV2'], radar_state.leadOne)):
      output_should_stop_e2e = False
    opening_gap = radar_state.leadOne.dRel >= SCC_DEPARTURE_GAP and radar_state.leadOne.vRel >= MIN_SCC_OPENING_SPEED
    min_restart_accel = MIN_RESTART_MODEL_ACCEL if confirmed_scc_restart else 0.0
    if ((confirmed_scc_restart or (queue_blend > 0.0 and opening_gap)) and v_ego <= MODEL_STOP_CAPTURE_SPEED
        and not output_should_stop_e2e and min_restart_accel <= model_action.desiredAcceleration < 0.1
        and curve_offset == 0.0 and output_a_target_mpc > 0.0 and sm.all_checks(['modelV2'])):
      # A confirmed SCC lead can leave the queue speed range before ego starts rolling.
      output_a_target_e2e = max(output_a_target_e2e, min(MAX_CREEP_ACCEL, output_a_target_mpc))

    candidates = [(output_a_target_mpc, self.mpc.source, output_should_stop_mpc),
                  (self.a_cruise, LongitudinalPlanSource.cruise, cruise_should_stop),
                  (output_a_target_e2e, LongitudinalPlanSource.e2e, output_should_stop_e2e)]

    output_a_target, self.mpc.source, _ = min(candidates, key=lambda c: c[0])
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

    pm.send('longitudinalPlan', plan_send)
