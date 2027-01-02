#!/usr/bin/env python3
import math
import numpy as np
from typing import NamedTuple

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
from openpilot.selfdrive.controls.lib.stinger_stop_and_go import (CRAWL_STOP_DECEL, CRAWL_STOP_SPEED, MAX_CREEP_SPEED, STOP_GAP, STOP_GAP_MAX,
                                                                 scc_queue_blend, stinger_radar_is_valid, stinger_stop_gap, stopping_brake,
                                                                 stinger_long_control_ready)
from openpilot.selfdrive.controls.radard import STINGER_VISION_STOP_SPEED, get_RadarState_from_vision, get_stinger_camera_leads
from openpilot.selfdrive.car.cruise import StingerCruiseTarget, V_CRUISE_MAX, V_CRUISE_UNSET
from openpilot.selfdrive.car.stinger_scc import camera_enabled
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


class LeadApproach(NamedTuple):
  track_id: int | None
  time_ns: int
  distance: float
  lateral: float
  speed: float
  relative_speed: float
  accel: float

  def matches(self, lead, time_ns):
    if self.track_id is not None and lead.radar:
      return self.track_id == lead.radarTrackId

    # Vision has no persistent ID. Project the previous range to the new
    # measurement time before comparing the two observations.
    elapsed = (time_ns - self.time_ns) * 1e-9
    expected = self.distance + self.relative_speed * elapsed
    return (elapsed >= 0.0 and abs(lead.dRel - expected) <= 5.0 and
            abs(lead.vLead - self.speed) < 2.0 and abs(lead.yRel - self.lateral) <= 1.5)


def current_vision_lead(model, v_ego):
  # radarState may be a model frame behind. Keep the raw probability and
  # position from the same observation when deciding whether to start braking.
  if not len(model.leadsV3) or not len(model.velocity.x):
    return None
  lead = model.leadsV3[0]
  if not (0.0 < lead.prob <= 1.0 and len(lead.x) and len(lead.y) and len(lead.v) and len(lead.a)):
    return None
  return log.RadarState.LeadData.new_message(**get_RadarState_from_vision(lead, v_ego, model.velocity.x[0], lead.prob))


def approach_brake(cs, lead, delay, gap):
  closing = min(cs.vEgo, max(0.0, -lead.vRel))
  required, _ = stopping_brake(closing, cs.aEgo, delay, lead.dRel, gap)
  return required


def blend_approach(v_ego, lead, accel, base):
  # Smoothstep from ordinary following to full correction for a stationary lead.
  ratio = min(1.0, max(0.0, -lead.vRel / v_ego))
  weight = ratio * ratio * (3.0 - 2.0 * ratio)
  return base + weight * (accel - base)


def stinger_approach(cs, lead, action_t, stop_distance, dt, previous: LeadApproach | None, time_ns: int) -> LeadApproach | None:
  """Rate-limit only this lead's correction, independently of the selected plan."""
  if cs.standstill or cs.vEgo <= MAX_CREEP_SPEED or lead is None or not lead.present:
    return None
  if not all(math.isfinite(x) for x in (lead.dRel, lead.yRel, lead.vLead, lead.vRel, cs.vEgo, cs.aEgo)):
    return None
  if lead.dRel <= 0.0 or lead.vRel >= 0.0 or (not lead.radar and abs(lead.yRel) > 1.5):
    return None

  continuing = previous is not None and previous.matches(lead, time_ns)
  # A weak observation can sustain a confirmed lead, never start a new one.
  if not lead.radar and not continuing and lead.modelProb <= 0.5:
    return None
  required = approach_brake(cs, lead, action_t, stop_distance)
  step = float(np.interp(cs.vEgo, J_CRUISE_BP, J_CRUISE_VALS)) * dt
  prev = min(cs.aEgo, previous.accel if continuing else 0.0)
  return LeadApproach(lead.radarTrackId if lead.radar else None, time_ns, lead.dRel, lead.yRel, lead.vLead, lead.vRel,
                      max(ACCEL_MIN, prev - step, -required))


def camera_obstacle_accel(cs, lead, delay, stop_accel, base):
  # A distinct, closer camera obstacle retains its immediate braking response.
  stopped = lead.vLead <= STINGER_VISION_STOP_SPEED
  if not stopped and (cs.vEgo <= 0.0 or lead.vRel >= 0.0):
    return None
  required = approach_brake(cs, lead, delay, STOP_DISTANCE)
  if lead.dRel > STOP_DISTANCE and required < CRAWL_STOP_DECEL:
    return None
  accel = max(stop_accel, -max(required, CRAWL_STOP_DECEL)) if cs.vEgo > 0.0 else 0.0
  if stopped and cs.vEgo <= MAX_CREEP_SPEED:
    return accel, should_stop(cs.vEgo, accel)
  return blend_approach(cs.vEgo, lead, accel, base), False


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
    self.stinger_camera_enabled = False
    self.stinger_long_active = False
    self.stinger_target = StingerCruiseTarget(dt) if self.use_stinger_scc else None
    self.stinger_params = Params() if self.stinger_target is not None else None
    self.stinger_approach: LeadApproach | None = None
    self.soft_stop = False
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
        self.stinger_camera_enabled = camera_enabled(self.stinger_params)
      self.stinger_long_active = active
      v_cruise_kph = self.stinger_target.update(car_state, v_cruise_kph, active, self.stinger_camera_enabled)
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
    approach_lead = radar_state.leadOne
    previous_approach = self.stinger_approach
    self.stinger_approach = None
    projected_gap = None
    rolling_gap = None
    queue_blend = 0.0
    vision_obstacle = None
    action_t = self.CP.longitudinalActuatorDelay + DT_MDL
    if self.CP.openpilotLongitudinalControl:
      # SCC provides a measured lead with its own speed and acceleration estimate.
      scc_lead = self.use_stinger_scc and radar_state.leadOne.present and radar_state.leadOne.radar
      scc_model_lead = None
      now_ns = max(sm.logMonoTime['carState'], sm.logMonoTime['modelV2'])
      lead_valid = (self.use_stinger_scc and radar_state.leadOne.present and stinger_radar_is_valid(sm)
                    and 0 < radar_state.mdMonoTime <= now_ns)
      approach_active = (lead_valid and not reset_state and sm['carControl'].longActive and stinger_long_control_ready(car_state)
                         and not (car_state.gasPressed or car_state.brakePressed or car_state.regenBraking or sm['controlsState'].forceDecel))
      if scc_lead and not radar_state.leadTwo.present and sm.all_checks(['modelV2']):
        scc_model_lead, obstacle = get_stinger_camera_leads(v_ego, sm['modelV2'], radar_state.leadOne)
        if not lead_valid:
          scc_model_lead = None
        if obstacle is not None:
          radar_state = log.RadarState.new_message(leadOne=radar_state.leadOne, leadTwo=obstacle,
                                                   mdMonoTime=radar_state.mdMonoTime, radarErrors=radar_state.radarErrors)
          if approach_active:
            vision_obstacle = radar_state.leadTwo
      if scc_lead and approach_active and not radar_state.leadTwo.present:
        queue_blend = scc_queue_blend(v_ego, radar_state.leadOne)
        if queue_blend > 0.0 and sm.all_checks(['modelV2']) and not sm['modelV2'].action.shouldStop:
          projected_gap = stinger_stop_gap(car_state, self.CP, radar_state.leadOne, now_ns - radar_state.mdMonoTime)
      stop_distance = STOP_DISTANCE - queue_blend * (STOP_DISTANCE - STOP_GAP)
      if approach_active:
        sample_time = radar_state.mdMonoTime
        if not scc_lead:
          sample_time = sm.logMonoTime['modelV2']
          approach_lead = current_vision_lead(sm['modelV2'], v_ego) if sm.all_checks(['modelV2']) else None
        self.stinger_approach = stinger_approach(car_state, approach_lead, action_t, stop_distance, self.dt, previous_approach, sample_time)
      danger_factor = LEAD_DANGER_FACTOR + queue_blend * (1.0 - LEAD_DANGER_FACTOR)
      # Use measured speed without tracking the earlier, stronger braking trajectory during the final approach.
      if v_ego > CRAWL_STOP_SPEED and sm['controlsState'].longControlState == LongCtrlState.pid:
        rolling_gap = projected_gap
      track_previous = prev_accel_constraint and (rolling_gap is None or self.output_a_target >= 0.0)
      self.mpc.set_weights(track_previous, personality=personality)
      self.mpc.set_cur_state(v_ego if rolling_gap is not None else self.v_desired_filter.x, self.output_a_target)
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
    # Do not keep creeping just to close the last few centimetres.
    if rolling_gap is not None and rolling_gap > STOP_GAP_MAX and output_a_target_mpc > -CRAWL_STOP_DECEL:
      output_should_stop_mpc = False
    curve_offset = self.curve_speed.update(sm['modelV2'], sm['vehicleParameters'].roll)
    model_action = sm['modelV2'].action
    output_a_target_e2e = model_action.desiredAcceleration + curve_offset
    output_should_stop_e2e = model_action.shouldStop

    self.a_cruise = get_cruise_accel(v_cruise, self.v_desired_filter.x, self.a_cruise, self.output_a_target, self.dt, a_cruise_min)
    cruise_should_stop = should_stop(v_ego, self.a_cruise)

    output_a_target_e2e = self.accel_boost.update(sm, output_a_target_e2e, curve_offset)

    candidates = [(output_a_target_mpc, self.mpc.source, output_should_stop_mpc),
                  (self.a_cruise, LongitudinalPlanSource.cruise, cruise_should_stop),
                  (output_a_target_e2e, LongitudinalPlanSource.e2e, output_should_stop_e2e)]

    base = min(c[0] for c in candidates)
    if self.stinger_approach is not None:
      accel = blend_approach(v_ego, approach_lead, self.stinger_approach.accel, base)
      candidates.append((accel, LongitudinalPlanSource.lead0, False))
    if vision_obstacle is not None:
      camera = camera_obstacle_accel(car_state, vision_obstacle, action_t, self.CP.stopAccel, base)
      if camera is not None:
        candidates.append((camera[0], LongitudinalPlanSource.lead1, camera[1]))

    output_a_target, self.mpc.source, _ = min(candidates, key=lambda c: c[0])
    self.output_should_stop = any(should_stop for _, _, should_stop in candidates)
    self.output_a_target = np.clip(output_a_target, ACCEL_MIN, ACCEL_MAX)
    self.soft_stop = bool(projected_gap is not None and STOP_GAP <= projected_gap <= STOP_GAP_MAX
                          and output_should_stop_mpc and not cruise_should_stop and self.output_a_target > -CRAWL_STOP_DECEL)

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
    longitudinalPlan.stingerSoftStop = self.soft_stop
    longitudinalPlan.allowBrake = True
    # The zone cap remains in effect even when the driver selects a lower cruise speed.
    if self.stinger_target is not None:
      longitudinalPlan.stingerCameraLimitKph = self.stinger_target.camera_limit

    pm.send('longitudinalPlan', plan_send)
