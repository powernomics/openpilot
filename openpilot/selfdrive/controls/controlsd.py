#!/usr/bin/env python3
import math
from numbers import Number

from openpilot.cereal import log
from opendbc.car.structs import car
import openpilot.cereal.messaging as messaging
from openpilot.common.constants import CV
from openpilot.common.params import Params
from openpilot.common.realtime import config_realtime_process, DT_CTRL, Priority, Ratekeeper
from openpilot.common.swaglog import cloudlog

from opendbc.car.car_helpers import interfaces
from opendbc.car.hyundai.values import CAR as HYUNDAI
from opendbc.car.vehicle_model import VehicleModel
from openpilot.selfdrive.car.scc_following import scc_following_bars, stinger_long_control_ready, uses_scc_following
from openpilot.selfdrive.controls.lib.drive_helpers import clip_curvature, smooth_value
from openpilot.selfdrive.controls.lib.latcontrol import LatControl
from openpilot.selfdrive.controls.lib.latcontrol_pid import LatControlPID
from openpilot.selfdrive.controls.lib.latcontrol_angle import LatControlAngle, STEER_ANGLE_SATURATION_THRESHOLD
from openpilot.selfdrive.controls.lib.latcontrol_curvature import LatControlCurvature
from openpilot.selfdrive.controls.lib.latcontrol_torque import LatControlTorque
from openpilot.selfdrive.controls.lib.longcontrol import LongControl
from openpilot.selfdrive.controls.lib.stinger_lane_centering import StingerLaneCentering
from openpilot.selfdrive.controls.lib.stinger_manual_steering import StingerManualSteering
from openpilot.selfdrive.controls.lib.stinger_stop_and_go import (GAP_CORRECTION_BRAKE_RELEASE, MAX_LEAD_AGE_NS,
                                                                 StingerStopAndGo, stinger_scc_control_lead)
from openpilot.selfdrive.controls.radard import stinger_model_supports_scc_creep
from openpilot.selfdrive.modeld.modeld import LAT_SMOOTH_SECONDS
from openpilot.selfdrive.locationd.helpers import PoseCalibrator, Pose

State = log.SelfdriveState.OpenpilotState
LaneChangeState = log.LaneChangeState
LaneChangeDirection = log.LaneChangeDirection
ButtonType = car.CarState.ButtonEvent.Type

ACTUATOR_FIELDS = tuple(car.CarControl.Actuators.schema.fields.keys())
STINGER_OPEN_ROAD_ACCEL = 1.0  # m/s²
STINGER_OPEN_ROAD_ACCEL_RATE = 0.6  # m/s³
STINGER_LANE_SMOOTH_REFERENCE_SPEED = 45 * CV.KPH_TO_MS
STINGER_LANE_SMOOTH_FULL_SPEED = 115 * CV.KPH_TO_MS
STINGER_LANE_SMOOTH_MIN_SECONDS = 0.004
STINGER_LANE_SMOOTH_MAX_SECONDS = 0.08


def smooth_stinger_lane_curvature(v_ego: float, previous: float, target: float) -> float:
  if v_ego <= 0.0 or not all(map(math.isfinite, (v_ego, previous, target))):
    return target

  # Keep tight turns out of the filter at low speeds, where lateral acceleration alone is small.
  speed_squared = max(v_ego, STINGER_LANE_SMOOTH_REFERENCE_SPEED) ** 2
  correction = abs(target - previous) * speed_squared
  lateral_accel = max(abs(previous), abs(target)) * speed_squared
  if correction >= 0.20 or lateral_accel >= 0.60:
    return target

  speed_weight = min(1.0, v_ego / STINGER_LANE_SMOOTH_FULL_SPEED) ** 2
  speed_time_constant = STINGER_LANE_SMOOTH_MIN_SECONDS + speed_weight * (STINGER_LANE_SMOOTH_MAX_SECONDS - STINGER_LANE_SMOOTH_MIN_SECONDS)
  correction_weight = min(1.0, (0.20 - correction) / 0.12)
  straight_weight = min(1.0, (0.60 - lateral_accel) / 0.30)
  time_constant = speed_time_constant * correction_weight * straight_weight
  return float(smooth_value(target, previous, time_constant, dt=DT_CTRL))


class Controls:
  def __init__(self) -> None:
    self.params = Params()
    cloudlog.info("controlsd is waiting for CarParams")
    self.CP = messaging.log_from_bytes(self.params.get("CarParams", block=True), car.CarParams)
    cloudlog.info("controlsd got CarParams")

    self.CI = interfaces[self.CP.carFingerprint](self.CP)

    services = ['lateralDelay', 'vehicleParameters', 'lateralTorqueParameters', 'modelV2', 'selfdriveState',
                'extrinsicsCalibration', 'deviceMotion', 'longitudinalPlan', 'lateralManeuverPlan', 'carState', 'carOutput',
                'driverMonitoringState', 'onroadEvents', 'driverAssistance']
    self.stinger_stop_and_go = None
    if self.CP.openpilotLongitudinalControl and uses_scc_following(self.CP):
      self.stinger_stop_and_go = StingerStopAndGo(self.CP, prefer_scc=True)
      services.extend(['radarState', 'radarTracks'])
    self.sm = messaging.SubMaster([*services, 'selfdriveStateSP'], poll='selfdriveState')
    self.pm = messaging.PubMaster(['carControl', 'controlsState'])

    self.steer_limited_by_safety = False
    self.curvature = 0.0
    self.desired_curvature = 0.0
    self.stinger_lane_centering = StingerLaneCentering() if self.CP.carFingerprint == HYUNDAI.KIA_STINGER else None
    self.stinger_manual_steering = StingerManualSteering() if self.CP.carFingerprint == HYUNDAI.KIA_STINGER else None

    self.pose_calibrator = PoseCalibrator()
    self.calibrated_pose: Pose | None = None

    self.LoC = LongControl(self.CP)
    self.VM = VehicleModel(self.CP)
    self.LaC: LatControl
    if self.CP.steerControlType == car.CarParams.SteerControlType.angle:
      self.LaC = LatControlAngle(self.CP, self.CI, DT_CTRL)
    elif self.CP.steerControlType == car.CarParams.SteerControlType.curvature:
      self.LaC = LatControlCurvature(self.CP, self.CI, DT_CTRL)
    elif self.CP.lateralTuning.which() == 'pid':
      self.LaC = LatControlPID(self.CP, self.CI, DT_CTRL)
    elif self.CP.lateralTuning.which() == 'torque':
      self.LaC = LatControlTorque(self.CP, self.CI, DT_CTRL)

  def update(self):
    self.sm.update(15)
    if self.sm.updated["extrinsicsCalibration"]:
      self.pose_calibrator.feed_extrinsics_calibration(self.sm['extrinsicsCalibration'])
    if self.sm.updated["deviceMotion"]:
      device_motion = Pose.from_device_motion(self.sm['deviceMotion'])
      self.calibrated_pose = self.pose_calibrator.build_calibrated_pose(device_motion)

  def state_control(self):
    CS = self.sm['carState']

    # Update VehicleModel
    lp = self.sm['vehicleParameters']
    x = max(lp.stiffnessFactor, 0.1)
    sr = max(lp.steerRatio, 0.1)
    self.VM.update_params(x, sr)

    steer_angle_without_offset = math.radians(CS.steeringAngleDeg - lp.angleOffsetDeg)
    self.curvature = -self.VM.calc_curvature(steer_angle_without_offset, CS.vEgo, lp.roll)

    # Update Torque Params
    if isinstance(self.LaC, LatControlTorque):
      torque_params = self.sm['lateralTorqueParameters']
      if self.sm.all_checks(['lateralTorqueParameters']) and torque_params.useParams:
        self.LaC.update_torque_parameters(torque_params.latAccelFactorFiltered, torque_params.latAccelOffsetFiltered,
                                           torque_params.frictionCoefficientFiltered)

    long_plan = self.sm['longitudinalPlan']
    model_v2 = self.sm['modelV2']

    CC = car.CarControl.new_message()
    CC.enabled = self.sm['selfdriveState'].enabled

    # Check which actuators can be enabled
    standstill = abs(CS.vEgo) <= max(self.CP.minSteerSpeed, 0.3) or CS.standstill
    mads = self.sm['selfdriveStateSP'].mads
    lat_active = mads.active if mads.available else self.sm['selfdriveState'].active
    CC.latActive = lat_active and not CS.steerFaultTemporary and not CS.steerFaultPermanent and \
                   (not standstill or self.CP.steerAtStandstill)
    steering_limited = self.steer_limited_by_safety
    if self.stinger_manual_steering is not None:
      CC.latActive = self.stinger_manual_steering.update(
        CS, mads.available and mads.enabled, CC.latActive,
        self.sm.all_checks(['carState', 'selfdriveStateSP']), self.sm.updated['carState'])
      steering_limited = steering_limited or self.stinger_manual_steering.limiting
    CC.longActive = CC.enabled and not any(e.overrideLongitudinal for e in self.sm['onroadEvents']) and self.CP.openpilotLongitudinalControl
    if self.stinger_stop_and_go is not None:
      CC.longActive = CC.longActive and stinger_long_control_ready(CS)

    actuators = CC.actuators
    actuators.longControlState = self.LoC.long_control_state

    # Enable blinkers while lane changing
    if model_v2.meta.laneChangeState != LaneChangeState.off:
      CC.leftBlinker = model_v2.meta.laneChangeDirection == LaneChangeDirection.left
      CC.rightBlinker = model_v2.meta.laneChangeDirection == LaneChangeDirection.right

    if not CC.latActive:
      self.LaC.reset()
    if not CC.longActive:
      self.LoC.reset()

    # accel PID loop
    pid_accel_limits = self.CI.get_pid_accel_limits(self.CP, CS.vEgo, CS.vCruise * CV.KPH_TO_MS)
    a_target, should_stop = long_plan.aTarget, long_plan.shouldStop
    accel_cap = None
    if self.stinger_stop_and_go is not None:
      radar_state = self.sm['radarState']
      model_time_ns = self.sm.logMonoTime['modelV2']
      now_ns = max(self.sm.logMonoTime['carState'], model_time_ns, self.sm.logMonoTime['radarTracks'])
      lead, lead_time_ns = stinger_scc_control_lead(self.sm, CS.vEgo, now_ns)
      model_action = model_v2.action if self.sm.all_checks(['modelV2']) else None
      resume_requested = self.sm.updated['carState'] and any(
        button.pressed and button.type in (ButtonType.accelCruise, ButtonType.resumeCruise) for button in CS.buttonEvents)
      plan_permits_restart = (math.isfinite(a_target) and a_target > 0.0 and not should_stop
                              and self.sm.all_checks(['longitudinalPlan']) and long_plan.modelMonoTime > 0
                              and 0 <= now_ns - long_plan.modelMonoTime <= MAX_LEAD_AGE_NS)
      model_creep_ok = model_action is not None and lead is not None and stinger_model_supports_scc_creep(model_v2, lead)
      accel_cap, hold_stop = self.stinger_stop_and_go.update(CS, CC.longActive, lead, lead_time_ns, now_ns,
                                                            model_action=model_action, model_time_ns=model_time_ns,
                                                            resume_requested=resume_requested, plan_permits_restart=plan_permits_restart,
                                                            model_creep_ok=model_creep_ok)
      if (CC.longActive and math.isfinite(a_target) and a_target > 0.0
          and not (radar_state.leadOne.present or radar_state.leadTwo.present or should_stop or hold_stop)):
        open_road_cap = min(STINGER_OPEN_ROAD_ACCEL, max(0.0, self.LoC.last_output_accel) + STINGER_OPEN_ROAD_ACCEL_RATE * DT_CTRL)
        accel_cap = open_road_cap if accel_cap is None else min(accel_cap, open_road_cap)
      if accel_cap is not None:
        if self.stinger_stop_and_go.correcting_gap and not (should_stop or hold_stop):
          release_limit = self.LoC.last_output_accel + GAP_CORRECTION_BRAKE_RELEASE * DT_CTRL
          accel_cap = min(accel_cap, release_limit)
        a_target = min(a_target, accel_cap) if math.isfinite(a_target) else accel_cap
      should_stop = should_stop or hold_stop
    actuators.accel = float(self.LoC.update(CC.longActive, CS, a_target, should_stop, pid_accel_limits, accel_cap=accel_cap))

    # Steering PID loop and lateral MPC
    # Reset desired curvature to current to avoid violating the limits on engage
    if self.sm.valid['lateralManeuverPlan']:
      new_desired_curvature = self.sm['lateralManeuverPlan'].desiredCurvature if CC.latActive else self.curvature
    else:
      new_desired_curvature = model_v2.action.desiredCurvature if CC.latActive else self.curvature
    if self.stinger_lane_centering is not None:
      if (CC.latActive and CS.canValid and not self.sm.valid['lateralManeuverPlan']
          and model_v2.meta.laneChangeState == LaneChangeState.off and not model_v2.meta.hardBrakePredicted
          and self.sm.all_checks(['modelV2', 'carState'])
          and not (CS.steeringPressed or CS.leftBlinker or CS.rightBlinker or steering_limited)):
        model_time_ns = self.sm.logMonoTime['modelV2']
        now_ns = max(model_time_ns, self.sm.logMonoTime['carState'], self.sm.logMonoTime['selfdriveState'])
        new_desired_curvature = self.stinger_lane_centering.update(model_v2, CS.vEgo, new_desired_curvature, model_time_ns, now_ns)
        new_desired_curvature = smooth_stinger_lane_curvature(CS.vEgo, self.desired_curvature, new_desired_curvature)
      else:
        self.stinger_lane_centering.reset()
    self.desired_curvature, curvature_limited = clip_curvature(CS.vEgo, self.desired_curvature, new_desired_curvature, lp.roll)
    lat_delay = self.sm["lateralDelay"].lateralDelay + LAT_SMOOTH_SECONDS

    actuators.curvature = self.desired_curvature
    steer, lateral_output, lac_log = self.LaC.update(CC.latActive, CS, self.VM, lp,
                                                     steering_limited, self.desired_curvature,
                                                     curvature_limited, lat_delay)
    if self.stinger_manual_steering is not None:
      steer = self.stinger_manual_steering.limit_torque(steer)
    actuators.torque = float(steer)
    if self.CP.steerControlType == car.CarParams.SteerControlType.curvature:
      actuators.curvature = float(lateral_output)
    else:
      actuators.steeringAngleDeg = float(lateral_output)
    # Ensure no NaNs/Infs
    for p in ACTUATOR_FIELDS:
      attr = getattr(actuators, p)
      if not isinstance(attr, Number):
        continue

      if not math.isfinite(attr):
        cloudlog.error(f"actuators.{p} not finite {actuators.to_dict()}")
        setattr(actuators, p, 0.0)

    return CC, lac_log

  def publish(self, CC, lac_log):
    CS = self.sm['carState']

    # Orientation and angle rates can be useful for carcontroller
    # Only calibrated (car) frame is relevant for the carcontroller
    CC.currentCurvature = self.curvature
    if self.calibrated_pose is not None:
      CC.orientationNED = self.calibrated_pose.orientation.xyz.tolist()
      CC.angularVelocity = self.calibrated_pose.angular_velocity.xyz.tolist()

    CC.cruiseControl.override = CC.enabled and not CC.longActive and self.CP.openpilotLongitudinalControl
    CC.cruiseControl.cancel = CS.cruiseState.enabled and (not CC.enabled or not self.CP.pcmCruise)
    CC.cruiseControl.resume = CC.enabled and CS.cruiseState.standstill and not self.sm['longitudinalPlan'].shouldStop

    hudControl = CC.hudControl
    hudControl.setSpeed = float(CS.vCruiseCluster * CV.KPH_TO_MS)
    hudControl.speedVisible = CC.enabled
    hudControl.lanesVisible = CC.enabled
    hudControl.leadVisible = self.sm['longitudinalPlan'].hasLead
    if uses_scc_following(self.CP):
      hudControl.leadDistanceBars = scc_following_bars(CS.cruiseState.leadDistanceBars)
    else:
      hudControl.leadDistanceBars = self.sm['selfdriveState'].personality.raw + 1
    hudControl.visualAlert = self.sm['selfdriveState'].alertHudVisual

    hudControl.rightLaneVisible = True
    hudControl.leftLaneVisible = True
    if self.sm.valid['driverAssistance']:
      hudControl.leftLaneDepart = self.sm['driverAssistance'].leftLaneDeparture
      hudControl.rightLaneDepart = self.sm['driverAssistance'].rightLaneDeparture

    if self.sm['selfdriveState'].active:
      CO = self.sm['carOutput']
      if self.CP.steerControlType == car.CarParams.SteerControlType.angle:
        self.steer_limited_by_safety = abs(CC.actuators.steeringAngleDeg - CO.actuatorsOutput.steeringAngleDeg) > \
                                              STEER_ANGLE_SATURATION_THRESHOLD
      else:
        self.steer_limited_by_safety = abs(CC.actuators.torque - CO.actuatorsOutput.torque) > 1e-2

    # TODO: both controlsState and carControl valids should be set by
    #       sm.all_checks(), but this creates a circular dependency

    # controlsState
    dat = messaging.new_message('controlsState')
    dat.valid = CS.canValid
    cs = dat.controlsState

    cs.curvature = self.curvature
    cs.longitudinalPlanMonoTime = self.sm.logMonoTime['longitudinalPlan']
    cs.lateralPlanMonoTime = self.sm.logMonoTime['modelV2']
    cs.desiredCurvature = self.desired_curvature
    cs.longControlState = self.LoC.long_control_state
    if self.stinger_stop_and_go is not None:
      cs.stingerSccRestartLeadId = self.stinger_stop_and_go.scc_restart_lead_id
    cs.upAccelCmd = float(self.LoC.pid.p)
    cs.uiAccelCmd = float(self.LoC.pid.i)
    cs.ufAccelCmd = float(self.LoC.pid.f)
    cs.forceDecel = bool(self.sm['driverMonitoringState'].noResponseForceDecel or
                         (self.sm['selfdriveState'].state == State.softDisabling))

    # trigger the car's stock driver monitoring escalation
    CC.driverMonitoringEscalation = cs.forceDecel

    lat_tuning = self.CP.lateralTuning.which()
    if self.CP.steerControlType == car.CarParams.SteerControlType.angle:
      cs.lateralControlState.angleState = lac_log
    elif self.CP.steerControlType == car.CarParams.SteerControlType.curvature:
      cs.lateralControlState.curvatureState = lac_log
    elif lat_tuning == 'pid':
      cs.lateralControlState.pidState = lac_log
    elif lat_tuning == 'torque':
      cs.lateralControlState.torqueState = lac_log

    self.pm.send('controlsState', dat)

    # carControl
    cc_send = messaging.new_message('carControl')
    cc_send.valid = CS.canValid
    cc_send.carControl = CC
    self.pm.send('carControl', cc_send)

  def run(self):
    rk = Ratekeeper(100, print_delay_threshold=None)
    while True:
      self.update()
      CC, lac_log = self.state_control()
      self.publish(CC, lac_log)
      rk.monitor_time()


def main():
  config_realtime_process(4, Priority.CTRL_HIGH)
  controls = Controls()
  controls.run()


if __name__ == "__main__":
  main()
