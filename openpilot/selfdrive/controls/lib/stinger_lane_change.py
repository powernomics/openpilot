"""
Copyright (c) 2021-, Haibin Wen, rav4kumar, sunnypilot, and a number of other contributors.
Adapted from sunnypilot 0e7e5be1947d5260344c78ff1bd01300ba07ff37
(desire_helper.py, auto_lane_change.py, relc.py). See openpilot/sunnypilot/LICENSE.md.
"""
import math

import numpy as np

from openpilot.cereal import log
from openpilot.common.constants import CV
from openpilot.common.realtime import DT_MDL

LaneChangeState = log.LaneChangeState
LaneChangeDirection = log.LaneChangeDirection
# Match CarState.vEgo's Float32 representation at exactly 30 km/h.
LANE_CHANGE_SPEED_MIN = float(np.float32(30 * CV.KPH_TO_MS))
LANE_CHANGE_TIME_MAX = 10.
LANE_CHANGE_START_TIME = 0.5


class AutoLaneChangeMode:
  OFF = -1
  NUDGE = 0  # default
  NUDGELESS = 1
  HALF_SECOND = 2
  ONE_SECOND = 3
  TWO_SECONDS = 4
  THREE_SECONDS = 5


AUTO_LANE_CHANGE_TIMER = {
  AutoLaneChangeMode.OFF: 0.0,            # Off
  AutoLaneChangeMode.NUDGE: 0.0,          # Nudge
  AutoLaneChangeMode.NUDGELESS: 0.05,     # Nudgeless
  AutoLaneChangeMode.HALF_SECOND: 0.5,    # 0.5-second delay
  AutoLaneChangeMode.ONE_SECOND: 1.0,     # 1-second delay
  AutoLaneChangeMode.TWO_SECONDS: 2.0,    # 2-second delay
  AutoLaneChangeMode.THREE_SECONDS: 3.0,  # 3-second delay
}

ONE_SECOND_DELAY = -1
EDGE_DELAY = -2


class AutoLaneChangeController:
  def __init__(self, desire_helper, delay_ms):
    self.DH = desire_helper

    self.lane_change_wait_timer = 0.0
    self.lane_change_delay = 0.0

    self.lane_change_set_timer = {
      500: AutoLaneChangeMode.HALF_SECOND,
      1000: AutoLaneChangeMode.ONE_SECOND,
      2000: AutoLaneChangeMode.TWO_SECONDS,
      3000: AutoLaneChangeMode.THREE_SECONDS,
    }[delay_ms]
    self.lane_change_bsm_delay = False

    self.prev_brake_pressed = False
    self.auto_lane_change_allowed = False
    self.prev_lane_change = False
    self.lane_change_blocked = False

  def reset(self) -> None:
    # Auto reset if parent state indicates we should
    if self.DH.lane_change_state == log.LaneChangeState.off and \
       self.DH.lane_change_direction == log.LaneChangeDirection.none:
      self.lane_change_wait_timer = 0.0
      self.prev_brake_pressed = False
      self.prev_lane_change = False

  def update_lane_change_timers(self, blindspot_detected: bool, edge_detected: bool) -> None:
    self.lane_change_delay = AUTO_LANE_CHANGE_TIMER.get(self.lane_change_set_timer,
                                                        AUTO_LANE_CHANGE_TIMER[AutoLaneChangeMode.NUDGE])

    self.lane_change_wait_timer += DT_MDL

    if self.lane_change_bsm_delay and blindspot_detected and self.lane_change_delay > 0:
      if self.lane_change_delay == AUTO_LANE_CHANGE_TIMER[AutoLaneChangeMode.NUDGELESS]:
        self.lane_change_wait_timer = ONE_SECOND_DELAY
      else:
        self.lane_change_wait_timer = self.lane_change_delay + ONE_SECOND_DELAY

    if edge_detected and self.lane_change_delay > 0:
      if self.lane_change_delay == AUTO_LANE_CHANGE_TIMER[AutoLaneChangeMode.NUDGELESS]:
        self.lane_change_wait_timer = min(self.lane_change_wait_timer, EDGE_DELAY)
      else:
        self.lane_change_wait_timer = min(self.lane_change_wait_timer, self.lane_change_delay + EDGE_DELAY)

  def update_allowed(self) -> bool:
    # Auto lane change allowed if:
    # 1. A valid delay is set (non-zero)
    # 2. Brake wasn't previously pressed
    # 3. We've waited long enough

    if self.lane_change_set_timer in (AutoLaneChangeMode.OFF, AutoLaneChangeMode.NUDGE):
      return False

    if self.prev_brake_pressed:
      return False

    if self.prev_lane_change:
      return False

    return bool(self.lane_change_wait_timer > self.lane_change_delay)

  def update_lane_change(self, blindspot_detected: bool, edge_detected: bool, brake_pressed: bool,
                         torque_applied: bool = False) -> None:
    if brake_pressed and not self.prev_brake_pressed:
      self.prev_brake_pressed = brake_pressed

    self.update_lane_change_timers(blindspot_detected, edge_detected)

    self.auto_lane_change_allowed = self.update_allowed()

    # BSM always blocks. Edge blocks auto mode but nudge can override.
    if blindspot_detected:
      self.lane_change_blocked = True
    elif edge_detected:
      self.lane_change_blocked = not torque_applied
    else:
      self.lane_change_blocked = False

  def update_state(self):
    if self.DH.lane_change_state == log.LaneChangeState.laneChangeStarting:
      self.prev_lane_change = True

    self.reset()


NEARSIDE_PROB = 0.2
EDGE_PROB = 0.35
EDGE_REACTION_TIME = 1.0
EDGE_CLEAR_TIME = 0.3
MIN_SPEED = LANE_CHANGE_SPEED_MIN
VEHICLE_EDGE_MARGIN = 1.08
EDGE_CLEARANCE = 3.7


class RoadEdgeLaneChangeController:
  def __init__(self, enabled):
    self.enabled = enabled
    self.left_edge_detected = False
    self.right_edge_detected = False
    self.left_edge_timer = 0.0
    self.right_edge_timer = 0.0
    self.left_clear_timer = 0.0
    self.right_clear_timer = 0.0

  def reset(self) -> None:
    self.left_edge_detected = False
    self.right_edge_detected = False
    self.left_edge_timer = 0.0
    self.right_edge_timer = 0.0
    self.left_clear_timer = 0.0
    self.right_clear_timer = 0.0

  def update(self, road_edge_stds, lane_line_probs, v_ego: float, road_edges=None) -> None:
    if not self.enabled or v_ego < MIN_SPEED:
      self.reset()
      return

    left_edge_prob = np.clip(1.0 - road_edge_stds[0], 0.0, 1.0)
    right_edge_prob = np.clip(1.0 - road_edge_stds[1], 0.0, 1.0)
    left_lane_prob = lane_line_probs[0]
    right_lane_prob = lane_line_probs[3]

    if road_edges is not None and len(road_edges) == 2 and len(road_edges[0].y) > 0 and len(road_edges[1].y) > 0:
      left_clearance = abs(road_edges[0].y[0]) - VEHICLE_EDGE_MARGIN
      right_clearance = abs(road_edges[1].y[0]) - VEHICLE_EDGE_MARGIN
    else:
      left_clearance = 0.0
      right_clearance = 0.0

    left_cond = left_edge_prob > EDGE_PROB and left_lane_prob < NEARSIDE_PROB and left_clearance < EDGE_CLEARANCE
    right_cond = right_edge_prob > EDGE_PROB and right_lane_prob < NEARSIDE_PROB and right_clearance < EDGE_CLEARANCE

    if left_cond:
      self.left_edge_timer = min(self.left_edge_timer + DT_MDL, EDGE_REACTION_TIME + EDGE_CLEAR_TIME)
      self.left_clear_timer = 0.0
      if self.left_edge_timer > EDGE_REACTION_TIME:
        self.left_edge_detected = True
    else:
      self.left_clear_timer += DT_MDL
      if self.left_clear_timer > EDGE_CLEAR_TIME:
        self.left_edge_timer = 0.0
        self.left_edge_detected = False

    if right_cond:
      self.right_edge_timer = min(self.right_edge_timer + DT_MDL, EDGE_REACTION_TIME + EDGE_CLEAR_TIME)
      self.right_clear_timer = 0.0
      if self.right_edge_timer > EDGE_REACTION_TIME:
        self.right_edge_detected = True
    else:
      self.right_clear_timer += DT_MDL
      if self.right_clear_timer > EDGE_CLEAR_TIME:
        self.right_edge_timer = 0.0
        self.right_edge_detected = False


class StingerLaneChange:
  def __init__(self, delay_ms, road_edge):
    self.lane_change_state = LaneChangeState.off
    self.lane_change_direction = LaneChangeDirection.none
    self.lane_change_timer = 0.0
    self.prev_one_blinker = False
    self.left_yellow_seen = False
    self.prev_steering_pressed = False
    self.steering_pressed = False
    self.desire = log.Desire.none
    self.alc = AutoLaneChangeController(self, delay_ms)
    self.edge = RoadEdgeLaneChangeController(road_edge)

  @staticmethod
  def get_lane_change_direction(CS):
    return LaneChangeDirection.left if CS.leftBlinker else LaneChangeDirection.right

  def update(self, carstate, lateral_active, lane_change_prob, left_edge_detected=False, right_edge_detected=False,
             left_yellow_detected=False):
    v_ego = carstate.vEgo
    one_blinker = carstate.leftBlinker != carstate.rightBlinker
    below_lane_change_speed = v_ego < LANE_CHANGE_SPEED_MIN

    # Hold a detection through gaps in the line for this left signal only.
    if not carstate.leftBlinker or carstate.steeringPressed:
      self.left_yellow_seen = False
    elif one_blinker and left_yellow_detected:
      self.left_yellow_seen = True

    # only count steering presses that start after engaging
    self.steering_pressed = lateral_active and carstate.steeringPressed and (self.steering_pressed or not self.prev_steering_pressed)
    self.prev_steering_pressed = carstate.steeringPressed

    if not lateral_active or self.lane_change_timer > LANE_CHANGE_TIME_MAX or self.alc.lane_change_set_timer == AutoLaneChangeMode.OFF:
      self.lane_change_state = LaneChangeState.off
      self.lane_change_direction = LaneChangeDirection.none
      self.lane_change_timer = 0.0
    else:
      if self.lane_change_state == LaneChangeState.off and one_blinker and not self.prev_one_blinker and not below_lane_change_speed:
        self.lane_change_state = LaneChangeState.preLaneChange
        self.lane_change_timer = 0.0
        # Initialize lane change direction to prevent UI alert flicker
        self.lane_change_direction = self.get_lane_change_direction(carstate)

      elif self.lane_change_state == LaneChangeState.preLaneChange:
        # Update lane change direction
        self.lane_change_direction = self.get_lane_change_direction(carstate)

        torque_applied = self.steering_pressed and \
                         ((carstate.steeringTorque > 0 and self.lane_change_direction == LaneChangeDirection.left) or
                          (carstate.steeringTorque < 0 and self.lane_change_direction == LaneChangeDirection.right))

        blindspot_detected = ((carstate.leftBlindspot and self.lane_change_direction == LaneChangeDirection.left) or
                              (carstate.rightBlindspot and self.lane_change_direction == LaneChangeDirection.right))

        edge_detected = ((left_edge_detected and self.lane_change_direction == LaneChangeDirection.left) or
                         (right_edge_detected and self.lane_change_direction == LaneChangeDirection.right))

        self.alc.update_lane_change(blindspot_detected, edge_detected, carstate.brakePressed, torque_applied)

        if not one_blinker or below_lane_change_speed:
          self.lane_change_state = LaneChangeState.off
          self.lane_change_direction = LaneChangeDirection.none
          self.lane_change_timer = 0.0
        elif (torque_applied or (self.alc.auto_lane_change_allowed and not self.left_yellow_seen)) and not self.alc.lane_change_blocked:
          self.lane_change_state = LaneChangeState.laneChangeStarting
          self.lane_change_timer = 0.0

      elif self.lane_change_state == LaneChangeState.laneChangeStarting:
        self.lane_change_timer += DT_MDL

        if lane_change_prob < 0.02 and self.lane_change_timer >= LANE_CHANGE_START_TIME:
          self.lane_change_timer = 0.0
          if one_blinker:
            self.lane_change_state = LaneChangeState.preLaneChange
            self.lane_change_direction = self.get_lane_change_direction(carstate)
          else:
            self.lane_change_state = LaneChangeState.off
            self.lane_change_direction = LaneChangeDirection.none

    self.prev_one_blinker = one_blinker and lateral_active

    self.desire = log.Desire.none
    if self.lane_change_state == LaneChangeState.laneChangeStarting:
      if self.lane_change_direction == LaneChangeDirection.left:
        self.desire = log.Desire.laneChangeLeft
      elif self.lane_change_direction == LaneChangeDirection.right:
        self.desire = log.Desire.laneChangeRight

    self.alc.update_state()

  def update_model(self, cs, lateral_active, lane_change_prob, model):
    self.edge.update(model.roadEdgeStds, model.laneLineProbs, cs.vEgo, model.roadEdges)
    self.update(cs, lateral_active, lane_change_prob, self.edge.left_edge_detected, self.edge.right_edge_detected,
                left_yellow_detected=model.meta.stingerYellowDetected)
    model.meta.stingerLaneStatus = self.status(cs, lateral_active)

  def status(self, cs, lateral_active):
    if self.lane_change_state == LaneChangeState.laneChangeStarting:
      side = "좌측" if self.lane_change_direction == LaneChangeDirection.left else "우측"
      return f"{side} 차선변경 중"
    if cs.leftBlinker == cs.rightBlinker:
      return ""
    side = "좌측" if cs.leftBlinker else "우측"
    if not lateral_active:
      return "차선변경 불가 · 조향보조 꺼짐"
    if cs.vEgo < LANE_CHANGE_SPEED_MIN:
      return "차선변경 · 30km/h 이상에서 가능"
    if self.lane_change_state == LaneChangeState.off:
      return "차선변경 · 방향지시등 다시 켜세요"
    if self.alc.prev_lane_change:
      return "추가 변경 시 방향지시등 다시 켜세요"
    if (cs.leftBlindspot if cs.leftBlinker else cs.rightBlindspot):
      return f"{side} 후측방 차량 감지"
    if (self.edge.left_edge_detected if cs.leftBlinker else self.edge.right_edge_detected):
      return f"{side} 도로 가장자리 감지"
    if self.alc.prev_brake_pressed:
      return "브레이크 입력 · 자동변경 해제"
    if cs.leftBlinker and self.left_yellow_seen:
      return "좌측 황색선 감지 · 자동변경 차단"
    delay = AUTO_LANE_CHANGE_TIMER[self.alc.lane_change_set_timer]
    remaining = max(0., delay - self.alc.lane_change_wait_timer)
    return f"{side} 차선변경 대기 {math.ceil(remaining * 10) / 10:g}초"
