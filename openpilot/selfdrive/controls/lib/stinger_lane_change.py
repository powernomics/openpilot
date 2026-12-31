"""
Copyright (c) 2021-, Haibin Wen, rav4kumar, sunnypilot, and a number of other contributors.
Adapted from sunnypilot 0e7e5be1947d5260344c78ff1bd01300ba07ff37
(desire_helper.py, auto_lane_change.py, relc.py). See openpilot/sunnypilot/LICENSE.md.
"""
import math

import numpy as np

from openpilot.common.constants import CV
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper, LaneChangeDirection, LaneChangeState

# Match CarState.vEgo's Float32 representation at exactly 30 km/h.
LANE_CHANGE_SPEED_MIN = float(np.float32(30 * CV.KPH_TO_MS))

NEARSIDE_PROB = 0.2
EDGE_PROB = 0.35
EDGE_REACTION_TIME = 1.0
EDGE_CLEAR_TIME = 0.3
VEHICLE_EDGE_MARGIN = 1.08
EDGE_CLEARANCE = 3.7


class RoadEdgeLaneChangeController:
  def __init__(self):
    self.reset()

  def reset(self) -> None:
    self.left_edge_detected = False
    self.right_edge_detected = False
    self.left_edge_timer = 0.0
    self.right_edge_timer = 0.0
    self.left_clear_timer = 0.0
    self.right_clear_timer = 0.0

  def update(self, road_edge_stds, lane_line_probs, v_ego: float, road_edges=None) -> None:
    if v_ego < LANE_CHANGE_SPEED_MIN:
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


class StingerLaneChange(DesireHelper):
  min_speed = LANE_CHANGE_SPEED_MIN

  def __init__(self, delay_ms, road_edge):
    super().__init__()
    self.delay = delay_ms / 1000.
    self.left_yellow_seen = False
    self.edge = RoadEdgeLaneChangeController() if road_edge else None
    self._reset_signal()

  def _reset_signal(self):
    self.wait_time = 0.
    self.prev_brake_pressed = False
    self.prev_lane_change = False

  def _at_edge(self, left):
    return self.edge is not None and (self.edge.left_edge_detected if left else self.edge.right_edge_detected)

  def _can_start(self, carstate, torque_applied, blindspot_detected):
    self.prev_brake_pressed |= carstate.brakePressed
    self.wait_time += DT_MDL
    edge_detected = self._at_edge(carstate.leftBlinker)
    if edge_detected:
      # dev2 / sunnypilot EDGE_DELAY. A driver nudge can override the edge, not BSM.
      self.wait_time = min(self.wait_time, self.delay - 2.)
    automatic = not self.prev_brake_pressed and not self.prev_lane_change and not self.left_yellow_seen and self.wait_time > self.delay
    return not blindspot_detected and (torque_applied or (automatic and not edge_detected))

  def update_model(self, cs, lateral_active, lane_change_prob, model):
    # Driver input stops scanning, but only clearing the left signal clears a detection.
    if not cs.leftBlinker:
      self.left_yellow_seen = False
    elif not cs.rightBlinker and model.meta.stingerYellowDetected:
      self.left_yellow_seen = True
    if self.edge is not None:
      self.edge.update(model.roadEdgeStds, model.laneLineProbs, cs.vEgo, model.roadEdges)
    self.update(cs, lateral_active, lane_change_prob)
    if self.lane_change_state == LaneChangeState.laneChangeStarting:
      self.prev_lane_change = True
    elif self.lane_change_state == LaneChangeState.off:
      self._reset_signal()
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
    if self.prev_lane_change:
      return "추가 변경 시 방향지시등 다시 켜세요"
    if (cs.leftBlindspot if cs.leftBlinker else cs.rightBlindspot):
      return f"{side} 후측방 차량 감지"
    if self._at_edge(cs.leftBlinker):
      return f"{side} 도로 가장자리 감지"
    if self.prev_brake_pressed:
      return "브레이크 입력 · 자동변경 해제"
    if self.left_yellow_seen:
      return "좌측 황색선 감지 · 자동변경 차단"
    remaining = max(0., self.delay - self.wait_time)
    return f"{side} 차선변경 대기 {math.ceil(remaining * 10) / 10:g}초"
