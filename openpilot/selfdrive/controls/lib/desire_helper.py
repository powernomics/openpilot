import math

from openpilot.cereal import log
from openpilot.common.constants import CV
from openpilot.common.realtime import DT_MDL

LaneChangeState = log.LaneChangeState
LaneChangeDirection = log.LaneChangeDirection

LANE_CHANGE_SPEED_MIN = 20 * CV.MPH_TO_MS
LANE_CHANGE_TIME_MAX = 10.
LANE_CHANGE_START_TIME = 0.5

class DesireHelper:
  def __init__(self):
    self.lane_change_state = LaneChangeState.off
    self.lane_change_direction = LaneChangeDirection.none
    self.lane_change_timer = 0.0
    self.prev_one_blinker = False
    self.prev_steering_pressed = False
    self.steering_pressed = False
    self.desire = log.Desire.none

  @staticmethod
  def get_lane_change_direction(CS):
    return LaneChangeDirection.left if CS.leftBlinker else LaneChangeDirection.right

  def update(self, carstate, lateral_active, lane_change_prob):
    v_ego = carstate.vEgo
    one_blinker = carstate.leftBlinker != carstate.rightBlinker
    below_lane_change_speed = v_ego < LANE_CHANGE_SPEED_MIN

    # only count steering presses that start after engaging
    self.steering_pressed = lateral_active and carstate.steeringPressed and (self.steering_pressed or not self.prev_steering_pressed)
    self.prev_steering_pressed = carstate.steeringPressed

    if not lateral_active or self.lane_change_timer > LANE_CHANGE_TIME_MAX:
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

        if not one_blinker or below_lane_change_speed:
          self.lane_change_state = LaneChangeState.off
          self.lane_change_direction = LaneChangeDirection.none
          self.lane_change_timer = 0.0
        elif torque_applied and not blindspot_detected:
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


def stinger_adjacent_lane(model, left: bool) -> bool:
  # Require both boundaries of the destination lane. Free pavement beyond
  # the current lane alone is insufficient (e.g. a shoulder or gore).
  inner, outer, edge, sign = (1, 0, 0, -1) if left else (2, 3, 1, 1)
  if (len(model.laneLines) != 4 or len(model.laneLineProbs) != 4 or
      len(model.roadEdges) != 2 or len(model.roadEdgeStds) != 2):
    return False
  if not (0.6 <= model.laneLineProbs[inner] <= 1 and 0.6 <= model.laneLineProbs[outer] <= 1
          and 0 <= model.roadEdgeStds[edge] < 0.65):
    return False
  near, far, boundary = model.laneLines[inner].y, model.laneLines[outer].y, model.roadEdges[edge].y
  if min(len(near), len(far), len(boundary)) < 13:
    return False
  # ModelConstants.X_IDXS, 0 through 27 m. Compare at matching longitudinal
  # positions so a bend in the road does not look like an extra lane.
  for i in range(13):
    width = sign * (far[i] - near[i])
    clearance = sign * (boundary[i] - near[i])
    if not (2.5 <= width <= 4.8 and math.isfinite(clearance) and clearance >= width):
      return False
  return 0.8 <= sign * near[0] <= 2.6


class StingerLaneChange:
  """One driver-initiated request per signal. No direct actuator commands."""

  def __init__(self, delay_ms: int):
    self.delay = delay_ms / 1000
    self.ready = False
    self.neutral_since = None
    self.frame = None
    self.frame_time = 0.
    self.geometry = False
    self.probability = 0.
    self.cancel()

  def cancel(self, reason=""):
    self.lane_change_state = LaneChangeState.off
    self.lane_change_direction = LaneChangeDirection.none
    self.desire = log.Desire.none
    self.status = reason
    self.ready = False
    self.neutral_since = None
    self.geometry = False
    self.clear_since = None
    self.blocked_until = 0.
    self.started_at = 0.
    self.requested_at = 0.

  def observe(self, model, valid, probability):
    self.frame = model.frameId
    self.frame_time = model.timestampEof * 1e-9
    self.probability = probability
    self.geometry = (valid and self.lane_change_state == LaneChangeState.preLaneChange
                     and not model.meta.hardBrakePredicted and math.isfinite(probability)
                     and stinger_adjacent_lane(model, self.lane_change_direction == LaneChangeDirection.left))

  def step(self, sm, now, frame, timestamp_eof):
    cs = sm["carState"]
    dm = sm["driverMonitoringState"]
    self.desire = log.Desire.none
    fresh = all(sm.alive[k] and sm.valid[k] and 0 <= now - sm.recv_time[k] <= ttl
                and 0 <= now - sm.logMonoTime[k] * 1e-9 <= ttl
                for k, ttl in (("carState", .10), ("carControl", .10), ("driverMonitoringState", .20)))
    if not fresh or not cs.canValid or not sm["carControl"].latActive:
      self.cancel()
      return

    # After the pulse the existing model owns the trajectory. Never send a
    # reverse maneuver or a second pulse, even if the blinker remains on.
    if self.lane_change_state == LaneChangeState.laneChangeStarting:
      elapsed = now - self.started_at
      if elapsed >= LANE_CHANGE_TIME_MAX or (elapsed >= LANE_CHANGE_START_TIME and self.probability < 0.02):
        self.cancel()
      return

    if not cs.leftBlinker and not cs.rightBlinker:
      if self.neutral_since is None:
        self.cancel()
        self.neutral_since = now
      self.ready = now - self.neutral_since >= 0.5
      return

    left = cs.leftBlinker
    direction = LaneChangeDirection.left if left else LaneChangeDirection.right
    side = "좌측" if left else "우측"
    lamp = 1 if left else 2
    if self.lane_change_state == LaneChangeState.off and not self.ready:
      return
    self.neutral_since = None
    if (cs.leftBlinker == cs.rightBlinker or cs.brakePressed or cs.regenBraking or cs.steeringDisengage
        or cs.gearShifter not in ("drive", "sport") or cs.doorOpen or cs.seatbeltUnlatched
        or cs.steerFaultTemporary or cs.steerFaultPermanent or cs.espActive or cs.espDisabled
        or cs.stockAeb or cs.stockFcw or cs.vehicleSensorsInvalid or not math.isfinite(cs.vEgo)
        or cs.vEgo < 40 * CV.KPH_TO_MS or not math.isfinite(cs.steeringTorque)
        or (cs.steeringPressed and (cs.steeringTorque < 0 if left else cs.steeringTorque > 0))):
      self.cancel()
      return
    if not cs.stingerBsmReady:
      self.cancel("후측방 신호 확인 불가")
      return
    if (self.frame is None or frame != self.frame + 1 or not 0 <= now - self.frame_time <= .2
        or not self.frame_time < timestamp_eof * 1e-9 <= now):
      self.cancel("차선 인식 신호 확인 불가")
      return
    if self.ready:
      if cs.stingerTurnLamp != lamp:
        self.cancel()
        return
      self.ready = False
      self.requested_at = now
      self.lane_change_direction = direction
      self.lane_change_state = LaneChangeState.preLaneChange
    if direction != self.lane_change_direction or now - self.requested_at >= 8.0:
      self.cancel()
      return

    blindspot = cs.leftBlindspot if left else cs.rightBlindspot
    if blindspot:
      self.blocked_until = now + 1.0
      self.clear_since = None
      self.status = f"{side} 후측방 차량 감지"
    elif (dm.activePolicy != "vision" or dm.alertLevel != "none" or dm.lockout or dm.noResponseForceDecel
          or not dm.visionPolicyState.faceDetected or dm.visionPolicyState.isDistracted):
      self.cancel("운전자 주시 확인 필요")
    elif not self.geometry:
      self.clear_since = None
      self.status = f"{side} 변경 가능한 차로 없음" if now > self.requested_at else f"{side} 차로 확인 중"
    else:
      if self.clear_since is None:
        self.clear_since = now
      remaining = max(self.clear_since + self.delay, self.blocked_until) - now
      # The debounced blinkers outlive the last flash. Require a current
      # matching raw lamp, not only the latched direction, before starting.
      if remaining <= 0 and cs.stingerTurnLamp == lamp:
        self.lane_change_state = LaneChangeState.laneChangeStarting
        self.started_at = now
        self.desire = log.Desire.laneChangeLeft if left else log.Desire.laneChangeRight
        self.status = f"{side} 차선변경 중"
      elif remaining > 0:
        self.status = f"{side} 차선변경 대기 {math.ceil(remaining * 10) / 10:g}초"
      else:
        self.status = f"{side} 방향지시등 확인 중"
