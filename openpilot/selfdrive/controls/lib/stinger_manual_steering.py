import math

from opendbc.car import DT_CTRL, structs


MANUAL_TURN_ANGLE = 65.0  # degrees, below the Hyundai steering angle guard
RESUME_ANGLE = 55.0  # degrees
RESUME_RATE = 30.0  # degrees per second
RESUME_SAMPLES = round(0.30 / DT_CTRL)
FADE_STEP = DT_CTRL / 0.60


class StingerManualSteering:
  def __init__(self):
    self.reset()

  def reset(self):
    self._yielding = False
    self._settled_samples = 0
    self._scale = 1.0
    self._last_torque = 0.0

  @property
  def limiting(self) -> bool:
    return self._scale < 1.0

  def update(self, CS: structs.CarState, mads_enabled: bool, steering_available: bool,
             feedback_valid: bool, new_sample: bool) -> bool:
    if not mads_enabled:
      self.reset()
      return steering_available

    angle = abs(CS.steeringAngleDeg)
    rate = abs(CS.steeringRateDeg)
    driver_turn = CS.steeringPressed and angle >= MANUAL_TURN_ANGLE
    if not (driver_turn or self._yielding or self.limiting):
      return steering_available

    if not (steering_available and feedback_valid and math.isfinite(angle) and math.isfinite(rate)):
      self._yielding = True
      self._settled_samples = 0
      self._scale = 0.0
      return False

    # If the driver intervenes again during recovery, return control even at a smaller angle.
    if driver_turn or (self.limiting and (CS.steeringPressed or angle >= MANUAL_TURN_ANGLE)):
      self._yielding = True

    if self._yielding:
      # A full-scale fade takes enough time for the existing Hyundai torque rate limit.
      previous_scale = self._scale
      self._scale = max(0.0, self._scale - FADE_STEP)
      if previous_scale > 0.0:
        self._last_torque *= self._scale / previous_scale
      if CS.steeringPressed or angle > RESUME_ANGLE or rate > RESUME_RATE:
        self._settled_samples = 0
      elif new_sample:
        self._settled_samples += 1
      if self._scale == 0.0 and self._settled_samples >= RESUME_SAMPLES:
        self._yielding = False
    elif new_sample:
      self._scale = min(1.0, self._scale + FADE_STEP)

    return self._scale > 0.0

  def limit_torque(self, requested: float) -> float:
    torque = requested * self._scale
    if self._yielding:
      # The lateral controller may still change its target while we are tapering.
      # During a handoff the command may only move toward zero.
      torque = math.copysign(min(abs(torque), abs(self._last_torque)), torque) if torque * self._last_torque > 0 else 0.0
    self._last_torque = torque
    return torque
