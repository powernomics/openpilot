"""Smooth the Stinger's model curvature without adding a lane-center target."""
import math

from openpilot.common.constants import CV
from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.controls.lib.drive_helpers import smooth_value

REFERENCE_SPEED = 45 * CV.KPH_TO_MS
STRAIGHT_TAU = 0.160
CUTOFF_CURVATURE_PER_KM = 0.8  # 1250 m radius


def smooth_stinger_lane_curvature(v_ego: float, previous: float, target: float) -> float:
  if v_ego <= 0.0 or not all(map(math.isfinite, (v_ego, previous, target))):
    return target

  # Preserve the large-correction and lateral acceleration bypasses.
  speed_squared = max(v_ego, REFERENCE_SPEED) ** 2
  correction = abs(target - previous) * speed_squared
  bend = max(abs(previous), abs(target))
  lateral_accel = bend * speed_squared
  if correction >= 0.20 or lateral_accel >= 0.60:
    return target

  correction_weight = min(1.0, (0.20 - correction) / 0.12)
  straight_weight = min(1.0, (0.60 - lateral_accel) / 0.30)
  curvature_weight = max(0.0, (CUTOFF_CURVATURE_PER_KM - bend * 1000.0) / CUTOFF_CURVATURE_PER_KM)
  time_constant = STRAIGHT_TAU * (correction_weight * straight_weight * curvature_weight)
  return float(smooth_value(target, previous, time_constant, dt=DT_CTRL))
