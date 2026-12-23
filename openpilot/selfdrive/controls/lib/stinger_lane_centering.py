import math

import numpy as np

from openpilot.common.constants import CV
from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.controls.lib.drive_helpers import smooth_value
from openpilot.selfdrive.controls.lib.ldw import CAMERA_OFFSET

MIN_SPEED = 40 * CV.KPH_TO_MS
FULL_WEIGHT_SPEED = 65 * CV.KPH_TO_MS
MAX_MODEL_AGE_NS = 150_000_000
STABLE_MODEL_FRAMES = 8
MAX_LANE_WEIGHT = 0.8
LANE_WEIGHT_RATE = 1.6  # per second
MAX_TARGET_LAT_ACCEL = 0.5  # m/s²
MAX_LANE_CORRECTION = 0.20  # m/s² relative to model steering


def sample_path_y(path, distances):
  x, y = np.asarray(path.x), np.asarray(path.y)
  if (x.size < 2 or x.shape != y.shape or not np.all(np.isfinite(x)) or not np.all(np.isfinite(y))
      or not np.all(np.diff(x) > 0) or x[0] > distances[0] or x[-1] < distances[-1]):
    return None
  return np.interp(distances, x, y)


def straight_lane_curvature(model, speed: float) -> float | None:
  if min(len(model.laneLines), len(model.laneLineProbs), len(model.laneLineStds)) < 3:
    return None
  if not all(0.80 <= model.laneLineProbs[i] <= 1.0 and 0 <= model.laneLineStds[i] <= 0.30 for i in (1, 2)):
    return None

  # Sample the near lane and the preview point in vehicle coordinates (right is positive).
  lookahead = min(42.0, max(24.0, 1.25 * speed))
  distances = np.linspace(6.0, lookahead, 5)
  left = sample_path_y(model.laneLines[1], distances)
  right = sample_path_y(model.laneLines[2], distances)
  path = sample_path_y(model.position, distances)
  if left is None or right is None or path is None:
    return None

  widths = right - left
  centers = (left + right) * 0.5
  centerline = np.linspace(centers[0], centers[-1], len(centers))
  if (left[0] >= 0 or right[0] <= 0 or np.min(widths) < 2.8 or np.max(widths) > 4.25 or np.ptp(widths) > 0.35
      or np.max(np.abs(centers - centerline)) > 0.12 or np.max(np.abs(centers - path)) > 0.35):
    return None

  # The preview point includes both lateral position and lane heading. Constrain the assist to gentle corrections.
  preview_y = float(centers[-1] + CAMERA_OFFSET)
  curvature = 2 * preview_y / (lookahead ** 2 + preview_y ** 2)
  return curvature if abs(curvature) * speed ** 2 <= MAX_TARGET_LAT_ACCEL else None


class StingerLaneCentering:
  def __init__(self):
    self.reset()

  def reset(self):
    self._model_time_ns = 0
    self._stable_frames = 0
    self._lane_curvature = 0.0
    self._weight = 0.0

  def update(self, model, speed: float, target: float, model_time_ns: int, now_ns: int) -> float:
    if (not math.isfinite(speed) or speed < MIN_SPEED or not math.isfinite(target)
        or abs(target) * speed ** 2 > MAX_TARGET_LAT_ACCEL
        or not 0 < model_time_ns <= now_ns or now_ns - model_time_ns > MAX_MODEL_AGE_NS):
      self.reset()
      return target

    if model_time_ns != self._model_time_ns:
      elapsed_ns = model_time_ns - self._model_time_ns
      if not 0 < elapsed_ns <= MAX_MODEL_AGE_NS:
        self.reset()
      self._model_time_ns = model_time_ns
      lane_target = straight_lane_curvature(model, speed)
      if lane_target is None:
        self._stable_frames = 0
        self._weight = 0.0
      else:
        self._lane_curvature = (float(smooth_value(lane_target, self._lane_curvature, 0.18, dt=elapsed_ns * 1e-9))
                                if self._stable_frames else lane_target)
        self._stable_frames = min(self._stable_frames + 1, STABLE_MODEL_FRAMES)

    if self._stable_frames < STABLE_MODEL_FRAMES:
      return target

    self._weight = min(MAX_LANE_WEIGHT, self._weight + LANE_WEIGHT_RATE * DT_CTRL)
    speed_weight = min(1.0, (speed - MIN_SPEED) / (FULL_WEIGHT_SPEED - MIN_SPEED))
    max_delta = MAX_LANE_CORRECTION / speed ** 2
    lane_delta = np.clip(self._lane_curvature - target, -max_delta, max_delta)
    return float(target + self._weight * speed_weight * lane_delta)
