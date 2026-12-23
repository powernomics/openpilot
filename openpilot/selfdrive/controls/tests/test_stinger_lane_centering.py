import pytest

from openpilot.cereal import log
from openpilot.selfdrive.controls.lib.ldw import CAMERA_OFFSET
from openpilot.selfdrive.controls.lib.stinger_lane_centering import StingerLaneCentering, straight_lane_curvature


SPEED = 100 / 3.6
BASE_CURVATURE = 0.10 / SPEED ** 2
FRAME_NS = 50_000_000


def straight_model(offset=0.0, slope=0.0, width_slope=0.0):
  model = log.ModelDataV2.new_message()
  lines = model.init("laneLines", 4)
  model.laneLineProbs = [0.0, 0.95, 0.95, 0.0]
  model.laneLineStds = [1.0, 0.10, 0.10, 1.0]
  x = [float(distance) for distance in range(0, 51, 2)]
  centers = [offset + slope * distance - CAMERA_OFFSET for distance in x]
  for index, side in ((1, -1), (2, 1)):
    lines[index].x = x
    lines[index].y = [center + side * (1.75 + width_slope * distance * 0.5) for distance, center in zip(x, centers, strict=True)]
  model.position.x = x
  model.position.y = centers
  return model


@pytest.mark.parametrize("offset,slope", [(0.15, 0.0), (0.0, 0.005), (-0.15, 0.0), (0.0, -0.005)])
def test_lane_target_follows_center_offset_and_heading(offset, slope):
  target = straight_lane_curvature(straight_model(offset=offset, slope=slope), SPEED)
  assert target is not None
  assert target * (offset or slope) > 0.0


def test_lane_target_waits_for_fresh_frames_and_releases_on_stale_input():
  controller = StingerLaneCentering()
  model = straight_model()
  start = 1_000_000_000
  for tick in range(12):
    assert controller.update(model, SPEED, BASE_CURVATURE, start, start + tick * 10_000_000) == BASE_CURVATURE

  for tick in range(12, 221):
    now = start + tick * 10_000_000
    model_time = start + (tick // 5) * FRAME_NS
    target = controller.update(model, SPEED, BASE_CURVATURE, model_time, now)
  assert 0.0 < target < 0.35 * BASE_CURVATURE
  assert controller.update(model, SPEED, BASE_CURVATURE, now, now + 200_000_000) == BASE_CURVATURE
  now += 250_000_000
  assert controller.update(model, SPEED, BASE_CURVATURE, now, now) == BASE_CURVATURE


@pytest.mark.parametrize("case", ["low_confidence", "uncertain", "merge", "curve", "model_disagrees", "invalid"])
def test_lane_target_releases_when_geometry_is_unreliable(case):
  controller = StingerLaneCentering()
  clean = straight_model()
  now = 1_000_000_000
  for _ in range(40):
    target = controller.update(clean, SPEED, BASE_CURVATURE, now, now)
    now += FRAME_NS
  assert target < BASE_CURVATURE

  bad = straight_model(width_slope=0.04 if case == "merge" else 0.0)
  if case == "low_confidence":
    bad.laneLineProbs[2] = 0.6
  elif case == "uncertain":
    bad.laneLineStds[1] = 0.5
  elif case == "curve":
    for i in (1, 2):
      bad.laneLines[i].y = [float(y) + 0.003 * x ** 2 for x, y in zip(bad.laneLines[i].x, bad.laneLines[i].y, strict=True)]
    bad.position.y = [0.003 * x ** 2 - CAMERA_OFFSET for x in bad.position.x]
  elif case == "model_disagrees":
    bad.position.y = [0.6] * len(bad.position.x)
  elif case == "invalid":
    bad.laneLines[1].y[6] = float("nan")

  assert controller.update(bad, SPEED, BASE_CURVATURE, now, now) == BASE_CURVATURE
  assert controller.update(clean, SPEED, BASE_CURVATURE, now + FRAME_NS, now + FRAME_NS) == BASE_CURVATURE


def test_lane_target_leaves_large_model_actions_and_low_speed_untouched():
  controller = StingerLaneCentering()
  model = straight_model()
  now = 1_000_000_000
  large_target = 0.8 / SPEED ** 2
  assert controller.update(model, SPEED, large_target, now, now) == large_target
  assert controller.update(model, 39 / 3.6, BASE_CURVATURE, now, now) == BASE_CURVATURE


@pytest.mark.parametrize("speed_kph,expected_weight", [(40, 0.0), (41, 0.032), (50, 0.32), (65, 0.8), (100, 0.8)])
def test_lane_target_increases_weight_gradually_with_speed(speed_kph, expected_weight):
  controller = StingerLaneCentering()
  model = straight_model()
  now = 1_000_000_000
  for _ in range(65):
    target = controller.update(model, speed_kph / 3.6, BASE_CURVATURE, now, now)
    now += FRAME_NS
  assert target == pytest.approx(BASE_CURVATURE * (1 - expected_weight), abs=1e-9)
