import unittest
from types import SimpleNamespace

import numpy as np

from opendbc.car.structs import car
from openpilot.cereal import log
from openpilot.selfdrive.controls.lib.stinger_lane_change import StingerLaneChange
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.selfdrive.modeld.stinger_yellow import YellowLineFilter


def detect_stripe(offset, chroma=(90, 148)):
  # Synthetic NV12 image of a straight road, with the left lane boundary at -1.8 m.
  w, h = 1928, 1208
  buf = SimpleNamespace(width=w, height=h, stride=w, uv_offset=w * h)
  camera = np.array([[w / 2, 2648., 0.], [h / 2, 0., 2648.], [1., 0., 0.]])
  line = SimpleNamespace(y=[-1.8] * ModelConstants.IDX_N, z=[1.2] * ModelConstants.IDX_N)
  y, x = np.ogrid[:h, :w]
  scale = (y - h / 2) / 1.2
  stripe = np.abs(x - (w / 2 + (-1.8 + offset) * scale)) <= 0.09 * scale
  frame = np.full(w * h * 3 // 2, 128, dtype=np.uint8)
  frame[:w * h] = 80
  frame[:w * h].reshape(h, w)[stripe] = 160
  frame[w * h:].reshape(h // 2, w // 2, 2)[stripe[::2, ::2]] = chroma
  return YellowLineFilter.detect(frame, buf, camera, line)


class TestStingerLaneChange(unittest.TestCase):
  def setUp(self):
    self.cs = car.CarState.new_message(vEgo=30 / 3.6, leftBlinker=True)
    self.model = log.ModelDataV2.new_message()
    self.helper = StingerLaneChange(500, False)

  def step(self, frames=1, detected=False):
    self.model.meta.stingerYellowDetected = detected
    for _ in range(frames):
      self.helper.update_model(self.cs, True, 1., self.model)
    return self.helper.desire

  def test_left_yellow_until_signal_off(self):
    self.step(detected=detect_stripe(0.))
    self.assertEqual(self.step(15), log.Desire.none)
    self.assertIn("황색선", self.model.meta.stingerLaneStatus)
    self.cs.leftBlinker = False
    self.step()
    self.cs.leftBlinker = True
    self.assertEqual(self.step(15), log.Desire.laneChangeLeft)
    self.assertEqual(self.step(detected=True), log.Desire.laneChangeLeft)

  def test_driver_override(self):
    self.step(detected=True)
    self.cs.steeringPressed, self.cs.steeringTorque = True, -1.
    self.assertEqual(self.step(15), log.Desire.none)
    self.cs.steeringTorque = 1.
    self.assertEqual(self.step(), log.Desire.laneChangeLeft)

  def test_right_skips_detection(self):
    self.cs.leftBlinker, self.cs.rightBlinker = False, True
    self.assertFalse(YellowLineFilter().requested(self.cs))
    self.assertEqual(self.step(15), log.Desire.laneChangeRight)

  def test_projected_strip(self):
    for side in (-1, 1):
      self.assertTrue(detect_stripe(side * 0.45))
      self.assertFalse(detect_stripe(side * 0.8))
    self.assertFalse(detect_stripe(0., (128, 128)))
