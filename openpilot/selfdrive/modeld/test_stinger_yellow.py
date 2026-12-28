import unittest
from types import SimpleNamespace

import numpy as np

from openpilot.cereal import log
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.selfdrive.modeld.stinger_yellow import YellowLineFilter
from openpilot.system.camerad.cameras.nv12_info import get_nv12_info


def road(marking, *, curve=0., night=False, tint=0., bias=0., phase=0., glare=False, seed=42, strength=1.,
         width=1344, height=760, focal=1141.5, line_width=.14, pitch=0., noise=1., occlusion=False):
  """Render a ground-plane stripe into a padded NV12 camera. Do not use detector sample positions."""
  stride, yh, uvh, _ = get_nv12_info(width, height)
  buf = SimpleNamespace(width=width, height=height, stride=stride, uv_offset=stride * yh)
  horizon = height / 2 + pitch
  matrix = np.array([[width / 2, focal, 0], [horizon, 0, focal], [1., 0., 0.]])
  model = log.ModelDataV2.new_message()
  line = model.init('laneLines', 4)[1]
  line.x = ModelConstants.X_IDXS
  line.y = [-1.7 + curve * d**2 + bias for d in line.x]
  line.z = [1.32] * len(line.x)
  frame = np.zeros((yh + uvh, stride), dtype=np.uint8)
  frame[:height, :width] = 34 if night else 90
  frame[yh:, :width] = 128
  rng = np.random.default_rng(seed)
  for row in range(int(horizon + focal * 1.32 / 44), height, 2):
    d = focal * 1.32 / (row + .5 - horizon)
    centre = width * .5 + focal * (-1.7 / d + curve * d)
    scale = focal / d
    lo, hi = max(0, int(centre - scale) & ~1), min(width, int(centre + scale) & ~1)
    if lo >= hi:
      continue
    x = (np.arange(lo, hi) - centre) / scale
    on = (d + phase) % 10 < 3.5
    if marking in ('doubleLine', 'mixed', 'mixedReverse'):
      stripe = ((np.abs(x + .15) < line_width / 2) & (on or marking != 'mixed')) | \
               ((np.abs(x - .15) < line_width / 2) & (on or marking != 'mixedReverse'))
    else:
      stripe = (np.abs(x) < line_width / 2) & (on or marking != 'dashed') & (marking != 'blank')
    if occlusion and 17 < d < 20:
      stripe[:] = False
    light = (.95 - .013 * d) if night else 1.
    # Warmer patches of pavement affect the paint as well as nearby asphalt.
    cast = tint * (.65 + .35 * np.cos(d / 4))
    k = stripe * light * strength
    y = (35 if night else 93) + k * (64 if night else 105)
    u = 128 - cast * (y - 16.) - (0 if marking == 'white' else (23 if night else 68)) * k
    v = 128 + cast * (y - 16.) * .45 + (0 if marking == 'white' else (7 if night else 24)) * k
    if glare:
      fade = np.exp(-((d - 16.) / 2.)**2)
      y += fade * 167
      u, v = (128 + (c - 128) * (1 - fade) for c in (u, v))
    y += rng.normal(0, noise, len(y))
    frame[row:row + 2, lo:hi] = np.clip(np.rint(y), 16, 235)
    for i, c in enumerate((u, v)):
      c = c.reshape(-1, 2).mean(axis=1) + rng.normal(0, noise, len(c) // 2)
      frame[yh + row // 2, lo + i:hi:2] = np.clip(np.rint(c), 16, 240)
  return frame.ravel(), buf, matrix, line


class TestYellowLine(unittest.TestCase):
  def test_yellow_any_pattern(self):
    for night in (False, True):
      for kind in ('solid', 'dashed', 'doubleLine', 'mixed', 'mixedReverse', 'white', 'blank'):
        expected = kind not in ('white', 'blank')
        for curve in (-.0018, 0., .0024):
          with self.subTest(kind=kind, night=night, curve=curve):
            data = road(kind, curve=curve, night=night, tint=.14 if night else .02, phase=4., bias=.08)
            self.assertEqual(YellowLineFilter.detect(*data), expected)

  def test_headlights_and_padding(self):
    for kind in ('solid', 'dashed', 'doubleLine', 'white'):
      with self.subTest(kind=kind):
        data = road(kind, width=1928, height=1208, focal=2648., night=True, glare=True, pitch=-60)
        self.assertEqual(YellowLineFilter.detect(*data), kind != 'white')

  def test_only_the_projected_line_is_sampled(self):
    frame, buf, matrix, line = road('solid', curve=.002, night=True)
    self.assertTrue(YellowLineFilter.detect(frame, buf, matrix, line))
    line.y = [v + 3.4 for v in line.y]
    self.assertFalse(YellowLineFilter.detect(frame, buf, matrix, line))

  def test_reject_off_line_yellow_and_warm_white_paint(self):
    for offset in (-.40, .40):
      self.assertFalse(YellowLineFilter.detect(*road('solid', night=True, bias=offset)))
    self.assertFalse(YellowLineFilter.detect(*road('white', night=True, tint=.22, glare=True)))
    for offset in (-.24, .24):
      self.assertTrue(YellowLineFilter.detect(*road('solid', night=True, bias=offset)))

  def test_no_carry_over_or_single_row_confirmation(self):
    yellow, buf, matrix, line = road('solid', night=True)
    blank, *_ = road('blank', night=True)
    self.assertTrue(YellowLineFilter.detect(yellow, buf, matrix, line))
    self.assertFalse(YellowLineFilter.detect(blank, buf, matrix, line))
    # A nearly horizontal projection only samples one NV12 chroma row.
    matrix[1] = [530., 0., 0.]
    self.assertFalse(YellowLineFilter.detect(yellow, buf, matrix, line))

  def test_input_and_serialization(self):
    frame, buf, matrix, line = road('solid', night=True)
    for pixels, camera in ((frame[:-buf.stride * 100], matrix), (frame, matrix * np.nan), (frame, -matrix)):
      self.assertFalse(YellowLineFilter.detect(pixels, buf, camera, line))
    for result in (False, True):
      msg = log.ModelDataV2.new_message()
      self.assertFalse(msg.meta.stingerYellowDetected)
      msg.meta.stingerYellowDetected = result
      with log.ModelDataV2.from_bytes(msg.to_bytes()) as decoded:
        self.assertEqual(decoded.meta.stingerYellowDetected, result)

  def test_left_signal_and_driver_cancellation(self):
    sensor = YellowLineFilter()
    for left, right, steer, active in [(0, 0, 0, 0), (0, 1, 0, 0), (1, 1, 0, 0), (1, 0, 0, 1), (1, 0, 0, 1),
                                      (1, 0, 1, 0), (1, 0, 0, 0), (0, 0, 0, 0), (1, 0, 0, 1)]:
      cs = SimpleNamespace(leftBlinker=bool(left), rightBlinker=bool(right), steeringPressed=bool(steer))
      self.assertEqual(sensor.requested(cs), bool(active))
