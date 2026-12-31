import math

from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.controls.lib.stinger_lane_centering import smooth_stinger_lane_curvature as smooth


def test_straight_filter_uses_fixed_base_tau():
  assert DT_CTRL == 0.01
  previous = 1e-9
  for speed in (30, 60, 80, 100, 120):
    result = smooth(speed / 3.6, previous, 0.)
    assert math.isclose(result, previous * math.exp(-DT_CTRL / .160), rel_tol=1e-6)


def test_linear_taper_on_both_sides_and_on_exit():
  for radius, tau in ((5000, .120), (2000, .060), (1500, .160 / 6)):
    for sign in (-1, 1):
      outer = sign / radius
      inner = outer * .9
      for prev, target in ((outer, inner), (inner, outer)):
        expected = target + (prev - target) * math.exp(-DT_CTRL / tau)
        assert math.isclose(smooth(15., prev, target), expected)


def test_tight_curve_bypass_in_both_directions():
  for sign in (-1, 1):
    for radius in (1250, 1000):
      k = sign / radius
      assert smooth(15., k * .95, k) == k
      assert smooth(15., k, k * .95) == k * .95


def test_existing_bypasses():
  assert smooth(30., 0., .00025) == .00025
  assert smooth(30., .00069, .0007) == .0007
  assert smooth(0., 0., .0001) == .0001
  assert smooth(20., math.nan, .0001) == .0001
  assert math.isnan(smooth(20., 0., math.nan))
