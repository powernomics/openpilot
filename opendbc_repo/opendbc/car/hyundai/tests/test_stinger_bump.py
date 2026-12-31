import unittest

from opendbc.can import CANPacker
from opendbc.car import Bus, gen_empty_fingerprint
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.values import CAR, DBC


def media(bus, zone=8):
  return [(0x1E6, bytes(8), bus), (0x1E7, bytes(8), bus), (0x1E5, bytes([0, 0, 0, 0xA0 | zone, 0, 0, 0, 0]), bus)]


class TestStingerBump(unittest.TestCase):
  def setUp(self):
    self.ci = CarInterface(CarInterface.get_params(CAR.KIA_STINGER, gen_empty_fingerprint(), [], True, False, False))
    self.ci.CS.update(self.ci.can_parsers)
    packer = CANPacker(DBC[CAR.KIA_STINGER][Bus.pt])
    self.background = [packer.make_can_msg(a, p.bus, {}) for p in self.ci.can_parsers.values() for a in p.addresses]
    self.background.append(packer.make_can_msg("WHL_SPD11", 0, {f"WHL_SPD_{side}": 36 for side in ("FL", "FR", "RL", "RR")}))

  def check(self, ms, frames, travel=None):
    state = self.ci.update([((1000 + ms) * 1_000_000, self.background + frames)])
    self.assertTrue(state.canValid)
    self.assertFalse(state.cruiseState.navCamera)
    self.assertEqual(state.cruiseState.navSpeedBump, travel is not None)
    self.assertAlmostEqual(state.cruiseState.navSpeedBumpTravel, travel or 0.0, places=4)

  def test_school_zone_does_not_trigger_or_extend_a_bump(self):
    self.check(0, media(1, 2))
    self.check(200, media(1, 8), 0.0)
    self.check(400, media(1, 8), 2.0)
    self.check(600, media(1, 2))
    self.check(800, media(1, 8), 0.0)

  def test_distance_while_disengaged(self):
    self.check(0, media(1, 0))
    for i in range(71):
      self.check(200 + i * 200, media(1), i * 2.0)
    self.check(14400, media(1, 0))
    self.check(14600, media(1), 0.0)
    self.check(14800, media(1, 3))

  def test_source_and_expiry(self):
    a, b, zone = media(2)
    self.check(0, [a, b, media(0)[2], (zone[0], zone[1][:4], 2)] + media(130) + media(3))
    self.check(100, [zone], 0.0)
    self.check(200, [zone, zone], 1.0)
    self.check(400, [media(0, 0)[2], (zone[0], bytes(4), 2)], 3.0)
    self.check(700, [a, b], 6.0)
    self.check(701, [a, b])
    self.check(800, [zone], 0.0)
    self.check(1400, media(2), 0.0)

  def test_ambiguous_source(self):
    self.check(0, media(0), 0.0)
    self.check(200, media(0) + media(1, 0))
