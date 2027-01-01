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
    self.packer = CANPacker(DBC[CAR.KIA_STINGER][Bus.pt])
    self.background = [self.packer.make_can_msg(a, p.bus, {}) for p in self.ci.can_parsers.values() for a in p.addresses]

  def check(self, ms, frames, zone=0):
    state = self.ci.update([((1000 + ms) * 1_000_000, self.background + frames)])
    self.assertTrue(state.canValid)
    self.assertFalse(state.cruiseState.navCamera)
    self.assertEqual(state.cruiseState.navSpeedBump, zone == 8)
    self.assertEqual(state.cruiseState.navSchoolZone, zone == 2)
    return state.cruiseState

  def wheel(self, kph):
    return self.packer.make_can_msg("WHL_SPD11", 0, {f"WHL_SPD_{side}": kph for side in ("FL", "FR", "RL", "RR")})

  def test_brake_takeover_persists_through_release_and_repeated_warnings(self):
    pedal = self.packer.make_can_msg("TCS13", 0, {"DriverOverride": 2})
    light = self.packer.make_can_msg("TCS13", 0, {"BrakeLight": 1})
    entry = self.check(0, media(1, 8) + [self.wheel(54), light], 8)
    self.assertFalse(entry.enabled)
    self.assertFalse(entry.navWarningPedalOverride)
    self.assertAlmostEqual(entry.navWarningEntrySpeed, 15)
    # A 10 ms press between two planner ticks must still cancel the warning's braking.
    self.assertTrue(self.check(10, [pedal], 8).navWarningPedalOverride)
    self.assertTrue(self.check(20, [], 8).navWarningPedalOverride)
    resumed = self.packer.make_can_msg("TCS13", 0, {"ACC_REQ": 1})
    later = self.check(200, media(1, 8) + [self.wheel(36), resumed], 8)
    self.assertTrue(later.enabled)
    self.assertTrue(later.navWarningPedalOverride)
    self.assertAlmostEqual(later.navWarningEntrySpeed, 15)
    switched = self.check(400, media(1, 2) + [self.wheel(36)], 2)
    self.assertFalse(switched.navWarningPedalOverride)
    self.assertAlmostEqual(switched.navWarningEntrySpeed, 10)
    self.assertTrue(self.check(410, [pedal], 2).navWarningPedalOverride)
    self.assertTrue(self.check(600, media(1, 8) + [pedal], 8).navWarningPedalOverride)
    self.assertFalse(self.check(800, media(1, 0)).navWarningPedalOverride)
    self.assertFalse(self.check(1000, media(1, 8), 8).navWarningPedalOverride)

  def test_brief_accelerator_takeover(self):
    gas = self.packer.make_can_msg("EMS16", 0, {"CF_Ems_AclAct": 1})
    self.assertFalse(self.check(0, media(1, 2), 2).navWarningPedalOverride)
    self.assertTrue(self.check(10, [gas], 2).navWarningPedalOverride)
    self.assertTrue(self.check(20, [], 2).navWarningPedalOverride)
    self.assertTrue(self.check(200, media(1, 2), 2).navWarningPedalOverride)
    self.assertFalse(self.check(400, media(1, 8), 8).navWarningPedalOverride)
    self.assertTrue(self.check(600, media(1, 8) + [gas], 8).navWarningPedalOverride)
    self.assertTrue(self.check(800, media(1, 8), 8).navWarningPedalOverride)

  def test_brake_before_source_identification_and_timeout(self):
    pedal = self.packer.make_can_msg("TCS13", 0, {"DriverOverride": 2})
    a, b, zone = media(1, 2)
    self.check(0, [zone, self.wheel(72), pedal])
    active = self.check(100, [a, b, self.wheel(54)], 2)
    self.assertTrue(active.navWarningPedalOverride)
    self.assertAlmostEqual(active.navWarningEntrySpeed, 20)
    self.assertTrue(self.check(500, [], 2).navWarningPedalOverride)
    self.assertFalse(self.check(501, []).navWarningPedalOverride)
    fresh = self.check(600, media(1, 2), 2)
    self.assertFalse(fresh.navWarningPedalOverride)
    self.assertEqual(fresh.navWarningEntrySpeed, 0)
    self.assertEqual(self.check(800, media(1, 2) + [self.wheel(36)], 2).navWarningEntrySpeed, 0)

  def test_wheel_distance_stops_and_restarts_with_each_warning(self):
    def sample(ms, kph, zone):
      return self.check(ms, media(1, zone) + [self.wheel(kph)], zone)

    self.assertEqual(sample(0, 36, 2).navSchoolZoneTravel, 0)
    self.assertAlmostEqual(sample(200, 36, 2).navSchoolZoneTravel, 2)
    self.assertAlmostEqual(sample(300, 0, 2).navSchoolZoneTravel, 2.5)
    self.assertAlmostEqual(sample(500, 0, 2).navSchoolZoneTravel, 2.5)
    self.assertAlmostEqual(sample(700, 36, 2).navSchoolZoneTravel, 3.5)
    changed = sample(900, 36, 8)
    self.assertEqual((changed.navSchoolZoneTravel, changed.navSpeedBumpTravel), (0, 0))
    self.assertAlmostEqual(sample(1200, 36, 8).navSpeedBumpTravel, 3)
    self.assertEqual(sample(1800, 36, 8).navSpeedBumpTravel, 0)

  def test_warning_switches_without_latching(self):
    for i, zone in enumerate((0, 2, 8, 8, 2, 0, 8, 3, 2, 10, 15)):
      self.check(i * 200, media(1, zone), zone)

  def test_school_zone_stays_active_only_with_fresh_warning(self):
    for ms in range(0, 20001, 200):
      self.check(ms, media(1, 2), 2)
    self.check(20500, [], 2)
    self.check(20501, [])
    self.check(20600, media(1, 2), 2)
    self.check(20800, media(1, 0))

  def test_source_and_expiry(self):
    a, b, zone = media(2)
    self.check(0, [a, b, (zone[0], zone[1][:4], 2)] + media(130) + media(3))
    self.check(100, [zone], 8)
    self.check(200, [zone, zone], 8)
    self.check(400, [media(0, 0)[2], (zone[0], bytes(4), 2)], 8)
    self.check(700, [a, b], 8)
    self.check(701, [a, b])
    self.check(800, [zone], 8)
    self.check(1400, media(2), 8)

  def test_bump_without_navigation_distance_frames(self):
    for bus in (0, 1, 2):
      start = bus * 2000
      bump = media(bus, 8)[2]
      self.check(start, [bump], 8)
      self.check(start + 200, [bump], 8)
      self.check(start + 700, [], 8)
      self.check(start + 701, [])
      self.check(start + 800, [bump], 8)
      self.check(start + 900, [media(bus, 2)[2]])
      self.check(start + 1000, [bump], 8)
      self.check(start + 1100, [media(bus, 0)[2]])

  def test_ambiguous_source(self):
    self.check(0, [media(0)[2], media(1)[2]])
    self.check(600, media(0), 8)
    self.check(800, media(0) + media(1, 2))
