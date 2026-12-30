import unittest

from opendbc.can import CANPacker
from opendbc.car import Bus, gen_empty_fingerprint
from opendbc.car.hyundai.carstate import CarState
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.values import CAR, DBC, HyundaiFlags


class TestStingerSccGap(unittest.TestCase):
  def test_factory_gap(self):
    for bus in (0, 2):
      cp = CarInterface.get_non_essential_params(CAR.KIA_STINGER)
      if bus == 2:
        cp.flags |= int(HyundaiFlags.CAMERA_SCC)
      cs = CarState(cp)
      parsers = cs.get_can_parsers(cp)
      packer = CANPacker(DBC[cp.carFingerprint][Bus.pt])
      self.assertEqual(cs.update(parsers).cruiseState.leadDistanceBars, 0)

      for i, bars in enumerate((1, 2, 3, 4, 0, 2, 5, 3, 6, 4, 7), start=1):
        frames = [packer.make_can_msg("SCC11", bus, {"TauGapSet": bars}),
                  packer.make_can_msg("SCC11", 2 - bus, {"TauGapSet": 1 if bars != 1 else 4})]
        for parser in parsers.values():
          parser.update([(i * 20_000_000, frames)])
        self.assertEqual(cs.update(parsers).cruiseState.leadDistanceBars, bars if bars in (1, 2, 3, 4) else 0)

  def test_stock_longitudinal_does_not_subscribe_to_own_scc11(self):
    cp = CarInterface.get_params(CAR.KIA_STINGER, gen_empty_fingerprint(), [], True, False, False)
    cs = CarState(cp)
    parsers = cs.get_can_parsers(cp)
    self.assertEqual(cs.update(parsers).cruiseState.leadDistanceBars, 0)
    self.assertNotIn("SCC11", parsers[Bus.pt].vl)

  def test_longitudinal_gap_uses_only_can2(self):
    cp = CarInterface.get_params(CAR.KIA_STINGER, gen_empty_fingerprint(), [], True, False, False)
    ci = CarInterface(cp)
    packer = CANPacker(DBC[cp.carFingerprint][Bus.pt])
    ci.CS.update(ci.can_parsers)  # Register the stock signals before the first frame.
    background = [packer.make_can_msg(addr, p.bus, {}) for p in ci.can_parsers.values() for addr in p.addresses]
    own = packer.make_can_msg("SCC11", 0, {"TauGapSet": 4})
    initial = ci.update([(10_000_000, [*background, own])])
    self.assertTrue(initial.canValid)
    self.assertEqual(initial.cruiseState.leadDistanceBars, 0)

    for i, bars in enumerate((1, 4, 3, 2, 7, 1), start=1):
      factory = packer.make_can_msg("SCC11", 2, {"TauGapSet": bars, "ACC_ObjDist": 17.3, "ACC_ObjRelSpd": -2.1})
      frames = [factory, own] if i % 2 else [own, factory]
      state = ci.update([(i * 20_000_000, background + frames)])
      self.assertEqual(state.cruiseState.leadDistanceBars, 0 if bars == 7 else bars)
    self.assertAlmostEqual(ci.CS.scc_can2.vl["SCC11"]["ACC_ObjDist"], 17.3)
    self.assertAlmostEqual(ci.CS.scc_can2.vl["SCC11"]["ACC_ObjRelSpd"], -2.1)

    addr, data, _ = own
    self.assertEqual(ci.update([(140_000_000, [*background, (addr, data[:3], 2)])]).cruiseState.leadDistanceBars, 1)
    missing = ci.update([(500_000_000, [*background, own])])
    self.assertTrue(missing.canValid)
    self.assertFalse(missing.canTimeout)
    self.assertEqual(missing.cruiseState.leadDistanceBars, 1)
    self.assertEqual(ci.update([(520_000_000, [*background, (addr, data, 2)])]).cruiseState.leadDistanceBars, 4)
    self.assertNotIn("SCC11", ci.can_parsers[Bus.cam].vl)

  def test_other_models_do_not_add_can2_receiver(self):
    for car in (CAR.KIA_STINGER_2022, CAR.HYUNDAI_SONATA):
      cp = CarInterface.get_params(car, gen_empty_fingerprint(), [], True, False, False)
      self.assertIsNone(CarState(cp).scc_can2)
