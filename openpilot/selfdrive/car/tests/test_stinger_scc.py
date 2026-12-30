import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace

from opendbc.can import CANPacker
from opendbc.car import Bus, gen_empty_fingerprint, structs
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.values import CAR, DBC, Buttons, HyundaiFlags, HyundaiSafetyFlags
from openpilot.selfdrive.car.stinger_scc import apply_stinger_wiring, has_modified_wiring, save_wiring, wiring_path


class TestStingerWiring(unittest.TestCase):
  def setUp(self):
    directory = TemporaryDirectory()
    self.addCleanup(directory.cleanup)
    self.params = SimpleNamespace(get_param_path=lambda: str(Path(directory.name) / "d"))
    self.packer = CANPacker(DBC[CAR.KIA_STINGER][Bus.pt])
    self.can0 = self.packer.make_can_msg("SCC11", 0, {"TauGapSet": 1, "MainMode_ACC": 1})
    self.can2 = self.packer.make_can_msg("SCC11", 2, {"TauGapSet": 4, "MainMode_ACC": 0})

  def new_interface(self, car=CAR.KIA_STINGER, alpha=False):
    cp = CarInterface.get_params(car, gen_empty_fingerprint(), [], alpha, False, False)
    ci = CarInterface(cp)
    expected = cp.to_dict()
    if car == CAR.KIA_STINGER and has_modified_wiring(self.params):
      expected["flags"] |= HyundaiFlags.CAMERA_SCC.value
      expected["safetyConfigs"][0]["safetyParam"] |= HyundaiSafetyFlags.CAMERA_SCC.value
    apply_stinger_wiring(ci, self.params)
    self.assertEqual(cp.to_dict(), expected)
    return ci

  def start(self, car=CAR.KIA_STINGER, alpha=False):
    ci = self.new_interface(car, alpha)
    ci.CS.update(ci.can_parsers)  # Register the stock signals.
    packer = CANPacker(DBC[car][Bus.pt])
    background = [packer.make_can_msg(addr, p.bus, {}) for p in ci.can_parsers.values() for addr in p.addresses]
    self.assertTrue(ci.update([(1_000_000, background)]).canValid)
    return ci

  def test_first_scc11_and_malformed_frames(self):
    for modified in (False, True):
      save_wiring(self.params, modified)
      for alpha in (False, True):
        ci = self.new_interface(alpha=alpha)
        bus = 2 if modified or alpha else 0
        frame = self.packer.make_can_msg("SCC11", bus, {"TauGapSet": 3, "ObjValid": 1, "ACC_ObjDist": 33.5, "ACC_ObjRelSpd": -1.5})
        other = self.can0 if bus == 2 else self.can2
        first = ci.update([(10_000_000, [frame, other])]).cruiseState
        self.assertEqual((first.scc11MonoTime, first.leadDistanceBars, first.sccLeadDistance, first.sccLeadRelativeSpeed),
                         (10_000_000, 3, 33.5, -1.5))
        addr, data, _ = frame
        bad = [(addr, data[:3], bus), (addr, data[:6], bus), (addr, data + bytes(4), bus)]
        self.assertEqual(ci.update([(20_000_000, [other, *bad])]).cruiseState.to_dict(), first.to_dict())
        self.assertEqual(ci.update([(30_000_000, [frame])]).cruiseState.scc11MonoTime, 30_000_000)

  def test_profile_changes_on_next_start(self):
    self.assertFalse(has_modified_wiring(self.params))
    factory = self.start()
    save_wiring(self.params, modified=True)
    self.assertTrue(has_modified_wiring(self.params))
    frames = [(20_000_000, [self.can0, self.can2])]
    self.assertEqual(factory.update(frames).cruiseState.leadDistanceBars, 1)
    modified = self.start()
    self.assertEqual(modified.update([(10_000_000, [self.can0])]).cruiseState.leadDistanceBars, 0)
    state = modified.update(frames).cruiseState
    self.assertEqual(state.leadDistanceBars, 4)
    self.assertFalse(state.available)
    save_wiring(self.params, modified=False)
    self.assertEqual(self.start().update(frames).cruiseState.leadDistanceBars, 1)

  def test_modified_scc_only_on_can2(self):
    save_wiring(self.params, modified=True)
    ci = self.start()
    self.assertIsNone(ci.CS.scc_can2)  # Stock camera parser already reads both SCC messages.
    for name in ("SCC11", "SCC12"):
      self.assertNotIn(name, ci.can_parsers[Bus.pt].vl)
      self.assertIn(name, ci.can_parsers[Bus.cam].vl)

    on = [self.packer.make_can_msg("SCC11", 2, {"MainMode_ACC": 1, "SCCInfoDisplay": 4, "VSetDis": 72, "TauGapSet": 3}),
          self.packer.make_can_msg("SCC12", 2, {"ACCMode": 1, "TakeOverReq": 1})]
    off = [self.packer.make_can_msg(name, 0, {}) for name in ("SCC11", "SCC12")]
    units = self.packer.make_can_msg("CLU11", 0, {"CF_Clu_SPEED_UNIT": 0})
    state = ci.update([(20_000_000, [units, *on, *off])])
    self.assertTrue(state.cruiseState.available and state.cruiseState.enabled and state.cruiseState.standstill)
    self.assertTrue(state.stockFcw)
    self.assertAlmostEqual(state.cruiseState.speed, 20.)
    self.assertEqual(state.cruiseState.leadDistanceBars, 3)
    partial = [(addr, data[:3], 2) for addr, data, _ in off]
    retained = ci.update([(40_000_000, off + partial)])
    self.assertEqual(retained.cruiseState.to_dict(), state.cruiseState.to_dict())

  def test_modified_can2_loss_and_return(self):
    save_wiring(self.params, modified=True)
    ci = self.start()
    background = [self.packer.make_can_msg(addr, p.bus, {}) for p in ci.can_parsers.values()
                  for addr in p.addresses if p.message_states[addr].name not in ("SCC11", "SCC12")]
    scc2 = [self.can2, self.packer.make_can_msg("SCC12", 2, {})]
    scc0 = [self.can0, self.packer.make_can_msg("SCC12", 0, {"ACCMode": 1})]
    for i in range(1, 101):
      frames = scc2 if i <= 65 or i == 100 else scc0
      state = ci.update([(i * 20_000_000, background + frames)])
      if i in (65, 99, 100):
        self.assertEqual(state.canValid, i != 99)
        self.assertFalse(state.cruiseState.enabled)
        self.assertEqual(state.cruiseState.leadDistanceBars, 4)

  def test_longitudinal_never_reads_own_can0(self):
    for modified in (False, True):
      save_wiring(self.params, modified)
      ci = self.start(alpha=True)
      self.assertNotIn("SCC12", ci.can_parsers[Bus.pt].vl)
      self.assertEqual("SCC12" in ci.can_parsers[Bus.cam].vl, modified)
      self.assertEqual(ci.update([(10_000_000, [self.can0])]).cruiseState.leadDistanceBars, 0)
      self.assertEqual(ci.update([(20_000_000, [self.can2, self.can0])]).cruiseState.leadDistanceBars, 4)

  def test_gap_button_and_scc_setting_are_independent(self):
    save_wiring(self.params, modified=True)
    ci = self.start(alpha=True)
    # A press and release may precede the new gap reported by the SCC.
    steps = [(Buttons.NONE, 4, []), (Buttons.GAP_DIST, 4, [True]), (Buttons.GAP_DIST, 4, []),
             (Buttons.NONE, 4, [False]), (Buttons.NONE, 3, []), (Buttons.NONE, 2, []), (Buttons.NONE, 1, [])]
    for i, (button, bars, edges) in enumerate(steps, 1):
      key = self.packer.make_can_msg("CLU11", 0, {"CF_Clu_CruiseSwState": button})
      gap = self.packer.make_can_msg("SCC11", 2, {"TauGapSet": bars})
      state = ci.update([(i * 20_000_000, [key, gap, self.can0])])
      self.assertEqual(state.cruiseState.leadDistanceBars, bars)
      self.assertEqual([e.pressed for e in state.buttonEvents if e.type == structs.CarState.ButtonEvent.Type.gapAdjustCruise], edges)

  def test_scc_lead_uses_gap_source(self):
    samples = [(17.3, -2.1, True, 1), (2.7, 0., True, 2), (4.1, 1.3, True, 3), (204.7, 0., False, 0)]
    for modified in (False, True):
      save_wiring(self.params, modified)
      for alpha in (False, True):
        ci = self.start(alpha=alpha)
        bus = 2 if modified or alpha else 0
        other = self.packer.make_can_msg("SCC11", 2 - bus, {"TauGapSet": 1, "ACC_ObjDist": 95., "ACC_ObjRelSpd": 7.})
        for i, (distance, relative, valid, status) in enumerate(samples, 1):
          stamp = i * 20_000_000
          frame = self.packer.make_can_msg("SCC11", bus, {"TauGapSet": 4, "ACC_ObjDist": distance, "ACC_ObjRelSpd": relative,
                                                         "ObjValid": valid, "ACC_ObjStatus": status})
          state = ci.update([(stamp, [frame, other] if i % 2 else [other, frame])])
          with structs.CarState.from_bytes(state.to_bytes()) as decoded:
            cruise = decoded.cruiseState
            self.assertEqual(cruise.leadDistanceBars, 4)
            self.assertAlmostEqual(cruise.sccLeadDistance, distance, places=4)
            self.assertAlmostEqual(cruise.sccLeadRelativeSpeed, relative, places=4)
            self.assertEqual((cruise.sccObjValid, cruise.sccObjStatus, cruise.scc11MonoTime), (valid, status, stamp))

  def test_scc_lead_timestamp_tracks_can2_reception(self):
    save_wiring(self.params, modified=True)
    ci = self.start(alpha=True)
    self.assertEqual(ci.update([(10_000_000, [self.can0])]).cruiseState.scc11MonoTime, 0)
    frame = self.packer.make_can_msg("SCC11", 2, {"ACC_ObjDist": 12., "ACC_ObjRelSpd": -3., "ObjValid": 1})
    received = ci.update([(20_000_000, [frame]), (30_000_000, [self.can0])]).cruiseState
    self.assertEqual(received.scc11MonoTime, 20_000_000)
    short = (frame[0], frame[1][:3], 2)
    for stamp, frames in ((40_000_000, [short]), (500_000_000, [self.can0])):
      self.assertEqual(ci.update([(stamp, frames)]).cruiseState.to_dict(), received.to_dict())
    restored = ci.update([(520_000_000, [self.can2])]).cruiseState
    self.assertEqual(restored.scc11MonoTime, 520_000_000)
    self.assertFalse(restored.sccObjValid)

  def test_radar_and_command_routes(self):
    for modified in (False, True):
      save_wiring(self.params, modified)
      ci = self.start(alpha=True)
      cc = structs.CarControl()
      _, outgoing = ci.apply(cc.as_reader(), 20_000_000)
      routes = {(addr, bus) for addr, _, bus in outgoing}
      self.assertEqual((0x7D0, 0) in routes, not modified)
      self.assertIn((0x420, 0), routes)
      self.assertIn((0x421, 0), routes)
      ci = self.start()
      cc.cruiseControl.resume = True
      buttons = [bus for i in range(20) for addr, _, bus in ci.apply(cc.as_reader(), i * 10_000_000)[1] if addr == 0x4F1]
      self.assertEqual(set(buttons), {2 if modified else 0})

  def test_other_models_ignore_setting(self):
    save_wiring(self.params, modified=True)
    for car in (CAR.KIA_STINGER_2022, CAR.HYUNDAI_SONATA):
      ci = self.start(car)
      self.assertIsNone(ci.CS.scc_can2)
      self.assertEqual(ci.update([(20_000_000, [self.can0, self.can2])]).cruiseState.scc11MonoTime, 0)

  def test_unrecognized_setting_uses_default(self):
    wiring_path(self.params).write_bytes(b"\xff")
    self.assertFalse(has_modified_wiring(self.params))
    self.assertIsNone(self.start().CS.scc_can2)
