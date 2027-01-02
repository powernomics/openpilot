import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace

from opendbc.can import CANPacker, CANParser
from opendbc.car import Bus, gen_empty_fingerprint, structs
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.values import CAR, DBC, Buttons, HyundaiFlags, HyundaiSafetyFlags
from openpilot.selfdrive.car.cruise import StingerCruiseTarget, VCruiseHelper
from openpilot.selfdrive.car.stinger_scc import (SccVehicle, apply_stinger_wiring, camera_enabled, create_radar_interface, has_modified_wiring,
                                                read_scc_vehicle, save_camera_enabled, save_scc_vehicle, save_wiring, wiring_path)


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
      if cp.openpilotLongitudinalControl:
        expected["radarUnavailable"] = False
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

  def test_navigation_sign_and_factory_camera(self):
    for modified, alpha, bus in ((False, False, 0), (True, False, 2), (False, True, 2), (True, True, 2)):
      save_wiring(self.params, modified)
      ci = self.start(alpha=alpha)
      other = self.packer.make_can_msg("SCC11", 2 - bus, {"Navi_SCC_Camera_Act": 2})
      # HU bus, camera zone, posted speed, factory SCC indication, expected sign and icon
      steps = ((0, 1, 100, 0, 100, False), (0, 1, 100, 1, 100, True), (0, 1, 100, 0, 100, True),
               (2, 1, 80, 0, 80, False), (2, 1, 80, 2, 80, True), (2, 1, 80, 0, 80, True),
               (0, 0, 80, 2, 0, False), (0, 1, 255, 0, 0, False))
      for i, (hu, zone, limit, act, sign, icon) in enumerate(steps, 1):
        with self.subTest(modified=modified, alpha=alpha, step=i):
          nav = self.packer.make_can_msg("Navi_HU", hu, {"SpeedLim_Nav_Cam": zone, "SpeedLim_Nav_Clu": limit})
          scc = self.packer.make_can_msg("SCC11", bus, {"Navi_SCC_Camera_Act": act})
          cruise = ci.update([(i * 10_000_000, [nav, scc, other])]).cruiseState
          self.assertEqual((cruise.navCameraSpeedKph, cruise.navCamera), (sign, icon))

  def test_camera_warning_and_control_confirmation(self):
    save_wiring(self.params, modified=True)
    ci = self.start(alpha=True)
    nav = self.packer.make_can_msg("Navi_HU", 0, {"SpeedLim_Nav_Cam": 1, "SpeedLim_Nav_Clu": 100})
    warn = self.packer.make_can_msg("SCC11", 2, {"MainMode_ACC": 1, "Navi_SCC_Camera_Act": 1})
    act = self.packer.make_can_msg("SCC11", 2, {"MainMode_ACC": 1, "Navi_SCC_Camera_Act": 2})
    match = self.packer.make_can_msg("LFAHDA_MFC", 2, {"HDA_Active": 1, "HDA_VSetReq": 100})
    conflict = self.packer.make_can_msg("LFAHDA_MFC", 2, {"HDA_Active": 1, "HDA_VSetReq": 80})
    end = self.packer.make_can_msg("Navi_HU", 0, {})
    short = (nav[0], nav[1][:2], nav[2])
    for i, (frames, sign, icon, limit) in enumerate((
      ([nav, self.can2], 100, False, 0), ([nav, warn, match], 100, True, 0),
      ([warn], 100, True, 0), ([nav, warn, match], 100, True, 100),
      ([nav, act, conflict], 100, True, 0), ([nav, act, match], 100, True, 100),
      ([short, act], 100, True, 100), ([end, warn], 0, False, -1),
    ), 1):
      cruise = ci.update([(i * 20_000_000, frames)]).cruiseState
      self.assertEqual((cruise.navCameraSpeedKph, cruise.navCamera, cruise.hdaCameraLimitKph), (sign, icon, limit), i)
    # The previous SCC11 and HDA request cannot confirm a later zone.
    cruise = ci.update([(600_000_000, [nav])]).cruiseState
    self.assertEqual((cruise.navCameraSpeedKph, cruise.navCamera, cruise.hdaCameraLimitKph), (100, False, 0))

  def test_camera_scc_age_is_stricter_than_cruise_mode(self):
    save_wiring(self.params, modified=True)
    nav = self.packer.make_can_msg("Navi_HU", 0, {"SpeedLim_Nav_Cam": 1, "SpeedLim_Nav_Clu": 100})
    act = self.packer.make_can_msg("SCC11", 2, {"MainMode_ACC": 1, "Navi_SCC_Camera_Act": 2})
    for age, expected in ((100_000_000, 100), (100_000_001, 0), (150_000_000, 0), (200_000_000, 0)):
      ci = self.start(alpha=True)
      ci.update([(20_000_000, [act])])
      cruise = ci.update([(20_000_000 + age, [nav, self.can0])]).cruiseState
      self.assertTrue(cruise.madsAvailable)
      self.assertEqual(cruise.hdaCameraLimitKph, expected, age)

  def test_new_zone_cannot_reuse_scc_or_hda_from_before_exit(self):
    save_wiring(self.params, modified=True)
    ci = self.start(alpha=True)

    def nav(limit):
      return self.packer.make_can_msg("Navi_HU", 0, {"SpeedLim_Nav_Cam": int(limit > 0), "SpeedLim_Nav_Clu": limit})

    act = self.packer.make_can_msg("SCC11", 2, {"MainMode_ACC": 1, "Navi_SCC_Camera_Act": 2})
    warn = self.packer.make_can_msg("SCC11", 2, {"MainMode_ACC": 1, "Navi_SCC_Camera_Act": 1})
    hda = self.packer.make_can_msg("LFAHDA_MFC", 2, {"HDA_Active": 1, "HDA_VSetReq": 100})
    for i, (frames, sign, icon, cap) in enumerate((
      ([nav(100), act, hda], 100, True, 100), ([nav(0)], 0, False, -1),
      ([nav(80)], 80, False, 0), ([nav(100), warn], 100, True, 0),
      ([nav(100), warn], 100, True, 0), ([nav(100), warn, hda], 100, True, 100),
    ), 1):
      cruise = ci.update([(i * 20_000_000, frames)]).cruiseState
      self.assertEqual((cruise.navCameraSpeedKph, cruise.navCamera, cruise.hdaCameraLimitKph), (sign, icon, cap), i)

  def test_cluster_speed_on_initial_set_and_gas_override(self):
    for modified, initial, override in ((False, 95, 105), (True, 100, 110)):
      save_wiring(self.params, modified)
      cruise = VCruiseHelper(self.new_interface(alpha=True).CP)
      cs = structs.CarState.new_message(canValid=True, vEgo=95 / 3.6, vEgoCluster=100 / 3.6)
      cs.cruiseState.available = True
      cruise.initialize_v_cruise(cs, 40)
      self.assertEqual((cruise.v_cruise_kph, cruise.v_cruise_cluster_kph), (initial, initial))

      cs.gasPressed = True
      cs.vEgo, cs.vEgoCluster = 105 / 3.6, 110 / 3.6
      for pressed in (True, False):
        cs.buttonEvents = [{"type": "decelCruise", "pressed": pressed}]
        cruise.update_v_cruise(cs, enabled=True, is_metric=True)
      self.assertEqual((cruise.v_cruise_kph, cruise.v_cruise_cluster_kph), (override, override))

  def test_cluster_bias_applied_once_with_and_without_camera(self):
    target = StingerCruiseTarget(0.05)
    cs = structs.CarState.new_message(canValid=True, vEgo=95 / 3.6, vEgoCluster=100 / 3.6, vCruise=100)
    for enabled, limit, expected in ((False, 80, 95), (True, 80, 75), (True, 0, 75), (True, -1, 95), (True, 120, 95)):
      cs.cruiseState.hdaCameraLimitKph = limit
      self.assertAlmostEqual(target.update(cs, 100, True, enabled), expected, places=4)
      self.assertEqual(cs.vCruise, 100)
    self.assertEqual(target.update(cs, 100, False), 100)
    for displayed in (90, 140):
      cs.vEgoCluster = displayed / 3.6
      self.assertEqual(target.update(cs, 100, True), 100)

  def test_camera_limit_hold_and_release(self):
    self.assertFalse(camera_enabled(self.params))
    save_camera_enabled(self.params, True)
    self.assertTrue(camera_enabled(self.params))
    self.assertFalse(has_modified_wiring(self.params))
    target = StingerCruiseTarget(0.05)
    cs = structs.CarState.new_message(canValid=True, vCruise=120, vCruiseCluster=120, vEgo=25, vEgoCluster=25)
    for limit, speed, enabled, active, expected, cap in (
      (100, 120, False, True, 120, 0), (100, 120, True, True, 100, 100),
      (0, 120, True, True, 100, 100), (0, 90, True, True, 90, 100),
      (-1, 120, True, True, 120, 0), (80, 120, True, True, 80, 80),
      (0, 120, True, False, 120, 0), (0, 120, True, True, 120, 0),
    ):
      cs.cruiseState.hdaCameraLimitKph = limit
      cs.vCruise = cs.vCruiseCluster = speed
      self.assertEqual(target.update(cs, speed, active, enabled), expected)
      self.assertEqual(target.camera_limit, cap)
      self.assertEqual((cs.vCruise, cs.vCruiseCluster), (speed, speed))

  def test_camera_cluster_follows_applied_limit(self):
    save_wiring(self.params, modified=True)
    ci = self.start(alpha=True)
    cluster = CANParser(DBC[CAR.KIA_STINGER][Bus.pt], [("SCC11", 50)], 0)
    control = structs.CarControl.new_message(enabled=True, longActive=True)
    nav = self.packer.make_can_msg("Navi_HU", 0, {"SpeedLim_Nav_Cam": 1, "SpeedLim_Nav_Clu": 100})
    for i, (act, cap, expected) in enumerate(((2, 100, 2), (1, 100, 2), (1, 0, 1), (1, 80, 1), (0, 100, 0)), 1):
      now = i * 20_000_000
      scc = self.packer.make_can_msg("SCC11", 2, {"MainMode_ACC": 1, "Navi_SCC_Camera_Act": act, "Navi_SCC_Camera_Status": 2})
      ci.update([(now, [nav, scc])])
      control.hudControl.stingerCameraLimitKph = cap
      _, sends = ci.apply(control.as_reader(), now)
      self.assertIn(0x420, cluster.update([(now, sends)]))
      msg = cluster.vl["SCC11"]
      self.assertEqual((msg["Navi_SCC_Camera_Act"], msg["Navi_SCC_Camera_Status"]), (expected, 2))
      self.assertEqual(ci.CS.stinger_scc_camera, (act, 2))
      ci.apply(control.as_reader(), now + 10_000_000)

  def test_brake_lamp_pedal_and_hold_are_independent(self):
    ci = self.start()
    for i, (lamp, pedal, hold) in enumerate(((1, 0, 0), (0, 1, 0), (0, 0, 2), (0, 0, 3)), start=1):
      frames = [self.packer.make_can_msg("TCS13", 0, {"BrakeLight": lamp, "DriverOverride": 2 * pedal}),
                self.packer.make_can_msg("TCS15", 0, {"AVH_LAMP": hold})]
      cs = ci.update([(i * 10_000_000, frames)])
      self.assertEqual((cs.deprecated.brakeLights, cs.brakePressed, cs.brakeHoldActive), (bool(lamp), bool(pedal), hold == 2))

  def test_blind_spot_after_fingerprinting(self):
    for modified in (False, True):
      save_wiring(self.params, modified)
      for alpha in (False, True):
        ci = self.new_interface(alpha=alpha)
        self.assertFalse(ci.CP.flags & HyundaiFlags.HAS_BSM)
        for i, (bus, left, right) in enumerate(((0, 1, 0), (1, 0, 2), (2, 1, 1)), start=1):
          frame = self.packer.make_can_msg("LCA11", bus, {"CF_Lca_IndLeft": left, "CF_Lca_IndRight": right})
          cs = ci.update([(i * 100_000_000, [frame])])
          self.assertEqual((cs.leftBlindspot, cs.rightBlindspot), (bool(left), bool(right)))
          cs = ci.update([(i * 100_000_000 + 1, [self.packer.make_can_msg("LCA11", bus, {})])])
          self.assertFalse(cs.leftBlindspot or cs.rightBlindspot)
        self.assertTrue(ci.can_parsers[Bus.alt].can_valid)
        self.assertFalse(ci.can_parsers[Bus.alt].bus_timeout)

  def test_blind_spot_first_sample_ignores_old_bus_and_tx_echo(self):
    ci = self.new_interface()
    idle = (0x58B, bytes.fromhex("1200040000000000"), 0)
    both = self.packer.make_can_msg("LCA11", 1, {"CF_Lca_IndLeft": 1, "CF_Lca_IndRight": 1})
    echo = (both[0], both[1], 0x81)
    cs = ci.update([(1_000_000_000, [both]), (1_100_000_000, [idle, echo])])
    self.assertFalse(cs.leftBlindspot or cs.rightBlindspot)

  def test_blind_spot_merge_window_and_timeout(self):
    ci = self.new_interface()
    left = (0x58B, bytes.fromhex("1201040000000000"), 0)
    idle = (0x58B, bytes.fromhex("1200040000000000"), 2)
    right = self.packer.make_can_msg("LCA11", 1, {"CF_Lca_IndRight": 2})
    for t, frame, expected in (
      (1_000_000_000, left, (True, False)),
      (1_020_000_000, idle, (True, False)),
      (1_060_000_000, right, (True, True)),
      (1_060_000_001, idle, (False, True)),
      (1_360_000_000, self.can0, (False, True)),
      (1_360_000_001, self.can0, (False, False)),
    ):
      cs = ci.update([(t, [frame])])
      self.assertEqual((cs.leftBlindspot, cs.rightBlindspot), expected, t)

  def test_blind_spot_stock_can0_check(self):
    fingerprint = gen_empty_fingerprint()
    fingerprint[0][0x58B] = 8
    ci = CarInterface(CarInterface.get_params(CAR.KIA_STINGER, fingerprint, [], False, False, False))
    self.assertFalse(ci.can_parsers[Bus.pt].message_states[0x58B].ignore_alive)
    for bus in (Bus.alt, Bus.cam):
      self.assertTrue(ci.can_parsers[bus].message_states[0x58B].ignore_alive)
    self.assertNotIn(Bus.alt, self.new_interface(CAR.KIA_STINGER_2022).can_parsers)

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

  def test_vehicle_selection_preserves_dev4_wiring(self):
    path = wiring_path(self.params)
    self.assertEqual(read_scc_vehicle(self.params), SccVehicle.AUTO)
    for value, vehicle in ((b"factory", SccVehicle.STINGER_STOCK), (b"modified", SccVehicle.STINGER_CAN2)):
      path.write_bytes(value)
      self.assertEqual(read_scc_vehicle(self.params), vehicle)
      save_scc_vehicle(self.params, vehicle)
      self.assertEqual(path.read_bytes(), value)

    save_scc_vehicle(self.params, SccVehicle.AUTO)
    self.assertEqual(read_scc_vehicle(self.params), SccVehicle.AUTO)
    self.assertFalse(self.start().CP.flags & HyundaiFlags.CAMERA_SCC)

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

  def test_mads_cruise_limit_off(self):
    # CRUISE, then LIMIT with SCC main off, hold, release and press again to turn off.
    steps = ((0, 0, False), (1, 0, True), (0, 1, True), (0, 1, True), (0, 0, True), (0, 1, False), (0, 0, False))
    for modified, alpha, bus in ((False, False, 0), (True, False, 2), (False, True, 2), (True, True, 2)):
      save_wiring(self.params, modified)
      ci = self.start(alpha=alpha)
      for i, (main, limit, expected) in enumerate(steps, 1):
        with self.subTest(modified=modified, alpha=alpha, step=i):
          frames = [self.packer.make_can_msg("SCC11", bus, {"MainMode_ACC": main}),
                    self.packer.make_can_msg("SCC11", 2 - bus, {"MainMode_ACC": 1 - main}),
                    self.packer.make_can_msg("CLU11", 0, {"CF_Clu_SldMainSW": limit})]
          state = ci.update([(i * 20_000_000, frames)])
          with structs.CarState.from_bytes(state.to_bytes()) as decoded:
            self.assertEqual(decoded.cruiseState.madsAvailable, expected)
            self.assertEqual(decoded.cruiseState.available, bool(main) or (alpha and not modified))
            self.assertFalse(decoded.cruiseState.enabled)

  def test_factory_mode_reaches_cluster_without_changing_personality(self):
    for modified in (False, True):
      save_wiring(self.params, modified)
      ci = self.start(alpha=True)
      cluster = CANParser(DBC[CAR.KIA_STINGER][Bus.pt], [("SCC11", 50)], 0)
      control = structs.CarControl.new_message()
      control.hudControl.leadDistanceBars = 2
      # CRUISE, press LIMIT before SCC updates, LIMIT, OFF, then non-adaptive cruise.
      steps = ((1, 0, 0, True), (1, 1, 0, True), (0, 0, 0, True), (0, 1, 0, False), (1, 0, 2, True))
      for i, (main, button, info, mads) in enumerate(steps, 1):
        now = i * 20_000_000
        frames = [self.packer.make_can_msg("SCC11", 2, {"MainMode_ACC": main, "SCCInfoDisplay": info, "TauGapSet": 4}),
                  self.packer.make_can_msg("SCC11", 0, {"MainMode_ACC": 1 - main}),
                  self.packer.make_can_msg("CLU11", 0, {"CF_Clu_SldMainSW": button})]
        cruise = ci.update([(now, frames)]).cruiseState
        self.assertEqual(cruise.madsAvailable, mads)
        self.assertEqual(cruise.available, not modified or (bool(main) and not button))
        self.assertEqual(cruise.nonAdaptive, modified and info == 2)
        _, sends = ci.apply(control.as_reader(), now)
        self.assertIn(0x420, cluster.update([(now, sends)]))
        msg = cluster.vl["SCC11"]
        self.assertEqual((msg["MainMode_ACC"], msg["SCCInfoDisplay"]), (main, info) if modified else (1, 0))
        self.assertEqual(msg["TauGapSet"], 2)
        ci.apply(control.as_reader(), now + 10_000_000)

  def test_mads_uses_stock_message_validity(self):
    save_wiring(self.params, modified=True)
    ci = self.start(alpha=True)
    on = self.packer.make_can_msg("SCC11", 2, {"MainMode_ACC": 1})
    released = self.packer.make_can_msg("CLU11", 0, {})
    limit = self.packer.make_can_msg("CLU11", 0, {"CF_Clu_SldMainSW": 1})
    # CLU11 learns the actual rate. Use a different rate from the 50 Hz SCC11.
    for ms in range(10, 1210, 10):
      frames = [released, on] if ms % 20 == 0 else [released]
      ci.update([(ms * 1_000_000, frames)])
    scc = ci.CS.scc_can2.message_states[on[0]]
    clu = ci.can_parsers[Bus.pt].message_states[released[0]]
    self.assertGreater(scc.timeout_threshold, clu.timeout_threshold)

    def mode(time_ns, frames):
      return ci.update([(time_ns, frames)]).cruiseState.madsAvailable

    last = scc.timestamps[-1]
    for interval in (101_000_000, int(scc.timeout_threshold), int(scc.timeout_threshold) + 1):
      now = last + interval
      self.assertEqual(mode(now, [released, self.can0]), scc.valid(now, False))
    # A new LIMIT press does not need a CRUISE sample within a separate 100 ms window.
    self.assertTrue(mode(now + 10_000_000, [self.can2, limit]))
    last = now + 20_000_000
    self.assertTrue(mode(last, [self.can2, released]))
    for interval in (int(clu.timeout_threshold), int(clu.timeout_threshold) + 1):
      self.assertEqual(mode(last + interval, [self.can2]), clu.valid(last + interval, False))
    self.assertTrue(mode(last + 300_000_000, [on, released]))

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

  def test_modified_longitudinal_radar_uses_only_factory_scc(self):
    save_wiring(self.params, modified=True)
    ci = self.new_interface(alpha=True)
    radar = create_radar_interface(ci)
    self.assertIs(radar.rcp, ci.CS.scc_can2)
    self.assertTrue(radar.use_scc)
    self.assertFalse(ci.CP.radarUnavailable)
    self.assertEqual(radar.rcp.bus, 2)

    def sample(tick, distance, valid=True):
      values = {"ObjValid": valid, "ACC_ObjStatus": 1, "ACC_ObjDist": distance, "ACC_ObjRelSpd": -1.5, "ACC_ObjLatPos": 0.2}
      packets = [(tick * 10_000_000, [self.packer.make_can_msg("SCC11", 0, dict(values, ACC_ObjDist=85.)),
                                      self.packer.make_can_msg("SCC11", 2, values)])]
      state = ci.update(packets)
      result = radar.update(packets)
      self.assertEqual(state.cruiseState.sccLeadDistance, distance)
      self.assertEqual(len(radar.rcp.message_states[0x420].timestamps), tick)
      return result

    for tick in range(1, 5):
      self.assertIsNone(sample(tick, 8.0))
    lead, = sample(5, 8.0).points
    self.assertEqual((lead.dRel, lead.vRel), (8.0, -1.5))
    self.assertAlmostEqual(lead.yRel, -0.2)
    for tick in range(6, 11):
      lost = sample(tick, 8.0, False)
    self.assertFalse(lost.points)
    for tick in range(11, 16):
      recovered = sample(tick, 3.0)
    self.assertEqual(recovered.points[0].dRel, 3.0)
    self.assertNotEqual(recovered.points[0].trackId, lead.trackId)

  def test_scc_lead_follows_stock_message_validity_on_signal_loss(self):
    save_wiring(self.params, modified=True)
    ci = self.new_interface(alpha=True)
    radar = ci.RadarInterface(ci.CP)
    stock = CANParser(DBC[CAR.KIA_STINGER][Bus.pt], [("SCC11", 50)], 2)
    lead = self.packer.make_can_msg("SCC11", 2, {"ObjValid": 1, "ACC_ObjStatus": 1, "ACC_ObjDist": 8.0})
    seen = {}
    for tick in range(1, 61):
      frames = [lead, self.can0] if tick == 5 or tick == 60 else [self.can0]
      packets = [(tick * 10_000_000, frames)]
      stock.update(packets)
      data = radar.update(packets)
      if data is not None:
        seen[tick] = bool(data.points)
        self.assertEqual(seen[tick], stock.message_states[lead[0]].valid(packets[0][0], stock.bus_timeout))
    self.assertTrue(seen[20])  # 150 ms after last CAN2 SCC11
    self.assertTrue(seen[25])  # ten 50 Hz periods
    self.assertFalse(seen[30])
    self.assertTrue(seen[60])

  def test_other_profiles_keep_stock_radar(self):
    for modified, alpha, car in ((False, True, CAR.KIA_STINGER), (True, False, CAR.KIA_STINGER), (True, True, CAR.KIA_STINGER_2022),
                                 (True, True, CAR.HYUNDAI_SONATA)):
      save_wiring(self.params, modified)
      ci = self.new_interface(car, alpha)
      self.assertFalse(create_radar_interface(ci).use_scc)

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
    self.assertEqual(read_scc_vehicle(self.params), SccVehicle.AUTO)
    self.assertFalse(has_modified_wiring(self.params))
    self.assertIsNone(self.start().CS.scc_can2)
