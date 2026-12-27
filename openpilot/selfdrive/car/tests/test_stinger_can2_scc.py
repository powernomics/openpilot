import unittest
from functools import partial
from unittest.mock import patch

from opendbc.can.packer import CANPacker
from opendbc.can.parser import CANParser
from opendbc.car import Bus, structs
from opendbc.car.can_definitions import CanData
from opendbc.car.car_helpers import get_car
from opendbc.car.hyundai.radar_interface import SCC11_ADDR
from opendbc.car.hyundai.values import CAR, HyundaiFlags, HyundaiSafetyFlags
from openpilot.selfdrive.car.cruise import StingerCruiseTarget, VCruiseHelper
from openpilot.selfdrive.car.scc_following import (FACTORY_SCC_ADDRESSES, RELAY_SETTLE_NS, SCC_BUS_SAMPLE_NS, SCC_CRUISE_ADDRESSES,
                                                SCC_IDLE_CHECK_NS, SCC_MESSAGE_TIMEOUT_NS,
                                                STINGER_CAN2_PROFILE, STINGER_STOCK_PROFILE, SccFollowingSettings, StingerSccBusCheck,
                                                can_request_stinger_alpha, configure_stinger_scc, scc_following_time, uses_scc_following)


class TestStingerCan2Scc(unittest.TestCase):
  def get_interface(self, *, car=CAR.KIA_STINGER, scc=True, configure=True, camera=(SCC11_ADDR,), powertrain=(), vehicle="auto",
                    source=structs.CarParams.FingerprintSource.fw, alpha=False):
    fingerprints = {0: dict.fromkeys(powertrain, 8), 1: {}, 2: dict.fromkeys(camera, 8)}
    fingerprint = car, fingerprints, "", [], source, True
    setup = partial(configure_stinger_scc, settings=SccFollowingSettings(use_scc=scc, vehicle=vehicle)) if configure else None
    with patch("opendbc.car.car_helpers.fingerprint", return_value=fingerprint):
      return get_car(None, None, None, alpha, False, configure=setup)

  def test_stinger_optional_hda_and_navigation(self):
    packer = CANPacker("hyundai_can_generated")
    for alpha, vehicle, bus in ((False, STINGER_STOCK_PROFILE, 0), (True, STINGER_CAN2_PROFILE, 2)):
      ci = self.get_interface(vehicle=vehicle, alpha=alpha)
      self.assertEqual(ci.CP.openpilotLongitudinalControl, alpha)
      hda = packer.make_can_msg("LFAHDA_MFC", bus, {"HDA_Active": 1, "HDA_VSetReq": 80})
      nav = packer.make_can_msg("Navi_HU", 0, {"SpeedLim_Nav_Cam": 1, "SpeedLim_Nav_Clu": 80})
      zone = packer.make_can_msg("SCC11", bus, {"Navi_SCC_Camera_Act": 2})
      other = packer.make_can_msg("Navi_HU", 0, {"SpeedLim_Nav_Cam": 1, "SpeedLim_Nav_Clu": 90})
      end = packer.make_can_msg("Navi_HU", 0, {"SpeedLim_Nav_Cam": 0})
      idle = packer.make_can_msg("CLU11", 0, {})
      for ms, frames, expected in ((0, [idle], (False, 0)), (10, [hda], (True, 0)), (20, [other, zone], (True, 0)),
                                   (30, [nav], (True, 80)), (130, [idle], (True, 0)),
                                   (340, [idle], (False, 0)), (350, [hda, end], (True, -1)),
                                   (1400, [hda], (True, 0))):
        state = ci.update([(1_000_000_000 + ms * 1_000_000, frames)]).cruiseState
        self.assertEqual((state.hdaActive, state.hdaCameraLimitKph), expected)
      for parser in (ci.can_parsers[Bus.pt], ci.can_parsers[Bus.cam]):
        self.assertTrue(parser.message_states[0x485].ignore_alive)
        self.assertTrue(parser.message_states[0x544].ignore_alive)

  def test_stinger_hda_display_independent_of_speed_control(self):
    packer = CANPacker("hyundai_can_generated")
    for alpha, vehicle, bus in ((False, STINGER_STOCK_PROFILE, 0), (True, STINGER_CAN2_PROFILE, 2)):
      ci = self.get_interface(vehicle=vehicle, alpha=alpha)
      def icon(value):
        return packer.make_can_msg("LFAHDA_MFC", bus, {"HDA_Icon_State": value, "HDA_VSetReq": 80})

      camera = packer.make_can_msg("Navi_HU", 0, {"SpeedLim_Nav_Cam": 1, "SpeedLim_Nav_Clu": 80})
      end = packer.make_can_msg("Navi_HU", 0, {"SpeedLim_Nav_Cam": 0})
      zone = packer.make_can_msg("SCC11", bus, {"Navi_SCC_Camera_Act": 2})
      clear = packer.make_can_msg("SCC11", bus, {})
      cases = ((0, [icon(1)], True, False), (10, [camera], True, False), (20, [icon(2), zone], True, True),
               (30, [icon(0)], False, True), (40, [end], False, False), (50, [camera, clear], False, False),
               (60, [zone], False, True), (170, [camera], False, True), (1200, [icon(3), zone], False, False))
      for ms, frames, badge, cam in cases:
        state = ci.update([(1_000_000_000 + ms * 1_000_000, frames)]).cruiseState
        self.assertEqual((state.hdaIndicated, state.navCamera), (badge, cam))
        self.assertEqual(state.navCameraSpeedKph, 80 if ms in (10, 20, 30, 50, 60, 170) else 0)
        self.assertFalse(state.hdaActive)
        self.assertEqual(state.hdaCameraLimitKph, 80 if ms in (20, 30, 60) else (-1 if ms == 40 else 0))

  def test_stinger_camera_only_live_scc_confirms_new_limit(self):
    packer = CANPacker("hyundai_can_generated")
    for alpha, vehicle, bus in ((False, STINGER_STOCK_PROFILE, 0), (True, STINGER_CAN2_PROFILE, 2)):
      ci = self.get_interface(vehicle=vehicle, alpha=alpha)
      for i, (act, limit, expected) in enumerate(((0, 80, 0), (2, 80, 80), (2, 100, 100), (2, 110, 110),
                                                (2, 0, 0), (2, 255, 0), (2, 60, 60), (0, 60, 60), (0, 70, 0))):
        nav = packer.make_can_msg("Navi_HU", 0, {"SpeedLim_Nav_Cam": 1, "SpeedLim_Nav_Clu": limit})
        scc = packer.make_can_msg("SCC11", bus, {"Navi_SCC_Camera_Act": act})
        state = ci.update([(1_000_000_000 + i * 20_000_000, [scc, nav])]).cruiseState
        self.assertEqual(state.navCameraSpeedKph, limit if 0 < limit < 255 else 0)
        self.assertEqual(state.navCamera and state.navCameraSpeedKph > 0, bool(expected))
        self.assertEqual(state.hdaCameraLimitKph, expected if act == 2 else 0)

  def test_stinger_camera_requires_factory_scc_activity(self):
    packer = CANPacker("hyundai_can_generated")
    nav = packer.make_can_msg("Navi_HU", 0, {"SpeedLim_Nav_Cam": 1, "SpeedLim_Nav_Clu": 80})
    for alpha, vehicle, bus in ((False, STINGER_STOCK_PROFILE, 0), (True, STINGER_CAN2_PROFILE, 2)):
      ci = self.get_interface(vehicle=vehicle, alpha=alpha)
      hda = packer.make_can_msg("LFAHDA_MFC", bus, {"HDA_Active": 1, "HDA_VSetReq": 80})
      wrong_bus = packer.make_can_msg("SCC11", 2 - bus, {"Navi_SCC_Camera_Act": 2})
      for i, act in enumerate((None, 0, 1, 3, 2, 0)):
        frames = [nav, hda, wrong_bus]
        if act is not None:
          frames.append(packer.make_can_msg("SCC11", bus, {"Navi_SCC_Camera_Act": act}))
        state = ci.update([(1_000_000_000 + i * 20_000_000, frames)]).cruiseState
        self.assertEqual(state.navCamera, i >= 4)
        self.assertEqual(state.hdaCameraLimitKph, 80 if act == 2 else 0)

  def test_stinger_camera_warning_outlasts_scc_activity(self):
    packer = CANPacker("hyundai_can_generated")
    for alpha, vehicle, bus in ((False, STINGER_STOCK_PROFILE, 0), (True, STINGER_CAN2_PROFILE, 2)):
      ci = self.get_interface(vehicle=vehicle, alpha=alpha)
      for ms, act, flag, visible in ((0, 1, 1, False), (20, 2, 1, True), (40, 1, 1, True),
                                    (240, 1, 1, True), (440, 1, 0, False), (640, 1, 1, False)):
        frames = [packer.make_can_msg("SCC11", bus, {"Navi_SCC_Camera_Act": act, "Navi_SCC_Camera_Status": 2}),
                  packer.make_can_msg("Navi_HU", 0, {"SpeedLim_Nav_Cam": flag, "SpeedLim_Nav_Clu": 100}),
                  packer.make_can_msg("LFAHDA_MFC", bus, {"HDA_Active": 1, "HDA_VSetReq": 100})]
        state = ci.update([(1_000_000_000 + ms * 1_000_000, frames)]).cruiseState
        self.assertEqual(state.navCamera, visible)
        self.assertEqual(state.navCameraSpeedKph, 100 if flag else 0)
        self.assertEqual(state.hdaCameraLimitKph, 100 if act == 2 or (alpha and visible) else (0 if flag else -1))

  def test_stinger_camera_zone_survives_lower_actual_and_set_speeds(self):
    packer = CANPacker("hyundai_can_generated")
    for alpha, vehicle, bus in ((False, STINGER_STOCK_PROFILE, 0), (True, STINGER_CAN2_PROFILE, 2)):
      ci = self.get_interface(vehicle=vehicle, alpha=alpha)
      target = StingerCruiseTarget(0.05)
      ci.update([(980_000_000, [packer.make_can_msg("CLU11", 0, {})])])
      end = 162  # 32.4 seconds of 5 Hz navigation updates
      for i in range(end + 1):
        speed = 110 if i == 0 else 100 if i == 1 else 74
        inside = i < end
        frames = [packer.make_can_msg("SCC11", bus, {"Navi_SCC_Camera_Act": 2 if i == 0 else 1}),
                  packer.make_can_msg("Navi_HU", 0, {"SpeedLim_Nav_Cam": int(inside), "SpeedLim_Nav_Clu": 100})]
        cs = ci.update([(1_000_000_000 + i * 200_000_000, frames)])
        cs.canValid = True  # Only the two zone messages are needed for this scenario.
        cs.vEgo = cs.vEgoCluster = speed / 3.6
        cs.vCruise = 110 if i == 0 else 90
        self.assertEqual(cs.cruiseState.navCamera, inside)
        self.assertEqual(cs.cruiseState.navCameraSpeedKph, 100 if inside else 0)
        if alpha:
          self.assertEqual(target.update(cs, cs.vCruise, True, True), 100 if i == 0 else 90)
          self.assertEqual(target.camera_limit, 100 if inside else 0)

  def test_stinger_camera_restart_mid_zone_is_display_only(self):
    packer = CANPacker("hyundai_can_generated")
    for alpha, vehicle, bus in ((False, STINGER_STOCK_PROFILE, 0), (True, STINGER_CAN2_PROFILE, 2)):
      ci = self.get_interface(vehicle=vehicle, alpha=alpha)
      warning = packer.make_can_msg("SCC11", bus, {"Navi_SCC_Camera_Act": 1})
      idle = packer.make_can_msg("SCC11", bus, {})
      nav = packer.make_can_msg("Navi_HU", 0, {"SpeedLim_Nav_Cam": 1, "SpeedLim_Nav_Clu": 100})
      other = packer.make_can_msg("Navi_HU", 0, {"SpeedLim_Nav_Cam": 1, "SpeedLim_Nav_Clu": 80})
      end = packer.make_can_msg("Navi_HU", 0, {"SpeedLim_Nav_Cam": 0})
      cases = ((0, [warning, nav], 0), (20, [warning], 0), (40, [warning, nav], 100),
               (60, [idle, nav], 100), (80, [idle, end], 0), (100, [idle, nav], 0),
               (120, [warning, nav], 0), (140, [warning, other], 0), (160, [other], 0),
               (180, [warning], 80), (1200, [warning], 0), (1220, [warning, other], 0))
      for ms, frames, expected in cases:
        state = ci.update([(1_000_000_000 + ms * 1_000_000, frames)]).cruiseState
        self.assertEqual(state.navCamera, bool(expected), ms)
        sign = 0 if ms in (80, 1200) else (100 if ms < 140 else 80)
        self.assertEqual(state.navCameraSpeedKph, sign, ms)
        self.assertEqual(state.hdaCameraLimitKph, -1 if ms == 80 else 0, ms)

  def test_stinger_sign_with_and_without_mads(self):
    packer = CANPacker("hyundai_can_generated")
    for alpha, vehicle, bus in ((False, STINGER_STOCK_PROFILE, 0), (True, STINGER_CAN2_PROFILE, 2)):
      ci = self.get_interface(vehicle=vehicle, alpha=alpha)
      for i, (mode, flag) in enumerate(((0, 1), (1, 1), (1, 1), (0, 0))):
        main = packer.make_can_msg("SCC11", bus, {"MainMode_ACC": mode})
        nav = packer.make_can_msg("Navi_HU", 0, {"SpeedLim_Nav_Cam": flag, "SpeedLim_Nav_Clu": 100})
        state = ci.update([(1_000_000_000 + i * 200_000_000, [main, nav])]).cruiseState
        if i == 0:
          self.assertFalse(state.madsAvailable)
        elif mode:
          self.assertTrue(state.madsAvailable)
        self.assertEqual(state.navCameraSpeedKph, 100 if flag else 0)
        self.assertFalse(state.navCamera)
        self.assertEqual(state.hdaCameraLimitKph, 0 if flag else -1)

  def test_stinger_resume_confirmed_zone_after_disengagement(self):
    packer = CANPacker("hyundai_can_generated")
    ci = self.get_interface(vehicle=STINGER_CAN2_PROFILE, alpha=True)
    target = StingerCruiseTarget(0.05)
    for i, (act, flag, active, expected) in enumerate((
      (2, 1, True, 100), (0, 1, False, 120), (0, 1, True, 120), (1, 1, True, 100),
      (1, 1, False, 120), (1, 1, True, 100), (1, 0, True, 120), (1, 1, True, 120), (1, 1, True, 120),
    )):
      frames = [packer.make_can_msg("SCC11", 2, {"Navi_SCC_Camera_Act": act}),
                packer.make_can_msg("Navi_HU", 0, {"SpeedLim_Nav_Cam": flag, "SpeedLim_Nav_Clu": 100})]
      cs = ci.update([(1_000_000_000 + i * 200_000_000, frames)])
      cs.canValid = True
      cs.vEgo = cs.vEgoCluster = 110 / 3.6
      cs.vCruise = 120
      self.assertEqual(target.update(cs, 120, active, True), expected, i)
      self.assertEqual(target.camera_limit, 100 if expected == 100 else 0, i)
      self.assertEqual(StingerCruiseTarget(0.05).update(cs, 120, active, False), 120)
      if expected == 100:
        self.assertEqual(target.update(cs, 90, active, True), 90)

  def test_stinger_relay_only_fresh_factory_camera_fields(self):
    ci = self.get_interface(vehicle=STINGER_CAN2_PROFILE, alpha=True)
    packer = CANPacker("hyundai_can_generated")
    cc = structs.CarControl.new_message(enabled=True, longActive=True).as_reader()
    now = 1_000_000_000
    for i in range(17):
      frames = [packer.make_can_msg("SCC11", 0, {"Navi_SCC_Camera_Act": 3})]
      if i < 16:
        frames.append(packer.make_can_msg("SCC11", 2, {"Navi_SCC_Camera_Act": i % 4, "Navi_SCC_Camera_Status": i // 4}))
      else:
        now += SCC_MESSAGE_TIMEOUT_NS
      ci.update([(now, frames)])
      _, commands = ci.apply(cc, now)
      data, = [d for addr, d, bus in commands if addr == SCC11_ADDR and bus == 0]
      self.assertEqual(data[7] >> 4, i if i < 16 else 0)
      ci.apply(cc, now + 10_000_000)
      now += 20_000_000

  def test_stinger_scc_camera_cruise_without_hda(self):
    ci = self.get_interface(vehicle=STINGER_CAN2_PROFILE, alpha=True)
    packer = CANPacker("hyundai_can_generated")
    target = StingerCruiseTarget(0.05)
    for i, (act, flag, expected) in enumerate(((1, 1, 120), (2, 1, 100), (1, 1, 100), (1, 0, 120))):
      frames = [packer.make_can_msg("SCC11", 2, {"Navi_SCC_Camera_Act": act}),
                packer.make_can_msg("Navi_HU", 0, {"SpeedLim_Nav_Cam": flag, "SpeedLim_Nav_Clu": 100})]
      cs = ci.update([(1_000_000_000 + i * 20_000_000, frames)])
      cs.canValid = True  # Synthetic frames omit unrelated CAN messages.
      cs.vEgo = cs.vEgoCluster = 120 / 3.6
      cs.vCruise = 120
      self.assertFalse(cs.cruiseState.hdaActive)
      self.assertEqual(target.update(cs, 120, True, True), expected)
      self.assertEqual(target.update(cs, 90, True, True), 90)
      self.assertEqual(StingerCruiseTarget(0.05).update(cs, 120, True, False), 120)
      self.assertEqual(cs.vCruise, 120)

  def test_stinger_display_speed_and_camera_target(self):
    cp = self.get_interface(vehicle=STINGER_CAN2_PROFILE, alpha=True).CP
    cs = structs.CarState.new_message(vEgo=95 / 3.6, vEgoCluster=100 / 3.6, vCruise=100, canValid=True)
    cruise = VCruiseHelper(cp)
    cruise.initialize_v_cruise(cs, 40)
    self.assertEqual(cruise.v_cruise_cluster_kph, 100)
    target = StingerCruiseTarget(0.05)
    cs.cruiseState.hdaActive = True
    cs.cruiseState.hdaCameraLimitKph = 80
    self.assertAlmostEqual(target.update(cs, 100, True), 95, places=4)
    for limit, expected in ((0, 95), (80, 75), (0, 75), (-1, 95), (120, 95)):
      cs.cruiseState.hdaActive = limit > 0
      cs.cruiseState.hdaCameraLimitKph = limit
      self.assertAlmostEqual(target.update(cs, 100, True, camera_enabled=True), expected, places=4)
    self.assertEqual(cs.vCruise, 100)
    self.assertEqual(target.update(cs, 100, False), 100)
    cs.vEgoCluster = 90 / 3.6
    self.assertEqual(target.update(cs, 100, True), 100)
    self.assertEqual(target.update(cs, 65, True), 65)
    cs.vCruise = 255
    self.assertEqual(target.update(cs, 145, True), 145)

  def test_stinger_cluster_camera_limit(self):
    from opendbc.car.hyundai.carcontroller import stinger_cluster_camera

    cs = structs.CarState.new_message(canValid=True)
    cc = structs.CarControl.new_message(enabled=True, longActive=True)
    cruise = cs.cruiseState
    cruise.navCamera = True
    cruise.navCameraSpeedKph = cruise.hdaCameraLimitKph = 100
    cc.hudControl.stingerCameraLimitKph = 100
    for camera in [None] + [(act, status) for act in range(4) for status in range(4)]:
      expected = (2, 2) if camera == (1, 2) else camera
      self.assertEqual(stinger_cluster_camera(camera, cs, cc), expected)

    for obj, field, value in ((cs, "canValid", False), (cs, "gasPressed", True), (cs, "brakePressed", True),
                              (cc, "enabled", False), (cc, "longActive", False), (cruise, "navCamera", False),
                              (cruise, "navCameraSpeedKph", 80), (cruise, "hdaCameraLimitKph", -1),
                              (cc.hudControl, "stingerCameraLimitKph", 0)):
      old = getattr(obj, field)
      setattr(obj, field, value)
      self.assertEqual(stinger_cluster_camera((1, 2), cs, cc), (1, 2))
      setattr(obj, field, old)

  def test_stinger_keeps_factory_cruise_even_if_alpha_was_enabled(self):
    for scc, has_can2 in ((False, True), (True, False), (True, True)):
      with self.subTest(scc=scc, has_can2=has_can2):
        cp = self.get_interface(scc=scc, camera=(SCC11_ADDR,) if has_can2 else (), alpha=True).CP
        self.assertFalse(cp.openpilotLongitudinalControl)
        self.assertFalse(cp.alphaLongitudinalAvailable)
        self.assertTrue(cp.pcmCruise)
        self.assertEqual(uses_scc_following(cp), scc)
        self.assertFalse(cp.safetyConfigs[0].safetyParam & (HyundaiSafetyFlags.CAMERA_SCC | HyundaiSafetyFlags.LONG))

  def test_stinger_blind_spot_frames_can_arrive_after_fingerprinting(self):
    interface = self.get_interface(vehicle=STINGER_CAN2_PROFILE, alpha=True)
    self.assertFalse(interface.CP.flags & HyundaiFlags.HAS_BSM)
    packer = CANPacker("hyundai_can_generated")
    timestamp = 1_000_000_000
    for bus, left, right in ((0, 1, 0), (2, 0, 2), (0, 1, 1), (2, 0, 0), (1, 0, 1)):
      timestamp += 100_000_000
      lca = packer.make_can_msg("LCA11", bus, {"CF_Lca_IndLeft": left, "CF_Lca_IndRight": right})
      state = interface.update([(timestamp, [lca])])
      self.assertEqual((state.leftBlindspot, state.rightBlindspot), (bool(left), bool(right)))
    clu = packer.make_can_msg("CLU11", 0, {})
    state = interface.update([(timestamp + 400_000_000, [clu])])
    self.assertFalse(state.leftBlindspot or state.rightBlindspot)
    self.assertFalse(state.stingerBsmReady)

  def test_stinger_blind_spot_warning_survives_nearby_idle_copy(self):
    interface = self.get_interface(vehicle=STINGER_CAN2_PROFILE, alpha=True)
    warning = CanData(0x58B, bytes.fromhex("1201040000000000"), 0)  # Left warning from the public Stinger route.
    idle = CanData(0x58B, bytes.fromhex("1200040000000000"), 2)
    now = 1_000_000_000
    state = interface.update([(now, [warning])])
    self.assertTrue(state.leftBlindspot)
    self.assertTrue(state.stingerBsmReady)
    state = interface.update([(now + 20_000_000, [idle])])
    self.assertTrue(state.leftBlindspot)
    self.assertFalse(state.rightBlindspot)
    self.assertFalse(interface.update([(now + 100_000_000, [idle])]).leftBlindspot)

  def test_stinger_blind_spot_can1_is_optional_in_both_wiring_profiles(self):
    for profile, alpha in ((STINGER_STOCK_PROFILE, False), (STINGER_CAN2_PROFILE, True)):
      with self.subTest(profile=profile):
        interface = self.get_interface(vehicle=profile, alpha=alpha)
        self.assertEqual(interface.CP.openpilotLongitudinalControl, alpha)
        can1 = interface.can_parsers[Bus.alt]
        # Delayed traffic on this bus must not invalidate the vehicle CAN state.
        timestamp = 1_000_000_000
        idle = CanData(0x58B, bytes.fromhex("1200040000000000"), 0)
        self.assertFalse(interface.update([(timestamp, [idle])]).leftBlindspot)
        self.assertTrue(can1.can_valid)
        self.assertFalse(can1.bus_timeout)

        left_warning = bytes.fromhex("1201040000000000")  # Actual factory LCA11 warning payload.
        echo = CanData(0x58B, left_warning, 0x81)
        self.assertFalse(interface.update([(timestamp + 10_000_000, [echo])]).leftBlindspot)
        warning = CanData(0x58B, left_warning, 1)
        state = interface.update([(timestamp + 20_000_000, [warning]), (timestamp + 40_000_000, [idle])])
        self.assertTrue(state.leftBlindspot)
        self.assertFalse(state.rightBlindspot)
        self.assertTrue(can1.can_valid)

  def test_alpha_requires_explicit_can2_wiring_and_scc(self):
    options = {"camera": (), "powertrain": FACTORY_SCC_ADDRESSES}
    cp = self.get_interface(vehicle=STINGER_CAN2_PROFILE, **options).CP
    self.assertTrue(cp.alphaLongitudinalAvailable)
    self.assertFalse(cp.openpilotLongitudinalControl)

    cp = self.get_interface(vehicle=STINGER_CAN2_PROFILE, alpha=True, **options).CP
    self.assertTrue(cp.alphaLongitudinalAvailable)
    self.assertTrue(cp.openpilotLongitudinalControl)
    self.assertFalse(cp.pcmCruise)
    self.assertTrue(cp.flags & HyundaiFlags.USE_FCA)
    self.assertTrue(uses_scc_following(cp))
    self.assertEqual(cp.safetyConfigs[0].safetyParam & (HyundaiSafetyFlags.LONG | HyundaiSafetyFlags.CAMERA_SCC),
                     HyundaiSafetyFlags.LONG | HyundaiSafetyFlags.CAMERA_SCC)

    for settings in ({"vehicle": STINGER_CAN2_PROFILE, "scc": False}, {"vehicle": STINGER_STOCK_PROFILE},
                     {"vehicle": STINGER_CAN2_PROFILE, "source": structs.CarParams.FingerprintSource.fixed},
                     {"vehicle": "auto", "camera": FACTORY_SCC_ADDRESSES, "powertrain": ()}):
      with self.subTest(settings=settings):
        cp = self.get_interface(alpha=True, **(options | settings)).CP
        self.assertFalse(cp.alphaLongitudinalAvailable)
        self.assertFalse(cp.openpilotLongitudinalControl)
        self.assertTrue(cp.pcmCruise)

  def test_can_save_next_drive_alpha_with_cached_stock_params(self):
    cp = self.get_interface(vehicle=STINGER_STOCK_PROFILE, powertrain=FACTORY_SCC_ADDRESSES).CP
    modified_settings = SccFollowingSettings(vehicle=STINGER_CAN2_PROFILE)
    self.assertFalse(cp.alphaLongitudinalAvailable)
    self.assertTrue(can_request_stinger_alpha(cp.as_reader(), modified_settings))
    self.assertFalse(can_request_stinger_alpha(cp.as_reader(), SccFollowingSettings(vehicle=STINGER_STOCK_PROFILE)))
    self.assertFalse(can_request_stinger_alpha(cp.as_reader(), SccFollowingSettings(use_scc=False, vehicle=STINGER_CAN2_PROFILE)))
    self.assertFalse(can_request_stinger_alpha(None, modified_settings))
    self.assertFalse(cp.openpilotLongitudinalControl)
    self.assertTrue(cp.pcmCruise)

    cp.fingerprintSource = structs.CarParams.FingerprintSource.fixed
    self.assertFalse(can_request_stinger_alpha(cp.as_reader(), modified_settings))

  def test_alpha_uses_isolated_lead_and_factory_gap_setting(self):
    interface = self.get_interface(vehicle=STINGER_CAN2_PROFILE, alpha=True)
    radar = interface.RadarInterface(interface.CP)
    packer = CANPacker("hyundai_can_generated")
    now = 1_000_000_000
    bus_zero = {"ObjValid": 1, "ACC_ObjStatus": 1, "ACC_ObjDist": 40.0, "TauGapSet": 4}

    for main, display, pressed, available, nonadaptive, bars in ((0, 0, 0, False, False, 1), (1, 0, 0, True, False, 2),
                                                                  (1, 2, 0, True, True, 3), (1, 0, 1, False, False, 4)):
      for _ in range(5):
        can0 = packer.make_can_msg("SCC11", 0, bus_zero)
        can2 = packer.make_can_msg("SCC11", 2, {"MainMode_ACC": main, "SCCInfoDisplay": display, "ObjValid": 1,
                                                "ACC_ObjStatus": 1, "ACC_ObjDist": 12.0, "TauGapSet": bars})
        clu11 = packer.make_can_msg("CLU11", 0, {"CF_Clu_CruiseSwMain": pressed})
        packets = [(now, [can0, can2, clu11])]
        state = interface.update(packets)
        lead = radar.update(packets)
        now += 20_000_000
      self.assertEqual(state.cruiseState.available, available)
      self.assertEqual(state.cruiseState.nonAdaptive, nonadaptive)
      self.assertEqual(state.cruiseState.leadDistanceBars, bars)
      self.assertAlmostEqual(lead.points[0].dRel, 12.0)

    for _ in range(10):
      packets = [(now, [packer.make_can_msg("SCC11", 0, bus_zero)])]
      state = interface.update(packets)
      lead = radar.update(packets)
      now += 20_000_000
    self.assertEqual(state.cruiseState.leadDistanceBars, 0)
    self.assertFalse(lead.points)
    self.assertEqual([scc_following_time(bars) for bars in (1, 2, 3, 4, 0)], [1.25, 1.45, 1.60, 2.10, 2.10])

  def test_alpha_keeps_factory_cruise_mode_in_scc11(self):
    interface = self.get_interface(vehicle=STINGER_CAN2_PROFILE, alpha=True)
    packer = CANPacker("hyundai_can_generated")
    output = CANParser("hyundai_can_generated", [("SCC11", 50), ("SCC12", 50)], 0)
    idle_control = structs.CarControl.new_message().as_reader()
    timestamp = 1_000_000_000

    # Replay the stock reports through OFF, adaptive cruise, non-adaptive mode, and OFF again.
    modes = ((0, 0, 0), (1, 0, 0), (1, 0, 1), (1, 2, 0), (0, 0, 0), (1, 0, 0))
    for main, display, limiter_button in modes:
      with self.subTest(main=main, display=display, limiter_button=limiter_button):
        for _ in range(2):
          scc11 = packer.make_can_msg("SCC11", 2, {"MainMode_ACC": main, "SCCInfoDisplay": display})
          clu11 = packer.make_can_msg("CLU11", 0, {"CF_Clu_SldMainSW": limiter_button})
          state = interface.update([(timestamp, [scc11, clu11])])
          _, commands = interface.apply(idle_control, timestamp)
          output.update([(timestamp, commands)])
          timestamp += 10_000_000
        self.assertEqual(output.vl["SCC11"]["MainMode_ACC"], main)
        self.assertEqual(output.vl["SCC11"]["SCCInfoDisplay"], display)
        self.assertEqual(state.cruiseState.available, bool(main and not limiter_button))
        self.assertEqual(state.cruiseState.nonAdaptive, display == 2)
        self.assertEqual(output.vl["SCC12"]["ACCMode"], 0)
        self.assertEqual(output.vl["SCC12"]["aReqValue"], 0)

    # An old CAN2 report cannot keep cruise available or leave the cluster indicating cruise.
    timestamp += SCC_MESSAGE_TIMEOUT_NS
    for _ in range(2):
      clu11 = packer.make_can_msg("CLU11", 0, {})
      state = interface.update([(timestamp, [clu11])])
      _, commands = interface.apply(idle_control, timestamp)
      output.update([(timestamp, commands)])
      timestamp += 10_000_000
    self.assertFalse(state.cruiseState.available)
    self.assertEqual(output.vl["SCC11"]["MainMode_ACC"], 0)
    self.assertEqual(output.vl["SCC11"]["SCCInfoDisplay"], 0)

  def test_factory_scc_bus_selection(self):
    routes = (
      (FACTORY_SCC_ADDRESSES, (), "auto", True),
      (SCC_CRUISE_ADDRESSES, (), "auto", True),
      ((SCC11_ADDR,), (), "auto", False),
      ((), FACTORY_SCC_ADDRESSES, "auto", False),
      (FACTORY_SCC_ADDRESSES, FACTORY_SCC_ADDRESSES, "auto", False),
      (SCC_CRUISE_ADDRESSES, (0x38D,), "auto", False),
      (FACTORY_SCC_ADDRESSES, FACTORY_SCC_ADDRESSES, STINGER_STOCK_PROFILE, False),
      (SCC_CRUISE_ADDRESSES, (), STINGER_STOCK_PROFILE, False),
      ((), FACTORY_SCC_ADDRESSES, STINGER_STOCK_PROFILE, False),
      (FACTORY_SCC_ADDRESSES, FACTORY_SCC_ADDRESSES, STINGER_CAN2_PROFILE, True),
      (SCC_CRUISE_ADDRESSES, FACTORY_SCC_ADDRESSES, STINGER_CAN2_PROFILE, True),
      ((SCC11_ADDR,), FACTORY_SCC_ADDRESSES, STINGER_CAN2_PROFILE, True),
      ((), FACTORY_SCC_ADDRESSES, STINGER_CAN2_PROFILE, True),
      ((), (), STINGER_CAN2_PROFILE, True),
    )
    for camera, powertrain, vehicle, camera_scc in routes:
      with self.subTest(camera=camera, powertrain=powertrain, vehicle=vehicle):
        interface = self.get_interface(scc=False, camera=camera, powertrain=powertrain, vehicle=vehicle)
        cp = interface.CP
        self.assertTrue(cp.pcmCruise)
        self.assertFalse(cp.openpilotLongitudinalControl)
        self.assertFalse(uses_scc_following(cp))
        self.assertEqual(bool(cp.flags & HyundaiFlags.CAMERA_SCC), camera_scc)
        self.assertEqual(bool(cp.safetyConfigs[0].safetyParam & HyundaiSafetyFlags.CAMERA_SCC), camera_scc)
        self.assertFalse(cp.safetyConfigs[0].safetyParam & HyundaiSafetyFlags.LONG)
        if camera_scc:
          messages = interface.can_parsers[Bus.cam].message_states
          self.assertTrue(all(not messages[address].ignore_alive for address in FACTORY_SCC_ADDRESSES))
          with patch("opendbc.car.hyundai.interface.disable_ecu") as disable_ecu:
            interface.init(cp, None, None)
          disable_ecu.assert_not_called()

  def test_manual_profile_does_not_override_vehicle_identification(self):
    interface = self.get_interface(camera=FACTORY_SCC_ADDRESSES, powertrain=FACTORY_SCC_ADDRESSES,
                                   vehicle=STINGER_CAN2_PROFILE, source=structs.CarParams.FingerprintSource.fixed)
    self.assertFalse(interface.CP.flags & HyundaiFlags.CAMERA_SCC)
    self.assertFalse(uses_scc_following(interface.CP))

  def test_scc_enabled_keeps_factory_can0_after_mirrored_boot(self):
    packer = CANPacker("hyundai_can_generated")
    cruise = packer.make_can_msg("SCC11", 0, {"MainMode_ACC": 1, "TauGapSet": 2})
    lkas = packer.make_can_msg("LKAS11", 2, {})
    for vehicle in ("auto", "stinger_2018"):
      with self.subTest(vehicle=vehicle):
        interface = self.get_interface(camera=FACTORY_SCC_ADDRESSES, powertrain=FACTORY_SCC_ADDRESSES, vehicle=vehicle)
        cp = interface.CP
        self.assertFalse(cp.flags & HyundaiFlags.CAMERA_SCC)
        self.assertFalse(cp.safetyConfigs[0].safetyParam & HyundaiSafetyFlags.CAMERA_SCC)
        self.assertTrue(uses_scc_following(cp))
        self.assertTrue(cp.pcmCruise)
        self.assertFalse(cp.openpilotLongitudinalControl)
        for frame in range(5):
          state = interface.update([(1_000_000_000 + frame * 20_000_000, [cruise, lkas])])
        self.assertTrue(state.cruiseState.available)
        self.assertEqual(state.cruiseState.leadDistanceBars, 2)

  def test_other_models_keep_their_original_parameters(self):
    cp = self.get_interface(car=CAR.HYUNDAI_ELANTRA).CP
    original = self.get_interface(car=CAR.HYUNDAI_ELANTRA, configure=False).CP
    self.assertFalse(uses_scc_following(cp))
    self.assertEqual(cp.to_dict(), original.to_dict())

  def test_stock_scc_frames_are_optional_and_do_not_enable_host_control(self):
    interface = self.get_interface()
    self.assertTrue(uses_scc_following(interface.CP))
    with patch("opendbc.car.hyundai.interface.disable_ecu") as disable_ecu:
      interface.init(interface.CP, None, None)
    disable_ecu.assert_not_called()

    packer = CANPacker("hyundai_can_generated")
    radar = interface.RadarInterface(interface.CP)
    lkas = packer.make_can_msg("LKAS11", 2, {})
    for frame in range(10):
      time_ns = 1_000_000_000 + frame * 20_000_000
      lead = packer.make_can_msg("SCC11", 2, {"MainMode_ACC": 1, "TauGapSet": 3, "ObjValid": 1,
                                             "ACC_ObjStatus": 1, "ACC_ObjDist": 12.0, "ACC_ObjRelSpd": -1.0})
      packets = [(time_ns, [lkas, lead])]
      state = interface.update(packets)
      radar_data = radar.update(packets)

    self.assertEqual(state.cruiseState.leadDistanceBars, 3)
    self.assertFalse(radar_data.errors.canError)
    self.assertAlmostEqual(radar_data.points[0].dRel, 12.0)
    self.assertAlmostEqual(radar_data.points[0].vRel, -1.0)
    cc = structs.CarControl.new_message(enabled=True, longActive=True)
    cc.actuators.accel = 0.5
    _, sent = interface.apply(cc.as_reader(), time_ns)
    self.assertTrue({SCC11_ADDR, 0x421, 0x38D, 0x7D0}.isdisjoint(addr for addr, _, _ in sent))

    for frame in range(10, 20):
      packets = [(1_000_000_000 + frame * 20_000_000, [lkas])]
      state = interface.update(packets)
      radar_data = radar.update(packets)

    self.assertTrue(interface.can_parsers[Bus.cam].can_valid)
    self.assertEqual(state.cruiseState.leadDistanceBars, 0)
    self.assertFalse(radar_data.errors.canError)
    self.assertFalse(radar_data.points)

  def test_reads_stock_can0_scc_that_arrives_after_fingerprinting(self):
    interface = self.get_interface(camera=(), powertrain=())
    self.assertTrue(uses_scc_following(interface.CP))
    self.assertFalse(interface.CP.flags & HyundaiFlags.CAMERA_SCC)
    self.assertFalse(interface.CP.openpilotLongitudinalControl)
    packer = CANPacker("hyundai_can_generated")
    radar = interface.RadarInterface(interface.CP)
    lead = packer.make_can_msg("SCC11", 0, {"MainMode_ACC": 1, "TauGapSet": 2, "ObjValid": 1,
                                           "ACC_ObjStatus": 1, "ACC_ObjDist": 21.0, "ACC_ObjRelSpd": -2.0})
    for frame in range(10):
      packets = [(1_000_000_000 + frame * 20_000_000, [lead])]
      state = interface.update(packets)
      radar_data = radar.update(packets)

    self.assertEqual(state.cruiseState.leadDistanceBars, 2)
    self.assertAlmostEqual(radar_data.points[0].dRel, 21.0)
    self.assertAlmostEqual(radar_data.points[0].vRel, -2.0)

  def test_scc_lead_prefers_cruise_bus_and_expires_both_sources(self):
    interface = self.get_interface(camera=(), powertrain=FACTORY_SCC_ADDRESSES, vehicle=STINGER_CAN2_PROFILE)
    self.assertTrue(interface.CP.flags & HyundaiFlags.CAMERA_SCC)
    radar = interface.RadarInterface(interface.CP)
    packer = CANPacker("hyundai_can_generated")
    main_lead = packer.make_can_msg("SCC11", 0, {"ObjValid": 1, "ACC_ObjStatus": 1, "ACC_ObjDist": 26.0})
    camera_lead = packer.make_can_msg("SCC11", 2, {"ObjValid": 1, "ACC_ObjStatus": 1, "ACC_ObjDist": 60.0})
    short_camera_lead = CanData(camera_lead[0], camera_lead[1][:7], 2)
    now = 1_000_000_000
    for _ in range(5):
      camera_data = radar.update([(now, [main_lead, camera_lead])])
      now += 20_000_000
    self.assertAlmostEqual(camera_data.points[0].dRel, 60.0)
    camera_track_id = camera_data.points[0].trackId

    for _ in range(10):
      main_data = radar.update([(now, [main_lead, short_camera_lead])])
      now += 20_000_000
    self.assertAlmostEqual(main_data.points[0].dRel, 26.0)
    self.assertNotEqual(main_data.points[0].trackId, camera_track_id)

    for _ in range(10):
      expired_data = radar.update([(now, [short_camera_lead])])
      now += 20_000_000
    self.assertFalse(expired_data.points)


class TestStingerSccBusCheck(unittest.TestCase):
  def setUp(self):
    self.check = StingerSccBusCheck()
    self.start_ns = 1_000_000_000
    self.sample_end_ns = self.start_ns + RELAY_SETTLE_NS + SCC_BUS_SAMPLE_NS
    self.can0 = [CanData(addr, bytes(8), 0) for addr in FACTORY_SCC_ADDRESSES]
    self.can2 = [CanData(addr, bytes(8), 2) for addr in FACTORY_SCC_ADDRESSES]

  def test_inactive_keepalive_requires_can2_isolation_before_full_validation(self):
    self.check.update([(self.start_ns, self.can0 + self.can2)], relay_active=True, can_valid=True)
    t = self.start_ns + SCC_IDLE_CHECK_NS
    self.check.update([(t, self.can2[:2])], relay_active=True, can_valid=True)
    self.check.update([(t + SCC_MESSAGE_TIMEOUT_NS, self.can2[:2])], relay_active=True, can_valid=True)
    self.assertFalse(self.check.idle_ready)
    t += SCC_MESSAGE_TIMEOUT_NS + 1
    self.check.update([(t, self.can2)], relay_active=True, can_valid=True)
    self.assertTrue(self.check.idle_ready)
    self.assertFalse(self.check.ready)
    self.check.update([(t + 1, self.can0 + self.can2)], relay_active=True, can_valid=True)
    self.assertFalse(self.check.idle_ready)
    self.check.update([(self.sample_end_ns, self.can2)], relay_active=True, can_valid=True)
    self.assertTrue(self.check.ready)

  def test_requires_fresh_can2_after_relay_transition(self):
    self.check.update([(self.start_ns, self.can0 + self.can2)], relay_active=False, can_valid=True)
    self.assertFalse(self.check.ready)
    self.check.update([(self.start_ns, self.can0 + self.can2)], relay_active=True, can_valid=True)
    self.check.update([(self.sample_end_ns - 1, self.can2)], relay_active=True, can_valid=True)
    self.assertFalse(self.check.ready)
    self.check.update([(self.sample_end_ns, self.can2)], relay_active=True, can_valid=True)
    self.assertTrue(self.check.ready)
    self.assertFalse(self.check.can0_messages)

    missing_ns = self.sample_end_ns + SCC_MESSAGE_TIMEOUT_NS + 1
    self.check.update([(missing_ns, self.can2[:-1])], relay_active=True, can_valid=True)
    self.assertFalse(self.check.ready)
    self.assertTrue(self.check.was_ready)

  def test_rejects_can0_scc_after_relay_settles(self):
    self.check.update([(self.start_ns, self.can0 + self.can2)], relay_active=True, can_valid=True)
    self.check.update([(self.sample_end_ns, self.can0 + self.can2)], relay_active=True, can_valid=True)
    self.assertEqual(self.check.can0_messages, set(FACTORY_SCC_ADDRESSES))
    self.assertFalse(self.check.ready)
    self.check.update([(self.sample_end_ns + 20_000_000, self.can2)], relay_active=True, can_valid=True)
    self.assertFalse(self.check.ready)

  def test_can2_cruise_pair_waits_for_factory_fca(self):
    self.check.update([(self.start_ns, self.can2[:-1])], relay_active=True, can_valid=True)
    self.check.update([(self.sample_end_ns, self.can2[:-1])], relay_active=True, can_valid=True)
    self.assertFalse(self.check.ready)
    self.check.update([(self.sample_end_ns + 20_000_000, self.can2)], relay_active=True, can_valid=True)
    self.assertTrue(self.check.ready)

  def test_safety_mode_loss_requires_a_new_relay_sample(self):
    self.check.update([(self.start_ns, self.can2)], relay_active=True, can_valid=True)
    self.check.update([(self.sample_end_ns, self.can2)], relay_active=True, can_valid=True)
    self.assertTrue(self.check.ready)
    self.check.update([], relay_active=True, can_valid=False)
    self.assertFalse(self.check.ready)
    self.check.update([], relay_active=False, can_valid=False)
    self.check.update([(self.sample_end_ns + 20_000_000, self.can2)], relay_active=True, can_valid=True)
    self.assertFalse(self.check.ready)


class TestStingerAutoLaneChange(unittest.TestCase):
  def setUp(self):
    from openpilot.cereal import log
    from openpilot.selfdrive.controls.lib.desire_helper import StingerLaneChange

    self.log = log
    self.helper = StingerLaneChange(500)
    self.cs = structs.CarState.new_message(canValid=True, gearShifter="drive", vEgo=20., stingerBsmReady=True)
    self.cc = structs.CarControl.new_message(latActive=True, longActive=False)
    self.dm = log.DriverMonitoringState.new_message(activePolicy="vision")
    self.dm.visionPolicyState.faceDetected = True

    class Inputs(dict):
      pass

    self.sm = Inputs(carState=self.cs, carControl=self.cc, driverMonitoringState=self.dm)
    self.sm.valid = dict.fromkeys(self.sm, True)
    self.sm.alive = dict.fromkeys(self.sm, True)
    self.model = log.ModelDataV2.new_message(laneLineProbs=[.9]*4, roadEdgeStds=[.1]*2)
    for key, offsets in (("laneLines", [-5.4, -1.8, 1.8, 5.4]), ("roadEdges", [-6., 6.])):
      for line, y in zip(self.model.init(key, len(offsets)), offsets, strict=True):
        line.y = [y]*33
    self.pulses = []
    self.frame = 0
    self.run_frames(15)

  def run_frames(self, count, stale=None):
    for _ in range(count):
      self.frame += 1
      now = 10. + self.frame / 20
      self.sm.recv_time = dict.fromkeys(self.sm, now)
      self.sm.logMonoTime = dict.fromkeys(self.sm, round((now - .01) * 1e9))
      if stale:
        self.sm.recv_time[stale] -= .4
      self.model.frameId = self.frame
      self.model.timestampEof = int((now - .04) * 1e9)
      self.helper.step(self.sm, now, self.frame, self.model.timestampEof)
      if self.helper.desire != self.log.Desire.none:
        self.pulses.append(self.helper.desire)
      self.helper.observe(self.model, True, 0.)

  def signal(self, left=True):
    self.cs.leftBlinker, self.cs.rightBlinker = left, not left
    self.cs.stingerTurnLamp = 1 if left else 2

  def test_one_request_per_signal(self):
    self.signal()
    self.run_frames(10)
    self.assertFalse(self.pulses)
    self.run_frames(220)
    self.assertEqual(self.pulses, [self.log.Desire.laneChangeLeft])
    self.cs.leftBlinker = False
    self.cs.stingerTurnLamp = 0
    self.run_frames(15)
    self.cc.longActive = True
    self.signal(False)
    self.run_frames(30)
    self.assertEqual(self.pulses, [self.log.Desire.laneChangeLeft, self.log.Desire.laneChangeRight])

  def test_bsm_clear_requires_an_extra_second(self):
    self.signal()
    self.cs.leftBlindspot = True
    self.run_frames(25)
    self.cs.leftBlindspot = False
    self.run_frames(19)
    self.assertFalse(self.pulses)
    self.run_frames(3)
    self.assertEqual(len(self.pulses), 1)

  def test_shoulder_and_taper_block_start(self):
    self.signal()
    self.model.laneLineProbs = [.1, .9, .9, .9]
    self.run_frames(20)
    self.model.laneLineProbs = [.9]*4
    self.model.roadEdges[0].y[12] = -3.
    self.run_frames(20)
    self.model.roadEdges[0].y[12] = -6.
    self.model.laneLines[0].y[0] = -4.
    self.run_frames(20)
    self.assertFalse(self.pulses)

  def test_cancel_without_rearming(self):
    for reason in ("brake", "steering", "hazards", "driver", "bsm", "can", "lat", "speed", "stale", "lamp"):
      with self.subTest(reason=reason):
        self.setUp()
        self.signal()
        self.run_frames(10)
        self.cs.brakePressed = reason == "brake"
        self.cs.steeringPressed = reason == "steering"
        self.cs.steeringTorque = -100 if self.cs.steeringPressed else 0
        self.cs.rightBlinker = reason == "hazards"
        self.dm.visionPolicyState.isDistracted = reason == "driver"
        self.cs.stingerBsmReady = reason != "bsm"
        self.cs.canValid = reason != "can"
        self.cc.latActive = reason != "lat"
        self.cs.vEgo = 10. if reason == "speed" else 20.
        if reason == "lamp":
          self.cs.stingerTurnLamp = 0
        self.run_frames(10, "driverMonitoringState" if reason == "stale" else None)
        self.cs.brakePressed = self.cs.steeringPressed = self.cs.rightBlinker = False
        self.cs.stingerBsmReady = self.cs.canValid = self.cc.latActive = True
        self.dm.visionPolicyState.isDistracted = False
        self.cs.vEgo = 20.
        self.run_frames(30)
        self.assertFalse(self.pulses)
