import unittest
from functools import partial
from unittest.mock import patch

from opendbc.can.packer import CANPacker
from opendbc.car import Bus, structs
from opendbc.car.car_helpers import get_car
from opendbc.car.hyundai.radar_interface import SCC11_ADDR
from opendbc.car.hyundai.values import CAR, HyundaiFlags, HyundaiSafetyFlags
from openpilot.selfdrive.car.scc_following import FACTORY_SCC_ADDRESSES, SccFollowingSettings, configure_stinger_scc, uses_scc_following


class TestStingerCan2Scc(unittest.TestCase):
  def get_interface(self, *, car=CAR.KIA_STINGER, scc=True, configure=True, camera=(SCC11_ADDR,), powertrain=()):
    fingerprints = {0: dict.fromkeys(powertrain, 8), 1: {}, 2: dict.fromkeys(camera, 8)}
    fingerprint = car, fingerprints, "", [], structs.CarParams.FingerprintSource.fw, True
    setup = partial(configure_stinger_scc, settings=SccFollowingSettings(use_scc=scc)) if configure else None
    with patch("opendbc.car.car_helpers.fingerprint", return_value=fingerprint):
      return get_car(None, None, None, True, False, configure=setup)

  def test_stinger_keeps_factory_cruise_even_if_alpha_was_enabled(self):
    for scc, has_can2 in ((False, True), (True, False), (True, True)):
      with self.subTest(scc=scc, has_can2=has_can2):
        cp = self.get_interface(scc=scc, camera=(SCC11_ADDR,) if has_can2 else ()).CP
        self.assertFalse(cp.openpilotLongitudinalControl)
        self.assertFalse(cp.alphaLongitudinalAvailable)
        self.assertTrue(cp.pcmCruise)
        self.assertEqual(uses_scc_following(cp), scc and has_can2)
        self.assertFalse(cp.safetyConfigs[0].safetyParam & (HyundaiSafetyFlags.CAMERA_SCC | HyundaiSafetyFlags.LONG))

  def test_isolated_complete_can2_route_uses_factory_camera_scc(self):
    routes = (
      (FACTORY_SCC_ADDRESSES, (), True),
      (FACTORY_SCC_ADDRESSES, FACTORY_SCC_ADDRESSES, False),
      (FACTORY_SCC_ADDRESSES[:-1], (), False),
    )
    for camera, powertrain, isolated in routes:
      with self.subTest(camera=camera, powertrain=powertrain):
        interface = self.get_interface(scc=False, camera=camera, powertrain=powertrain)
        cp = interface.CP
        self.assertTrue(cp.pcmCruise)
        self.assertFalse(cp.openpilotLongitudinalControl)
        self.assertFalse(uses_scc_following(cp))
        self.assertEqual(bool(cp.flags & HyundaiFlags.CAMERA_SCC), isolated)
        self.assertEqual(bool(cp.safetyConfigs[0].safetyParam & HyundaiSafetyFlags.CAMERA_SCC), isolated)
        self.assertFalse(cp.safetyConfigs[0].safetyParam & HyundaiSafetyFlags.LONG)
        if isolated:
          messages = interface.can_parsers[Bus.cam].message_states
          self.assertTrue(all(not messages[address].ignore_alive for address in FACTORY_SCC_ADDRESSES))
          with patch("opendbc.car.hyundai.interface.disable_ecu") as disable_ecu:
            interface.init(cp, None, None)
          disable_ecu.assert_not_called()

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
