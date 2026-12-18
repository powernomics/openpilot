import unittest

import numpy as np

from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.values import CAR, HyundaiFlags
from opendbc.car.structs import CarState
from openpilot.cereal import log
from openpilot.selfdrive.car.scc_following import scc_following_time
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner


class TestStingerLeadPrediction(unittest.TestCase):
  def setUp(self):
    self.CP = CarInterface.get_params(CAR.KIA_STINGER, {0: {}, 1: {}, 2: {}}, [], True, False, docs=False)
    self.CP.flags |= HyundaiFlags.STINGER_SCC_LEAD.value
    cs = CarState.new_message(vCruise=30.0, standstill=True)
    cs.cruiseState.leadDistanceBars = 3
    model = log.ModelDataV2.new_message()
    model.init("leadsV3", 2)[0].a = [0.0, 1.5, 1.5, 1.5, 1.5, 1.5]
    model.action.desiredAcceleration = 1.0
    self.radar_state = log.RadarState.new_message()
    self.radar_state.leadOne = {"present": True, "radar": True, "dRel": 7.0, "aLeadTau": 1.5, "modelProb": 0.99}
    self.sm = {
      'carState': cs,
      'controlsState': log.ControlsState.new_message(longControlState='stopping'),
      'modelV2': model,
      'radarState': self.radar_state,
      'selfdriveState': log.SelfdriveState.new_message(enabled=True),
      'vehicleParameters': log.VehicleParameters.new_message(),
    }

  def test_scc_lead_moves_only_with_radar_motion(self):
    planner = LongitudinalPlanner(self.CP)
    planner.update(self.sm)
    np.testing.assert_allclose(planner.mpc.params[:, 2], 7.0)
    np.testing.assert_allclose(planner.mpc.params[:, 4], scc_following_time(3))

    self.radar_state.leadOne.vLead = self.radar_state.leadOne.vRel = 0.4
    planner.update(self.sm)
    self.assertGreater(planner.mpc.params[-1, 2], planner.mpc.params[0, 2])

  def test_camera_prediction_is_used_for_the_vision_lead(self):
    for use_scc, radar in ((True, False), (False, True)):
      with self.subTest(use_scc=use_scc, radar=radar):
        self.CP.flags = HyundaiFlags.STINGER_SCC_LEAD.value if use_scc else 0
        self.radar_state.leadOne.radar = radar
        planner = LongitudinalPlanner(self.CP)
        planner.update(self.sm)
        self.assertGreater(planner.mpc.params[-1, 2], 7.0)

  def test_model_stop_still_applies_with_a_moving_scc_lead(self):
    self.radar_state.leadOne.vLead = self.radar_state.leadOne.vRel = 1.0
    self.sm['modelV2'].action.desiredAcceleration = -1.0
    self.sm['modelV2'].action.shouldStop = True
    planner = LongitudinalPlanner(self.CP)
    planner.update(self.sm)
    self.assertTrue(planner.output_should_stop)
    self.assertLessEqual(planner.output_a_target, -1.0)
