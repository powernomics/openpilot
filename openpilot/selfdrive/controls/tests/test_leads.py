from openpilot.common.test import OpenpilotTestCase
import openpilot.cereal.messaging as messaging

from opendbc.car.toyota.values import CAR as TOYOTA
from openpilot.cereal import log
from openpilot.selfdrive.controls.radard import RADAR_TO_CAMERA, get_stinger_vision_obstacle
from openpilot.selfdrive.test.process_replay import replay_process_with_name


class TestLeads(OpenpilotTestCase):
  def test_stinger_vision_obstacle_is_closer_and_distinct_from_scc(self):
    model = log.ModelDataV2.new_message()
    model.velocity.x = [12.5]
    lead = model.init('leadsV3', 1)[0]
    lead.prob, lead.x, lead.y, lead.v, lead.a = 0.99, [24.0 + RADAR_TO_CAMERA], [0.0], [0.0], [0.1]
    scc = log.RadarState.LeadData.new_message(present=True, radar=True, dRel=56.0, vLead=12.5)
    obstacle = get_stinger_vision_obstacle(12.5, model, scc)
    assert obstacle is not None and abs(obstacle['dRel'] - 24.0) < 1e-3
    assert obstacle['vLead'] == 0.0 and obstacle['aLeadK'] == 0.0

    # The stopped vehicle remains a separate obstacle throughout deceleration.
    for speed in (1.01, 0.99, 0.0):
      model.velocity.x = [speed]
      obstacle = get_stinger_vision_obstacle(speed, model, scc)
      assert obstacle is not None and obstacle['vLead'] == 0.0
    model.velocity.x = [12.5]

    scc.dRel, scc.vLead = 24.8, 0.0
    assert get_stinger_vision_obstacle(12.5, model, scc) is None

    scc.dRel, scc.vLead = 56.0, 12.5
    lead.y = [3.0]
    assert get_stinger_vision_obstacle(12.5, model, scc) is None
    lead.y, lead.prob = [0.0], 0.5
    assert get_stinger_vision_obstacle(12.5, model, scc) is None

  def test_radar_fault(self):
    # if there's no radar-related can traffic, radard should either not respond or respond with an error
    # this is tightly coupled with underlying car radar_interface implementation, but it's a good sanity check
    def single_iter_pkg():
      # single iter package, with meaningless cans and empty carState/modelV2
      msgs = []
      for _ in range(500):
        can = messaging.new_message("can", 1)
        cs = messaging.new_message("carState")
        cp = messaging.new_message("carParams")
        msgs.append(can.as_reader())
        msgs.append(cs.as_reader())
        msgs.append(cp.as_reader())
      model = messaging.new_message("modelV2")
      msgs.append(model.as_reader())

      return msgs

    msgs = [m for _ in range(3) for m in single_iter_pkg()]
    out = replay_process_with_name("card", msgs, fingerprint=TOYOTA.TOYOTA_COROLLA_TSS2)
    states = [m for m in out if m.which() == "radarTracks"]
    failures = [not state.valid for state in states]

    assert len(states) == 0 or all(failures)
