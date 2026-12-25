import pytest

from opendbc.can import CANParser
from opendbc.car import Bus, structs
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.values import CAR
from openpilot.selfdrive.controls.lib.stinger_manual_steering import RESUME_SAMPLES, StingerManualSteering


@pytest.mark.parametrize("direction", [-1, 1])
def test_large_manual_turn_releases_the_stinger_steering_request(direction):
  handoff = StingerManualSteering()
  interface = CarInterface(CarInterface.get_non_essential_params(CAR.KIA_STINGER))
  camera = interface.can_parsers[Bus.cam]
  interface.CS.lkas11 = camera.vl["LKAS11"]
  lkas_parser = CANParser(camera.dbc_name, [("LKAS11", 100)], 0)
  state = structs.CarState.new_message(canValid=True)
  control = structs.CarControl.new_message()

  def step(frame):
    control.latActive = handoff.update(state, True, True, True, True)
    control.actuators.torque = handoff.limit_torque(float(direction))
    interface.CS.out = state.as_reader()
    now_ns = 1_000_000_000 + frame * 10_000_000
    output, messages = interface.apply(control.as_reader(), now_ns)
    lkas_parser.update([(now_ns, messages)])
    lkas = lkas_parser.vl["LKAS11"]
    return abs(output.torqueOutputCan), int(lkas["CF_Lkas_ActToi"]), int(lkas["CF_Lkas_ToiFlt"])

  for frame in range(150):
    initial_torque, requested, fault = step(frame)
  assert initial_torque > 0 and requested == 1 and fault == 0

  state.steeringPressed = True
  state.steeringAngleDeg = 100.0 * direction
  state.steeringTorque = 200.0 * direction
  previous_torque = initial_torque
  for frame in range(150, 250):
    torque, requested, fault = step(frame)
    assert 0 <= previous_torque - torque <= interface.CC.params.STEER_DELTA_DOWN
    assert fault == 0
    previous_torque = torque
  assert torque == requested == 0

  state.steeringAngleDeg = 10.0 * direction
  state.steeringPressed = False
  state.steeringTorque = 0.0
  for frame in range(250, 250 + RESUME_SAMPLES):
    assert step(frame) == (0, 0, 0)
  torque, requested, fault = step(250 + RESUME_SAMPLES)
  assert 0 < torque <= interface.CC.params.STEER_DELTA_UP
  assert requested == 1 and fault == 0


@pytest.mark.parametrize("enabled,pressed,angle", [(False, True, 100.0), (True, False, 100.0), (True, True, 40.0)])
def test_handoff_is_limited_to_large_manual_turns_in_mads(enabled, pressed, angle):
  handoff = StingerManualSteering()
  state = structs.CarState.new_message(steeringAngleDeg=angle, steeringPressed=pressed)
  assert handoff.update(state, enabled, True, True, True)
  assert handoff.limit_torque(0.4) == 0.4


def test_handoff_stops_output_on_a_fault_and_does_not_reverse_torque():
  handoff = StingerManualSteering()
  state = structs.CarState.new_message(steeringAngleDeg=65.0, steeringPressed=True)
  assert handoff.limit_torque(0.4) == 0.4
  assert handoff.update(state, True, True, True, True)
  assert 0.0 < handoff.limit_torque(1.0) < 0.4
  assert handoff.update(state, True, True, True, True)
  assert handoff.limit_torque(-1.0) == 0.0
  assert not handoff.update(state, True, False, True, True)
  assert handoff.limit_torque(0.4) == 0.0


@pytest.mark.parametrize("angle,rate,available,valid,new_sample", [
  (60.0, 0.0, True, True, True),
  (10.0, 40.0, True, True, True),
  (10.0, 0.0, False, True, True),
  (10.0, 0.0, True, False, True),
  (10.0, 0.0, True, True, False),
])
def test_handoff_waits_for_stable_fresh_and_healthy_steering(angle, rate, available, valid, new_sample):
  handoff = StingerManualSteering()
  state = structs.CarState.new_message(steeringAngleDeg=90.0, steeringPressed=True)
  for _ in range(100):
    handoff.update(state, True, True, True, True)
  state.steeringAngleDeg = angle
  state.steeringRateDeg = rate
  state.steeringPressed = False
  for _ in range(RESUME_SAMPLES * 2):
    assert not handoff.update(state, True, available, valid, new_sample)
    assert handoff.limit_torque(0.5) == 0.0

  state.steeringAngleDeg = 0.0
  state.steeringRateDeg = 0.0
  for _ in range(RESUME_SAMPLES):
    assert not handoff.update(state, True, True, True, True)
  assert handoff.update(state, True, True, True, True)
  assert 0 < handoff.limit_torque(0.5) < 0.5

  state.steeringPressed = True
  assert not handoff.update(state, True, True, True, True)
  assert handoff.limit_torque(0.5) == 0.0
