"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

See the accompanying sunnypilot LICENSE.md.
"""
from opendbc.car import structs
from opendbc.car.hyundai.values import CAR, HyundaiFlags, HyundaiSafetyFlags
from opendbc.safety import ALTERNATIVE_EXPERIENCE


class MadsSteeringModeOnBrake:
  REMAIN_ACTIVE = 0
  PAUSE = 1
  DISENGAGE = 2


def apply_stinger_mads(CP: structs.CarParams, params) -> None:
  if CP.carFingerprint != CAR.KIA_STINGER or CP.safetyConfigs[0].safetyModel != structs.CarParams.SafetyModel.hyundai:
    return
  if not params.get_bool("Mads"):
    return

  CP.alternativeExperience |= ALTERNATIVE_EXPERIENCE.ENABLE_MADS
  steering_mode = params.get("MadsSteeringMode", return_default=True)
  if steering_mode == MadsSteeringModeOnBrake.DISENGAGE:
    CP.alternativeExperience |= ALTERNATIVE_EXPERIENCE.MADS_DISENGAGE_LATERAL_ON_BRAKE
  elif steering_mode == MadsSteeringModeOnBrake.PAUSE:
    CP.alternativeExperience |= ALTERNATIVE_EXPERIENCE.MADS_PAUSE_LATERAL_ON_BRAKE

  CP.safetyConfigs[0].safetyParam |= HyundaiSafetyFlags.STINGER_FACTORY_MODES.value
  if CP.flags & HyundaiFlags.HAS_LDA_BUTTON:
    CP.safetyConfigs[0].safetyParam |= HyundaiSafetyFlags.HAS_LDA_BUTTON.value
