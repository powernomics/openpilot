from opendbc.car import DT_CTRL, structs
from opendbc.car.hyundai.values import CAR, HyundaiSafetyFlags

SafetyModel = structs.CarParams.SafetyModel
ButtonType = structs.CarState.ButtonEvent.Type
ENABLE_FRAMES = round(1.0 / DT_CTRL)


def uses_stinger_mads(CP):
  return (CP is not None and CP.carFingerprint == CAR.KIA_STINGER
          and not CP.openpilotLongitudinalControl and len(CP.safetyConfigs) == 1
          and CP.safetyConfigs[0].safetyModel == SafetyModel.hyundai
          and bool(CP.safetyConfigs[0].safetyParam & HyundaiSafetyFlags.STINGER_MADS))


def stinger_mads_ready(CS):
  return (CS.canValid and CS.cruiseState.available and not CS.cruiseState.enabled
          and not CS.cruiseState.nonAdaptive and not CS.brakePressed and not CS.brakeHoldActive
          and not CS.accFaulted and not CS.steerFaultTemporary and not CS.steerFaultPermanent)


def stinger_mads_panda_allowed(CP, pandas):
  return (len(pandas) == 1 and pandas[0].controlsAllowed and not pandas[0].safetyRxChecksInvalid
          and pandas[0].safetyModel == CP.safetyConfigs[0].safetyModel
          and pandas[0].safetyParam == CP.safetyConfigs[0].safetyParam)


class StingerMads:
  def __init__(self):
    self.enable_until = -1

  def update(self, frame, CS, prior_CS, enabled, panda_allowed):
    main_pressed = any(event.type == ButtonType.mainCruise and event.pressed for event in CS.buttonEvents)
    cruise_pressed = any(event.pressed and event.type in (ButtonType.cancel, ButtonType.accelCruise, ButtonType.decelCruise)
                         for event in CS.buttonEvents)
    if not CS.canValid or CS.brakePressed or CS.brakeHoldActive or cruise_pressed or (enabled and main_pressed):
      self.enable_until = -1
      return False, enabled

    if main_pressed and not prior_CS.cruiseState.available:
      self.enable_until = frame + ENABLE_FRAMES

    ready = stinger_mads_ready(CS) and panda_allowed
    if not enabled and frame <= self.enable_until and ready:
      self.enable_until = -1
      return True, False
    return False, enabled and not ready
