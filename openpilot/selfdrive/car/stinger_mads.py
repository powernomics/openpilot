from opendbc.car import DT_CTRL, structs
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.values import CAR, HyundaiFlags, HyundaiSafetyFlags

SafetyModel = structs.CarParams.SafetyModel
ButtonType = structs.CarState.ButtonEvent.Type
GearShifter = structs.CarState.GearShifter
DRIVABLE_GEARS = (GearShifter.drive, *CarInterface.DRIVABLE_GEARS)
# Allow time for the Panda request window and the next pandaStates message.
ENABLE_FRAMES = round(1.7 / DT_CTRL)
# Match the Panda's allowance for CAN and carState samples arriving out of order.
STOCK_MAIN_ORDER_FRAMES = round(0.1 / DT_CTRL)


def uses_stinger_mads(CP):
  if CP is None or CP.carFingerprint != CAR.KIA_STINGER or len(CP.safetyConfigs) != 1:
    return False
  safety = CP.safetyConfigs[0]
  return (safety.safetyModel == SafetyModel.hyundai
          and bool(safety.safetyParam & HyundaiSafetyFlags.STINGER_MADS)
          and bool(safety.safetyParam & HyundaiSafetyFlags.LONG) == CP.openpilotLongitudinalControl)


def stinger_mads_ready(CS, *, allow_standstill_hold=False):
  brake_hold_ok = not CS.brakeHoldActive or (allow_standstill_hold and CS.standstill)
  return (CS.canValid and CS.gearShifter in DRIVABLE_GEARS and brake_hold_ok and not CS.parkingBrake
          and not CS.accFaulted and not CS.steerFaultTemporary and not CS.steerFaultPermanent)


def stinger_mads_panda_allowed(CP, pandas):
  return (len(pandas) == 1 and pandas[0].controlsAllowed and not pandas[0].safetyRxChecksInvalid
          and pandas[0].safetyModel == CP.safetyConfigs[0].safetyModel
          and pandas[0].safetyParam == CP.safetyConfigs[0].safetyParam)


class StingerMads:
  def __init__(self, CP):
    self.uses_stock_main = not CP.openpilotLongitudinalControl or bool(CP.flags & HyundaiFlags.CAMERA_SCC)
    self.disengage_buttons = (ButtonType.cancel,)
    if not self.uses_stock_main:
      self.disengage_buttons += (ButtonType.accelCruise, ButtonType.decelCruise)
    self.enable_until = -1
    self.stock_main_on_frame = -STOCK_MAIN_ORDER_FRAMES - 1
    self.stock_main_loss_frame: int | None = None
    self.limit_selected = False

  def update(self, frame, CS, prior_CS, enabled, mads_active, panda_allowed):
    cruise_presses = sum(event.type == ButtonType.mainCruise and event.pressed for event in CS.buttonEvents)
    limiter_presses = 0
    if self.uses_stock_main:
      limiter_presses = sum(event.type == ButtonType.speedLimiter and event.pressed for event in CS.buttonEvents)
    main_presses = cruise_presses + limiter_presses
    if not mads_active:
      self.limit_selected = False
      self.stock_main_loss_frame = None

    # On the Stinger's stock switch, the first press after confirmed Cruise selects LIMIT.
    # A second press from there selects OFF, even if the SCC display has not caught up.
    main_disables = enabled and main_presses > 0 and (
      not mads_active or not self.uses_stock_main or self.limit_selected or main_presses > 1)
    cruise_pressed = any(event.pressed and event.type in self.disengage_buttons for event in CS.buttonEvents)
    longitudinal_request = CS.buttonEnable and not (mads_active and self.uses_stock_main)
    if (not CS.canValid or CS.gearShifter not in DRIVABLE_GEARS or (CS.brakeHoldActive and not CS.standstill) or CS.parkingBrake
        or longitudinal_request or cruise_pressed or main_disables or (limiter_presses > 0 and not mads_active)):
      self.enable_until = -1
      self.stock_main_on_frame = frame - STOCK_MAIN_ORDER_FRAMES - 1
      self.stock_main_loss_frame = None
      self.limit_selected = False
      return False, mads_active or main_disables

    ready = stinger_mads_ready(CS, allow_standstill_hold=True) and panda_allowed
    if mads_active:
      if self.uses_stock_main:
        if main_presses == 1:
          self.limit_selected = True
        if self.limit_selected or CS.cruiseState.available:
          self.stock_main_loss_frame = None
        elif self.stock_main_loss_frame is None:
          self.stock_main_loss_frame = frame
        if self.stock_main_loss_frame is not None and frame - self.stock_main_loss_frame > STOCK_MAIN_ORDER_FRAMES:
          ready = False
      else:
        ready = ready and CS.cruiseState.available and not CS.cruiseState.enabled
      if not ready:
        self.limit_selected = False
        self.stock_main_loss_frame = None
      return False, not ready

    if CS.cruiseState.available and not prior_CS.cruiseState.available:
      self.stock_main_on_frame = frame
    stock_main_just_turned_on = frame - self.stock_main_on_frame <= STOCK_MAIN_ORDER_FRAMES
    if not enabled and cruise_presses == 1 and (not self.uses_stock_main or not prior_CS.cruiseState.available or stock_main_just_turned_on):
      self.enable_until = frame + ENABLE_FRAMES

    if not enabled and frame <= self.enable_until and ready and CS.cruiseState.available and not CS.cruiseState.enabled:
      self.enable_until = -1
      return True, False
    return False, False
