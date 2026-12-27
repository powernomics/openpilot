from collections import deque
import copy
import math

from opendbc.can import CANDefine, CANParser
from opendbc.car import Bus, create_button_events, structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.hyundai.hyundaicanfd import CanBus
from opendbc.car.hyundai.radar_interface import SCC11_TIMEOUT_NS, get_fresh_scc11_parser
from opendbc.car.hyundai.values import HyundaiFlags, CAR, DBC, Buttons, CarControllerParams
from opendbc.car.interfaces import CarStateBase

ButtonType = structs.CarState.ButtonEvent.Type

PREV_BUTTON_SAMPLES = 8
CLUSTER_SAMPLE_RATE = 20  # frames
STANDSTILL_THRESHOLD = 12 * 0.03125
LCA11_TIMEOUT_NS = 300_000_000
LCA11_MERGE_WINDOW_NS = 60_000_000  # Allow one 20 Hz message period plus jitter.
STINGER_MODE_BUTTON_TIMEOUT_NS = 100_000_000
STINGER_NAV_TIMEOUT_NS = 1_000_000_000

# Cancel button can sometimes be ACC pause/resume button, main button can also enable on some cars
ENABLE_BUTTONS = (Buttons.RES_ACCEL, Buttons.SET_DECEL, Buttons.CANCEL)
BUTTONS_DICT = {Buttons.RES_ACCEL: ButtonType.accelCruise, Buttons.SET_DECEL: ButtonType.decelCruise,
                Buttons.GAP_DIST: ButtonType.gapAdjustCruise, Buttons.CANCEL: ButtonType.cancel}


def update_stinger_hda(cruise, parsers, cp_cruise, now, metric, previous_limit, pending=None,
                       confirmed_limit=None) -> tuple[int, int] | None:
  # HDA and head unit traffic may reach different buses. Never read our TX echoes.
  def latest(name, signal, timeout_ns):
    parser = max(parsers, key=lambda p: p.ts_nanos[name][signal])
    timestamp = parser.ts_nanos[name][signal]
    return parser.vl[name] if timestamp > 0 and 0 <= now - timestamp <= timeout_ns else None

  hda = latest("LFAHDA_MFC", "HDA_Active", 300_000_000)
  active = hda is not None and hda["HDA_Active"] == 1
  nav = latest("Navi_HU", "SpeedLim_Nav_Cam", STINGER_NAV_TIMEOUT_NS)
  cruise.hdaActive = active
  cruise.hdaIndicated = active or (hda is not None and hda["HDA_Icon_State"] in (1, 2))
  # The head unit may assert the camera bit outside a zone. Use only the factory SCC bus.
  factory_scc = get_fresh_scc11_parser((cp_cruise,), now)
  camera_act = factory_scc.vl["SCC11"]["Navi_SCC_Camera_Act"] if factory_scc is not None else 0
  camera_active = camera_act == 2
  # Retaining a sign is independent of permission to limit cruise speed.
  cruise.navCamera = (nav is not None and nav["SpeedLim_Nav_Cam"] == 1 and
                      (camera_active or (previous_limit > 0 and previous_limit == nav["SpeedLim_Nav_Clu"])))

  cruise.navCameraSpeedKph = 0
  cruise.hdaCameraLimitKph = 0
  if nav is None or not metric:
    return None
  if nav["SpeedLim_Nav_Cam"] == 0:
    cruise.hdaCameraLimitKph = -1
    return None
  limit = int(nav["SpeedLim_Nav_Clu"])
  if not 0 < limit < 255:
    return None

  # The live sign is independent of SCC, MADS and vehicle speed. It must not
  # confirm a camera for the next frame or authorize a cruise target.
  cruise.navCameraSpeedKph = limit

  # A restart can miss Act=2 at entry. Recover the camera icon only after both sources
  # have refreshed with the same warning. A cached frame cannot confirm itself.
  if not cruise.navCamera and camera_act == 1 and factory_scc is not None:
    if pending is None or pending[0] != limit or not 0 <= now - pending[1] <= STINGER_NAV_TIMEOUT_NS:
      return limit, now
    nav_ts = max(p.ts_nanos["Navi_HU"]["SpeedLim_Nav_Cam"] for p in parsers)
    scc_ts = factory_scc.ts_nanos["SCC11"]["Navi_SCC_Camera_Act"]
    if min(nav_ts, scc_ts) <= pending[1]:
      return pending
    cruise.navCamera = True

  if cruise.navCamera:
    # Only isolated Stinger longitudinal control may resume an already confirmed zone.
    # An Act=1 warning alone cannot supply a new target. After a cold start require
    # an independent, matching HDA request or wait for the usual Act=2 confirmation.
    hda_match = active and hda["HDA_VSetReq"] == limit
    resume = (confirmed_limit is not None and camera_act == 1 and
              (confirmed_limit == limit or hda_match))
    if (camera_active or resume) and (not active or hda_match):
      cruise.hdaCameraLimitKph = limit
  return None


class CarState(CarStateBase):
  def __init__(self, CP):
    super().__init__(CP)
    can_define = CANDefine(DBC[CP.carFingerprint][Bus.pt])
    self.cruise_buttons: deque = deque([Buttons.NONE] * PREV_BUTTON_SAMPLES, maxlen=PREV_BUTTON_SAMPLES)
    self.main_buttons: deque = deque([Buttons.NONE] * PREV_BUTTON_SAMPLES, maxlen=PREV_BUTTON_SAMPLES)
    self.lda_button = 0

    self.gear_msg_canfd = "ACCELERATOR" if CP.flags & HyundaiFlags.EV else \
                          "GEAR_ALT" if CP.flags & HyundaiFlags.CANFD_ALT_GEARS else \
                          "GEAR_ALT_2" if CP.flags & HyundaiFlags.CANFD_ALT_GEARS_2 else \
                          "GEAR_SHIFTER"
    if CP.flags & HyundaiFlags.CANFD:
      self.shifter_values = can_define.dv[self.gear_msg_canfd]["GEAR"]
    elif CP.flags & (HyundaiFlags.HYBRID | HyundaiFlags.EV):
      self.shifter_values = can_define.dv["ELECT_GEAR"]["Elect_Gear_Shifter"]
    elif self.CP.flags & HyundaiFlags.CLUSTER_GEARS:
      self.shifter_values = can_define.dv["CLU15"]["CF_Clu_Gear"]
    elif self.CP.flags & HyundaiFlags.TCU_GEARS:
      self.shifter_values = can_define.dv["TCU12"]["CUR_GR"]
    elif CP.flags & HyundaiFlags.FCEV:
      self.shifter_values = can_define.dv["EMS20"]["HYDROGEN_GEAR_SHIFTER"]
    else:
      self.shifter_values = can_define.dv["LVR12"]["CF_Lvr_Gear"]

    self.accelerator_msg_canfd = "ACCELERATOR" if CP.flags & HyundaiFlags.EV else \
                                 "ACCELERATOR_ALT" if CP.flags & HyundaiFlags.HYBRID else \
                                 "ACCELERATOR_BRAKE_ALT"
    self.cruise_btns_msg_canfd = "CRUISE_BUTTONS_ALT" if CP.flags & HyundaiFlags.CANFD_ALT_BUTTONS else \
                                 "CRUISE_BUTTONS"
    self.is_metric = False
    self.buttons_counter = 0

    self.cruise_info = {}
    self.stinger_scc_mode: tuple[int, int] | None = None
    self.stinger_scc_camera: tuple[int, int] | None = None
    self.stinger_pending_camera: tuple[int, int] | None = None
    self.stinger_confirmed_limit = 0
    self.stinger_cruise_on = False
    self.stinger_last_cruise_on_ns = 0
    self.stinger_limit_selected = False
    self.stinger_mode_button_pressed = False
    self.stinger_mode_button_ns = 0
    if CP.openpilotLongitudinalControl and CP.flags & HyundaiFlags.STINGER_SCC_LEAD:
      self.stinger_scc_mode = (0, 0)

    # On some cars, CLU15->CF_Clu_VehicleSpeed can oscillate faster than the dash updates. Sample at 5 Hz
    self.cluster_speed = 0
    self.cluster_speed_counter = CLUSTER_SAMPLE_RATE

    self.params = CarControllerParams(CP)

  def recent_button_interaction(self) -> bool:
    # On some newer model years, the CANCEL button acts as a pause/resume button based on the PCM state
    # To avoid re-engaging when openpilot cancels, check user engagement intention via buttons
    # Main button also can trigger an engagement on these cars
    return any(btn in ENABLE_BUTTONS for btn in self.cruise_buttons) or any(self.main_buttons)

  def stinger_mads_mode_available(self, cp, cp_cruise, now: int) -> bool:
    factory_scc = get_fresh_scc11_parser((cp_cruise,), now)
    cruise_on = factory_scc is not None and factory_scc.vl["SCC11"]["MainMode_ACC"] == 1
    if cruise_on:
      self.stinger_last_cruise_on_ns = factory_scc.ts_nanos["SCC11"]["MainMode_ACC"]
      if not self.stinger_cruise_on:
        self.stinger_limit_selected = False
    self.stinger_cruise_on = cruise_on

    clu_ts = cp.ts_nanos["CLU11"]["CF_Clu_SldMainSW"]
    buttons_fresh = 0 < clu_ts <= now and now - clu_ts <= STINGER_MODE_BUTTON_TIMEOUT_NS
    if not buttons_fresh or clu_ts - self.stinger_mode_button_ns > STINGER_MODE_BUTTON_TIMEOUT_NS:
      self.stinger_limit_selected = False
      self.stinger_mode_button_ns = 0
      self.stinger_mode_button_pressed = True

    if buttons_fresh:
      buttons = cp.vl_all["CLU11"]
      for main, limit in zip(buttons["CF_Clu_CruiseSwMain"], buttons["CF_Clu_SldMainSW"], strict=True):
        pressed = bool(main or limit)
        if pressed and not self.stinger_mode_button_pressed and self.stinger_mode_button_ns:
          # The limiter switch selects LIMIT before the engine starts enforcing a set speed.
          recent_cruise = (0 < self.stinger_last_cruise_on_ns <= now
                           and now - self.stinger_last_cruise_on_ns <= SCC11_TIMEOUT_NS)
          self.stinger_limit_selected = bool(limit and recent_cruise and not self.stinger_limit_selected)
        self.stinger_mode_button_pressed = pressed
        self.stinger_mode_button_ns = clu_ts

    return cruise_on or self.stinger_limit_selected

  def update(self, can_parsers) -> structs.CarState:
    cp = can_parsers[Bus.pt]
    cp_cam = can_parsers[Bus.cam]

    if self.CP.flags & HyundaiFlags.CANFD:
      return self.update_canfd(can_parsers)

    ret = structs.CarState()
    cp_cruise = cp_cam if self.CP.flags & HyundaiFlags.CAMERA_SCC else cp
    self.is_metric = cp.vl["CLU11"]["CF_Clu_SPEED_UNIT"] == 0
    speed_conv = CV.KPH_TO_MS if self.is_metric else CV.MPH_TO_MS

    ret.doorOpen = any([cp.vl["CGW1"]["CF_Gway_DrvDrSw"], cp.vl["CGW1"]["CF_Gway_AstDrSw"],
                        cp.vl["CGW2"]["CF_Gway_RLDrSw"], cp.vl["CGW2"]["CF_Gway_RRDrSw"]])

    ret.seatbeltUnlatched = cp.vl["CGW1"]["CF_Gway_DrvSeatBeltSw"] == 0

    self.parse_wheel_speeds(ret,
      cp.vl["WHL_SPD11"]["WHL_SPD_FL"],
      cp.vl["WHL_SPD11"]["WHL_SPD_FR"],
      cp.vl["WHL_SPD11"]["WHL_SPD_RL"],
      cp.vl["WHL_SPD11"]["WHL_SPD_RR"],
    )
    ret.standstill = cp.vl["WHL_SPD11"]["WHL_SPD_FL"] <= STANDSTILL_THRESHOLD and cp.vl["WHL_SPD11"]["WHL_SPD_RR"] <= STANDSTILL_THRESHOLD

    self.cluster_speed_counter += 1
    if self.cluster_speed_counter > CLUSTER_SAMPLE_RATE:
      self.cluster_speed = cp.vl["CLU15"]["CF_Clu_VehicleSpeed"]
      self.cluster_speed_counter = 0

      # Mimic how dash converts to imperial.
      # Sorento is the only platform where CF_Clu_VehicleSpeed is already imperial when not is_metric
      # TODO: CGW_USM1->CF_Gway_DrLockSoundRValue may describe this
      if not self.is_metric and self.CP.carFingerprint not in (CAR.KIA_SORENTO,):
        self.cluster_speed = math.floor(self.cluster_speed * CV.KPH_TO_MPH + CV.KPH_TO_MPH)

    ret.vEgoCluster = self.cluster_speed * speed_conv

    ret.steeringAngleDeg = cp.vl["SAS11"]["SAS_Angle"]
    ret.steeringRateDeg = cp.vl["SAS11"]["SAS_Speed"]
    ret.leftBlinker, ret.rightBlinker = self.update_blinker_from_lamp(
      50, cp.vl["CGW1"]["CF_Gway_TurnSigLh"], cp.vl["CGW1"]["CF_Gway_TurnSigRh"])
    ret.steeringTorque = cp.vl["MDPS12"]["CR_Mdps_StrColTq"]
    ret.steeringTorqueEps = cp.vl["MDPS12"]["CR_Mdps_OutTq"]
    ret.steeringPressed = self.update_steering_pressed(abs(ret.steeringTorque) > self.params.STEER_THRESHOLD, 5)
    ret.steerFaultTemporary = cp.vl["MDPS12"]["CF_Mdps_ToiUnavail"] != 0 or cp.vl["MDPS12"]["CF_Mdps_ToiFlt"] != 0

    scc = None
    now = max(cp.last_nonempty_nanos, cp_cam.last_nonempty_nanos)
    if self.CP.flags & HyundaiFlags.STINGER_SCC_LEAD:
      other_bus = cp if cp_cruise is cp_cam else cp_cam
      scc_parsers = (cp_cruise,) if self.CP.openpilotLongitudinalControl else (cp_cruise, other_bus)
      scc = get_fresh_scc11_parser(scc_parsers, now)

    # cruise state
    if self.CP.openpilotLongitudinalControl:
      # These are not used for engage/disengage since openpilot keeps track of state using the buttons
      ret.cruiseState.available = cp.vl["TCS13"]["ACCEnable"] == 0
      ret.cruiseState.enabled = cp.vl["TCS13"]["ACC_REQ"] == 1
      ret.cruiseState.standstill = False
      ret.cruiseState.nonAdaptive = False
      if self.stinger_scc_mode is not None:
        # The factory SCC selects the mode. Keep its indication in the SCC11 sent to the cluster.
        main_mode, info_display = 0, 0
        self.stinger_scc_camera = None
        if scc is not None:
          msg = scc.vl["SCC11"]
          main_mode = int(msg["MainMode_ACC"])
          info_display = int(msg["SCCInfoDisplay"])
          self.stinger_scc_camera = int(msg["Navi_SCC_Camera_Act"]), int(msg["Navi_SCC_Camera_Status"])
        self.stinger_scc_mode = main_mode, info_display

        clu11 = cp.vl["CLU11"]
        mode_switch_pressed = clu11["CF_Clu_CruiseSwMain"] or clu11["CF_Clu_SldMainSW"]
        ret.cruiseState.available = ret.cruiseState.available and main_mode == 1 and not mode_switch_pressed
        ret.cruiseState.nonAdaptive = info_display == 2
    else:
      ret.cruiseState.available = cp_cruise.vl["SCC11"]["MainMode_ACC"] == 1
      ret.cruiseState.enabled = cp_cruise.vl["SCC12"]["ACCMode"] != 0
      ret.cruiseState.standstill = cp_cruise.vl["SCC11"]["SCCInfoDisplay"] == 4.
      ret.cruiseState.nonAdaptive = cp_cruise.vl["SCC11"]["SCCInfoDisplay"] == 2.  # Shows 'Cruise Control' on dash
      ret.cruiseState.speed = cp_cruise.vl["SCC11"]["VSetDis"] * speed_conv

    if scc is not None:
      bars = scc.vl["SCC11"]["TauGapSet"]
      if 1 <= bars <= 4:
        ret.cruiseState.leadDistanceBars = int(bars)

    ret.brakePressed = cp.vl["TCS13"]["DriverOverride"] == 2  # 2 includes regen braking by user on HEV/EV
    if self.CP.carFingerprint == CAR.KIA_STINGER:
      ret.deprecated.brakeLights = bool(cp.vl["TCS13"]["BrakeLight"])
    ret.brakeHoldActive = cp.vl["TCS15"]["AVH_LAMP"] == 2  # 0 OFF, 1 ERROR, 2 ACTIVE, 3 READY
    ret.parkingBrake = cp.vl["TCS13"]["PBRAKE_ACT"] == 1
    ret.espDisabled = cp.vl["TCS11"]["TCS_PAS"] == 1
    ret.espActive = cp.vl["TCS11"]["ABS_ACT"] == 1
    ret.accFaulted = cp.vl["TCS13"]["ACCEnable"] != 0  # 0 ACC CONTROL ENABLED, 1-3 ACC CONTROL DISABLED

    if self.CP.flags & (HyundaiFlags.HYBRID | HyundaiFlags.EV | HyundaiFlags.FCEV):
      if self.CP.flags & HyundaiFlags.FCEV:
        ret.gasPressed = cp.vl["FCEV_ACCELERATOR"]["ACCELERATOR_PEDAL"] > 0
      elif self.CP.flags & HyundaiFlags.HYBRID:
        ret.gasPressed = cp.vl["E_EMS11"]["CR_Vcu_AccPedDep_Pos"] > 0
      else:
        ret.gasPressed = cp.vl["E_EMS11"]["Accel_Pedal_Pos"] > 0
    else:
      ret.gasPressed = bool(cp.vl["EMS16"]["CF_Ems_AclAct"])

    # Gear Selection via Cluster - For those Kia/Hyundai which are not fully discovered, we can use the Cluster Indicator for Gear Selection,
    # as this seems to be standard over all cars, but is not the preferred method.
    if self.CP.flags & (HyundaiFlags.HYBRID | HyundaiFlags.EV):
      gear = cp.vl["ELECT_GEAR"]["Elect_Gear_Shifter"]
    elif self.CP.flags & HyundaiFlags.FCEV:
      gear = cp.vl["EMS20"]["HYDROGEN_GEAR_SHIFTER"]
    elif self.CP.flags & HyundaiFlags.CLUSTER_GEARS:
      gear = cp.vl["CLU15"]["CF_Clu_Gear"]
    elif self.CP.flags & HyundaiFlags.TCU_GEARS:
      gear = cp.vl["TCU12"]["CUR_GR"]
    else:
      gear = cp.vl["LVR12"]["CF_Lvr_Gear"]

    ret.gearShifter = self.parse_gear_shifter(self.shifter_values.get(gear))

    if not self.CP.openpilotLongitudinalControl or self.CP.flags & HyundaiFlags.CAMERA_SCC:
      aeb_src = "FCA11" if self.CP.flags & HyundaiFlags.USE_FCA.value else "SCC12"
      aeb_sig = "FCA_CmdAct" if self.CP.flags & HyundaiFlags.USE_FCA.value else "AEB_CmdAct"
      aeb_warning = cp_cruise.vl[aeb_src]["CF_VSM_Warn"] != 0
      scc_warning = cp_cruise.vl["SCC12"]["TakeOverReq"] == 1  # sometimes only SCC system shows an FCW
      aeb_braking = cp_cruise.vl[aeb_src]["CF_VSM_DecCmdAct"] != 0 or cp_cruise.vl[aeb_src][aeb_sig] != 0
      ret.stockFcw = (aeb_warning or scc_warning) and not aeb_braking
      ret.stockAeb = aeb_warning and aeb_braking

    if self.CP.carFingerprint == CAR.KIA_STINGER:
      # Multiple receive buses can report the same warning at different times.
      lca_parsers = (cp, can_parsers[Bus.alt], cp_cam)
      lca_samples = [(parser, parser.ts_nanos["LCA11"]["CF_Lca_IndLeft"]) for parser in lca_parsers]
      newest = max(timestamp for _, timestamp in lca_samples)
      now = max(parser.last_nonempty_nanos for parser in lca_parsers)
      cruise = ret.cruiseState
      cruise.madsAvailable = self.stinger_mads_mode_available(cp, cp_cruise, now)
      previous = self.out.cruiseState
      recover = self.stinger_scc_mode is not None and cp_cruise is cp_cam
      self.stinger_pending_camera = update_stinger_hda(
        cruise, (cp_cam, cp), cp_cruise, now, self.is_metric, previous.navCameraSpeedKph if previous.navCamera else 0,
        self.stinger_pending_camera, self.stinger_confirmed_limit if recover else None)
      # Forget the confirmation on exit, navigation timeout, a different limit or an HDA conflict.
      if recover and cruise.hdaCameraLimitKph > 0:
        self.stinger_confirmed_limit = cruise.hdaCameraLimitKph
      elif not cruise.navCamera or cruise.navCameraSpeedKph != self.stinger_confirmed_limit or cruise.hdaActive:
        self.stinger_confirmed_limit = 0
      # Status 2 is present in the Stinger's recorded idle and warning frames.
      # A missing, conflicting or unrecognized status cannot authorize a maneuver.
      ret.stingerBsmReady = newest > 0 and 0 <= now - newest <= 150_000_000
      stamp = cp.ts_nanos["CGW1"]["CF_Gway_TurnSigLh"]
      if stamp > 0 and 0 <= now - stamp <= 100_000_000:
        lamps = cp.vl["CGW1"]
        pair = (lamps["CF_Gway_TurnSigLh"], lamps["CF_Gway_TurnSigRh"])
        ret.stingerTurnLamp = 1 if pair == (1, 0) else 2 if pair == (0, 1) else 0
      for parser, timestamp in lca_samples:
        if timestamp > 0 and 0 <= now - timestamp <= LCA11_TIMEOUT_NS and newest - timestamp <= LCA11_MERGE_WINDOW_NS:
          lca = parser.vl["LCA11"]
          if lca["CF_Lca_Stat"] != 2:
            ret.stingerBsmReady = False
          ret.leftBlindspot |= lca["CF_Lca_IndLeft"] != 0
          ret.rightBlindspot |= lca["CF_Lca_IndRight"] != 0
    elif self.CP.flags & HyundaiFlags.HAS_BSM:
      ret.leftBlindspot = cp.vl["LCA11"]["CF_Lca_IndLeft"] != 0
      ret.rightBlindspot = cp.vl["LCA11"]["CF_Lca_IndRight"] != 0

    # save the entire LKAS11 and CLU11
    self.lkas11 = copy.copy(cp_cam.vl["LKAS11"])
    self.clu11 = copy.copy(cp.vl["CLU11"])
    self.steer_state = cp.vl["MDPS12"]["CF_Mdps_ToiActive"]  # 0 NOT ACTIVE, 1 ACTIVE
    prev_cruise_buttons = self.cruise_buttons[-1]
    prev_main_buttons = self.main_buttons[-1]
    prev_lda_button = self.lda_button
    self.cruise_buttons.extend(cp.vl_all["CLU11"]["CF_Clu_CruiseSwState"])
    self.main_buttons.extend(cp.vl_all["CLU11"]["CF_Clu_CruiseSwMain"])
    if self.CP.flags & HyundaiFlags.HAS_LDA_BUTTON:
      self.lda_button = cp.vl["BCM_PO_11"]["LDA_BTN"]

    ret.buttonEvents = [*create_button_events(self.cruise_buttons[-1], prev_cruise_buttons, BUTTONS_DICT),
                        *create_button_events(self.main_buttons[-1], prev_main_buttons, {1: ButtonType.mainCruise}),
                        *create_button_events(self.lda_button, prev_lda_button, {1: ButtonType.lkas})]

    ret.blockPcmEnable = not self.recent_button_interaction()

    # low speed steer alert hysteresis logic (only for cars with steer cut off above 10 m/s)
    if ret.vEgo < (self.CP.minSteerSpeed + 2.) and self.CP.minSteerSpeed > 10.:
      self.low_speed_alert = True
    if ret.vEgo > (self.CP.minSteerSpeed + 4.):
      self.low_speed_alert = False
    ret.lowSpeedAlert = self.low_speed_alert

    return ret

  def update_canfd(self, can_parsers) -> structs.CarState:
    cp = can_parsers[Bus.pt]
    cp_cam = can_parsers[Bus.cam]

    ret = structs.CarState()

    self.is_metric = cp.vl["CRUISE_BUTTONS_ALT"]["DISTANCE_UNIT"] != 1
    speed_factor = CV.KPH_TO_MS if self.is_metric else CV.MPH_TO_MS

    if self.CP.flags & (HyundaiFlags.EV | HyundaiFlags.HYBRID):
      ret.gasPressed = cp.vl[self.accelerator_msg_canfd]["ACCELERATOR_PEDAL"] > 1e-5
    else:
      ret.gasPressed = bool(cp.vl[self.accelerator_msg_canfd]["ACCELERATOR_PEDAL_PRESSED"])

    ret.brakePressed = cp.vl["TCS"]["DriverBraking"] == 1

    ret.doorOpen = cp.vl["DOORS_SEATBELTS"]["DRIVER_DOOR"] == 1
    ret.seatbeltUnlatched = cp.vl["DOORS_SEATBELTS"]["DRIVER_SEATBELT"] == 0

    gear = cp.vl[self.gear_msg_canfd]["GEAR"]
    ret.gearShifter = self.parse_gear_shifter(self.shifter_values.get(gear))

    # TODO: figure out positions
    self.parse_wheel_speeds(ret,
      cp.vl["WHEEL_SPEEDS"]["WHL_SpdFLVal"],
      cp.vl["WHEEL_SPEEDS"]["WHL_SpdFRVal"],
      cp.vl["WHEEL_SPEEDS"]["WHL_SpdRLVal"],
      cp.vl["WHEEL_SPEEDS"]["WHL_SpdRRVal"],
    )
    ret.standstill = cp.vl["WHEEL_SPEEDS"]["WHL_SpdFLVal"] <= STANDSTILL_THRESHOLD and cp.vl["WHEEL_SPEEDS"]["WHL_SpdFRVal"] <= STANDSTILL_THRESHOLD and \
                     cp.vl["WHEEL_SPEEDS"]["WHL_SpdRLVal"] <= STANDSTILL_THRESHOLD and cp.vl["WHEEL_SPEEDS"]["WHL_SpdRRVal"] <= STANDSTILL_THRESHOLD

    ret.steeringRateDeg = cp.vl["STEERING_SENSORS"]["STEERING_RATE"]
    ret.steeringAngleDeg = cp.vl["STEERING_SENSORS"]["STEERING_ANGLE"]
    ret.steeringTorque = cp.vl["MDPS"]["MDPS_StrTqSnsrVal"]
    ret.steeringTorqueEps = cp.vl["MDPS"]["MDPS_OutTqVal"]
    ret.steeringPressed = self.update_steering_pressed(abs(ret.steeringTorque) > self.params.STEER_THRESHOLD, 5)
    ret.steerFaultTemporary = cp.vl["MDPS"]["MDPS_LkaFailSta"] != 0

    # TODO: alt signal usage may be described by cp.vl['BLINKERS']['USE_ALT_LAMP']
    left_blinker_sig, right_blinker_sig = "LEFT_LAMP", "RIGHT_LAMP"
    if self.CP.carFingerprint == CAR.HYUNDAI_KONA_EV_2ND_GEN:
      left_blinker_sig, right_blinker_sig = "LEFT_LAMP_ALT", "RIGHT_LAMP_ALT"
    ret.leftBlinker, ret.rightBlinker = self.update_blinker_from_lamp(50, cp.vl["BLINKERS"][left_blinker_sig],
                                                                      cp.vl["BLINKERS"][right_blinker_sig])
    if self.CP.flags & HyundaiFlags.HAS_BSM:
      ret.leftBlindspot = bool(cp.vl["ADAS_CMD_50_50ms"]["BCW_LtIndSta"])
      ret.rightBlindspot = bool(cp.vl["ADAS_CMD_50_50ms"]["BCW_RtIndSta"])

    # cruise state
    # CAN FD cars enable on main button press, set available if no TCS faults preventing engagement
    ret.cruiseState.available = cp.vl["TCS"]["ACCEnable"] == 0
    if self.CP.openpilotLongitudinalControl:
      # These are not used for engage/disengage since openpilot keeps track of state using the buttons
      ret.cruiseState.enabled = cp.vl["TCS"]["ACC_REQ"] == 1
      ret.cruiseState.standstill = False
    else:
      cp_cruise_info = cp_cam if self.CP.flags & HyundaiFlags.CANFD_CAMERA_SCC else cp
      ret.cruiseState.enabled = cp_cruise_info.vl["SCC_CONTROL"]["ACCMode"] in (1, 2)
      ret.cruiseState.standstill = cp_cruise_info.vl["SCC_CONTROL"]["CRUISE_STANDSTILL"] == 1
      ret.cruiseState.speed = cp_cruise_info.vl["SCC_CONTROL"]["VSetDis"] * speed_factor
      self.cruise_info = copy.copy(cp_cruise_info.vl["SCC_CONTROL"])

    # Manual Speed Limit Assist is a feature that replaces non-adaptive cruise control on EV CAN FD platforms.
    # It limits the vehicle speed, overridable by pressing the accelerator past a certain point.
    # The car will brake, but does not respect positive acceleration commands in this mode
    # TODO: find this message on ICE & HYBRID cars + cruise control signals (if exists)
    if self.CP.flags & HyundaiFlags.EV:
      ret.cruiseState.nonAdaptive = cp.vl["MANUAL_SPEED_LIMIT_ASSIST"]["MSLA_ENABLED"] == 1

    prev_cruise_buttons = self.cruise_buttons[-1]
    prev_main_buttons = self.main_buttons[-1]
    prev_lda_button = self.lda_button
    self.cruise_buttons.extend(cp.vl_all[self.cruise_btns_msg_canfd]["CRUISE_BUTTONS"])
    self.main_buttons.extend(cp.vl_all[self.cruise_btns_msg_canfd]["ADAPTIVE_CRUISE_MAIN_BTN"])
    self.lda_button = cp.vl[self.cruise_btns_msg_canfd]["LDA_BTN"]
    self.buttons_counter = cp.vl[self.cruise_btns_msg_canfd]["COUNTER"]
    ret.accFaulted = cp.vl["TCS"]["ACCEnable"] != 0  # 0 ACC CONTROL ENABLED, 1-3 ACC CONTROL DISABLED

    if self.CP.flags & HyundaiFlags.CANFD_LKA_STEER_MSG:
      self.lfa_block_msg = copy.copy(cp_cam.vl["CAM_0x362"] if self.CP.flags & HyundaiFlags.CANFD_LKA_STEER_MSG_ALT
                                          else cp_cam.vl["CAM_0x2a4"])

    ret.buttonEvents = [*create_button_events(self.cruise_buttons[-1], prev_cruise_buttons, BUTTONS_DICT),
                        *create_button_events(self.main_buttons[-1], prev_main_buttons, {1: ButtonType.mainCruise}),
                        *create_button_events(self.lda_button, prev_lda_button, {1: ButtonType.lkas})]

    ret.blockPcmEnable = not self.recent_button_interaction()

    return ret

  def get_can_parsers_canfd(self, CP):
    msgs = []
    if not (CP.flags & HyundaiFlags.CANFD_ALT_BUTTONS):
      # TODO: this can be removed once we add dynamic support to vl_all
      msgs += [
        # this message is 50Hz but the ECU frequently stops transmitting for ~0.5s
        ("CRUISE_BUTTONS", 1)
      ]
    return {
      Bus.pt: CANParser(DBC[CP.carFingerprint][Bus.pt], msgs, CanBus(CP).ECAN),
      Bus.cam: CANParser(DBC[CP.carFingerprint][Bus.pt], [], CanBus(CP).CAM),
    }

  def get_can_parsers(self, CP):
    if CP.flags & HyundaiFlags.CANFD:
      return self.get_can_parsers_canfd(CP)

    cam_msgs = []
    if CP.carFingerprint == CAR.KIA_STINGER and CP.flags & HyundaiFlags.CAMERA_SCC:
      cam_msgs = [("SCC11", 50), ("SCC12", 50), ("FCA11", 50)]
    elif CP.flags & HyundaiFlags.STINGER_SCC_LEAD:
      # The SCC11 copy is optional when factory cruise state comes from CAN 0.
      cam_msgs = [("SCC11", float("nan"))]
    dbc = DBC[CP.carFingerprint][Bus.pt]
    stinger = CP.carFingerprint == CAR.KIA_STINGER
    # Blind spot indicators are optional display inputs on all three receive buses.
    lca_msgs = [("LCA11", float("nan"))] if stinger else []
    # Missing optional navigation messages must not affect CAN validity.
    optional = lca_msgs + ([("LFAHDA_MFC", float("nan")), ("Navi_HU", float("nan"))] if stinger else [])
    parsers = {
      Bus.pt: CANParser(dbc, optional, 0),
      Bus.cam: CANParser(dbc, cam_msgs + optional, 2),
    }
    if stinger:
      parsers[Bus.alt] = CANParser(dbc, lca_msgs, 1)
    return parsers
