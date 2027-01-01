from collections import deque
import copy
import math

from opendbc.can import CANDefine, CANParser
from opendbc.car import Bus, create_button_events, structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.hyundai.hyundaicanfd import CanBus
from opendbc.car.hyundai.radar_interface import scc11_valid, uses_stinger_scc
from opendbc.car.hyundai.values import HyundaiFlags, CAR, DBC, Buttons, CarControllerParams
from opendbc.car.interfaces import CarStateBase

ButtonType = structs.CarState.ButtonEvent.Type

PREV_BUTTON_SAMPLES = 8
CLUSTER_SAMPLE_RATE = 20  # frames
STANDSTILL_THRESHOLD = 12 * 0.03125
CLU11_ADDR = 0x4F1
LCA11_TIMEOUT_NS = 300_000_000
LCA11_MERGE_WINDOW_NS = 60_000_000  # One 20 Hz message period plus jitter.
STINGER_CAMERA_SCC_TIMEOUT_NS = 100_000_000
STINGER_NAV_TIMEOUT_NS = 1_000_000_000
STINGER_MEDIA_TIMEOUT_NS = 500_000_000  # HU_CLU_PE_11/12/13 normally arrive at 5 Hz.

# Cancel button can sometimes be ACC pause/resume button, main button can also enable on some cars
ENABLE_BUTTONS = (Buttons.RES_ACCEL, Buttons.SET_DECEL, Buttons.CANCEL)
BUTTONS_DICT = {Buttons.RES_ACCEL: ButtonType.accelCruise, Buttons.SET_DECEL: ButtonType.decelCruise,
                Buttons.GAP_DIST: ButtonType.gapAdjustCruise, Buttons.CANCEL: ButtonType.cancel}


class StingerMedia:
  """Passively identify a head unit on one RX bus, independent of SCC and camera data."""
  def __init__(self):
    self.rx_ns = [0, 0, 0]
    self.identified = False
    self.zone = 0
    self.travel = 0.0
    self.last_ns = 0
    self.last_speed: float | None = None
    self.entry_speed: float | None = None
    self.pedal_override = False

  def receive(self, now: int, address: int, data: bytes) -> None:
    index = address - 0x1E5
    if len(data) != 8 or now <= 0 or now < self.last_ns or now < self.rx_ns[index]:
      return
    if address == 0x1E5:
      zone = data[3] & 0x0F  # HU_CLU_PE_11.Navi_WarningZone
      expired = now - self.rx_ns[0] > STINGER_MEDIA_TIMEOUT_NS
      if expired:
        self.identified = False
      if expired or zone != self.zone:
        self.zone = zone
        self.travel = 0.0
        self.last_ns = now
        self.last_speed = self.entry_speed = None
        self.pedal_override = False
    self.rx_ns[index] = now

  def update(self, now: int, speed: float | None, pedal_pressed: bool) -> bool:
    if now < self.last_ns or now - self.rx_ns[0] > STINGER_MEDIA_TIMEOUT_NS:
      self.identified = False
      self.zone = 0
      return False
    # Track the entire warning at wheel sampling rate, even with cruise disengaged.
    if self.zone in (2, 8):
      self.pedal_override |= pedal_pressed
      if self.entry_speed is None:
        self.entry_speed = speed
      if speed is not None and self.last_speed is not None:
        self.travel += (self.last_speed + speed) * 0.5 * (now - self.last_ns) * 1e-9
    self.last_ns = now
    self.last_speed = speed
    # A speed bump is signalled by HU_CLU_PE_11 alone. Keep source identification for other zones.
    oldest = min(self.rx_ns)
    self.identified |= oldest > 0 and now - oldest <= STINGER_MEDIA_TIMEOUT_NS
    return self.zone == 8 or self.identified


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
    self.stinger_cruise_on = False
    self.stinger_scc_mode: tuple[int, int] | None = None
    self.stinger_scc_camera: tuple[int, int] | None = None
    self.stinger_pending_camera: tuple[int, int] | None = None
    self.stinger_camera_zone = 0
    self.stinger_camera_exit_ns = 0
    self.stinger_confirmed_limit = 0
    self.stinger_limit_selected = False
    self.stinger_mode_button_pressed = True  # Wait for a release before counting a press already held at startup.
    self.scc_can2: CANParser | None = None
    if CP.carFingerprint == CAR.KIA_STINGER:
      self.stinger_media = [StingerMedia() for _ in range(3)]
      if CP.openpilotLongitudinalControl:
        self.use_scc_can2()

    # On some cars, CLU15->CF_Clu_VehicleSpeed can oscillate faster than the dash updates. Sample at 5 Hz
    self.cluster_speed = 0
    self.cluster_speed_counter = CLUSTER_SAMPLE_RATE

    self.params = CarControllerParams(CP)

  def use_scc_can2(self) -> None:
    # Keep the factory feed out of the stock CAN validity and timeout checks.
    self.scc_can2 = CANParser(DBC[self.CP.carFingerprint][Bus.pt], [("SCC11", 50)], 2)

  def recent_button_interaction(self) -> bool:
    # On some newer model years, the CANCEL button acts as a pause/resume button based on the PCM state
    # To avoid re-engaging when openpilot cancels, check user engagement intention via buttons
    # Main button also can trigger an engagement on these cars
    return any(btn in ENABLE_BUTTONS for btn in self.cruise_buttons) or any(self.main_buttons)

  def _update_stinger_camera(self, cruise, previous, parsers, scc11, now, recover) -> None:
    def latest(name, signal, timeout_ns):
      parser = max(parsers, key=lambda p: p.ts_nanos[name][signal])
      timestamp = parser.ts_nanos[name][signal]
      return (parser.vl[name] if timestamp > 0 and 0 <= now - timestamp <= timeout_ns else None), timestamp

    hda, hda_ts = latest("LFAHDA_MFC", "HDA_Active", 300_000_000)
    nav, nav_ts = latest("Navi_HU", "SpeedLim_Nav_Cam", STINGER_NAV_TIMEOUT_NS)
    cruise.hdaActive = hda is not None and hda["HDA_Active"] == 1
    cruise.hdaIndicated = cruise.hdaActive or (hda is not None and hda["HDA_Icon_State"] in (1, 2))

    if nav is not None and nav["SpeedLim_Nav_Cam"] == 0:
      self.stinger_camera_exit_ns = nav_ts
      if self.is_metric:
        cruise.hdaCameraLimitKph = -1

    # SCC11 can still be valid for cruise mode after its camera indication has expired.
    scc_ts = cruise.scc11MonoTime
    fresh = scc11 is not None and 0 < scc_ts <= now <= scc_ts + STINGER_CAMERA_SCC_TIMEOUT_NS
    camera_act = int(scc11["Navi_SCC_Camera_Act"]) if fresh else 0
    self.stinger_scc_camera = (camera_act, int(scc11["Navi_SCC_Camera_Status"])) if recover and fresh else None

    # Relay fresh factory data unmodified, but never use a pre-exit sample to confirm a new zone.
    if scc_ts <= self.stinger_camera_exit_ns:
      camera_act = 0
    if nav is not None and nav["SpeedLim_Nav_Cam"] == 1:
      limit = int(nav["SpeedLim_Nav_Clu"])
      cruise.navCamera = camera_act in (1, 2) or (previous.navCamera and 0 < previous.navCameraSpeedKph == limit)
      if self.is_metric and 0 < limit < 255:
        cruise.navCameraSpeedKph = limit

    pending = self.stinger_pending_camera
    self.stinger_pending_camera = None
    limit = cruise.navCameraSpeedKph
    if not limit or not cruise.navCamera:
      self.stinger_camera_zone = self.stinger_confirmed_limit = 0
      return

    # Show the first warning immediately, but require both sources to refresh before recovery.
    if camera_act == 1 and self.stinger_camera_zone != limit:
      if pending is None or pending[0] != limit or not 0 <= now - pending[1] <= STINGER_NAV_TIMEOUT_NS:
        self.stinger_pending_camera = limit, now
      elif min(nav_ts, scc_ts) <= pending[1]:
        self.stinger_pending_camera = pending

    confirmed = self.stinger_pending_camera is None and (camera_act in (1, 2) or self.stinger_camera_zone == limit)
    self.stinger_camera_zone = limit if confirmed else 0

    hda_match = cruise.hdaActive and hda_ts > self.stinger_camera_exit_ns and hda["HDA_VSetReq"] == limit
    resume = recover and camera_act == 1 and confirmed and (self.stinger_confirmed_limit == limit or hda_match)
    if (camera_act == 2 or resume) and (not cruise.hdaActive or hda_match):
      cruise.hdaCameraLimitKph = limit
      self.stinger_confirmed_limit = limit if recover else 0
    elif limit != self.stinger_confirmed_limit or cruise.hdaActive:
      self.stinger_confirmed_limit = 0

  def update_stinger_mode(self, can_parsers, scc, state: structs.CarState, previous) -> None:
    # Use stock message validity without polling the shared parsers' can_valid a second time.
    cp = can_parsers[Bus.pt]
    now = max(cp.last_nonempty_nanos, can_parsers[Bus.cam].last_nonempty_nanos)
    valid = scc11_valid(scc, now, state.canTimeout)
    cruise_on = valid and scc.vl["SCC11"]["MainMode_ACC"] == 1
    if cruise_on and not self.stinger_cruise_on:
      self.stinger_limit_selected = False
    self.stinger_cruise_on = cruise_on

    if not cp.message_states[CLU11_ADDR].valid(now, state.canTimeout):
      self.stinger_limit_selected = False
      self.stinger_mode_button_pressed = True
    else:
      buttons = cp.vl_all["CLU11"]
      for main, limit in zip(buttons["CF_Clu_CruiseSwMain"], buttons["CF_Clu_SldMainSW"], strict=True):
        pressed = bool(main or limit)
        if pressed and not self.stinger_mode_button_pressed:
          self.stinger_limit_selected = bool(limit and not self.stinger_limit_selected)
        self.stinger_mode_button_pressed = pressed

    state.cruiseState.madsAvailable = cruise_on or self.stinger_limit_selected

    recover = uses_stinger_scc(self.CP)
    self._update_stinger_camera(state.cruiseState, previous, (can_parsers[Bus.cam], cp), scc.vl["SCC11"] if valid else None,
                                max(now, can_parsers[Bus.alt].last_nonempty_nanos), recover)
    if recover:
      # Only the isolated factory SCC selects the cluster mode. LIMIT still permits MADS.
      info = int(scc.vl["SCC11"]["SCCInfoDisplay"]) if valid else 0
      self.stinger_scc_mode = int(cruise_on), info
      clu = cp.vl["CLU11"]
      switching = clu["CF_Clu_CruiseSwMain"] or clu["CF_Clu_SldMainSW"]
      state.cruiseState.available = state.cruiseState.available and cruise_on and not switching
      state.cruiseState.nonAdaptive = info == 2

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

    # cruise state
    if self.CP.openpilotLongitudinalControl:
      # These are not used for engage/disengage since openpilot keeps track of state using the buttons
      ret.cruiseState.available = cp.vl["TCS13"]["ACCEnable"] == 0
      ret.cruiseState.enabled = cp.vl["TCS13"]["ACC_REQ"] == 1
      ret.cruiseState.standstill = False
      ret.cruiseState.nonAdaptive = False
    else:
      ret.cruiseState.available = cp_cruise.vl["SCC11"]["MainMode_ACC"] == 1
      ret.cruiseState.enabled = cp_cruise.vl["SCC12"]["ACCMode"] != 0
      ret.cruiseState.standstill = cp_cruise.vl["SCC11"]["SCCInfoDisplay"] == 4.
      ret.cruiseState.nonAdaptive = cp_cruise.vl["SCC11"]["SCCInfoDisplay"] == 2.  # Shows 'Cruise Control' on dash
      ret.cruiseState.speed = cp_cruise.vl["SCC11"]["VSetDis"] * speed_conv

    if self.CP.carFingerprint == CAR.KIA_STINGER:
      scc = self.scc_can2 if self.scc_can2 is not None else cp_cruise
      scc11 = scc.vl["SCC11"]
      bars = int(scc11["TauGapSet"])
      ret.cruiseState.leadDistanceBars = bars if 1 <= bars <= 4 else 0
      ret.cruiseState.sccLeadDistance = scc11["ACC_ObjDist"]
      ret.cruiseState.sccLeadRelativeSpeed = scc11["ACC_ObjRelSpd"]
      ret.cruiseState.sccObjValid = bool(scc11["ObjValid"])
      ret.cruiseState.sccObjStatus = int(scc11["ACC_ObjStatus"])
      ret.cruiseState.scc11MonoTime = scc.ts_nanos["SCC11"]["ACC_ObjDist"]
      ret.deprecated.brakeLights = bool(cp.vl["TCS13"]["BrakeLight"])

    ret.brakePressed = cp.vl["TCS13"]["DriverOverride"] == 2  # 2 includes regen braking by user on HEV/EV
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
      # Merge only contemporaneous copies of the factory warning across buses.
      samples = [(p, p.ts_nanos["LCA11"]["CF_Lca_IndLeft"]) for p in can_parsers.values()]
      newest = max(t for _, t in samples)
      now = max(p.last_nonempty_nanos for p, _ in samples)
      for parser, t in samples:
        if t > 0 and 0 <= now - t <= LCA11_TIMEOUT_NS and newest - t <= LCA11_MERGE_WINDOW_NS:
          lca = parser.vl["LCA11"]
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

    dbc = DBC[CP.carFingerprint][Bus.pt]
    stinger = CP.carFingerprint == CAR.KIA_STINGER
    optional = [("LCA11", math.nan)] if stinger else []
    # Preserve the stock CAN0 presence check when LCA11 was fingerprinted.
    pt = [("LCA11", 0)] if stinger and CP.flags & HyundaiFlags.HAS_BSM else optional
    nav = [("LFAHDA_MFC", math.nan), ("Navi_HU", math.nan)] if stinger else []
    parsers = {Bus.pt: CANParser(dbc, pt + nav, 0), Bus.cam: CANParser(dbc, optional + nav, 2)}
    if stinger:
      parsers[Bus.alt] = CANParser(dbc, optional, 1)
    return parsers
