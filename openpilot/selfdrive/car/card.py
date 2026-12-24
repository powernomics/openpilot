#!/usr/bin/env python3
import os
import time
import threading
from functools import partial

import openpilot.cereal.messaging as messaging

from openpilot.cereal import custom, log
from opendbc.car.structs import car

from openpilot.common.params import Params
from openpilot.common.realtime import config_realtime_process, Priority, Ratekeeper
from openpilot.common.swaglog import cloudlog, ForwardingHandler

from opendbc.can.parser import MAX_BAD_COUNTER
from opendbc.car import Bus, DT_CTRL, structs
from opendbc.car.can_definitions import CanData, CanRecvCallable, CanSendCallable
from opendbc.car.carlog import carlog
from opendbc.car.fw_versions import ObdCallback
from opendbc.car.car_helpers import get_car, interfaces
from opendbc.car.hyundai.radar_interface import get_fresh_scc11_parser
from opendbc.car.hyundai.values import CAR as HYUNDAI, HyundaiFlags
from opendbc.car.interfaces import CarInterfaceBase, RadarInterfaceBase
from opendbc.safety import ALTERNATIVE_EXPERIENCE
from opendbc.sunnypilot.car.hyundai.values import HyundaiSafetyFlagsSP
from openpilot.selfdrive.pandad import can_capnp_to_list, can_list_to_can_capnp
from openpilot.selfdrive.car.cruise import VCruiseHelper
from openpilot.sunnypilot.mads.helpers import set_alternative_experience, set_car_specific_params
from openpilot.selfdrive.car.scc_following import (FACTORY_SCC_MESSAGES, STINGER_CAN2_PROFILE, StingerSccBusCheck, configure_stinger_scc,
                                                read_scc_settings, scc_following_bars, stinger_firmware_matches, stinger_long_control_ready)
from openpilot.system.ui.lib.multilang import tr_noop

REPLAY = "REPLAY" in os.environ

EventName = log.OnroadEvent.EventName

# forward
carlog.addHandler(ForwardingHandler(cloudlog))


def obd_callback(params: Params) -> ObdCallback:
  def set_obd_multiplexing(obd_multiplexing: bool):
    if params.get_bool("ObdMultiplexingEnabled") != obd_multiplexing:
      cloudlog.warning(f"Setting OBD multiplexing to {obd_multiplexing}")
      params.remove("ObdMultiplexingChanged")
      params.put_bool("ObdMultiplexingEnabled", obd_multiplexing, block=True)
      params.get_bool("ObdMultiplexingChanged", block=True)
      cloudlog.warning("OBD multiplexing set successfully")
  return set_obd_multiplexing


def can_comm_callbacks(logcan: messaging.SubSocket, sendcan: messaging.PubSocket) -> tuple[CanRecvCallable, CanSendCallable]:
  def can_recv(wait_for_one: bool = False) -> list[list[CanData]]:
    """
    wait_for_one: wait the normal logcan socket timeout for a CAN packet, may return empty list if nothing comes

    Returns: CAN packets comprised of CanData objects for easy access
    """
    ret = []
    for can in messaging.drain_sock(logcan, wait_for_one=wait_for_one):
      ret.append([CanData(msg.address, msg.dat, msg.src) for msg in can.can])
    return ret

  def can_send(msgs: list[CanData]) -> None:
    sendcan.send(can_list_to_can_capnp(msgs, msgtype='sendcan'))

  return can_recv, can_send


class Car:
  CI: CarInterfaceBase
  RI: RadarInterfaceBase
  CP: car.CarParams

  def __init__(self, CI=None, RI=None) -> None:
    self.can_sock = messaging.sub_sock('can', timeout=20)
    self.sm = messaging.SubMaster(['pandaStates', 'carControl', 'onroadEvents'])
    self.pm = messaging.PubMaster(['sendcan', 'carState', 'carParams', 'carOutput', 'radarTracks'])

    self.can_rcv_cum_timeout_counter = 0

    self.CC_prev = car.CarControl.new_message()
    self.CS_prev = car.CarState.new_message()
    self.initialized_prev = False

    self.last_actuators_output = structs.CarControl.Actuators()

    self.params = Params()
    self.stinger_scc_boot_detail = ""

    self.can_callbacks = can_comm_callbacks(self.can_sock, self.pm.sock['sendcan'])

    is_release = self.params.get_bool("IsReleaseBranch")

    if CI is None:
      # wait for one pandaState and one CAN packet
      print("Waiting for CAN messages...")
      while True:
        can = messaging.recv_one_retry(self.can_sock)
        if len(can.can) > 0:
          break

      alpha_long_allowed = self.params.get_bool("AlphaLongitudinalEnabled")

      cached_params = None
      cached_params_raw = self.params.get("CarParamsCache")
      if cached_params_raw is not None:
        with car.CarParams.from_bytes(cached_params_raw) as _cached_params:
          cached_params = _cached_params

      configure = partial(self._configure_stinger_scc, settings=read_scc_settings(self.params))
      self.CI = get_car(*self.can_callbacks, obd_callback(self.params), alpha_long_allowed, is_release, cached_params, configure=configure)
      self.RI = interfaces[self.CI.CP.carFingerprint].RadarInterface(self.CI.CP)
      self.CP = self.CI.CP

      # continue onto next fingerprinting step in pandad
      self.params.put_bool("FirmwareQueryDone", True, block=True)
    else:
      assert RI is not None
      self.CI, self.CP = CI, CI.CP
      self.RI = RI

    self.CP.alternativeExperience = 0
    openpilot_enabled_toggle = self.params.get_bool("OpenpilotEnabledToggle")
    controller_available = self.CI.CC is not None and openpilot_enabled_toggle and not self.CP.dashcamOnly
    self.CP.passive = not controller_available or self.CP.dashcamOnly
    if self.CP.passive:
      safety_config = structs.CarParams.SafetyConfig()
      safety_config.safetyModel = structs.CarParams.SafetyModel.noOutput
      self.CP.safetyConfigs = [safety_config]
    elif (self.CP.carFingerprint == HYUNDAI.KIA_STINGER and
          self.CP.safetyConfigs[0].safetyModel == structs.CarParams.SafetyModel.hyundai):
      CP_SP = custom.CarParamsSP.new_message()
      set_car_specific_params(self.CP, CP_SP, self.params)
      set_alternative_experience(self.CP, CP_SP, self.params)
      if self.CP.alternativeExperience & ALTERNATIVE_EXPERIENCE.ENABLE_MADS:
        if self.CP.flags & HyundaiFlags.HAS_LDA_BUTTON:
          CP_SP.safetyParam |= HyundaiSafetyFlagsSP.HAS_LDA_BUTTON
        self.CP.safetyConfigs[0].safetyParam |= CP_SP.safetyParam << 10

    verify_stinger_bus = (not self.CP.passive and self.CP.carFingerprint == HYUNDAI.KIA_STINGER
                          and bool(self.CP.flags & HyundaiFlags.CAMERA_SCC))
    self.stinger_scc_bus_check = StingerSccBusCheck() if verify_stinger_bus else None

    if self.CP.secOcRequired:
      # Copy user key if available
      try:
        with open("/cache/params/SecOCKey") as f:
          user_key = f.readline().strip()
          if len(user_key) == 32:
            self.params.put("SecOCKey", user_key, block=True)
      except Exception:
        pass

      secoc_key = self.params.get("SecOCKey")
      if secoc_key is not None:
        saved_secoc_key = bytes.fromhex(secoc_key.strip())
        if len(saved_secoc_key) == 16:
          self.CP.secOcKeyAvailable = True
          self.CI.CS.secoc_key = saved_secoc_key
          if controller_available:
            self.CI.CC.secoc_key = saved_secoc_key
        else:
          cloudlog.warning("Saved SecOC key is invalid")

    # Write previous route's CarParams
    prev_cp = self.params.get("CarParamsPersistent")
    if prev_cp is not None:
      self.params.put("CarParamsPrevRoute", prev_cp, block=True)

    # Write CarParams for controls and radard
    cp_bytes = self.CP.to_bytes()
    self.params.put("CarParams", cp_bytes, block=True)
    self.params.put("CarParamsCache", cp_bytes)
    self.params.put("CarParamsPersistent", cp_bytes)

    self.v_cruise_helper = VCruiseHelper(self.CP)

    self.is_metric = self.params.get_bool("IsMetric")
    self.initial_cruise_speed = self.params.get("InitialCruiseSpeedKph", return_default=True)

    # card is driven by can recv, expected at 100Hz
    self.rk = Ratekeeper(100, print_delay_threshold=None)

  def _configure_stinger_scc(self, CP, fingerprints, settings) -> bool:
    configured = configure_stinger_scc(CP, fingerprints, settings)
    self.stinger_scc_boot_detail = ""
    if not configured or CP.carFingerprint != HYUNDAI.KIA_STINGER or CP.flags & HyundaiFlags.CAMERA_SCC:
      return configured
    if not stinger_firmware_matches(CP):
      self.stinger_scc_boot_detail = tr_noop("Stinger firmware match incomplete")
    elif settings.vehicle == STINGER_CAN2_PROFILE:
      self.stinger_scc_boot_detail = tr_noop("CAN2 safety profile unavailable")
    return configured

  def _stinger_can_error_detail(self, timestamp: int) -> str:
    invalid_messages = [
      (parser.bus, message.address, message.name)
      for parser in self.CI.can_parsers.values()
      for message in parser.message_states.values()
      if message.counter_fail >= MAX_BAD_COUNTER or not message.valid(timestamp, parser.bus_timeout)
    ]
    if self.stinger_scc_boot_detail and any(address in FACTORY_SCC_MESSAGES for _, address, _ in invalid_messages):
      return self.stinger_scc_boot_detail
    return "  |  ".join(f"CAN{bus}: {name}" for bus, _, name in invalid_messages[:2])

  def _update_stinger_scc_bus(self, CS, can_list) -> None:
    check = self.stinger_scc_bus_check
    assert check is not None
    panda_states = self.sm["pandaStates"]
    mode_active = False
    panda_can_valid = False
    if self.initialized_prev and self.sm.all_checks(["pandaStates"]) and len(panda_states) == 1:
      panda = panda_states[0]
      safety = self.CP.safetyConfigs[0]
      mode_active = (panda.safetyModel == safety.safetyModel and panda.safetyParam == safety.safetyParam
                     and panda.alternativeExperience == self.CP.alternativeExperience)
      panda_can_valid = not panda.safetyRxChecksInvalid and log.PandaState.FaultType.relayMalfunction not in panda.faults
    valid_can = CS.canValid and panda_can_valid
    if valid_can and self.CP.openpilotLongitudinalControl:
      # The alpha output must stop when the factory SCC input expires in the radar parser.
      camera_parser = self.CI.can_parsers[Bus.cam]
      valid_can = bool(can_list) and get_fresh_scc11_parser((camera_parser,), can_list[-1][0]) is not None
    check.update(can_list, mode_active, valid_can)

    if not check.ready:
      CS.carNotReady = True
      if check.can0_messages:
        CS.canValid = False
        names = "/".join(name for address, name in FACTORY_SCC_MESSAGES.items() if address in check.can0_messages)
        CS.canErrorDetail = f"CAN0 after relay: {names}"
      elif check.was_ready:
        CS.canValid = False
        if not CS.canErrorDetail:
          if not mode_active:
            CS.canErrorDetail = tr_noop("Panda safety mode unavailable")
          elif not panda_can_valid:
            CS.canErrorDetail = tr_noop("Panda CAN/relay check")
          else:
            CS.canErrorDetail = tr_noop("CAN2: SCC/FCA verification")

  def state_update(self) -> tuple[car.CarState, structs.RadarDataT | None]:
    """carState update loop, driven by can"""

    can_strs = messaging.drain_sock_raw(self.can_sock, wait_for_one=True)
    can_list = can_capnp_to_list(can_strs)

    # Update carState from CAN
    CS = self.CI.update(can_list)

    # Update radar tracks from CAN
    RD: structs.RadarDataT | None = self.RI.update(can_list)

    self.sm.update(0)
    if self.CP.carFingerprint == HYUNDAI.KIA_STINGER and not CS.canValid and can_list:
      CS.canErrorDetail = self._stinger_can_error_detail(can_list[-1][0])
    if self.stinger_scc_bus_check is not None:
      self._update_stinger_scc_bus(CS, can_list)

    can_rcv_valid = len(can_strs) > 0

    # Check for CAN timeout
    if not can_rcv_valid:
      self.can_rcv_cum_timeout_counter += 1

    if can_rcv_valid and REPLAY:
      self.can_log_mono_time = messaging.log_from_bytes(can_strs[0]).logMonoTime

    self.v_cruise_helper.update_v_cruise(CS, self.sm['carControl'].enabled, self.is_metric)
    if self.sm['carControl'].enabled and not self.CC_prev.enabled:
      # Use CarState w/ buttons from the step selfdrived enables on
      self.v_cruise_helper.initialize_v_cruise(self.CS_prev, self.initial_cruise_speed)

    # TODO: mirror the carState.cruiseState struct?
    CS.vCruise = float(self.v_cruise_helper.v_cruise_kph)
    CS.vCruiseCluster = float(self.v_cruise_helper.v_cruise_cluster_kph)

    return CS, RD

  def state_publish(self, CS: car.CarState, RD: structs.RadarDataT | None):
    """carState and carParams publish loop"""

    # carParams - logged every 50 seconds (> 1 per segment)
    if self.sm.frame % int(50. / DT_CTRL) == 0:
      cp_send = messaging.new_message('carParams')
      cp_send.valid = True
      cp_send.carParams = self.CP
      self.pm.send('carParams', cp_send)

    # publish new carOutput
    co_send = messaging.new_message('carOutput')
    co_send.valid = self.sm.all_checks(['carControl'])
    co_send.carOutput.actuatorsOutput = self.last_actuators_output
    self.pm.send('carOutput', co_send)

    # kick off controlsd step while we actuate the latest carControl packet
    cs_send = messaging.new_message('carState')
    cs_send.valid = CS.canValid
    cs_send.carState = CS
    cs_send.carState.canErrorCounter = self.can_rcv_cum_timeout_counter
    cs_send.carState.cumLagMs = -self.rk.remaining * 1000.
    self.pm.send('carState', cs_send)

    if RD is not None:
      tracks_msg = messaging.new_message('radarTracks')
      # only CAN errors are invalid like carState, selfdrived handles the radar's own errors
      tracks_msg.valid = not RD.errors.canError
      tracks_msg.radarTracks = RD
      self.pm.send('radarTracks', tracks_msg)

  def controls_update(self, CS: car.CarState, CC: car.CarControl):
    """control update loop, driven by carControl"""

    if not self.initialized_prev:
      # Initialize CarInterface, once controls are ready
      # TODO: this can make us miss at least a few cycles when doing an ECU knockout
      self.CI.init(self.CP, *self.can_callbacks)
      # signal pandad to switch to car safety mode
      self.params.put_bool("ControlsReady", True)

    check = self.stinger_scc_bus_check
    if check is not None:
      if not CS.canValid:
        return
      alpha = self.CP.openpilotLongitudinalControl
      cruise_unavailable = alpha and not stinger_long_control_ready(CS)
      if not check.ready or cruise_unavailable:
        if not (alpha and check.idle_ready):
          return
        # Keep the factory receiver alive without requesting acceleration or braking.
        idle_control = car.CarControl.new_message()
        if check.ready and self.CP.alternativeExperience & ALTERNATIVE_EXPERIENCE.ENABLE_MADS:
          idle_control.latActive = CC.latActive
          idle_control.actuators.torque = CC.actuators.torque
        idle_control.hudControl.leadDistanceBars = scc_following_bars(CS.cruiseState.leadDistanceBars)
        CC = idle_control.as_reader()

    if self.sm.all_alive(['carControl']):
      # send car controls over can
      now_nanos = self.can_log_mono_time if REPLAY else int(time.monotonic() * 1e9)
      self.last_actuators_output, can_sends = self.CI.apply(CC, now_nanos)
      self.pm.send('sendcan', can_list_to_can_capnp(can_sends, msgtype='sendcan', valid=CS.canValid))

      self.CC_prev = CC

  def step(self):
    CS, RD = self.state_update()

    self.state_publish(CS, RD)

    initialized = (not any(e.name == EventName.selfdriveInitializing for e in self.sm['onroadEvents']) and
                   self.sm.seen['onroadEvents'])
    if not self.CP.passive and initialized:
      self.controls_update(CS, self.sm['carControl'])

    self.initialized_prev = initialized
    self.CS_prev = CS

  def params_thread(self, evt):
    while not evt.is_set():
      self.is_metric = self.params.get_bool("IsMetric")
      self.initial_cruise_speed = self.params.get("InitialCruiseSpeedKph", return_default=True)
      time.sleep(0.1)

  def card_thread(self):
    e = threading.Event()
    t = threading.Thread(target=self.params_thread, args=(e, ))
    try:
      t.start()
      while True:
        self.step()
        self.rk.monitor_time()
    finally:
      e.set()
      t.join()


def main():
  config_realtime_process(4, Priority.CTRL_HIGH)
  car = Car()
  car.card_thread()


if __name__ == "__main__":
  main()
