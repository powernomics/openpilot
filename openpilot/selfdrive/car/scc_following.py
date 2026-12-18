import json
from dataclasses import dataclass
from pathlib import Path

from opendbc.car import structs
from opendbc.car.hyundai.values import CAR, HyundaiFlags, HyundaiSafetyFlags, match_fw_to_car_fuzzy
from openpilot.common.params import Params
from openpilot.common.utils import atomic_write

SCC_VEHICLES = {"auto": None, "stinger_2018": CAR.KIA_STINGER}
SCC_FOLLOW_TIMES = (1.25, 1.45, 1.60, 2.10)
SCC_CAN_MESSAGES = {0x420: "SCC11", 0x421: "SCC12", 0x38D: "FCA11"}
RELAY_SETTLE_NS = 1_000_000_000
SCC_BUS_SAMPLE_NS = 500_000_000
SCC_MESSAGE_TIMEOUT_NS = 200_000_000
SCC_IDLE_CHECK_NS = 120_000_000


@dataclass(frozen=True)
class SccFollowingSettings:
  use_scc: bool = False
  vehicle: str = "auto"
  mads_enabled: bool = False


class StingerSccBusCheck:
  """Check the isolated SCC bus after Panda switches the harness relay."""
  def __init__(self) -> None:
    self.relay_active_since: int | None = None
    self.last_can0: int | None = None
    self.can2_last_seen: dict[int, int] = {}
    self.can0_messages: set[int] = set()
    self.idle_ready = False
    self.ready = False
    self.was_ready = False

  def update(self, can_packets, relay_active: bool, can_valid: bool) -> None:
    if not relay_active:
      self.relay_active_since = None
      self.last_can0 = None
      self.can2_last_seen.clear()
      self.idle_ready = False
      self.ready = False
      return
    if not can_packets:
      self.idle_ready = False
      self.ready = self.ready and can_valid
      return

    timestamp = can_packets[-1][0]
    if self.relay_active_since is None:
      self.relay_active_since = timestamp
    relay_settled = self.relay_active_since + RELAY_SETTLE_NS

    for packet_time, messages in can_packets:
      if packet_time <= self.relay_active_since:
        continue
      for address, data, bus in messages:
        if address in SCC_CAN_MESSAGES:
          if bus == 0:
            self.last_can0 = packet_time
            if packet_time >= relay_settled:
              self.can0_messages.add(address)
          elif bus == 2 and len(data) == 8:
            self.can2_last_seen[address] = packet_time

    quiet_since = self.last_can0 if self.last_can0 is not None else self.relay_active_since
    cutoff = max(quiet_since, timestamp - SCC_MESSAGE_TIMEOUT_NS)
    fresh_can2 = all(self.can2_last_seen.get(address, -1) >= cutoff for address in SCC_CAN_MESSAGES)
    # The isolated stock SCC is no longer forwarded once Panda enters long safety mode.
    # Allow inactive SCC messages during startup once fresh bus 2 traffic is isolated.
    self.idle_ready = can_valid and not self.can0_messages and fresh_can2 and timestamp - quiet_since >= SCC_IDLE_CHECK_NS
    self.ready = self.idle_ready and timestamp >= relay_settled + SCC_BUS_SAMPLE_NS
    self.was_ready |= self.ready


def _settings_path(params: Params) -> Path:
  return Path(params.get_param_path()).parent / "stinger-scc-following.json"


def read_scc_settings(params: Params) -> SccFollowingSettings:
  try:
    settings = json.loads(_settings_path(params).read_text())
    use_scc = settings["use_scc"]
    vehicle = settings["vehicle"]
    if type(use_scc) is bool and vehicle in SCC_VEHICLES:
      return SccFollowingSettings(use_scc, vehicle, settings.get("mads_enabled") is True)
  except (OSError, ValueError, KeyError, TypeError):
    pass
  return SccFollowingSettings()


def write_scc_settings(params: Params, settings: SccFollowingSettings) -> None:
  # Store this profile next to Params so the prebuilt release needs no new native parameter key.
  with atomic_write(str(_settings_path(params)), overwrite=True) as f:
    json.dump({"use_scc": settings.use_scc, "vehicle": settings.vehicle, "mads_enabled": settings.mads_enabled}, f)


def stinger_firmware_matches(CP: structs.CarParamsT) -> bool:
  source = CP.fingerprintSource
  if CP.carFingerprint != CAR.KIA_STINGER or source == structs.CarParams.FingerprintSource.fixed:
    return False
  if not CP.fuzzyFingerprint:
    return True
  if source != structs.CarParams.FingerprintSource.fw:
    return False

  # The Hyundai matcher checks the radar, camera, and steering ECU platform and part codes.
  # Reuse it for known Stinger variants with firmware revisions outside the exact table.
  from opendbc.car.fw_versions import build_fw_dict
  from opendbc.car.hyundai.fingerprints import FW_VERSIONS
  firmware = build_fw_dict(CP.carFw, filter_brand="hyundai")
  return match_fw_to_car_fuzzy(firmware, CP.carVin, FW_VERSIONS) == {CAR.KIA_STINGER}


def supports_stinger_mads(CP, fingerprints):
  if not stinger_firmware_matches(CP) or CP.dashcamOnly or len(CP.safetyConfigs) != 1:
    return False
  if CP.safetyConfigs[0].safetyModel != structs.CarParams.SafetyModel.hyundai:
    return False
  bus = 2 if CP.flags & HyundaiFlags.CAMERA_SCC else 0
  return all(fingerprints.get(bus, {}).get(address) == 8 for address in (0x420, 0x421))


def configure_stinger_scc(CP: structs.CarParamsT, fingerprints: dict[int, dict[int, int]], settings: SccFollowingSettings,
                          *, check_routing_after_relay: bool = False) -> bool:
  if settings.vehicle not in SCC_VEHICLES or CP.dashcamOnly:
    return not settings.use_scc
  selected_car = SCC_VEHICLES[settings.vehicle]
  if (selected_car is not None and CP.carFingerprint != selected_car) or not stinger_firmware_matches(CP):
    return not settings.use_scc

  # During fingerprinting Panda leaves the harness relay in pass-through, so both
  # buses can see the same stock traffic. Card checks isolation before actuating.
  powertrain = fingerprints.get(0, {})
  camera = fingerprints.get(2, {})
  if any(camera.get(address) != 8 for address in SCC_CAN_MESSAGES):
    return not settings.use_scc
  confirm_after_relay = check_routing_after_relay and (settings.use_scc or selected_car is not None)
  if not confirm_after_relay and any(address in powertrain for address in SCC_CAN_MESSAGES):
    return not settings.use_scc
  if len(CP.safetyConfigs) != 1 or CP.safetyConfigs[0].safetyModel != structs.CarParams.SafetyModel.hyundai:
    return not settings.use_scc

  CP.flags |= (HyundaiFlags.CAMERA_SCC | HyundaiFlags.USE_FCA).value
  CP.safetyConfigs[0].safetyParam |= HyundaiSafetyFlags.CAMERA_SCC.value
  if settings.use_scc and CP.openpilotLongitudinalControl:
    CP.flags |= HyundaiFlags.STINGER_SCC_LEAD.value
    CP.radarUnavailable = False
  return True


def scc_following_bars(bars: int) -> int:
  return bars if 1 <= bars <= len(SCC_FOLLOW_TIMES) else len(SCC_FOLLOW_TIMES)


def uses_scc_following(CP) -> bool:
  return CP.carFingerprint == CAR.KIA_STINGER and bool(CP.flags & HyundaiFlags.STINGER_SCC_LEAD)


def scc_following_time(bars: int) -> float:
  return SCC_FOLLOW_TIMES[scc_following_bars(bars) - 1]
