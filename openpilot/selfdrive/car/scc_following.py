import json
from dataclasses import dataclass
from pathlib import Path

from opendbc.car import structs
from opendbc.car.hyundai.values import CAR, HyundaiFlags, HyundaiSafetyFlags, match_fw_to_car_fuzzy
from openpilot.common.params import Params
from openpilot.common.utils import atomic_write

SCC_VEHICLES = {"auto": None, "stinger_2018": CAR.KIA_STINGER}
SCC_FOLLOW_TIMES = (1.25, 1.45, 1.60, 2.10)


@dataclass(frozen=True)
class SccFollowingSettings:
  use_scc: bool = False
  vehicle: str = "auto"


def _settings_path(params: Params) -> Path:
  return Path(params.get_param_path()).parent / "stinger-scc-following.json"


def read_scc_settings(params: Params) -> SccFollowingSettings:
  try:
    settings = json.loads(_settings_path(params).read_text())
    use_scc = settings["use_scc"]
    vehicle = settings["vehicle"]
    if type(use_scc) is bool and vehicle in SCC_VEHICLES:
      return SccFollowingSettings(use_scc, vehicle)
  except (OSError, ValueError, KeyError, TypeError):
    pass
  return SccFollowingSettings()


def write_scc_settings(params: Params, settings: SccFollowingSettings) -> None:
  # Store this profile next to Params so the prebuilt release needs no new native parameter key.
  with atomic_write(str(_settings_path(params)), overwrite=True) as f:
    json.dump({"use_scc": settings.use_scc, "vehicle": settings.vehicle}, f)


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


def configure_stinger_scc(CP: structs.CarParamsT, fingerprints: dict[int, dict[int, int]], settings: SccFollowingSettings) -> bool:
  if settings.vehicle not in SCC_VEHICLES or CP.dashcamOnly:
    return not settings.use_scc
  selected_car = SCC_VEHICLES[settings.vehicle]
  if (selected_car is not None and CP.carFingerprint != selected_car) or not stinger_firmware_matches(CP):
    return not settings.use_scc

  # The classic Hyundai camera-SCC safety mode isolates the stock SCC commands on bus 2
  # and leaves the separate factory FCA (emergency braking) message forwarding in place.
  isolated_messages = (0x420, 0x421, 0x38D)
  powertrain = fingerprints.get(0, {})
  camera = fingerprints.get(2, {})
  if any(camera.get(address) != 8 or address in powertrain for address in isolated_messages):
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
