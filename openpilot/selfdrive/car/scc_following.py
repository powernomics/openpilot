from __future__ import annotations

import json
from dataclasses import dataclass
from pathlib import Path
from typing import TYPE_CHECKING

from opendbc.car import structs
from opendbc.car.hyundai.radar_interface import SCC11_ADDR
from opendbc.car.hyundai.values import CAR, HyundaiFlags, match_fw_to_car_fuzzy
from openpilot.common.utils import atomic_write

if TYPE_CHECKING:
  from openpilot.common.params import Params

SCC_VEHICLES = {"auto": None, "stinger_2018": CAR.KIA_STINGER}


@dataclass(frozen=True)
class SccFollowingSettings:
  use_scc: bool = True
  vehicle: str = "auto"


def _settings_path(params: Params) -> Path:
  return Path(params.get_param_path()).parent / "stinger-dev2-scc.json"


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
  if source == structs.CarParams.FingerprintSource.fixed:
    return False
  if not CP.fuzzyFingerprint:
    return True
  if source != structs.CarParams.FingerprintSource.fw:
    return False

  from opendbc.car.fw_versions import build_fw_dict
  from opendbc.car.hyundai.fingerprints import FW_VERSIONS
  live_firmware = build_fw_dict(CP.carFw, filter_brand="hyundai")
  return match_fw_to_car_fuzzy(live_firmware, CP.carVin, FW_VERSIONS) == {CAR.KIA_STINGER}


def configure_stinger_scc(CP: structs.CarParamsT, fingerprints: dict[int, dict[int, int]], settings: SccFollowingSettings) -> bool:
  if CP.carFingerprint != CAR.KIA_STINGER:
    return True

  # Keep factory longitudinal control even if a previous dev build left alpha enabled.
  CP.alphaLongitudinalAvailable = False
  if CP.openpilotLongitudinalControl:
    return False

  valid_profile = (settings.vehicle in SCC_VEHICLES and SCC_VEHICLES[settings.vehicle] in (None, CP.carFingerprint)
                   and not CP.dashcamOnly and stinger_firmware_matches(CP))
  if settings.use_scc and valid_profile and fingerprints.get(2, {}).get(SCC11_ADDR) == 8:
    CP.flags |= HyundaiFlags.STINGER_SCC_LEAD.value
    CP.radarUnavailable = False
  return True


def scc_following_bars(bars: int) -> int:
  return bars if 1 <= bars <= 4 else 4


def uses_scc_following(CP) -> bool:
  return CP.carFingerprint == CAR.KIA_STINGER and bool(CP.flags & HyundaiFlags.STINGER_SCC_LEAD)
