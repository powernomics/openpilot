from enum import StrEnum
from pathlib import Path

from opendbc.car.hyundai.radar_interface import uses_stinger_scc
from opendbc.car.hyundai.values import CAR, HyundaiFlags, HyundaiSafetyFlags
from openpilot.common.utils import atomic_write


class SccVehicle(StrEnum):
  AUTO = "auto"
  # Keep the values already saved by the dev4 wiring buttons.
  STINGER_STOCK = "factory"
  STINGER_CAN2 = "modified"


def wiring_path(params) -> Path:
  # The release ships with a prebuilt Params library. Keep this setting separate from dev2.
  return Path(params.get_param_path()).parent / "stinger-dev4-scc-wiring"


def read_scc_vehicle(params) -> SccVehicle:
  try:
    return SccVehicle(wiring_path(params).read_text(encoding="ascii").strip())
  except (OSError, ValueError):
    return SccVehicle.AUTO


def save_scc_vehicle(params, vehicle: SccVehicle) -> None:
  with atomic_write(str(wiring_path(params)), overwrite=True) as f:
    f.write(vehicle.value)


def has_modified_wiring(params) -> bool:
  return read_scc_vehicle(params) == SccVehicle.STINGER_CAN2


def save_wiring(params, modified: bool) -> None:
  save_scc_vehicle(params, SccVehicle.STINGER_CAN2 if modified else SccVehicle.STINGER_STOCK)


def _camera_path(params) -> Path:
  return Path(params.get_param_path()).parent / "stinger-dev4-hda-camera"


def camera_enabled(params) -> bool:
  try:
    return _camera_path(params).read_bytes() == b"1"
  except OSError:
    return False


def save_camera_enabled(params, enabled: bool) -> None:
  with atomic_write(str(_camera_path(params)), overwrite=True) as f:
    f.write("1" if enabled else "0")


def apply_stinger_wiring(ci, params) -> None:
  if ci.CP.carFingerprint == CAR.KIA_STINGER and has_modified_wiring(params):
    # Select the same stock SCC bus in CarState and Panda before the first CAN update.
    ci.CP.flags |= HyundaiFlags.CAMERA_SCC.value
    ci.CP.safetyConfigs[0].safetyParam |= HyundaiSafetyFlags.CAMERA_SCC.value
    if ci.CP.openpilotLongitudinalControl:
      ci.CP.radarUnavailable = False  # RadarInterface publishes the measured CAN2 SCC lead.


def create_radar_interface(ci):
  if uses_stinger_scc(ci.CP):
    # card updates the vehicle interface before the radar on the same CAN batch.
    return ci.RadarInterface(ci.CP, scc_can2=ci.CS.scc_can2)
  return ci.RadarInterface(ci.CP)
