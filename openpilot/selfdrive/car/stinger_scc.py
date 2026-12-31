from enum import Enum
from pathlib import Path

from opendbc.car.hyundai.radar_interface import uses_stinger_scc
from opendbc.car.hyundai.values import CAR, HyundaiFlags, HyundaiSafetyFlags
from openpilot.common.utils import atomic_write


def wiring_path(params) -> Path:
  # The release ships with a prebuilt Params library. Keep this setting separate from dev2.
  return Path(params.get_param_path()).parent / "stinger-dev4-scc-wiring"


def has_modified_wiring(params) -> bool:
  try:
    return wiring_path(params).read_bytes().strip() == b"modified"
  except OSError:
    return False


def save_wiring(params, modified: bool) -> None:
  with atomic_write(str(wiring_path(params)), overwrite=True) as f:
    f.write("modified" if modified else "factory")


class DecelSetting(Enum):
  CAMERA = "stinger-dev4-hda-camera"
  SPEED_BUMP = "stinger-dev4-speed-bump-zone8"  # Do not inherit opt-in for the old zone code.
  SCHOOL_ZONE = "stinger-dev4-school-zone2"

  def path(self, params) -> Path:
    return Path(params.get_param_path()).parent / self.value

  def enabled(self, params) -> bool:
    try:
      return self.path(params).read_bytes() == b"1"
    except OSError:
      return False

  def save(self, params, enabled: bool) -> None:
    with atomic_write(str(self.path(params)), overwrite=True) as f:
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
