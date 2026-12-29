from __future__ import annotations

import json
from dataclasses import dataclass
from pathlib import Path
from typing import TYPE_CHECKING

from opendbc.car import structs
from opendbc.car.hyundai.radar_interface import SCC11_ADDR
from opendbc.car.hyundai.values import CAR, HyundaiFlags, HyundaiSafetyFlags, match_fw_to_car_fuzzy
from openpilot.common.utils import atomic_write

if TYPE_CHECKING:
  from collections.abc import Sequence

  from opendbc.car.can_definitions import CanData
  from openpilot.common.params import Params

STINGER_STOCK_PROFILE = "stinger_2018"
STINGER_CAN2_PROFILE = "stinger_2018_can2"
SCC_VEHICLES = {"auto": None, STINGER_STOCK_PROFILE: CAR.KIA_STINGER, STINGER_CAN2_PROFILE: CAR.KIA_STINGER}
FACTORY_SCC_MESSAGES = {SCC11_ADDR: "SCC11", 0x421: "SCC12", 0x38D: "FCA11"}
FACTORY_SCC_ADDRESSES = tuple(FACTORY_SCC_MESSAGES)
SCC_CRUISE_ADDRESSES = (SCC11_ADDR, 0x421)
SCC_FOLLOW_TIMES = (1.25, 1.45, 1.60, 2.10)
RELAY_SETTLE_NS = 1_000_000_000
SCC_BUS_SAMPLE_NS = 500_000_000
SCC_MESSAGE_TIMEOUT_NS = 200_000_000
SCC_IDLE_CHECK_NS = 120_000_000


@dataclass(frozen=True)
class SccFollowingSettings:
  use_scc: bool = True
  vehicle: str = "auto"
  hda_camera: bool = False
  auto_lane_change: bool = False
  lane_delay_ms: int = 2000
  lane_road_edge: bool = False
  lane_left_yellow: bool = False


class StingerSccBusCheck:
  """Verify that the factory SCC is isolated on CAN2 once Panda opens the harness relay."""

  def __init__(self) -> None:
    self.relay_active_since: int | None = None
    self.last_can0: int | None = None
    self.can2_last_seen: dict[int, int] = {}
    self.can0_messages: set[int] = set()
    self.idle_ready = False
    self.ready = False
    self.was_ready = False

  def update(self, can_packets: Sequence[tuple[int, Sequence[CanData]]], relay_active: bool, can_valid: bool) -> None:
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
      if packet_time < self.relay_active_since:
        continue
      for address, data, bus in messages:
        if address in FACTORY_SCC_ADDRESSES:
          if bus == 0:
            self.last_can0 = packet_time
            if packet_time >= relay_settled:
              self.can0_messages.add(address)
          elif bus == 2 and len(data) == 8:
            self.can2_last_seen[address] = packet_time

    quiet_since = self.last_can0 if self.last_can0 is not None else self.relay_active_since
    cutoff = max(quiet_since, timestamp - SCC_MESSAGE_TIMEOUT_NS)
    fresh_can2 = all(cutoff <= self.can2_last_seen.get(address, -1) <= timestamp for address in FACTORY_SCC_ADDRESSES)
    self.idle_ready = can_valid and not self.can0_messages and fresh_can2 and timestamp - quiet_since >= SCC_IDLE_CHECK_NS
    self.ready = self.idle_ready and timestamp >= relay_settled + SCC_BUS_SAMPLE_NS
    self.was_ready |= self.ready


def _settings_path(params: Params) -> Path:
  return Path(params.get_param_path()).parent / "stinger-dev2-scc.json"


def read_scc_settings(params: Params) -> SccFollowingSettings:
  try:
    settings = json.loads(_settings_path(params).read_text())
    use_scc = settings["use_scc"]
    vehicle = settings["vehicle"]
    if type(use_scc) is bool and vehicle in SCC_VEHICLES:
      delay = settings.get("lane_delay_ms")
      valid_delay = type(delay) is int and delay in (500, 1000, 2000, 3000)
      return SccFollowingSettings(use_scc, vehicle, settings.get("hda_camera") is True,
                                  valid_delay and settings.get("auto_lane_change") is True, delay if valid_delay else 2000,
                                  settings.get("lane_road_edge") is True, settings.get("lane_left_yellow") is True)
  except (OSError, ValueError, KeyError, TypeError):
    pass
  return SccFollowingSettings()


def write_scc_settings(params: Params, settings: SccFollowingSettings) -> None:
  # Store this profile next to Params so the prebuilt release needs no new native parameter key.
  with atomic_write(str(_settings_path(params)), overwrite=True) as f:
    json.dump({"use_scc": settings.use_scc, "vehicle": settings.vehicle, "hda_camera": settings.hda_camera,
               "auto_lane_change": settings.auto_lane_change, "lane_delay_ms": settings.lane_delay_ms,
               "lane_road_edge": settings.lane_road_edge, "lane_left_yellow": settings.lane_left_yellow}, f)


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


def _supports_can2_scc(CP) -> bool:
  return len(CP.safetyConfigs) == 1 and CP.safetyConfigs[0].safetyModel == structs.CarParams.SafetyModel.hyundai


def can_request_stinger_alpha(CP, settings: SccFollowingSettings) -> bool:
  return (CP is not None and CP.carFingerprint == CAR.KIA_STINGER and settings.vehicle == STINGER_CAN2_PROFILE
          and settings.use_scc and not CP.dashcamOnly and _supports_can2_scc(CP) and stinger_firmware_matches(CP))


def configure_stinger_scc(CP: structs.CarParamsT, fingerprints: dict[int, dict[int, int]], settings: SccFollowingSettings) -> bool:
  if CP.carFingerprint != CAR.KIA_STINGER:
    return True

  selected_car = SCC_VEHICLES.get(settings.vehicle)
  valid_profile = (settings.vehicle in SCC_VEHICLES and selected_car in (None, CP.carFingerprint)
                   and not CP.dashcamOnly and stinger_firmware_matches(CP))
  camera_safety_supported = _supports_can2_scc(CP)
  # Alpha uses the isolated factory SCC and FCA feed on the manually selected CAN2 profile.
  CP.alphaLongitudinalAvailable = (CP.alphaLongitudinalAvailable and valid_profile and camera_safety_supported
                                   and settings.vehicle == STINGER_CAN2_PROFILE and settings.use_scc)
  if CP.openpilotLongitudinalControl and not CP.alphaLongitudinalAvailable:
    return False
  if not valid_profile:
    return True

  camera = fingerprints.get(2, {})
  powertrain = fingerprints.get(0, {})
  camera_has_cruise = all(camera.get(addr) == 8 for addr in SCC_CRUISE_ADDRESSES)
  # Boot traffic can be mirrored before the Panda relay opens. Preserve the factory
  # CAN0 profile when automatic detection sees SCC or FCA on the powertrain bus.
  auto_camera = selected_car is None and not any(addr in powertrain for addr in FACTORY_SCC_ADDRESSES)
  # For explicit CAN2 wiring, the live checks in Card verify the route after the relay opens.
  camera_candidate = settings.vehicle == STINGER_CAN2_PROFILE or (auto_camera and camera_has_cruise)
  if camera_candidate and camera_safety_supported:
    # Keep the host parser and the Panda SCC12 receive check on the same factory bus.
    CP.flags |= (HyundaiFlags.CAMERA_SCC | HyundaiFlags.USE_FCA).value
    CP.safetyConfigs[0].safetyParam |= HyundaiSafetyFlags.CAMERA_SCC.value

  if settings.use_scc and (CP.alphaLongitudinalAvailable or CP.radarUnavailable
                           or camera.get(SCC11_ADDR) == 8 or powertrain.get(SCC11_ADDR) == 8):
    CP.flags |= HyundaiFlags.STINGER_SCC_LEAD.value
    CP.radarUnavailable = False
  return True


def scc_following_bars(bars: int) -> int:
  return bars if 1 <= bars <= len(SCC_FOLLOW_TIMES) else len(SCC_FOLLOW_TIMES)


def scc_following_time(bars: int) -> float:
  return SCC_FOLLOW_TIMES[scc_following_bars(bars) - 1]


def uses_scc_following(CP) -> bool:
  return CP.carFingerprint == CAR.KIA_STINGER and bool(CP.flags & HyundaiFlags.STINGER_SCC_LEAD)


def stinger_long_control_ready(CS) -> bool:
  return (CS.canValid and not CS.carNotReady and not CS.accFaulted and not CS.stockAeb
          and CS.cruiseState.available and not CS.cruiseState.nonAdaptive)
