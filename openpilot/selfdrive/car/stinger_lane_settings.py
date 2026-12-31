import json
from dataclasses import asdict, dataclass
from pathlib import Path

from openpilot.common.utils import atomic_write

LANE_DELAYS_MS = (500, 1000, 2000, 3000)


@dataclass(frozen=True)
class LaneSettings:
  auto_lane_change: bool = False
  lane_delay_ms: int = 2000
  lane_road_edge: bool = False
  lane_left_yellow: bool = False


def _lane_path(params) -> Path:
  return Path(params.get_param_path()).parent / "stinger-dev4-lane.json"


def read_lane_settings(params) -> LaneSettings:
  try:
    settings = json.loads(_lane_path(params).read_text())
    delay = settings["lane_delay_ms"]
    if type(delay) is int and delay in LANE_DELAYS_MS:
      return LaneSettings(settings.get("auto_lane_change") is True, delay,
                          settings.get("lane_road_edge") is True, settings.get("lane_left_yellow") is True)
  except (OSError, ValueError, KeyError, TypeError):
    pass
  return LaneSettings()


def write_lane_settings(params, settings: LaneSettings) -> None:
  with atomic_write(str(_lane_path(params)), overwrite=True) as f:
    json.dump(asdict(settings), f)
