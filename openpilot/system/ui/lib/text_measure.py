from functools import lru_cache
from itertools import groupby
from unicodedata import normalize

import raylib_nb as rl
from openpilot.system.ui.lib.application import FONT_SCALE, HANGUL_RUN, font_fallback, gui_app

_cache: dict[int, rl.Vector2] = {}


@lru_cache(maxsize=1024)
def _layout_korean_text(font: rl.Font, text: str, font_size: float, spacing: float):
  """Keep Latin and UI symbols in their existing font and render Hangul in KoPubWorld."""
  lines = text.split('\n')
  height = rl.measure_text_ex(font, text, font_size, spacing).y  # noqa: TID251
  line_step = (height - font_size) / max(1, len(lines) - 1)
  # Align KoPubWorld's Hangul baseline with the original Korean UI font.
  hangul_baseline_offset = 0.10 * font_size
  runs = []
  width = 0.0
  for line_index, line in enumerate(lines):
    x = 0.0
    y = line_index * line_step
    line_width = 0.0
    for index, part in enumerate(HANGUL_RUN.split(line)):
      if not part:
        continue
      is_hangul = index % 2 == 1
      font_runs = groupby(normalize("NFC", part), gui_app.hangul_font) if is_hangul else ((font, part),)
      for run_font, chars in font_runs:
        run = "".join(chars)
        runs.append((run_font, run, x, y + hangul_baseline_offset if is_hangul else y))
        line_width = x + rl.measure_text_ex(run_font, run, font_size, spacing).x  # noqa: TID251
        x = line_width + spacing
    width = max(width, line_width)
  return tuple(runs), rl.Vector2(width, height)


def layout_korean_text(font: rl.Font, text: str, font_size: float, spacing: float):
  # Both the draw hook and text measurement must select KoPubWorld by script.
  if HANGUL_RUN.search(text):
    return _layout_korean_text(font, text, font_size, spacing)
  return None


def centered_text_y(text: str, center: float, height: float) -> float:
  # KoPubWorld's visible center includes the baseline shift in _layout_korean_text.
  return center - height * (0.575 if HANGUL_RUN.search(text) else 0.5)


def clear_text_caches() -> None:
  # Texture IDs can be reused when the UI window is recreated.
  _layout_korean_text.cache_clear()
  _cache.clear()


def measure_text_cached(font: rl.Font, text: str, font_size: int, spacing: float = 0) -> rl.Vector2:
  """Caches text measurements to avoid redundant calculations."""
  font = font_fallback(font)
  spacing = round(spacing, 4)
  key = hash((font.texture.id, text, font_size, spacing))
  if key in _cache:
    return _cache[key]

  scaled_size = font_size * FONT_SCALE
  layout = layout_korean_text(font, text, scaled_size, spacing)
  result = layout[1] if layout is not None else rl.measure_text_ex(font, text, scaled_size, spacing)  # noqa: TID251

  _cache[key] = result
  return result


def fit_text(font: rl.Font, text: str, size: int, max_width: float) -> tuple[int, rl.Vector2]:
  bounds = measure_text_cached(font, text, size)
  if bounds.x > max_width > 0:
    size = max(1, int(size * max_width / bounds.x))
    bounds = measure_text_cached(font, text, size)
  return size, bounds
