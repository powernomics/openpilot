"""Localize values already formatted by selfdrived and updated."""
import re
from functools import lru_cache
from string import Formatter

from openpilot.system.ui.lib.multilang import multilang, tr, tr_noop, trn


# selfdrived has already formatted the values. Match only its known messages and
# interpolate the original strings so rounding, signs, units and codes survive.
_ALERT_TEMPLATES = (
  tr_noop("Driving Personality: {personality}"),
  tr_noop("Drive above {speed} to engage"),
  tr_noop("Steer Assist Unavailable Below {speed}"),
  tr_noop("Drive Above {speed}"),
  tr_noop("Calibrating: {percent:.0f}%"),
  tr_noop("Recalibrating: {percent:.0f}%"),
  tr_noop("{percent}% full"),
  tr_noop("{percent}% used"),
  tr_noop("{percent:.1f}% frames dropped"),
  tr_noop("Speed Error: {error:.1f} m/s"),
  tr_noop("Remount Device (Pitch: {pitch:.1f}°, Yaw: {yaw:.1f}°)"),
  tr_noop("Angle offset too high (Offset: {offset:.1f}°)"),
  tr_noop("Steering rack geometry may be off (Ratio: {ratio:.1f})"),
  tr_noop("Check tires, pressure, or alignment (Factor: {factor:.1f})"),
  tr_noop("Gas: {gas}%, Steer: {steer}%"),
)
_FIELDS = {"personality": "Relaxed|Standard|Aggressive", "speed": r"-?\d+ (?:km/h|mph)"}
_NUMBER = r"-?(?:\d+(?:\.\d+)?|nan|inf)"


def _pattern(template: str) -> re.Pattern:
  parts = []
  for literal, key, _, _ in Formatter().parse(template):
    parts.append(re.escape(literal))
    if key:
      parts.append(f"(?P<{key}>{_FIELDS.get(key, _NUMBER)})")
  return re.compile("".join(parts))


_PATTERNS = tuple((_pattern(template), template) for template in _ALERT_TEMPLATES)


@lru_cache(maxsize=256)
def _formatted_alert(text: str) -> str:
  if match := re.fullmatch(r"(\d{1,5}) minutes? Left", text):
    minutes = int(match[1])
    return trn("{minutes} minute Left", "{minutes} minutes Left", minutes).format(minutes=minutes)
  if text.endswith("Camera"):
    return ", ".join(tr(camera) for camera in text.split(", "))
  for pattern, template in _PATTERNS:
    if match := pattern.fullmatch(text):
      # Keep the original numeric formatting. Only names like Standard need translation.
      return "".join(literal + (tr(match[key]) if key else "") for literal, key, _, _ in Formatter().parse(tr(template)))
  return text


def onroad_alert_text(text: str) -> str:
  translated = tr(text)
  if text and multilang.language == "ko" and translated == text:
    return _formatted_alert(text)
  return translated


def offroad_alert_text(alert: dict) -> str:
  extra = alert.get("extra") or ""
  if match := re.fullmatch(r"(\d{1,5}) hours?", extra):
    hours = int(match[1])
    extra = trn("{hours} hour", "{hours} hours", hours).format(hours=hours)
  else:
    extra = tr(extra)
  return tr(alert.get("text", "")).replace("%1", extra)


def version_description(description: str | None) -> str:
  """Keep the version, branch and commit intact. Only format the trailing 'Dec 31'."""
  if not description or multilang.language != "ko":
    return description or ""
  prefix, sep, date = description.rpartition(" / ")
  month, _, day = date.partition(" ")
  months = "Jan Feb Mar Apr May Jun Jul Aug Sep Oct Nov Dec".split()
  if sep and month in months and len(day) == 2 and day.isdecimal():
    return f"{prefix}{sep}{months.index(month) + 1}월 {int(day)}일"
  return description
