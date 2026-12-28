"""Single-frame yellow paint detection for the left lane boundary, with no control output."""
import numpy as np

from openpilot.selfdrive.modeld.constants import ModelConstants

# Measure along the model curve in metres. Keep the full scan under 6k points.
_FORWARD = np.arange(5., 40., .4)
_LATERAL = np.arange(-30, 31) / 50.
_ROAD = np.abs(_LATERAL) > .45
_PAINT = np.abs(_LATERAL) <= .30


def _paint(y: np.ndarray, u: np.ndarray, v: np.ndarray) -> np.ndarray:
  # Sample the pavement at 46-60 cm on both sides of the line. Account for
  # the increase in the light's blue deficit when a white stripe is brighter.
  road_y, road_u, road_v = (p[:, _ROAD] for p in (y, u, v))
  y, u, v = (p[:, _PAINT] for p in (y, u, v))
  y0, u0, v0 = (np.median(p, axis=1, keepdims=True) for p in (road_y, road_u, road_v))
  light = np.clip((y - y0) / np.maximum(y0 - 16., 14.), 0., 4.)
  warm = np.maximum(128. - u0, 0.)
  blue = u0 - u - warm * light
  red = v - v0

  # Reject a colour gradient across wet pavement. Paint must look more yellow
  # than both margins, even if one is in shadow or has a warm reflection.
  half = road_y.shape[1] // 2
  for side in (slice(None, half), slice(half, None)):
    sy = np.median(road_y[:, side], axis=1, keepdims=True)
    su = np.median(road_u[:, side], axis=1, keepdims=True)
    gain = np.clip((y - sy) / np.maximum(sy - 16., 14.), 0., 4.)
    blue = np.where(su - u > np.maximum(128. - su, 0.) * gain, blue, 0.)

  # Allow weaker chroma in low light.
  minimum = np.clip(y * .03, 3., 7.) + np.maximum(0., light - 1.)
  # The blue deficit must dominate red excess to distinguish amber paint from red light.
  return ((blue >= minimum) & ((u <= 124) | ((u <= 127) & (v >= 129))) & (red > -.25 * blue - 2.) &
          (red < u0 - u) & (y > y0 + 4.))


def _detected(band: np.ndarray) -> bool:
  # Spatial support at a consistent lateral position on this frame alone.
  stripe = band[:, 1:-1] & band[:, :-2] & band[:, 2:]
  adjacent = stripe[1:, 1:-1] & (stripe[:-1, :-2] | stripe[:-1, 1:-1] | stripe[:-1, 2:])
  aligned = adjacent[:, :-2] | adjacent[:, 1:-1] | adjacent[:, 2:]
  return bool(np.any(np.count_nonzero(aligned, axis=0) >= 3))


def classify_strip(frame: np.ndarray, width: int, height: int, stride: int, uv_offset: int,
                   x: np.ndarray, y: np.ndarray, pixels_per_m: np.ndarray) -> bool:
  """Sample a projected set of road cross-sections. No full-frame colour conversion."""
  if (width < 2 or height < 2 or width % 2 or height % 2 or stride < width or uv_offset < stride * height or
      frame.ndim != 1 or frame.dtype != np.uint8 or frame.size < uv_offset + stride * (height // 2)):
    return False
  radius = pixels_per_m * .60
  valid = (pixels_per_m > 0) & (x >= radius) & (x + radius <= width - 1) & (y >= 0) & (y <= height - 1)
  # NV12 shares each colour sample between two adjacent rows. Do not count
  # the same distant patch as independent evidence as perspective compresses.
  rows = np.rint(y) // 2
  valid[1:] &= (rows[1:] != rows[:-1]) | ~valid[:-1]
  if np.count_nonzero(valid) < 4:
    return False
  xx = np.rint(x[valid, None] + pixels_per_m[valid, None] * _LATERAL).astype(np.intp)
  yy = np.rint(y[valid, None]).astype(np.intp)
  uv = uv_offset + (yy // 2) * stride + (xx & ~1)
  lum = frame[yy * stride + xx].astype(np.float32)
  return _detected(_paint(lum, frame[uv].astype(np.float32), frame[uv + 1].astype(np.float32)))


class YellowLineFilter:
  def __init__(self):
    self.cancelled = False

  def requested(self, cs) -> bool:
    if not cs.leftBlinker:
      self.cancelled = False
    elif cs.steeringPressed:
      self.cancelled = True
    return cs.leftBlinker and not cs.rightBlinker and not self.cancelled

  @staticmethod
  def detect(frame: np.ndarray, buf, camera_from_calib: np.ndarray, line) -> bool:
    # Same coordinate system as the UI lane line, before screen scaling or cropping.
    if len(line.y) != ModelConstants.IDX_N or len(line.z) != ModelConstants.IDX_N:
      return False
    y = np.interp(_FORWARD, ModelConstants.X_IDXS, list(line.y))
    z = np.interp(_FORWARD, ModelConstants.X_IDXS, list(line.z))
    projected = camera_from_calib @ np.stack((_FORWARD, y, z))
    if not np.isfinite(projected).all() or np.any(projected[2] <= 0):
      return False
    u, v = projected[:2] / projected[2]
    scale = (camera_from_calib[0, 1] - u * camera_from_calib[2, 1]) / projected[2]
    return classify_strip(frame, buf.width, buf.height, buf.stride, buf.uv_offset, u, v, scale)
