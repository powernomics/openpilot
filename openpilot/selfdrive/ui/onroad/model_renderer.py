import colorsys
import math
from dataclasses import dataclass, field
from time import monotonic

import numpy as np
import raylib_nb as rl
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.selfdrive.car.scc_following import uses_scc_following
from openpilot.selfdrive.locationd.calibrationd import HEIGHT_INIT
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import FontWeight, gui_app
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.lib.polygon import Gradient, draw_polygon
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.system.ui.widgets import Widget
from opendbc.car.hyundai.values import CAR as HYUNDAI

CLIP_MARGIN = 500
MIN_DRAW_DISTANCE = 10.0
MAX_DRAW_DISTANCE = 100.0
RADAR_LEAD_COLOR = rl.Color(112, 162, 245, 255)
VISION_LEAD_COLOR = rl.Color(218, 202, 37, 255)
RAINBOW_PATH_STOPS = [i / 8 for i in range(9)]
RAINBOW_CYCLES_PER_SECOND = 50 / 360
BLIND_SPOT_PULSE_PERIOD = 0.4

STOCK_PATH_GRADIENT = Gradient(
  start=(0.0, 1.0),
  end=(0.0, 0.0),
  colors=[rl.Color(13, 248, 122, 102), rl.Color(114, 255, 92, 89), rl.Color(114, 255, 92, 0)],
  stops=[0.0, 0.5, 1.0],
)


@dataclass
class ModelPoints:
  raw_points: np.ndarray = field(default_factory=lambda: np.empty((0, 3), dtype=np.float32))
  projected_points: np.ndarray = field(default_factory=lambda: np.empty((0, 2), dtype=np.float32))


@dataclass
class LeadVehicle:
  glow: list[tuple[float, float]] = field(default_factory=list)
  chevron: list[tuple[float, float]] = field(default_factory=list)
  fill_alpha: int = 0
  radar: bool = False


class ModelRenderer(Widget):
  LANE_LINE_WIDTHS = (0.025, 0.025, 0.025, 0.025)
  ROAD_EDGE_WIDTH = 0.025

  def __init__(self):
    super().__init__()
    self._lane_line_probs = np.zeros(4, dtype=np.float32)
    self._road_edge_stds = np.zeros(2, dtype=np.float32)
    self._lead_vehicles = [LeadVehicle(), LeadVehicle()]
    self._lead_font = gui_app.font(FontWeight.BOLD)
    self._path_offset_z = HEIGHT_INIT[0]
    self._blind_spot_fades = [FirstOrderFilter(0.0, 0.12, 1 / gui_app.target_fps) for _ in range(2)]
    self._blind_spot_turn_started: list[float | None] = [None, None]
    ui_state.add_offroad_transition_callback(self._reset_blind_spots)

    # Initialize ModelPoints objects
    self._path = ModelPoints()
    self._lane_lines = [ModelPoints() for _ in range(4)]
    self._road_edges = [ModelPoints() for _ in range(2)]
    self._acceleration_x = np.empty((0,), dtype=np.float32)

    # Transform matrix (3x3 for car space to screen space)
    self._car_space_transform = np.zeros((3, 3), dtype=np.float32)
    self._transform_dirty = True
    self._clip_region = rl.Rectangle(0, 0, 0, 0)

    self._path_gradient = Gradient(
      start=(0.0, 1.0),  # Bottom of path
      end=(0.0, 0.0),  # Top of path
      colors=[],
      stops=[],
    )

  def set_transform(self, transform: np.ndarray):
    self._car_space_transform = transform.astype(np.float32)
    self._transform_dirty = True

  def _draw_offset(self) -> np.ndarray:
    return np.zeros(2, dtype=np.float32)

  def _render(self, rect: rl.Rectangle):
    self._render_model(rect)

    sm = ui_state.sm
    redline_hud = ui_state.CP is not None and ui_state.CP.carFingerprint == HYUNDAI.KIA_STINGER
    if (not redline_hud and not ui_state.has_longitudinal_control and sm.valid['carState'] and sm.alive['carState']
        and ui_state.received_since_started('carState')):
      car_state = sm['carState']
      distance = car_state.cruiseState.stockLeadDistance
      if not (car_state.carNotReady or car_state.accFaulted) and 0 < distance < math.inf:
        self._draw_lead_distances(rect, [(distance, True)])

  def _render_model(self, rect: rl.Rectangle):
    sm = ui_state.sm

    # Check if data is up-to-date
    if not ui_state.received_since_started("extrinsicsCalibration") or not ui_state.received_since_started("modelV2"):
      return

    # Set up clipping region
    self._clip_region = rl.Rectangle(
      rect.x - CLIP_MARGIN, rect.y - CLIP_MARGIN, rect.width + 2 * CLIP_MARGIN, rect.height + 2 * CLIP_MARGIN
    )

    # Update state
    extrinsics_calibration = sm['extrinsicsCalibration']
    self._path_offset_z = extrinsics_calibration.height[0] if extrinsics_calibration.height else HEIGHT_INIT[0]

    model = sm['modelV2']
    scc_mode = ui_state.CP is not None and uses_scc_following(ui_state.CP)
    radar_valid = sm.valid['radarState']
    if scc_mode:
      radar_valid = radar_valid and sm.alive['radarState'] and ui_state.received_since_started('radarState')
    radar_state = sm['radarState'] if radar_valid else None
    lead_one = radar_state.leadOne if radar_state else None
    render_lead_indicator = ui_state.has_longitudinal_control and radar_state is not None
    leads = (radar_state.leadOne, radar_state.leadTwo) if render_lead_indicator else ()
    if scc_mode:
      leads = tuple(lead for lead in leads if lead.present and math.isfinite(lead.dRel) and lead.dRel > 0.0)

    # Update model data when needed
    model_updated = sm.updated['modelV2']
    if model_updated or sm.updated['radarState'] or self._transform_dirty:
      if model_updated:
        self._update_raw_points(model)

      path_x_array = self._path.raw_points[:, 0]
      if path_x_array.size == 0:
        return

      self._update_model(lead_one, path_x_array)
      if render_lead_indicator:
        self._update_leads(leads, path_x_array, scc_mode)
      self._transform_dirty = False

    # Draw elements
    self._draw_lane_lines()
    self._draw_path()
    if ui_state.CP is not None and ui_state.CP.carFingerprint == HYUNDAI.KIA_STINGER:
      self._draw_blind_spots()

    if render_lead_indicator:
      self._draw_lead_indicator(scc_mode)
      if scc_mode and leads and ui_state.CP.carFingerprint != HYUNDAI.KIA_STINGER:
        self._draw_lead_distances(rect, [(lead.dRel, lead.radar) for lead in leads])

  def _update_raw_points(self, model):
    """Update raw 3D points from model data"""
    self._path.raw_points = np.array([model.position.x, model.position.y, model.position.z], dtype=np.float32).T

    for i, lane_line in enumerate(model.laneLines):
      self._lane_lines[i].raw_points = np.array([lane_line.x, lane_line.y, lane_line.z], dtype=np.float32).T

    for i, road_edge in enumerate(model.roadEdges):
      self._road_edges[i].raw_points = np.array([road_edge.x, road_edge.y, road_edge.z], dtype=np.float32).T

    self._lane_line_probs = np.array(model.laneLineProbs, dtype=np.float32)
    self._road_edge_stds = np.array(model.roadEdgeStds, dtype=np.float32)
    self._acceleration_x = np.array(model.acceleration.x, dtype=np.float32)

  def _update_leads(self, leads, path_x_array, scc_mode):
    """Update positions of lead vehicles"""
    self._lead_vehicles = [LeadVehicle(), LeadVehicle()]

    for i, lead_data in enumerate(leads):
      if lead_data and lead_data.present:
        d_rel, y_rel, v_rel = lead_data.dRel, lead_data.yRel, lead_data.vRel
        if scc_mode and i == 1 and abs(leads[0].dRel - d_rel) <= 2.0:
          continue
        idx = self._get_path_length_idx(path_x_array, d_rel)

        # Get z-coordinate from path at the lead vehicle position
        z = self._path.raw_points[idx, 2] if idx < len(self._path.raw_points) else 0.0
        point = self._map_to_screen(d_rel, -y_rel, z + self._path_offset_z)
        if point:
          self._lead_vehicles[i] = self._update_lead_vehicle(d_rel, v_rel, point, self._rect)
          self._lead_vehicles[i].radar = lead_data.radar

  def _update_model(self, lead, path_x_array):
    """Update model visualization data based on model message"""
    max_distance = np.clip(path_x_array[-1], MIN_DRAW_DISTANCE, MAX_DRAW_DISTANCE)
    max_idx = self._get_path_length_idx(self._lane_lines[0].raw_points[:, 0], max_distance)

    # Update lane lines using raw points
    for i, lane_line in enumerate(self._lane_lines):
      lane_line.projected_points = self._map_line_to_polygon(
        lane_line.raw_points, self.LANE_LINE_WIDTHS[i] * self._lane_line_probs[i], 0.0, max_idx, max_distance
      )

    # Update road edges using raw points
    for road_edge in self._road_edges:
      road_edge.projected_points = self._map_line_to_polygon(road_edge.raw_points, self.ROAD_EDGE_WIDTH, 0.0, max_idx, max_distance)

    # Update path using raw points
    if lead and lead.present:
      lead_d = lead.dRel * 2.0
      max_distance = np.clip(lead_d - min(lead_d * 0.35, 10.0), 0.0, max_distance)

    max_idx = self._get_path_length_idx(path_x_array, max_distance)
    self._path.projected_points = self._map_line_to_polygon(
      self._path.raw_points, 0.9, self._path_offset_z, max_idx, max_distance, allow_invert=False
    )

    self._update_path_gradient()

  def _update_path_gradient(self):
    if not ui_state.has_longitudinal_control:
      return

    path_pts = self._path.projected_points + self._draw_offset()
    max_len = min(len(path_pts) // 2, len(self._acceleration_x))

    segment_colors = []
    gradient_stops = []

    i = 0
    while i < max_len:
      # Some points (screen space) are out of frame (rect space)
      track_y = path_pts[i][1]
      if track_y < self._rect.y or track_y > (self._rect.y + self._rect.height):
        i += 1
        continue

      # Calculate color based on acceleration (0 is bottom, 1 is top)
      lin_grad_point = 1 - (track_y - self._rect.y) / self._rect.height

      # speed up: 120, slow down: 0
      path_hue = np.clip(60 + self._acceleration_x[i] * 35, 0, 120)

      saturation = min(abs(self._acceleration_x[i] * 1.5), 1)
      lightness = np.interp(saturation, [0.0, 1.0], [0.95, 0.62])
      alpha = np.interp(lin_grad_point, [0.75 / 2.0, 0.75], [0.4, 0.0])

      # Use HSL to RGB conversion
      color = self._hsla_to_color(path_hue / 360.0, saturation, lightness, alpha)

      gradient_stops.append(lin_grad_point)
      segment_colors.append(color)

      # Skip a point, unless next is last
      i += 1 + (1 if (i + 2) < max_len else 0)

    # Store the gradient in the path object
    self._path_gradient = Gradient(
      start=(0.0, 1.0),  # Bottom of path
      end=(0.0, 0.0),  # Top of path
      colors=segment_colors,
      stops=gradient_stops,
    )

  def _update_lead_vehicle(self, d_rel, v_rel, point, rect):
    speed_buff, lead_buff = 10.0, 40.0

    # Calculate fill alpha
    fill_alpha = 0
    if d_rel < lead_buff:
      fill_alpha = 255 * (1.0 - (d_rel / lead_buff))
      if v_rel < 0:
        fill_alpha += 255 * (-1 * (v_rel / speed_buff))
      fill_alpha = min(fill_alpha, 255)

    # Calculate size and position
    sz = np.clip((25 * 30) / (d_rel / 3 + 30), 15.0, 30.0) * 2.35
    x = np.clip(point[0], 0.0, rect.width - sz / 2)
    y = min(point[1], rect.height - sz * 0.6)

    g_xo = sz / 5
    g_yo = sz / 10

    glow = [(x + (sz * 1.35) + g_xo, y + sz + g_yo), (x, y - g_yo), (x - (sz * 1.35) - g_xo, y + sz + g_yo)]
    chevron = [(x + (sz * 1.25), y + sz), (x, y), (x - (sz * 1.25), y + sz)]

    return LeadVehicle(glow=glow, chevron=chevron, fill_alpha=int(fill_alpha))

  def _draw_lane_lines(self):
    """Draw lane lines and road edges"""
    for i, lane_line in enumerate(self._lane_lines):
      if lane_line.projected_points.size == 0:
        continue

      alpha = np.clip(self._lane_line_probs[i], 0.0, 0.7)
      color = rl.Color(255, 255, 255, int(alpha * 255))
      draw_polygon(self._rect, lane_line.projected_points, color)

    for i, road_edge in enumerate(self._road_edges):
      if road_edge.projected_points.size == 0:
        continue

      alpha = np.clip(1.0 - self._road_edge_stds[i], 0.0, 1.0)
      color = rl.Color(255, 0, 0, int(alpha * 255))
      draw_polygon(self._rect, road_edge.projected_points, color)

  def _draw_path(self):
    points = self._path.projected_points
    if not points.size:
      return

    if ui_state.rainbow_path_enabled:
      top = max(self._rect.y, float(points[:, 1].min()))
      bottom = min(self._rect.y + self._rect.height, float(points[:, 1].max()))
      if bottom <= top:
        return

      phase = monotonic() * RAINBOW_CYCLES_PER_SECOND % 1.0
      colors = [self._hsla_to_color((phase + stop) % 1.0, 0.88, 0.61, 0.64 * (1.0 - 0.85 * stop))
                for stop in RAINBOW_PATH_STOPS]
      gradient = Gradient((0.0, 1.0), (0.0, 0.0), colors, RAINBOW_PATH_STOPS)
      # The polygon renderer measures vertical gradient coordinates from the bottom of the display.
      gradient_bounds = rl.Rectangle(self._rect.x, gui_app.height - bottom, self._rect.width, bottom - top)
      draw_polygon(gradient_bounds, points, gradient=gradient)
    elif not ui_state.has_longitudinal_control:
      draw_polygon(self._rect, points, gradient=STOCK_PATH_GRADIENT)
    elif len(self._path_gradient.colors) > 1:
      draw_polygon(self._rect, points, gradient=self._path_gradient)
    else:
      draw_polygon(self._rect, points, rl.Color(255, 255, 255, 30))

  def _reset_blind_spots(self):
    for fade in self._blind_spot_fades:
      fade.x = 0.0
    self._blind_spot_turn_started = [None, None]

  def _draw_blind_spots(self):
    sm = ui_state.sm
    if (not sm.all_checks(["carState", "modelV2"]) or not ui_state.received_since_started("carState")
        or not sm["carState"].canValid):
      self._reset_blind_spots()
      return

    car_state = sm["carState"]
    left_turn, right_turn = car_state.leftBlinker, car_state.rightBlinker
    sides = ((car_state.leftBlindspot, left_turn and not right_turn, -1),
             (car_state.rightBlindspot, right_turn and not left_turn, 1))
    now = monotonic()
    for index, (detected, signaling, side) in enumerate(sides):
      opacity = self._blind_spot_fades[index].update(float(detected))
      strength = 0.63
      if detected and signaling:
        started = self._blind_spot_turn_started[index]
        if started is None:
          started = self._blind_spot_turn_started[index] = now
        elapsed = now - started
        strength = 1.0
        if elapsed < 2 * BLIND_SPOT_PULSE_PERIOD:
          strength = 0.75 + 0.25 * math.sin(math.pi * elapsed / BLIND_SPOT_PULSE_PERIOD) ** 2
      else:
        self._blind_spot_turn_started[index] = None

      lane_index = index + 1
      if opacity > 0.01 and self._lane_line_probs[lane_index] >= 0.35:
        self._draw_blind_spot_ribbon(self._lane_lines[lane_index].raw_points, side, opacity * strength)

  def _draw_blind_spot_ribbon(self, lane: np.ndarray, side: int, opacity: float):
    if not lane.size:
      return

    max_distance = min(45.0, float(lane[-1, 0]))
    max_idx = self._get_path_length_idx(lane[:, 0], max_distance)
    for half_width, color, alpha in ((0.23, (255, 144, 45), 124), (0.035, (255, 188, 110), 228)):
      alpha *= opacity
      points = self._map_line_to_polygon(lane, half_width, 0.0, max_idx, max_distance, allow_invert=False,
                                         y_shift=side * (0.025 + half_width))
      gradient = Gradient((0.0, 1.0), (0.0, 0.0),
                          [rl.Color(*color, int(alpha)), rl.Color(*color, int(alpha * 0.75)), rl.Color(*color, 0)],
                          [0.0, 0.35, 0.72])
      draw_polygon(self._rect, points, gradient=gradient)

  def _draw_lead_indicator(self, scc_mode):
    # Draw lead vehicles if available
    for lead in self._lead_vehicles:
      if not lead.glow or not lead.chevron:
        continue

      color = RADAR_LEAD_COLOR if scc_mode and lead.radar else VISION_LEAD_COLOR
      rl.draw_triangle_fan(lead.glow, len(lead.glow), color)
      rl.draw_triangle_fan(lead.chevron, len(lead.chevron), rl.Color(201, 34, 49, lead.fill_alpha))

  def _draw_lead_distances(self, rect, distances):
    width = 350
    row_height = 66
    left = rect.x + 60
    top = rect.y + rect.height * 0.44
    panel = rl.Rectangle(left, top, width, len(distances) * row_height + 12)
    rl.draw_rectangle_rounded(panel, 0.24, 10, rl.Color(0, 0, 0, 166))

    for i, (distance, radar) in enumerate(distances):
      label = "SCC" if radar else tr("Vision")
      color = RADAR_LEAD_COLOR if radar else VISION_LEAD_COLOR
      distance_text = f"{distance:.1f} m"
      label_size, distance_size = 32, 46
      label_dim = measure_text_cached(self._lead_font, label, label_size)
      distance_dim = measure_text_cached(self._lead_font, distance_text, distance_size)
      center_y = top + 6 + (i + 0.5) * row_height
      rl.draw_text_ex(self._lead_font, label, rl.Vector2(left + 20, center_y - label_dim.y / 2), label_size, 0, color)
      rl.draw_text_ex(self._lead_font, distance_text, rl.Vector2(left + width - 20 - distance_dim.x, center_y - distance_dim.y / 2),
                      distance_size, 0, rl.WHITE)

  @staticmethod
  def _get_path_length_idx(pos_x_array: np.ndarray, path_distance: float) -> int:
    """Get the index corresponding to the given path distance"""
    if len(pos_x_array) == 0:
      return 0
    indices = np.where(pos_x_array <= path_distance)[0]
    return indices[-1] if indices.size > 0 else 0

  def _map_to_screen(self, in_x, in_y, in_z):
    """Project a point in car space to screen space"""
    input_pt = np.array([in_x, in_y, in_z])
    pt = self._car_space_transform @ input_pt

    if abs(pt[2]) < 1e-6:
      return None

    x, y = pt[0] / pt[2], pt[1] / pt[2]

    clip = self._clip_region
    if not (clip.x <= x <= clip.x + clip.width and clip.y <= y <= clip.y + clip.height):
      return None

    return (x, y)

  def _map_line_to_polygon(self, line: np.ndarray, y_off: float, z_off: float, max_idx: int, max_distance: float,
                           allow_invert: bool = True, *, y_shift: float = 0.0) -> np.ndarray:
    """Convert 3D line to 2D polygon for rendering."""
    if line.shape[0] == 0:
      return np.empty((0, 2), dtype=np.float32)

    # Slice points and filter non-negative x-coordinates
    points = line[:max_idx + 1]

    # Interpolate around max_idx so path end is smooth (max_distance is always >= p0.x)
    if 0 < max_idx < line.shape[0] - 1:
      p0 = line[max_idx]
      p1 = line[max_idx + 1]
      x0, x1 = p0[0], p1[0]
      interp_y = np.interp(max_distance, [x0, x1], [p0[1], p1[1]])
      interp_z = np.interp(max_distance, [x0, x1], [p0[2], p1[2]])
      interp_point = np.array([max_distance, interp_y, interp_z], dtype=points.dtype)
      points = np.concatenate((points, interp_point[None, :]), axis=0)

    points = points[points[:, 0] >= 0]
    if points.shape[0] == 0:
      return np.empty((0, 2), dtype=np.float32)

    N = points.shape[0]
    # Generate left and right 3D points in one array using broadcasting
    offsets = np.array([[0, y_shift - y_off, z_off], [0, y_shift + y_off, z_off]], dtype=np.float32)
    points_3d = points[None, :, :] + offsets[:, None, :]  # Shape: 2xNx3
    points_3d = points_3d.reshape(2 * N, 3)  # Shape: (2*N)x3

    # Transform all points to projected space in one operation
    proj = self._car_space_transform @ points_3d.T  # Shape: 3x(2*N)
    proj = proj.reshape(3, 2, N)
    left_proj = proj[:, 0, :]
    right_proj = proj[:, 1, :]

    # Filter points where z is sufficiently large
    valid_proj = (np.abs(left_proj[2]) >= 1e-6) & (np.abs(right_proj[2]) >= 1e-6)
    if not np.any(valid_proj):
      return np.empty((0, 2), dtype=np.float32)

    # Compute screen coordinates
    left_screen = left_proj[:2, valid_proj] / left_proj[2, valid_proj][None, :]
    right_screen = right_proj[:2, valid_proj] / right_proj[2, valid_proj][None, :]

    # Define clip region bounds
    clip = self._clip_region
    x_min, x_max = clip.x, clip.x + clip.width
    y_min, y_max = clip.y, clip.y + clip.height

    # Filter points within clip region
    left_in_clip = (
      (left_screen[0] >= x_min) & (left_screen[0] <= x_max) &
      (left_screen[1] >= y_min) & (left_screen[1] <= y_max)
    )
    right_in_clip = (
      (right_screen[0] >= x_min) & (right_screen[0] <= x_max) &
      (right_screen[1] >= y_min) & (right_screen[1] <= y_max)
    )
    both_in_clip = left_in_clip & right_in_clip

    if not np.any(both_in_clip):
      return np.empty((0, 2), dtype=np.float32)

    # Select valid and clipped points
    left_screen = left_screen[:, both_in_clip]
    right_screen = right_screen[:, both_in_clip]

    # Handle Y-coordinate inversion on hills
    if not allow_invert and left_screen.shape[1] > 1:
      y = left_screen[1, :]  # y-coordinates
      keep = y == np.minimum.accumulate(y)
      if not np.any(keep):
        return np.empty((0, 2), dtype=np.float32)
      left_screen = left_screen[:, keep]
      right_screen = right_screen[:, keep]

    return np.vstack((left_screen.T, right_screen[:, ::-1].T)).astype(np.float32)

  @staticmethod
  def _hsla_to_color(h, s, l, a):
    rgb = colorsys.hls_to_rgb(h, l, s)
    return rl.Color(
      int(rgb[0] * 255),
      int(rgb[1] * 255),
      int(rgb[2] * 255),
      int(a * 255)
    )
