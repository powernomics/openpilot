import raylib_nb as rl
from dataclasses import dataclass
from math import isfinite
from time import monotonic
from opendbc.car.hyundai.values import CAR as HYUNDAI
from openpilot.common.constants import CV
from openpilot.selfdrive.car.scc_following import uses_scc_following
from openpilot.selfdrive.controls.lib.stinger_stop_and_go import MAX_LEAD_AGE_NS
from openpilot.selfdrive.ui import UI_BORDER_SIZE
from openpilot.selfdrive.ui.onroad.driver_state import BTN_SIZE
from openpilot.selfdrive.ui.ui_state import ui_state, UIStatus
from openpilot.system.ui.lib.application import gui_app, FontWeight
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.system.ui.widgets import Widget

# Constants
SET_SPEED_NA = 255
KM_TO_MILE = 0.621371
CRUISE_DISABLED_CHAR = '–'
REDLINE_DIGIT_WIDTH = 208
# Barlow Condensed Bold, 420 px source. Each tile stores its ink bounds and advance.
BARLOW_DIGITS = ((12, 166, 190), (3, 102, 119), (10, 167, 184), (9, 161, 183), (5, 193, 203),
                 (13, 162, 184), (13, 163, 185), (5, 162, 171), (12, 161, 185), (7, 163, 183))
REDLINE_DIGIT_HEIGHT = 174
REDLINE_DIGIT_ADVANCE = 193
REDLINE_SPEED_TOP = 87
REDLINE_UNIT_FONT_SIZE = 58
TURN_SIGNAL_PERIOD = 0.8
TURN_SIGNAL_X_OFFSET = REDLINE_DIGIT_ADVANCE + REDLINE_DIGIT_WIDTH / 2 + 84  # Leave room for three speed digits.
TURN_SIGNAL_ARROW = ((0, 0), (56, 0), (-3, -38), (-3, -18), (-54, -18), (-54, 18), (-3, 18), (-3, 38), (56, 0))
STEERING_COMMA_TAIL = ((0.075, 0.12), (0.14, -0.04), (0.04, 0.02), (0.03, 0.12), (-0.01, 0.18),
                       (-0.09, 0.23), (-0.05, 0.32), (0.06, 0.26), (0.14, 0.17), (0.17, 0.06), (0.14, -0.04))


@dataclass(frozen=True)
class UIConfig:
  header_height: int = 300
  set_speed_width_metric: int = 200
  set_speed_width_imperial: int = 172
  set_speed_height: int = 204


@dataclass(frozen=True)
class FontSizes:
  current_speed: int = 176
  speed_unit: int = 66
  max_speed: int = 40
  set_speed: int = 90


@dataclass(frozen=True)
class Colors:
  WHITE = rl.WHITE
  DISENGAGED = rl.Color(145, 155, 149, 255)
  OVERRIDE = rl.Color(145, 155, 149, 255)  # Added
  ENGAGED = rl.Color(128, 216, 166, 255)
  GREY = rl.Color(166, 166, 166, 255)
  DARK_GREY = rl.Color(114, 114, 114, 255)
  BLACK_TRANSLUCENT = rl.Color(0, 0, 0, 166)
  WHITE_TRANSLUCENT = rl.Color(255, 255, 255, 200)
  BORDER_TRANSLUCENT = rl.Color(255, 255, 255, 75)
  HEADER_GRADIENT_START = rl.Color(0, 0, 0, 114)
  HEADER_GRADIENT_END = rl.BLANK
  REDLINE_PANEL = rl.Color(8, 17, 27, 140)
  REDLINE_STATUS_DIM_BACKGROUND = rl.Color(8, 17, 27, 76)
  REDLINE_STATUS_DIM = rl.Color(255, 255, 255, 76)
  REDLINE_LEAD_PANEL = rl.Color(10, 18, 31, 229)
  REDLINE_SCC = rl.Color(116, 228, 215, 255)
  REDLINE_VISION = rl.Color(203, 186, 255, 255)
  HOLD_GREEN = rl.Color(140, 235, 181, 255)
  TURN_SIGNAL_GREEN = rl.Color(112, 246, 159, 255)
  MONOPILOT_LOGO_TINT = rl.Color(255, 255, 255, round(255 * 0.90))


UI_CONFIG = UIConfig()
FONT_SIZES = FontSizes()
COLORS = Colors()


class HudRenderer(Widget):
  def __init__(self):
    super().__init__()
    """Initialize the HUD renderer."""
    self.is_cruise_set: bool = False
    self.is_cruise_available: bool = True
    self.set_speed: float = SET_SPEED_NA
    self.speed: float = 0.0
    self.v_ego_cluster_seen: bool = False
    self.stinger_hud = False
    self.lane_status = ""
    self.nav_camera = False
    self.camera_limit_applied = False
    self.camera_speed_kph = 0
    self.brake_active = False
    self.hold_active = False
    self.steering_active = False
    self.cpu_temperature: float | None = None
    self.lead: tuple[float | None, bool] | None = None
    self.turn_signals = (False, False)
    self.turn_started = 0.0

    self._font_semi_bold: rl.Font = gui_app.font(FontWeight.SEMI_BOLD)
    self._font_bold: rl.Font = gui_app.font(FontWeight.BOLD)
    self._font_medium: rl.Font = gui_app.font(FontWeight.MEDIUM)
    self._brake_icon = gui_app.texture("images/img_brake_disc.png", 144, 144, keep_aspect_ratio=False)
    self._redline_digits: rl.Texture | None = None
    self._limit_digits: rl.Texture | None = None
    self._redline_units: rl.Texture | None = None
    self._monopilot_logo: rl.Texture | None = None

  def _update_state(self) -> None:
    """Update HUD state based on car state and controls state."""
    sm = ui_state.sm
    self.stinger_hud = ui_state.CP is not None and ui_state.CP.carFingerprint == HYUNDAI.KIA_STINGER
    self.cpu_temperature = None
    if self.stinger_hud and sm.all_checks(["deviceState"]):
      self.cpu_temperature = max((temp for temp in sm["deviceState"].cpuTempC if isfinite(temp)), default=None)
    self.brake_active = False
    self.hold_active = False
    self.lead = None
    car_state = sm['carState']
    car_state_received = ui_state.received_since_started("carState")
    car_valid = self.stinger_hud and car_state_received and sm.alive['carState'] and sm.valid['carState'] and car_state.canValid
    self.lane_status = ""
    if car_valid and sm.valid["modelV2"] and sm.alive["modelV2"] and 0 <= monotonic() - sm.recv_time["modelV2"] <= 0.25:
      self.lane_status = sm["modelV2"].meta.stingerLaneStatus
    self.nav_camera = car_valid and car_state.cruiseState.navCamera
    self.camera_speed_kph = car_state.cruiseState.navCameraSpeedKph if car_valid else 0
    # A held planner cap may outlast the SCC camera icon. Check the current
    # samples directly, without depending on the UI's average receive rate.
    self.camera_limit_applied = False
    if car_valid and ui_state.CP.openpilotLongitudinalControl:
      now = monotonic()
      fresh = all(ui_state.received_since_started(service) and sm.valid[service] and sm.alive[service]
                  and 0 <= now - sm.recv_time[service] <= 0.25 for service in ("carControl", "longitudinalPlan"))
      if fresh and sm["carControl"].longActive:
        cap = sm["longitudinalPlan"].stingerCameraLimitKph
        self.camera_limit_applied = cap > 0 and cap == self.camera_speed_kph
    self.steering_active = (car_valid and ui_state.received_since_started("carControl")
                            and sm.alive["carControl"] and sm.valid["carControl"] and sm["carControl"].latActive)
    turn_signals = (car_state.leftBlinker, car_state.rightBlinker) if car_valid else (False, False)
    if turn_signals != self.turn_signals:
      self.turn_started = monotonic()
      self.turn_signals = turn_signals
    if not car_state_received:
      self.is_cruise_set = False
      self.set_speed = SET_SPEED_NA
      self.speed = 0.0
      return

    self.brake_active = car_valid and (car_state.brakePressed or car_state.deprecated.brakeLights)
    self.hold_active = car_valid and car_state.brakeHoldActive
    if car_valid and not car_state.carNotReady and not car_state.accFaulted:
      use_scc = uses_scc_following(ui_state.CP)
      scc_only = use_scc and not ui_state.CP.openpilotLongitudinalControl and not car_state.cruiseState.nonAdaptive
      stopped_with_scc = use_scc and (car_state.standstill or (scc_only and car_state.cruiseState.standstill))
      if stopped_with_scc:
        distance = self._stopped_scc_distance()
        if distance is not None or scc_only:
          self.lead = (distance, True)
      if self.lead is None and ui_state.received_since_started("radarState") and sm.all_checks(["radarState"]):
        lead = sm["radarState"].leadOne
        if lead.present and 0.0 < lead.dRel < float("inf") and (not lead.radar or (use_scc and not stopped_with_scc)):
          self.lead = (lead.dRel, lead.radar)

    self.set_speed = car_state.vCruiseCluster
    self.is_cruise_set = 0 < self.set_speed < SET_SPEED_NA
    self.is_cruise_available = self.set_speed != -1

    if self.is_cruise_set and not ui_state.is_metric:
      self.set_speed *= KM_TO_MILE

    v_ego_cluster = car_state.vEgoCluster
    self.v_ego_cluster_seen = self.v_ego_cluster_seen or v_ego_cluster != 0.0
    v_ego = v_ego_cluster if self.v_ego_cluster_seen else car_state.vEgo
    speed_conversion = CV.MS_TO_KPH if ui_state.is_metric else CV.MS_TO_MPH
    self.speed = max(0.0, v_ego * speed_conversion) if isfinite(v_ego) else 0.0

  def _stopped_scc_distance(self) -> float | None:
    sm = ui_state.sm
    # The latest measured sample can still be good if the UI missed earlier updates.
    if not ui_state.received_since_started("radarTracks") or not sm.valid["radarTracks"]:
      return None

    radar = sm["radarTracks"]
    errors = radar.errors
    if len(radar.points) != 1 or (errors.canError or errors.radarFault or errors.wrongConfig or errors.radarUnavailableTemporary):
      return None

    sample_time = sm.logMonoTime["radarTracks"]
    now_ns = max(sm.logMonoTime["carState"], sm.logMonoTime["modelV2"], sample_time)
    if (sample_time <= 0 or now_ns - sample_time > MAX_LEAD_AGE_NS
        or monotonic() - sm.recv_time["radarTracks"] > MAX_LEAD_AGE_NS * 1e-9):
      return None

    distance = radar.points[0].dRel
    return distance if 0.0 < distance < float("inf") else None

  @property
  def yellow_line_message(self) -> str:
    return self.lane_status if self.lane_status.startswith("좌측 황색선 감지") else ""

  def _draw_toast(self, rect: rl.Rectangle, unit_bottom: float, text: str, color: rl.Color, size: int) -> float:
    max_width = rect.width - 160
    width = measure_text_cached(self._font_semi_bold, text, size).x
    if width > max_width:
      size = max(1, int(size * max_width / width))
    bounds = measure_text_cached(self._font_semi_bold, text, size)
    center = rect.x + rect.width / 2
    top = unit_bottom + 16
    width = bounds.x + 112
    box = rl.Rectangle(center - width / 2, top, width, bounds.y + 32)
    rl.draw_rectangle_rounded(box, 1.0, 24, rl.Color(0, 0, 0, 242))
    self._draw_centered_label(text, center, top + 16, size, color)
    return top + bounds.y + 32

  def _render(self, rect: rl.Rectangle) -> None:
    """Render HUD elements to the screen."""
    # Draw the header background
    rl.draw_rectangle_gradient_v(
      int(rect.x),
      int(rect.y),
      int(rect.width),
      UI_CONFIG.header_height,
      COLORS.HEADER_GRADIENT_START,
      COLORS.HEADER_GRADIENT_END,
    )

    if self.is_cruise_available:
      self._draw_set_speed(rect)

    if self.stinger_hud:
      if self.camera_speed_kph:
        self._draw_camera_speed(rect)
      unit_bottom = self._draw_redline_speed(rect)
      self._draw_cpu_temperature(rect)
      self._draw_stinger_status(rect)
      if self.nav_camera and self.camera_limit_applied:
        unit_bottom = self._draw_toast(rect, unit_bottom, "제한속도 적용 중", COLORS.WHITE, 62)
      if self.lane_status and not self.yellow_line_message:
        color = rl.Color(255, 176, 45, 255)
        if "차량 감지" in self.lane_status:
          color = rl.Color(255, 80, 80, 255)
        elif "변경 대기" in self.lane_status or "변경 중" in self.lane_status:
          color = rl.Color(74, 231, 144, 255)
        self._draw_toast(rect, unit_bottom, self.lane_status, color, 48)
    else:
      self._draw_current_speed(rect)

  def _draw_centered_label(self, text: str, x: float, y: float, size: int, color: rl.Color) -> None:
    width = measure_text_cached(self._font_semi_bold, text, size).x
    rl.draw_text_ex(self._font_semi_bold, text, rl.Vector2(x - width / 2, y), size, 0, color)

  def _draw_cpu_temperature(self, rect: rl.Rectangle) -> None:
    width, height = 164, 92
    pin_length, stroke = 18, 4
    inset = 42 + pin_length + stroke / 2
    x = rect.x + rect.width - width - inset
    y = rect.y + inset
    if self.nav_camera:
      green = rl.Color(34, 245, 105, 255)
      left, top = x - pin_length - 92 - 101, y + (height - 56) / 2
      rl.draw_rectangle_rounded(rl.Rectangle(left, top, 66, 56), 0.30, 8, green)
      lens = [(left + 73, top + 14), (left + 73, top + 42), (left + 101, top + 56), (left + 101, top)]
      rl.draw_triangle_fan(lens, len(lens), green)

    if self.cpu_temperature is None:
      return

    chip = rl.Rectangle(x, y, width, height)
    outline = COLORS.WHITE_TRANSLUCENT
    rl.draw_rectangle_rounded(chip, 0.27, 8, COLORS.REDLINE_PANEL)
    for pin in range(1, 7):
      pin_x = x + width * pin / 7
      pin_y = y + height * pin / 7
      for inner, outer in (
        ((x, pin_y), (x - pin_length, pin_y)),
        ((x + width, pin_y), (x + width + pin_length, pin_y)),
        ((pin_x, y), (pin_x, y - pin_length)),
        ((pin_x, y + height), (pin_x, y + height + pin_length)),
      ):
        end = rl.Vector2(*outer)
        rl.draw_line_ex(rl.Vector2(*inner), end, stroke, outline)
        rl.draw_circle_v(end, stroke / 2, outline)
    rl.draw_rectangle_rounded_lines_ex(chip, 0.27, 8, stroke, outline)

    # Center the reading and unit together, using fixed-width digit slots.
    if self._limit_digits is None:
      self._limit_digits = gui_app.texture("images/stinger_speed_bold.png")
    origin = rl.Vector2(0, 0)
    cy = y + height / 2
    reading = str(round(self.cpu_temperature))
    pitch = 93 / max(3, len(reading))
    gap, unit_width = 3, 48
    unit_x = x + (width + len(reading) * pitch + gap - unit_width) / 2
    unit = rl.Rectangle(unit_x, cy - 25, unit_width, 50)
    rl.draw_texture_pro(self._limit_digits, rl.Rectangle(680, 330, 328, 342), unit, origin, 0.0, COLORS.WHITE)
    scale = min(0.145, (pitch - 3) / 193)
    for column, char in enumerate(reversed(reading)):
      cx = unit_x - gap - (column + 0.5) * pitch
      if char == "-":
        source = rl.Rectangle(1050, 330, 119, 51)
        dest = rl.Rectangle(cx - 59.5 * scale, cy, 119 * scale, 51 * scale)
      else:
        digit = int(char)
        offset, ink, _ = BARLOW_DIGITS[digit]
        source = rl.Rectangle(digit * 224 + offset, 0, ink, 320)
        dest = rl.Rectangle(cx - ink * scale / 2, cy + 3 - 160 * scale, ink * scale, 320 * scale)
      rl.draw_texture_pro(self._limit_digits, source, dest, origin, 0.0, COLORS.WHITE)

  def _draw_speed_value(self, text: str, center: float, y: float, color: rl.Color) -> None:
    width, height = (109, 64) if len(text) == 3 else (95, 72)
    self._draw_barlow(text, center, y, width, height, color)

  def _draw_barlow(self, text: str, center: float, y: float, max_width: float, height: float, color: rl.Color) -> None:
    if self._limit_digits is None:
      self._limit_digits = gui_app.texture("images/stinger_speed_bold.png")
    origin = rl.Vector2(0, 0)
    if text == "MAX":
      width = min(max_width, height * 604 / 294)
      source = rl.Rectangle(17, 334, 604, 294)
      dest = rl.Rectangle(center - width / 2, y - height / 2, width, height)
      rl.draw_texture_pro(self._limit_digits, source, dest, origin, 0.0, color)
      return

    digits = [int(c) for c in text]
    first = BARLOW_DIGITS[digits[0]][0]
    last, ink, _ = BARLOW_DIGITS[digits[-1]]
    span = sum(BARLOW_DIGITS[d][2] for d in digits[:-1]) + last + ink - first
    scale = min(max_width / span, height / 303)
    x = center - (span / 2 + first) * scale
    for digit in digits:
      advance = BARLOW_DIGITS[digit][2]
      source = rl.Rectangle(digit * 224, 0, advance + 2, 320)
      dest = rl.Rectangle(x, y - 160 * scale, (advance + 2) * scale, 320 * scale)
      rl.draw_texture_pro(self._limit_digits, source, dest, origin, 0.0, color)
      x += advance * scale

  def _draw_redline_speed(self, rect: rl.Rectangle) -> float:
    if self._redline_digits is None:
      self._redline_digits = gui_app.texture("images/redline_speed_digits.png")
    speed = str(round(self.speed))
    center = rect.x + rect.width / 2
    speed_width = (len(speed) - 1) * REDLINE_DIGIT_ADVANCE + REDLINE_DIGIT_WIDTH
    start = center - speed_width / 2
    speed_y = rect.y + REDLINE_SPEED_TOP
    unit_y = speed_y + REDLINE_DIGIT_HEIGHT + 12
    origin = rl.Vector2(0, 0)
    for index, digit in enumerate(speed):
      source = rl.Rectangle(int(digit) * REDLINE_DIGIT_WIDTH, 0, REDLINE_DIGIT_WIDTH, REDLINE_DIGIT_HEIGHT)
      destination = rl.Rectangle(start + index * REDLINE_DIGIT_ADVANCE, speed_y, REDLINE_DIGIT_WIDTH, REDLINE_DIGIT_HEIGHT)
      rl.draw_texture_pro(self._redline_digits, source, destination, origin, 0.0, COLORS.WHITE)
    self._draw_turn_signals(center, speed_y + REDLINE_DIGIT_HEIGHT / 2)

    unit = tr("km/h") if ui_state.is_metric else tr("mph")
    unit_scale = 0.7 if ui_state.is_metric else 1.0
    if unit in ("km/h", "mph"):
      if self._redline_units is None:
        self._redline_units = gui_app.texture("images/redline_speed_units.png")
      tile_width = self._redline_units.width / 2
      tile_height = self._redline_units.height
      source = rl.Rectangle(0 if unit == "km/h" else tile_width, 0, tile_width, tile_height)
      width = tile_width / 2 * unit_scale
      unit_height = tile_height / 2 * unit_scale
      destination = rl.Rectangle(center - width / 2, unit_y, width, unit_height)
      rl.draw_texture_pro(self._redline_units, source, destination, rl.Vector2(0, 0), 0.0, COLORS.WHITE)
    else:
      unit_size = round(REDLINE_UNIT_FONT_SIZE * unit_scale)
      self._draw_centered_label(unit, center, unit_y, unit_size, COLORS.WHITE)
      unit_height = measure_text_cached(self._font_semi_bold, unit, unit_size).y
    return unit_y + unit_height

  def _draw_turn_signals(self, center: float, y: float) -> None:
    if (monotonic() - self.turn_started) % TURN_SIGNAL_PERIOD >= TURN_SIGNAL_PERIOD / 2:
      return
    for side, signaling in zip((-1, 1), self.turn_signals, strict=True):
      if not signaling:
        continue
      x = center + side * TURN_SIGNAL_X_OFFSET
      points = [(x + side * dx, y + side * dy) for dx, dy in TURN_SIGNAL_ARROW]
      rl.draw_triangle_fan(points, len(points), COLORS.TURN_SIGNAL_GREEN)

  def _draw_stinger_lead(self, logo: rl.Rectangle) -> None:
    if self.lead is None:
      return

    distance, radar = self.lead
    source = "SCC" if radar else "VISION"
    accent = COLORS.REDLINE_SCC if radar else COLORS.REDLINE_VISION
    if distance is not None and not 0 <= distance < 999.5:
      distance = None
    value = CRUISE_DISABLED_CHAR if distance is None else f"{distance:.{1 if radar else 0}f}"
    height, gap, tag_padding = 106, 12, 18
    panel = rl.Rectangle(logo.x, logo.y - height - 12, logo.width, height)
    rl.draw_rectangle_rounded(panel, 1.0, 16, COLORS.REDLINE_LEAD_PANEL)
    rl.draw_rectangle_rounded_lines_ex(panel, 1.0, 16, 2, rl.Color(accent.r, accent.g, accent.b, 132))

    # Lay out the source and units once per panel size, never from the live distance.
    slots = "000.0" if radar else "000"
    def digit_width(size):
      return max(measure_text_cached(self._font_bold, digit, size).x for digit in "0123456789")

    def layout(size):
      small = max(1, size // 2)
      digit = digit_width(size)
      point = measure_text_cached(self._font_bold, ".", size).x if radar else 0
      number = digit * (4 if radar else 3) + point
      label = measure_text_cached(self._font_bold, source, size).x + 2 * tag_padding
      unit = measure_text_cached(self._font_semi_bold, "m", small).x
      return label + number + unit + 2 * gap, label, digit, point, small

    size = 76
    total, label, digit, point, small = layout(size)
    if total > panel.width - 24:
      size = max(2, int(size * (panel.width - 24 - 2 * tag_padding - 2 * gap) / (total - 2 * tag_padding - 2 * gap)))
      total, label, digit, point, small = layout(size)
    x = panel.x + (panel.width - total) / 2
    tag = rl.Rectangle(x, panel.y + 9, label, panel.height - 18)
    rl.draw_rectangle_rounded(tag, 1.0, 16, rl.Color(accent.r, accent.g, accent.b, 54))

    def draw(text, font, font_size, left, color, slot_width=0):
      bound = measure_text_cached(font, text, font_size)
      pos = rl.Vector2(left + (slot_width - bound.x) / 2 if slot_width else left, panel.y + (panel.height - bound.y) / 2)
      rl.draw_text_ex(font, text, pos, font_size, 0, color)

    draw(source, self._font_bold, size, x + tag_padding, accent)
    x += label + gap
    if distance is None:
      draw(value, self._font_bold, size, x, COLORS.WHITE, 4 * digit + point if radar else 3 * digit)
      return
    for slot, char in zip(slots, value.rjust(len(slots)), strict=True):
      width = point if slot == "." else digit
      if char != " ":
        draw(char, self._font_bold, size, x, COLORS.WHITE, width)
      x += width
    draw("m", self._font_semi_bold, small, x + gap, COLORS.WHITE_TRANSLUCENT)

  def _draw_stinger_status(self, rect: rl.Rectangle) -> None:
    radius = BTN_SIZE // 2
    edge_offset = UI_BORDER_SIZE + radius
    y = rect.y + rect.height - edge_offset
    right_hand_drive = ui_state.sm["driverMonitoringState"].isRHD
    x = rect.x + (rect.width - edge_offset if right_hand_drive else edge_offset)
    step = -(BTN_SIZE + 32) if right_hand_drive else BTN_SIZE + 32
    brake_center = rl.Vector2(x + step, y)
    hold_center = rl.Vector2(x + 2 * step, y)
    steering_center = rl.Vector2(x + 3 * step, y)
    for center, active in ((brake_center, self.brake_active), (hold_center, self.hold_active)):
      background = COLORS.REDLINE_PANEL if active else COLORS.REDLINE_STATUS_DIM_BACKGROUND
      rl.draw_circle_v(center, radius, background)

    brake_color = COLORS.WHITE if self.brake_active else COLORS.REDLINE_STATUS_DIM
    brake_position = rl.Vector2(brake_center.x - self._brake_icon.width / 2, brake_center.y - self._brake_icon.height / 2)
    rl.draw_texture_v(self._brake_icon, brake_position, brake_color)

    hold_color = COLORS.HOLD_GREEN if self.hold_active else COLORS.REDLINE_STATUS_DIM
    rl.draw_ring(hold_center, radius - 24, radius - 20, 0, 360, 48, hold_color)
    self._draw_centered_label("AUTO", hold_center.x, y - 52, 40, hold_color)
    self._draw_centered_label("HOLD", hold_center.x, y - 2, 40, hold_color)

    self._draw_steering_icon(steering_center, radius)

    if self._monopilot_logo is None:
      self._monopilot_logo = gui_app.texture("images/monopilot_logo.png")
    logo = self._monopilot_logo
    logo_width = rect.width * 0.20
    logo_height = logo_width * logo.height / logo.width
    logo_x = rect.x + rect.width * 0.975 - logo_width
    logo_y = y - logo_height / 2
    if right_hand_drive or logo_x < steering_center.x + radius + UI_BORDER_SIZE:
      logo_y = y - radius - UI_BORDER_SIZE - logo_height
    source = rl.Rectangle(0, 0, logo.width, logo.height)
    destination = rl.Rectangle(logo_x, logo_y, logo_width, logo_height)
    rl.draw_texture_pro(logo, source, destination, rl.Vector2(0, 0), 0, COLORS.MONOPILOT_LOGO_TINT)
    self._draw_stinger_lead(destination)

  def _draw_steering_icon(self, center: rl.Vector2, radius: float) -> None:
    wheel_radius = radius - 24
    color = COLORS.ENGAGED if self.steering_active else COLORS.REDLINE_STATUS_DIM
    background = COLORS.REDLINE_PANEL if self.steering_active else COLORS.REDLINE_STATUS_DIM_BACKGROUND

    def wheel_point(x: float, y: float) -> rl.Vector2:
      return rl.Vector2(center.x + wheel_radius * x, center.y + wheel_radius * y)

    rl.draw_circle_v(center, radius, background)
    rl.draw_ring(center, wheel_radius * 0.85, wheel_radius, 0, 360, 64, color)
    for direction in (-1, 1):
      rl.draw_line_ex(wheel_point(direction * 0.88, -0.28), wheel_point(direction * 0.30, -0.03), wheel_radius * 0.12, color)
    rl.draw_line_ex(wheel_point(0, 0.41), wheel_point(0, 0.88), wheel_radius * 0.12, color)
    rl.draw_circle_v(wheel_point(-0.015, -0.065), wheel_radius * 0.17, color)
    tail = [(center.x + wheel_radius * x, center.y + wheel_radius * y) for x, y in STEERING_COMMA_TAIL]
    rl.draw_triangle_fan(tail, len(tail), color)

  def _draw_camera_speed(self, rect: rl.Rectangle) -> None:
    # The MAX box keeps the same center in metric and imperial layouts.
    center = rl.Vector2(rect.x + 60 + UI_CONFIG.set_speed_width_imperial / 2,
                        rect.y + 45 + UI_CONFIG.set_speed_height + 20 + 86)
    rl.draw_circle_v(center, 89, rl.Color(0, 0, 0, 165))
    rl.draw_circle_v(center, 86, COLORS.WHITE)
    rl.draw_circle_v(center, 82, rl.Color(215, 22, 36, 255))
    rl.draw_circle_v(center, 67, COLORS.WHITE)
    text = str(self.camera_speed_kph if ui_state.is_metric else round(self.camera_speed_kph * KM_TO_MILE))
    self._draw_speed_value(text, center.x, center.y, rl.Color(15, 15, 15, 255))

  def _draw_set_speed(self, rect: rl.Rectangle) -> None:
    """Draw the MAX speed indicator box."""
    set_speed_width = UI_CONFIG.set_speed_width_metric if ui_state.is_metric else UI_CONFIG.set_speed_width_imperial
    x = rect.x + 60 + (UI_CONFIG.set_speed_width_imperial - set_speed_width) // 2
    y = rect.y + 45

    set_speed_rect = rl.Rectangle(x, y, set_speed_width, UI_CONFIG.set_speed_height)
    rl.draw_rectangle_rounded(set_speed_rect, 0.35, 10, COLORS.BLACK_TRANSLUCENT)
    rl.draw_rectangle_rounded_lines_ex(set_speed_rect, 0.35, 10, 6, COLORS.BORDER_TRANSLUCENT)

    max_color = COLORS.GREY
    set_speed_color = COLORS.DARK_GREY
    if self.is_cruise_set:
      set_speed_color = COLORS.WHITE
      if ui_state.status == UIStatus.ENGAGED:
        max_color = COLORS.ENGAGED
      elif ui_state.status == UIStatus.DISENGAGED:
        max_color = COLORS.DISENGAGED
      elif ui_state.status == UIStatus.OVERRIDE:
        max_color = COLORS.OVERRIDE

    max_text = tr("MAX")
    center = x + set_speed_width / 2
    if self.stinger_hud and max_text == "MAX":
      self._draw_barlow("MAX", center, y + 46, set_speed_width - 24, 48, max_color)
    else:
      max_font_size = 54
      max_font = gui_app.font(FontWeight.ALERT) if self.stinger_hud else self._font_semi_bold
      max_text_width = measure_text_cached(max_font, max_text, max_font_size).x
      rl.draw_text_ex(
        max_font,
        max_text,
        rl.Vector2(x + (set_speed_width - max_text_width) / 2, y + 13),
        max_font_size,
        0,
        max_color,
      )

    set_speed_text = CRUISE_DISABLED_CHAR if not self.is_cruise_set else str(round(self.set_speed))
    if self.stinger_hud and self.is_cruise_set:
      self._draw_speed_value(set_speed_text, center, y + 132, set_speed_color)
      return
    speed_text_width = measure_text_cached(self._font_bold, set_speed_text, FONT_SIZES.set_speed).x
    rl.draw_text_ex(
      self._font_bold,
      set_speed_text,
      rl.Vector2(x + (set_speed_width - speed_text_width) / 2, y + 77),
      FONT_SIZES.set_speed,
      0,
      set_speed_color,
    )

  def _draw_current_speed(self, rect: rl.Rectangle) -> None:
    """Draw the current vehicle speed and unit."""
    speed_text = str(round(self.speed))
    speed_text_size = measure_text_cached(self._font_bold, speed_text, FONT_SIZES.current_speed)
    speed_pos = rl.Vector2(rect.x + rect.width / 2 - speed_text_size.x / 2, 180 - speed_text_size.y / 2)
    rl.draw_text_ex(self._font_bold, speed_text, speed_pos, FONT_SIZES.current_speed, 0, COLORS.WHITE)

    unit_text = tr("km/h") if ui_state.is_metric else tr("mph")
    unit_text_size = measure_text_cached(self._font_medium, unit_text, FONT_SIZES.speed_unit)
    unit_pos = rl.Vector2(rect.x + rect.width / 2 - unit_text_size.x / 2, 290 - unit_text_size.y / 2)
    rl.draw_text_ex(self._font_medium, unit_text, unit_pos, FONT_SIZES.speed_unit, 0, COLORS.WHITE_TRANSLUCENT)
