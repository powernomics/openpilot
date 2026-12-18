import raylib_nb as rl
from dataclasses import dataclass, replace
from math import ceil, isfinite
from opendbc.car.hyundai.values import CAR as HYUNDAI
from openpilot.common.constants import CV
from openpilot.selfdrive.car.scc_following import uses_scc_following
from openpilot.selfdrive.car.stinger_mads import stinger_mads_panda_allowed, uses_stinger_mads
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
REDLINE_DIGIT_HEIGHT = 174
REDLINE_DIGIT_ADVANCE = 193
REDLINE_SPEED_TOP = 87


@dataclass(frozen=True)
class UIConfig:
  header_height: int = 300
  current_speed_center_y: int = 180
  brake_indicator_offset_x: int = 620
  brake_indicator_offset_bottom: int = 150
  brake_indicator_radius: int = 96
  brake_icon_size: int = 144
  set_speed_width_metric: int = 200
  set_speed_width_imperial: int = 172
  set_speed_height: int = 204
  set_speed_value_offset: int = 77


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
  BRAKE_BACKGROUND = rl.Color(0, 0, 0, 76)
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
  REDLINE_BORDER = rl.Color(184, 204, 229, 82)
  REDLINE_MUTED = rl.Color(195, 206, 222, 255)
  REDLINE_SCC = rl.Color(145, 206, 255, 255)
  REDLINE_VISION = rl.Color(218, 202, 37, 255)
  HOLD_GREEN = rl.Color(140, 235, 181, 255)


UI_CONFIG = UIConfig()
FONT_SIZES = FontSizes()
REDLINE_UI_CONFIG = replace(UI_CONFIG, set_speed_width_metric=244, set_speed_width_imperial=224,
                            set_speed_height=230, set_speed_value_offset=91)
REDLINE_FONT_SIZES = replace(FONT_SIZES, speed_unit=58, max_speed=47, set_speed=103)
COLORS = Colors()


class HudRenderer(Widget):
  def __init__(self):
    super().__init__()
    """Initialize the HUD renderer."""
    self.is_cruise_set: bool = False
    self.is_cruise_available: bool = True
    self.set_speed: float = SET_SPEED_NA
    self.speed: float = 0.0
    self.brake_active: bool = False
    self.hold_active = False
    self.fan_active = False
    self.redline_hud = False
    self.device_temperature: float | None = None
    self.mads_enabled = False
    self.leads: list[tuple[float, bool, float | None]] = []
    self.following_gap = CRUISE_DISABLED_CHAR
    self.speed_control = ""
    self.v_ego_cluster_seen: bool = False

    self._font_semi_bold: rl.Font = gui_app.font(FontWeight.SEMI_BOLD)
    self._font_bold: rl.Font = gui_app.font(FontWeight.BOLD)
    self._font_medium: rl.Font = gui_app.font(FontWeight.MEDIUM)
    self._brake_icon: rl.Texture = gui_app.texture(
      "images/img_brake_disc.png", UI_CONFIG.brake_icon_size, UI_CONFIG.brake_icon_size, keep_aspect_ratio=False,
    )
    # Account for the transparent padding so the fan rim matches the Auto Hold ring.
    self._fan_icon: rl.Texture = gui_app.texture("icons/cooling_fan.png", 174, 174)
    self._lead_icon: rl.Texture = gui_app.texture("icons/lead_detection_frame.png", 152, 152)
    self._redline_digits: rl.Texture | None = None
    self._redline_units: rl.Texture | None = None

  def _update_state(self) -> None:
    """Update HUD state based on car state and controls state."""
    sm = ui_state.sm
    self.redline_hud = ui_state.CP is not None and ui_state.CP.carFingerprint == HYUNDAI.KIA_STINGER
    temperature = sm["deviceState"].maxTempC
    self.device_temperature = temperature if self.redline_hud and sm.all_checks(["deviceState"]) and isfinite(temperature) else None
    self.fan_active = (self.redline_hud and ui_state.received_since_started("peripheralState")
                       and sm.all_checks(["peripheralState"]) and sm["peripheralState"].fanSpeedRpm > 0)
    self.mads_enabled = False
    self.hold_active = False
    self.leads = []
    self.following_gap = CRUISE_DISABLED_CHAR
    self.speed_control = ""
    if not ui_state.received_since_started("carState"):
      self.is_cruise_set = False
      self.set_speed = SET_SPEED_NA
      self.speed = 0.0
      self.brake_active = False
      return

    car_state = sm['carState']
    car_valid = sm.alive['carState'] and sm.valid['carState'] and car_state.canValid
    self.brake_active = car_valid and (car_state.brakePressed or car_state.deprecated.brakeLights)
    self.hold_active = car_valid and car_state.brakeHoldActive
    if self.redline_hud and car_valid:
      self._update_redline_info(car_state)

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

  def _update_redline_info(self, car_state):
    sm = ui_state.sm
    cruise = car_state.cruiseState
    control_valid = sm.all_checks(["carControl", "selfdriveState"]) and ui_state.received_since_started("carControl")
    self.mads_enabled = (uses_stinger_mads(ui_state.CP) and control_valid and sm["selfdriveState"].stingerMadsActive
                         and not sm["carControl"].longActive and sm["selfdriveState"].enabled and sm.all_checks(["pandaStates"])
                         and stinger_mads_panda_allowed(ui_state.CP, sm["pandaStates"]))

    if control_valid and sm["carControl"].longActive:
      self.speed_control = "openpilot"
    else:
      self.speed_control = tr("Factory SCC") if cruise.enabled and not ui_state.has_longitudinal_control else tr("Driver")
    if 1 <= cruise.leadDistanceBars <= 4:
      self.following_gap = f"{cruise.leadDistanceBars}"

    if uses_scc_following(ui_state.CP) and sm.all_checks(["radarState"]) and ui_state.received_since_started("radarState"):
      radar_state = sm["radarState"]
      for lead in (radar_state.leadOne, radar_state.leadTwo):
        if lead.present and 0.0 < lead.dRel < float("inf"):
          if not self.leads or abs(self.leads[0][0] - lead.dRel) > 2.0:
            self.leads.append((lead.dRel, lead.radar, lead.vRel if isfinite(lead.vRel) else None))
    elif not (car_state.carNotReady or car_state.accFaulted) and 0.0 < cruise.stockLeadDistance < float("inf"):
      relative_speed = cruise.stockLeadRelativeSpeed if cruise.stockLeadRelativeSpeedValid else None
      self.leads.append((cruise.stockLeadDistance, True, relative_speed))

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

    if self.redline_hud:
      self._draw_redline_speed(rect)
      self._draw_device_temperature(rect)
      self._draw_redline_info(rect)
      self._draw_redline_status(rect)
    else:
      self._draw_current_speed(rect)
    if self.brake_active and not self.redline_hud:
      self._draw_brake_indicator(rect)

  def _hud_text(self, text: str, x: float, y: float, size: int, color=rl.WHITE, align="left", max_width: float | None = None,
                *, center_y: bool = False):
    text_size = measure_text_cached(self._font_semi_bold, text, size)
    if max_width is not None and text_size.x > max_width:
      size = max(1, int(size * max_width / text_size.x))
      text_size = measure_text_cached(self._font_semi_bold, text, size)
    if align == "right":
      x -= text_size.x
    elif align == "center":
      x -= text_size.x / 2
    if center_y:
      y -= text_size.y / 2
    rl.draw_text_ex(self._font_semi_bold, text, rl.Vector2(x, y), size, 0, color)

  def _draw_redline_speed(self, rect: rl.Rectangle):
    if self._redline_digits is None:
      self._redline_digits = gui_app.texture("images/redline_speed_digits.png")
    speed = str(round(self.speed))
    center = rect.x + rect.width / 2
    start = center - ((len(speed) - 1) * REDLINE_DIGIT_ADVANCE + REDLINE_DIGIT_WIDTH) / 2
    speed_y = rect.y + REDLINE_SPEED_TOP
    unit_y = speed_y + REDLINE_DIGIT_HEIGHT + 12
    for index, digit in enumerate(speed):
      source = rl.Rectangle(int(digit) * REDLINE_DIGIT_WIDTH, 0, REDLINE_DIGIT_WIDTH, REDLINE_DIGIT_HEIGHT)
      destination = rl.Rectangle(start + index * REDLINE_DIGIT_ADVANCE, speed_y, REDLINE_DIGIT_WIDTH, REDLINE_DIGIT_HEIGHT)
      rl.draw_texture_pro(self._redline_digits, source, destination, rl.Vector2(0, 0), 0.0, COLORS.WHITE)
    unit = tr("km/h") if ui_state.is_metric else tr("mph")
    unit_scale = 0.7 if ui_state.is_metric else 1.0
    if unit in ("km/h", "mph"):
      if self._redline_units is None:
        self._redline_units = gui_app.texture("images/redline_speed_units.png")
      tile_width = self._redline_units.width / 2
      tile_height = self._redline_units.height
      source = rl.Rectangle(0 if unit == "km/h" else tile_width, 0, tile_width, tile_height)
      width = tile_width / 2 * unit_scale
      height = tile_height / 2 * unit_scale
      destination = rl.Rectangle(center - width / 2, unit_y, width, height)
      rl.draw_texture_pro(self._redline_units, source, destination, rl.Vector2(0, 0), 0.0, COLORS.WHITE)
    else:
      self._hud_text(unit, center, unit_y, round(REDLINE_FONT_SIZES.speed_unit * unit_scale), align="center")

  def _draw_device_temperature(self, rect: rl.Rectangle):
    if self.device_temperature is None:
      return

    width, height = 164, 92
    pin_length, stroke = 18, 4
    inset = 42 + pin_length + stroke / 2
    x = rect.x + rect.width - width - inset
    y = rect.y + inset
    chip = rl.Rectangle(x, y, width, height)
    outline = COLORS.WHITE_TRANSLUCENT
    rl.draw_rectangle_rounded(chip, 0.27, 8, COLORS.REDLINE_PANEL)
    for pin in range(1, 7):
      pin_x, pin_y = x + width * pin / 7, y + height * pin / 7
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
    self._hud_text(f"{self.device_temperature:.0f}°C", x + width / 2, y + height / 2, 48,
                   align="center", max_width=width - 20, center_y=True)

  def _draw_redline_info(self, rect: rl.Rectangle):
    # Match the circles drawn from the driver monitoring geometry.
    bottom = rect.y + rect.height - UI_BORDER_SIZE
    if self.speed_control:
      panel_width, panel_height = 570, 262
      x, y = rect.x + rect.width - panel_width - 34, bottom - panel_height
      if ui_state.sm["driverMonitoringState"].isRHD:
        y -= BTN_SIZE + 24
      panel = rl.Rectangle(x, y, panel_width, panel_height)
      rl.draw_rectangle_rounded(panel, 0.24, 10, COLORS.REDLINE_PANEL)
      rl.draw_rectangle_rounded_lines_ex(panel, 0.24, 10, 2, COLORS.REDLINE_BORDER)
      relative_speed = self.leads[0][2] if self.leads else None
      relative_text = CRUISE_DISABLED_CHAR
      if relative_speed is not None and isfinite(relative_speed):
        conversion = CV.MS_TO_KPH if ui_state.is_metric else CV.MS_TO_MPH
        relative = round(relative_speed * conversion)
        relative_text = f"{relative:+d}" if relative else "0"
        relative_text += " " + (tr("km/h") if ui_state.is_metric else tr("mph"))
      rows = ((tr("Relative Speed"), relative_text), (tr("Gap Setting"), self.following_gap),
              (tr("Speed Control"), self.speed_control))
      content_width = panel_width - 54
      value_size = 47
      for index, (title, value) in enumerate(rows):
        row_y = y + 20 + index * 80
        value_width = min(measure_text_cached(self._font_semi_bold, value, value_size).x, content_width * 0.55)
        self._hud_text(title, x + 27, row_y + 4, 40, COLORS.REDLINE_MUTED, max_width=content_width - value_width - 18)
        self._hud_text(value, x + panel_width - 27, row_y, value_size, align="right", max_width=value_width)
        if index < len(rows) - 1:
          line_y = int(row_y + 72)
          rl.draw_line(int(x + 27), line_y, int(x + panel_width - 27), line_y, COLORS.REDLINE_BORDER)

    if self.leads:
      vision = tr("Vision")
      label = tr("Lead Distance")
      source_size, label_size = 39, 34
      source_width = max(measure_text_cached(self._font_semi_bold, source, source_size).x for source in ("SCC", vision))
      label_width = measure_text_cached(self._font_semi_bold, label, label_size).x
      panel_width, panel_height = max(348, min(460, ceil(66 + source_width + label_width))), 182
      source_width = min(source_width, (panel_width - 66) / 2)
      for i, (distance, is_radar, _) in enumerate(self.leads):
        x, y = rect.x + 34, bottom - BTN_SIZE - panel_height - 24 - i * (panel_height + 16)
        panel = rl.Rectangle(x, y, panel_width, panel_height)
        rl.draw_rectangle_rounded(panel, 0.34, 10, COLORS.REDLINE_PANEL)
        rl.draw_rectangle_rounded_lines_ex(panel, 0.34, 10, 2, COLORS.REDLINE_BORDER)
        source, color = ("SCC", COLORS.REDLINE_SCC) if is_radar else (vision, COLORS.REDLINE_VISION)
        self._hud_text(source, x + 25, y + 19, source_size, color, max_width=source_width)
        self._hud_text(label, x + panel_width - 25, y + 24, label_size, COLORS.REDLINE_MUTED,
                       align="right", max_width=panel_width - 66 - source_width)
        self._hud_text(f"{distance:.1f} m", x + 25, y + 72, 69, max_width=panel_width - 50)

  def _draw_redline_status(self, rect: rl.Rectangle):
    radius = BTN_SIZE // 2
    dm_offset = UI_BORDER_SIZE + radius
    y = rect.y + rect.height - dm_offset
    # Driver monitoring is mirrored on right hand drive cars.
    right_hand_drive = ui_state.sm["driverMonitoringState"].isRHD
    x = rect.x + (rect.width - dm_offset if right_hand_drive else dm_offset)
    step = -(BTN_SIZE + 32) if right_hand_drive else BTN_SIZE + 32
    brake_center = rl.Vector2(x + step, y)
    hold_center = rl.Vector2(x + 2 * step, y)
    fan_center = rl.Vector2(x + 3 * step, y)
    lead_center = rl.Vector2(x + 4 * step, y)
    for center, active in ((brake_center, self.brake_active), (hold_center, self.hold_active), (fan_center, self.fan_active),
                           (lead_center, bool(self.leads))):
      background = COLORS.REDLINE_PANEL if active else COLORS.REDLINE_STATUS_DIM_BACKGROUND
      rl.draw_circle_v(center, radius, background)

    brake_color = COLORS.WHITE if self.brake_active else COLORS.REDLINE_STATUS_DIM
    fan_color = COLORS.REDLINE_SCC if self.fan_active else COLORS.REDLINE_STATUS_DIM
    lead_color = COLORS.REDLINE_STATUS_DIM
    if self.leads:
      lead_color = COLORS.REDLINE_SCC if self.leads[0][1] else COLORS.REDLINE_VISION
    for icon, center, color in ((self._brake_icon, brake_center, brake_color), (self._fan_icon, fan_center, fan_color),
                                (self._lead_icon, lead_center, lead_color)):
      icon_pos = rl.Vector2(center.x - icon.width / 2, center.y - icon.height / 2)
      rl.draw_texture_v(icon, icon_pos, color)

    hold_color = COLORS.HOLD_GREEN if self.hold_active else COLORS.REDLINE_STATUS_DIM
    rl.draw_ring(hold_center, radius - 24, radius - 20, 0, 360, 48, hold_color)
    self._hud_text("AUTO", hold_center.x, y - 52, 40, hold_color, align="center")
    self._hud_text("HOLD", hold_center.x, y - 2, 40, hold_color, align="center")

  def _draw_brake_indicator(self, rect: rl.Rectangle) -> None:
    # Match the nPilot footer's brake disc position and size.
    radius = UI_CONFIG.brake_indicator_radius
    x = rect.x + min(UI_CONFIG.brake_indicator_offset_x, rect.width - radius)
    y = rect.y + rect.height - UI_CONFIG.brake_indicator_offset_bottom
    rl.draw_circle_v(rl.Vector2(x, y), radius, COLORS.BRAKE_BACKGROUND)
    icon_pos = rl.Vector2(x - self._brake_icon.width / 2, y - self._brake_icon.height / 2)
    rl.draw_texture_v(self._brake_icon, icon_pos, COLORS.WHITE)

  def _draw_set_speed(self, rect: rl.Rectangle) -> None:
    """Draw the MAX speed indicator box."""
    config = REDLINE_UI_CONFIG if self.redline_hud else UI_CONFIG
    sizes = REDLINE_FONT_SIZES if self.redline_hud else FONT_SIZES
    set_speed_width = config.set_speed_width_metric if ui_state.is_metric else config.set_speed_width_imperial
    x = rect.x + 60 + (UI_CONFIG.set_speed_width_imperial - set_speed_width) // 2
    y = rect.y + 45

    set_speed_rect = rl.Rectangle(x, y, set_speed_width, config.set_speed_height)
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
    max_text_width = measure_text_cached(self._font_semi_bold, max_text, sizes.max_speed).x
    rl.draw_text_ex(
      self._font_semi_bold,
      max_text,
      rl.Vector2(x + (set_speed_width - max_text_width) / 2, y + 27),
      sizes.max_speed,
      0,
      max_color,
    )

    set_speed_text = CRUISE_DISABLED_CHAR if not self.is_cruise_set else str(round(self.set_speed))
    speed_text_width = measure_text_cached(self._font_bold, set_speed_text, sizes.set_speed).x
    rl.draw_text_ex(
      self._font_bold,
      set_speed_text,
      rl.Vector2(x + (set_speed_width - speed_text_width) / 2, y + config.set_speed_value_offset),
      sizes.set_speed,
      0,
      set_speed_color,
    )

  def _draw_current_speed(self, rect: rl.Rectangle) -> None:
    """Draw the current vehicle speed and unit."""
    speed_text = str(round(self.speed))
    speed_text_size = measure_text_cached(self._font_bold, speed_text, FONT_SIZES.current_speed)
    speed_pos = rl.Vector2(rect.x + rect.width / 2 - speed_text_size.x / 2, UI_CONFIG.current_speed_center_y - speed_text_size.y / 2)
    rl.draw_text_ex(self._font_bold, speed_text, speed_pos, FONT_SIZES.current_speed, 0, COLORS.WHITE)

    unit_text = tr("km/h") if ui_state.is_metric else tr("mph")
    unit_text_size = measure_text_cached(self._font_medium, unit_text, FONT_SIZES.speed_unit)
    unit_pos = rl.Vector2(rect.x + rect.width / 2 - unit_text_size.x / 2, 290 - unit_text_size.y / 2)
    rl.draw_text_ex(self._font_medium, unit_text, unit_pos, FONT_SIZES.speed_unit, 0, COLORS.WHITE_TRANSLUCENT)
