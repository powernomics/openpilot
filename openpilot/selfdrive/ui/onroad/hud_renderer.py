import raylib_nb as rl
from dataclasses import dataclass
from math import isfinite
from opendbc.car.hyundai.values import CAR as HYUNDAI
from openpilot.common.constants import CV
from openpilot.selfdrive.car.scc_following import uses_scc_following
from openpilot.selfdrive.car.stinger_mads import stinger_mads_panda_allowed, uses_stinger_mads
from openpilot.selfdrive.ui import UI_BORDER_SIZE
from openpilot.selfdrive.ui.onroad.driver_state import BTN_SIZE, IMG_SIZE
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
  REDLINE_BORDER = rl.Color(184, 204, 229, 82)
  REDLINE_MUTED = rl.Color(195, 206, 222, 255)
  REDLINE_SCC = rl.Color(145, 206, 255, 255)
  REDLINE_VISION = rl.Color(218, 202, 37, 255)
  MADS_RED = rl.Color(200, 36, 57, 255)
  HOLD_GREEN = rl.Color(140, 235, 181, 255)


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
    self.brake_active: bool = False
    self.hold_active = False
    self.redline_hud = False
    self.mads_active = False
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
    self._redline_digits: rl.Texture | None = None

  def _update_state(self) -> None:
    """Update HUD state based on car state and controls state."""
    sm = ui_state.sm
    self.redline_hud = ui_state.CP is not None and ui_state.CP.carFingerprint == HYUNDAI.KIA_STINGER
    self.mads_active = False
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
    self.mads_active = (uses_stinger_mads(ui_state.CP) and control_valid and sm["selfdriveState"].stingerMadsActive
                        and sm["carControl"].latActive and not sm["carControl"].longActive
                        and sm["selfdriveState"].active and sm.all_checks(["pandaStates"])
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
      self._draw_redline_info(rect)
      self._draw_redline_status(rect)
    else:
      self._draw_current_speed(rect)
    if self.brake_active and not self.redline_hud:
      self._draw_brake_indicator(rect)

  def _hud_text(self, text: str, x: float, y: float, size: int, color=rl.WHITE, align="left"):
    text_width = measure_text_cached(self._font_semi_bold, text, size).x
    if align == "right":
      x -= text_width
    elif align == "center":
      x -= text_width / 2
    rl.draw_text_ex(self._font_semi_bold, text, rl.Vector2(x, y), size, 0, color)

  def _draw_redline_speed(self, rect: rl.Rectangle):
    if self._redline_digits is None:
      self._redline_digits = gui_app.texture("images/redline_speed_digits.png")
    speed = str(round(self.speed))
    center = rect.x + rect.width / 2
    start = center - ((len(speed) - 1) * REDLINE_DIGIT_ADVANCE + REDLINE_DIGIT_WIDTH) / 2
    for index, digit in enumerate(speed):
      source = rl.Rectangle(int(digit) * REDLINE_DIGIT_WIDTH, 0, REDLINE_DIGIT_WIDTH, REDLINE_DIGIT_HEIGHT)
      destination = rl.Rectangle(start + index * REDLINE_DIGIT_ADVANCE, rect.y + 27, REDLINE_DIGIT_WIDTH, REDLINE_DIGIT_HEIGHT)
      rl.draw_texture_pro(self._redline_digits, source, destination, rl.Vector2(0, 0), 0.0, COLORS.WHITE)
    self._hud_text(tr("km/h") if ui_state.is_metric else tr("mph"), center, rect.y + 214, 40,
                   COLORS.WHITE, align="center")
    rl.draw_rectangle_rounded(rl.Rectangle(center - 85, rect.y + 269, 170, 6), 1.0, 8, COLORS.MADS_RED)

  def _draw_redline_info(self, rect: rl.Rectangle):
    # Match the circles drawn from the driver monitoring geometry.
    bottom = rect.y + rect.height - UI_BORDER_SIZE
    if self.speed_control:
      x, y = rect.x + rect.width - 494, bottom - 227
      if ui_state.sm["driverMonitoringState"].isRHD:
        y -= BTN_SIZE + 24
      panel = rl.Rectangle(x, y, 460, 227)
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
      for index, (title, value) in enumerate(rows):
        row_y = y + 21 + index * 67
        self._hud_text(title, x + 27, row_y + 5, 34, COLORS.REDLINE_MUTED)
        self._hud_text(value, x + 433, row_y, 39, align="right")
        if index < len(rows) - 1:
          line_y = int(row_y + 63)
          rl.draw_line(int(x + 27), line_y, int(x + 433), line_y, COLORS.REDLINE_BORDER)

    for i, (distance, is_radar, _) in enumerate(self.leads):
      x, y = rect.x + 34, bottom - BTN_SIZE - 184 - i * 176
      panel = rl.Rectangle(x, y, 293, 160)
      rl.draw_rectangle_rounded(panel, 0.34, 10, COLORS.REDLINE_PANEL)
      rl.draw_rectangle_rounded_lines_ex(panel, 0.34, 10, 2, COLORS.REDLINE_BORDER)
      source, color = ("SCC", COLORS.REDLINE_SCC) if is_radar else (tr("Vision"), COLORS.REDLINE_VISION)
      self._hud_text(source, x + 25, y + 28, 32, color)
      self._hud_text(tr("Lead Distance"), x + 270, y + 31, 28, COLORS.REDLINE_MUTED, align="right")
      self._hud_text(f"{distance:.1f} m", x + 25, y + 73, 58)

    if self.mads_active:
      x, y = rect.x + rect.width - 274, rect.y + 27
      rl.draw_rectangle_rounded(rl.Rectangle(x, y, 240, 88), 0.55, 10, COLORS.MADS_RED)
      self._hud_text("MADS", x + 120, y + 17, 49, align="center")

  def _draw_redline_status(self, rect: rl.Rectangle):
    radius = BTN_SIZE // 2
    dm_offset = UI_BORDER_SIZE + radius
    y = rect.y + rect.height - dm_offset
    # Driver monitoring is mirrored on right hand drive cars.
    right_hand_drive = ui_state.sm["driverMonitoringState"].isRHD
    x = rect.x + (rect.width - dm_offset if right_hand_drive else dm_offset)
    step = -(BTN_SIZE + 32) if right_hand_drive else BTN_SIZE + 32
    if self.brake_active:
      center = rl.Vector2(x + step, y)
      rl.draw_circle_v(center, radius, COLORS.REDLINE_PANEL)
      icon_pos = rl.Vector2(center.x - self._brake_icon.width / 2, y - self._brake_icon.height / 2)
      rl.draw_texture_v(self._brake_icon, icon_pos, COLORS.WHITE)
    if self.hold_active:
      center = rl.Vector2(x + 2 * step, y)
      rl.draw_circle_v(center, radius, COLORS.REDLINE_PANEL)
      rl.draw_ring(center, IMG_SIZE / 2 - 10, IMG_SIZE / 2 - 6, 0, 360, 48, COLORS.HOLD_GREEN)
      self._hud_text("AUTO", center.x, y - 42, 35, COLORS.HOLD_GREEN, align="center")
      self._hud_text("HOLD", center.x, y - 6, 35, COLORS.HOLD_GREEN, align="center")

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
    max_text_width = measure_text_cached(self._font_semi_bold, max_text, FONT_SIZES.max_speed).x
    rl.draw_text_ex(
      self._font_semi_bold,
      max_text,
      rl.Vector2(x + (set_speed_width - max_text_width) / 2, y + 27),
      FONT_SIZES.max_speed,
      0,
      max_color,
    )

    set_speed_text = CRUISE_DISABLED_CHAR if not self.is_cruise_set else str(round(self.set_speed))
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
    speed_pos = rl.Vector2(rect.x + rect.width / 2 - speed_text_size.x / 2, UI_CONFIG.current_speed_center_y - speed_text_size.y / 2)
    rl.draw_text_ex(self._font_bold, speed_text, speed_pos, FONT_SIZES.current_speed, 0, COLORS.WHITE)

    unit_text = tr("km/h") if ui_state.is_metric else tr("mph")
    unit_text_size = measure_text_cached(self._font_medium, unit_text, FONT_SIZES.speed_unit)
    unit_pos = rl.Vector2(rect.x + rect.width / 2 - unit_text_size.x / 2, 290 - unit_text_size.y / 2)
    rl.draw_text_ex(self._font_medium, unit_text, unit_pos, FONT_SIZES.speed_unit, 0, COLORS.WHITE_TRANSLUCENT)
