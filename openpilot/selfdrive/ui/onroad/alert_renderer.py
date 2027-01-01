import time
import raylib_nb as rl
from dataclasses import dataclass, replace
from openpilot.cereal import messaging, log
from opendbc.car.structs import car
from openpilot.selfdrive.ui.lib.localization import onroad_alert_text
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.common.hardware import COMMA_HARDWARE
from openpilot.system.ui.lib.application import gui_app, FontWeight, TextAlignment, TextAlignmentVertical
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.lib.text_measure import centered_text_y, fit_text
from openpilot.system.ui.widgets import Widget
from openpilot.system.ui.widgets.label import Label

AlertSize = log.SelfdriveState.AlertSize
AlertStatus = log.SelfdriveState.AlertStatus

ALERT_MARGIN = 40
ALERT_PADDING = 60
ALERT_HEIGHT = 191
ALERT_LINE_SPACING = 24
ALERT_INK_HEIGHT_RATIO = 0.60
ALERT_BORDER_RADIUS = 30
ALERT_BACKGROUND_ALPHA = round(255 * 0.85)

ALERT_FONT_SMALL = 66
ALERT_FONT_MEDIUM = 74
ALERT_FONT_BIG = 88

SELFDRIVE_STATE_TIMEOUT = 5  # Seconds
SELFDRIVE_UNRESPONSIVE_TIMEOUT = 10  # Seconds

HIDDEN_LANE_MESSAGES = {
  "차선변경 · 30km/h 이상에서 가능",
  "차선변경 불가 · 조향보조 꺼짐",
  "차선변경 · 방향지시등 다시 켜세요",
  "추가 변경 시 방향지시등 다시 켜세요",
}

# Constants
ALERT_COLORS = {
  AlertStatus.normal: rl.Color(0x15, 0x15, 0x15, 0xF1),      # #151515 with alpha 0xF1
  AlertStatus.userPrompt: rl.Color(0xDA, 0x6F, 0x25, 0xF1),  # #DA6F25 with alpha 0xF1
  AlertStatus.critical: rl.Color(0xC9, 0x22, 0x31, 0xF1),    # #C92231 with alpha 0xF1
}


@dataclass
class Alert:
  text1: str = ""
  text2: str = ""
  size: int = 0
  status: int = 0
  visual_alert: int = car.CarControl.HUDControl.VisualAlert.none
  alert_type: str = ""


def get_alert(sm: messaging.SubMaster) -> Alert | None:
  """Generate the current alert based on selfdrive state."""
  ss = sm['selfdriveState']

  # Check if selfdriveState messages have stopped arriving
  if not sm.updated['selfdriveState']:
    time_since_onroad = time.monotonic() - ui_state.started_time

    # 1. Never received selfdriveState since going onroad
    waiting_for_startup = not ui_state.received_since_started('selfdriveState')
    if waiting_for_startup and time_since_onroad > 10:
      return Alert(tr("openpilot Unavailable"), tr("Waiting to start"), AlertSize.mid, AlertStatus.normal)

    # 2. Lost communication with selfdriveState after receiving it
    if COMMA_HARDWARE and not waiting_for_startup:
      ss_missing = time.monotonic() - sm.recv_time['selfdriveState']
      if ss_missing > SELFDRIVE_STATE_TIMEOUT:
        if ss.enabled and (ss_missing - SELFDRIVE_STATE_TIMEOUT) < SELFDRIVE_UNRESPONSIVE_TIMEOUT:
          return Alert(tr("TAKE CONTROL IMMEDIATELY"), tr("System Unresponsive"), AlertSize.full, AlertStatus.critical)
        return Alert(tr("System Unresponsive"), tr("Reboot Device"), AlertSize.mid, AlertStatus.normal)

  # No alert if size is none
  if ss.alertSize == 0:
    return None

  # Don't get old alert
  if not ui_state.received_since_started('selfdriveState'):
    return None

  # Return current alert
  return Alert(text1=onroad_alert_text(ss.alertText1), text2=onroad_alert_text(ss.alertText2),
               size=ss.alertSize.raw, status=ss.alertStatus.raw, visual_alert=ss.alertHudVisual, alert_type=ss.alertType)


def lane_change_alert(sm, alert: Alert | None) -> Alert | None:
  if not (sm.valid["modelV2"] and sm.alive["modelV2"] and ui_state.received_since_started("modelV2")):
    return alert
  text = sm["modelV2"].meta.stingerLaneStatus
  if not text or text in HIDDEN_LANE_MESSAGES:
    return alert
  if not (sm.valid["carState"] and sm.alive["carState"] and sm["carState"].canValid):
    return alert
  if alert is None:
    return Alert(text1=text, size=AlertSize.small, status=AlertStatus.normal)
  if alert.size == AlertSize.small and alert.status != AlertStatus.critical:
    if ((alert.alert_type == "laneChangeBlocked/warning" and text.endswith("후측방 차량 감지")) or
        (alert.alert_type == "laneChange/warning" and text.endswith("차선변경 중"))):
      return replace(alert, text1=text)
  return alert


def banner_top(rect: rl.Rectangle) -> float:
  return rect.y + rect.height - ALERT_MARGIN - ALERT_HEIGHT


def draw_alert_banner(rect: rl.Rectangle, alert: Alert) -> None:
  box = rl.Rectangle(rect.x + ALERT_MARGIN, banner_top(rect), rect.width - 2 * ALERT_MARGIN, ALERT_HEIGHT)
  color = ALERT_COLORS.get(alert.status, ALERT_COLORS[AlertStatus.normal])
  rl.draw_rectangle_rounded(box, 2 * ALERT_BORDER_RADIUS / box.height, 10, rl.Color(color.r, color.g, color.b, ALERT_BACKGROUND_ALPHA))

  # Each field has one row, including translations that contain a manual line break.
  font = gui_app.font(FontWeight.ALERT)
  lines = [(alert.text1, ALERT_FONT_MEDIUM if alert.size == AlertSize.small else ALERT_FONT_BIG)]
  if alert.size == AlertSize.mid:
    lines.append((alert.text2, ALERT_FONT_SMALL))
  rows = []
  for text, size in lines:
    if text:
      text = text.replace("\n", " ")
      size, bounds = fit_text(font, text, size, box.width - 2 * ALERT_PADDING)
      rows.append((text, size, bounds, bounds.y * ALERT_INK_HEIGHT_RATIO))

  height = sum(row[3] for row in rows) + ALERT_LINE_SPACING * (len(rows) - 1)
  top = box.y + (box.height - height) / 2
  for text, size, bounds, line_height in rows:
    x = box.x + (box.width - bounds.x) / 2
    y = centered_text_y(text, top + line_height / 2, bounds.y)
    rl.draw_text_ex(font, text, rl.Vector2(x, y), size, 0, rl.WHITE)
    top += line_height + ALERT_LINE_SPACING


class AlertRenderer(Widget):
  def __init__(self):
    super().__init__()
    self._alert: Alert | None = None
    self.set_visible(lambda: self._alert is not None)

    # font size is set dynamically
    self._full_text1_label = Label("", font_size=0, font_weight=FontWeight.ALERT, text_alignment=TextAlignment.CENTER,
                                   text_alignment_vertical=TextAlignmentVertical.TOP)
    self._full_text2_label = Label("", font_size=ALERT_FONT_BIG, font_weight=FontWeight.ALERT, text_alignment=TextAlignment.CENTER,
                                   text_alignment_vertical=TextAlignmentVertical.TOP)

  def _update_state(self):
    self._alert = lane_change_alert(ui_state.sm, get_alert(ui_state.sm))

  def _render(self, rect: rl.Rectangle):
    alert = self._alert
    assert alert is not None
    if alert.size != AlertSize.full:
      draw_alert_banner(rect, alert)
      return

    rl.draw_rectangle_rec(rect, ALERT_COLORS.get(alert.status, ALERT_COLORS[AlertStatus.normal]))
    rect = rl.Rectangle(rect.x + ALERT_PADDING, rect.y + ALERT_PADDING, rect.width - 2 * ALERT_PADDING, rect.height - 2 * ALERT_PADDING)
    is_long = len(alert.text1) > 15
    font_size1 = 132 if is_long else 177

    top_offset = 200 if is_long or '\n' in alert.text1 else 270
    title_rect = rl.Rectangle(rect.x, rect.y + top_offset, rect.width, 600)
    self._full_text1_label.set_font_size(font_size1)
    self._full_text1_label.set_text(alert.text1)
    self._full_text1_label.render(title_rect)

    bottom_offset = 361 if is_long else 420
    subtitle_rect = rl.Rectangle(rect.x, rect.y + rect.height - bottom_offset, rect.width, 300)
    self._full_text2_label.set_text(alert.text2)
    self._full_text2_label.render(subtitle_rect)
