from dataclasses import replace

from openpilot.cereal import log
from openpilot.common.params import Params, UnknownKeyName
from openpilot.selfdrive.car.stinger_lane_settings import LANE_DELAYS_MS, read_lane_settings, write_lane_settings
from openpilot.selfdrive.car.stinger_scc import DecelSetting, has_modified_wiring, save_wiring
from openpilot.system.ui.lib.application import gui_app
from openpilot.system.ui.widgets import Widget
from openpilot.system.ui.widgets.confirm_dialog import ConfirmDialog
from openpilot.system.ui.widgets.list_view import ListItem, multiple_button_item, text_item, toggle_item
from openpilot.system.ui.widgets.scroller_tici import Scroller
from openpilot.system.ui.lib.multilang import tr, tr_noop
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.selfdrive.ui.layouts.settings.initial_cruise_speed import InitialCruiseSpeedControl

PERSONALITY_TO_INT = log.LongitudinalPersonality.schema.enumerants

# Description constants
DESCRIPTIONS = {
  "OpenpilotEnabledToggle": tr_noop(
    "Use the openpilot system for adaptive cruise control and lane keep driver assistance. " +
    "Your attention is required at all times to use this feature."
  ),
  "DisengageOnAccelerator": tr_noop("When enabled, pressing the accelerator pedal will disengage openpilot."),
  "LongitudinalPersonality": tr_noop(
    "Standard is recommended. Aggressive follows closer, with firmer gas and braking. " +
    "Relaxed follows at the same distance as Standard, with gentler acceleration. " +
    "On supported cars, you can cycle through these personalities with your steering wheel distance button."
  ),
  "IsLdwEnabled": tr_noop(
    "Receive alerts to steer back into the lane when your vehicle drifts over a detected lane line " +
    "without a turn signal activated while driving over 31 mph (50 km/h)."
  ),
  "AlwaysOnDM": tr_noop("Enable driver monitoring even when openpilot is not engaged."),
  'RecordFront': tr_noop("Upload data from the cabin camera and help improve the driver monitoring algorithm."),
  "IsMetric": tr_noop("Display speed in km/h instead of mph."),
  "RecordAudio": tr_noop("Record and store microphone audio while driving. The audio will be included in the dashcam video in comma connect."),
}


class TogglesLayout(Widget):
  def __init__(self):
    super().__init__()
    self._params = Params()
    self._rainbow_path_toggle = toggle_item(
      lambda: tr("Rainbow Driving Path"),
      lambda: tr("Animate rainbow colors along the driving path."),
      initial_state=ui_state.rainbow_path_enabled, callback=self._set_rainbow_path,
      icon="rainbow_path.png",
    )

    # param, title, desc, icon, needs_restart
    self._toggle_defs = {
      "OpenpilotEnabledToggle": (
        lambda: tr("Enable openpilot"),
        DESCRIPTIONS["OpenpilotEnabledToggle"],
        "chffr_wheel.png",
        True,
      ),
      "Mads": (
        "MADS",
        tr_noop("Stinger steering assist in CRUISE or LIMIT. Requires matching Panda firmware. Changes apply next drive."),
        "chffr_wheel.png",
        False,
      ),
      "DisengageOnAccelerator": (
        lambda: tr("Disengage on Accelerator Pedal"),
        DESCRIPTIONS["DisengageOnAccelerator"],
        "disengage_on_accelerator.png",
        False,
      ),
      "IsLdwEnabled": (
        lambda: tr("Enable Lane Departure Warnings"),
        DESCRIPTIONS["IsLdwEnabled"],
        "warning.png",
        False,
      ),
      "AlwaysOnDM": (
        lambda: tr("Always-On Driver Monitoring"),
        DESCRIPTIONS["AlwaysOnDM"],
        "monitoring.png",
        False,
      ),
      "RecordFront": (
        lambda: tr("Record and Upload Cabin Camera"),
        DESCRIPTIONS["RecordFront"],
        "monitoring.png",
        True,
      ),
      "RecordAudio": (
        lambda: tr("Record and Upload Microphone Audio"),
        DESCRIPTIONS["RecordAudio"],
        "microphone.png",
        True,
      ),
      "IsMetric": (
        lambda: tr("Use Metric System"),
        DESCRIPTIONS["IsMetric"],
        "metric.png",
        False,
      ),
    }

    self._long_personality_setting = multiple_button_item(
      lambda: tr("Driving Personality"),
      lambda: tr(DESCRIPTIONS["LongitudinalPersonality"]),
      buttons=[lambda: tr("Aggressive"), lambda: tr("Standard"), lambda: tr("Relaxed")],
      button_width=255,
      callback=self._set_longitudinal_personality,
      selected_index=self._params.get("LongitudinalPersonality", return_default=True),
      icon="speed_limit.png"
    )

    self._stinger_wiring = multiple_button_item(
      lambda: tr("Stinger SCC wiring"),
      lambda: tr("2018–20 Stinger. Changes apply next drive. Factory wiring reads stock SCC on CAN0. Modified wiring reads SCC only on CAN2. " +
                 "With openpilot longitudinal control, both read the gap on CAN2."),
      buttons=[lambda: tr("Factory"), lambda: tr("Modified")],
      selected_index=int(has_modified_wiring(self._params)),
      callback=self._set_stinger_wiring,
      icon="speed_limit.png",
    )

    self._lane = read_lane_settings(self._params)
    self._alc = toggle_item(
      "스팅어 자동 차선변경",
      "조향 보조 중 30km/h 이상에서 방향지시등을 켜면 한 차로 변경을 요청합니다. 다음 주행부터 적용됩니다. "
      "실선과 빠르게 접근하는 후방 차량을 구분하지 못합니다. 거울과 사각지대를 직접 확인하세요.",
      initial_state=self._lane.auto_lane_change, callback=lambda on: self._save_lane(auto_lane_change=on), icon="road.png",
    )
    self._alc_delay = multiple_button_item(
      "차선변경 대기시간", "방향지시등을 켠 뒤 자동 차선변경을 요청할 때까지의 시간입니다. 다음 주행부터 적용됩니다.",
      buttons=[f"{ms / 1000:g}초" for ms in LANE_DELAYS_MS], button_width=175,
      selected_index=LANE_DELAYS_MS.index(self._lane.lane_delay_ms),
      callback=lambda index: self._save_lane(lane_delay_ms=LANE_DELAYS_MS[index]), icon="road.png",
    )
    self._alc_edge = toggle_item(
      "도로 가장자리 감지", "변경 방향의 도로 가장자리가 감지되면 자동 시작을 보류합니다. 다음 주행부터 적용됩니다.",
      initial_state=self._lane.lane_road_edge, callback=lambda on: self._save_lane(lane_road_edge=on), icon="road.png",
    )
    self._alc_left_yellow = toggle_item(
      "차선변경 시 좌측 황색선 인식",
      "좌측 방향지시등을 켰을 때 황색선을 감지하면 방향지시등을 끌 때까지 좌측 자동 차선변경을 차단합니다. 다음 주행부터 적용됩니다.",
      initial_state=self._lane.lane_left_yellow, callback=lambda on: self._save_lane(lane_left_yellow=on), icon="road.png",
    )
    for item in (self._alc_delay, self._alc_edge, self._alc_left_yellow):
      item.set_visible(lambda: self._lane.auto_lane_change)

    self._toggles: dict[str, ListItem] = {}
    self._initial_cruise_speed = ListItem(
      title=lambda: tr("Initial Max Speed"),
      description=lambda: tr("Max speed when engaging openpilot. If you are already driving faster, your current speed is used. " +
                             "Resume restores the previous max speed. Changes apply the next time you engage."),
      action_item=InitialCruiseSpeedControl(),
      icon="speed_limit.png",
    )
    self._initial_cruise_speed.set_visible(lambda: ui_state.CP is not None and ui_state.has_longitudinal_control and not ui_state.CP.pcmCruise)
    self._locked_toggles = set()
    for param, (title, desc, icon, needs_restart) in self._toggle_defs.items():
      toggle = toggle_item(
        title,
        desc,
        self._params.get_bool(param),
        callback=lambda state, p=param: self._toggle_callback(state, p),
        icon=icon,
      )

      try:
        locked = self._params.get_bool(param + "Lock")
      except UnknownKeyName:
        locked = False
      toggle.action_item.set_enabled(not locked)

      # Make description callable for live translation
      additional_desc = ""
      if needs_restart and not locked:
        additional_desc = tr("Changing this setting will restart openpilot if the car is powered on.")
      toggle.set_description(lambda og_desc=toggle.description, add_desc=additional_desc: tr(og_desc) + (" " + tr(add_desc) if add_desc else ""))

      # track for engaged state updates
      if locked:
        self._locked_toggles.add(param)

      self._toggles[param] = toggle

      # insert longitudinal personality after NDOG toggle
      if param == "DisengageOnAccelerator":
        self._toggles["LongitudinalPersonality"] = self._long_personality_setting
        self._toggles["InitialCruiseSpeedKph"] = self._initial_cruise_speed
        self._toggles["StingerWiring"] = self._stinger_wiring
        self._toggles["StingerAutoLaneChange"] = self._alc
        self._toggles["StingerLaneDelay"] = self._alc_delay
        self._toggles["StingerRoadEdge"] = self._alc_edge
        self._toggles["StingerLeftYellow"] = self._alc_left_yellow
        self._toggles["RainbowPath"] = self._rainbow_path_toggle

    self._scroller = Scroller(list(self._toggles.values()), line_separator=True, spacing=0)

    ui_state.add_engaged_transition_callback(self._update_toggles)

  def _update_state(self):
    if ui_state.sm.updated["selfdriveState"]:
      personality = PERSONALITY_TO_INT[ui_state.sm["selfdriveState"].personality]
      if personality != ui_state.personality and ui_state.started:
        self._long_personality_setting.action_item.set_selected_button(personality)
      ui_state.personality = personality

  def show_event(self):
    super().show_event()
    self._scroller.show_event()
    self._update_toggles()

  def _update_toggles(self):
    ui_state.update_params()
    self._rainbow_path_toggle.action_item.set_state(ui_state.rainbow_path_enabled)
    self._initial_cruise_speed.action_item.refresh()

    if ui_state.CP is not None:
      self._long_personality_setting.action_item.set_enabled(ui_state.has_longitudinal_control)

    # TODO: make a param control list item so we don't need to manage internal state as much here
    # refresh toggles from params to mirror external changes
    for param in self._toggle_defs:
      self._toggles[param].action_item.set_state(self._params.get_bool(param))

    # these toggles need restart, block while engaged
    for toggle_def in self._toggle_defs:
      if self._toggle_defs[toggle_def][3] and toggle_def not in self._locked_toggles:
        self._toggles[toggle_def].action_item.set_enabled(not ui_state.engaged)

  def _render(self, rect):
    self._scroller.render(rect)

  def _toggle_callback(self, state: bool, param: str):
    self._params.put_bool(param, state, block=True)
    if param == "IsMetric":
      self._update_toggles()

    if self._toggle_defs[param][3]:
      self._params.put_bool("OnroadCycleRequested", True, block=True)

  def _set_longitudinal_personality(self, button_index: int):
    self._params.put("LongitudinalPersonality", button_index, block=True)

  def _save_lane(self, **changes):
    updated = replace(self._lane, **changes)
    try:
      write_lane_settings(self._params, updated)
      self._lane = updated
    except OSError:
      self._alc.action_item.set_state(self._lane.auto_lane_change)
      self._alc_delay.action_item.set_selected_button(LANE_DELAYS_MS.index(self._lane.lane_delay_ms))
      self._alc_edge.action_item.set_state(self._lane.lane_road_edge)
      self._alc_left_yellow.action_item.set_state(self._lane.lane_left_yellow)
      gui_app.push_widget(ConfirmDialog("차선변경 설정을 저장하지 못했습니다.", tr("OK"), cancel_text=""))

  def _set_rainbow_path(self, enabled: bool) -> None:
    try:
      ui_state.set_rainbow_path_enabled(enabled)
    except OSError:
      self._rainbow_path_toggle.action_item.set_state(ui_state.rainbow_path_enabled)
      gui_app.push_widget(ConfirmDialog(tr("Could not save the rainbow path setting."), tr("OK"), cancel_text=""))

  def _set_stinger_wiring(self, button_index: int):
    try:
      save_wiring(self._params, modified=button_index == 1)
    except OSError:
      self._stinger_wiring.action_item.set_selected_button(int(has_modified_wiring(self._params)))
      gui_app.push_widget(ConfirmDialog(tr("Could not save the Stinger wiring setting."), tr("OK"), cancel_text=""))


class HkgLayout(Widget):
  def __init__(self):
    super().__init__()
    self._params = Params()
    options = {
      DecelSetting.SPEED_BUMP: (
        tr_noop("Speed Bump Slowdown"),
        tr_noop("Experimental. Assuming 100 m from AVN code 8, modified longitudinal control gradually slows toward 25 km/h. "
                "Either pedal cancels slowdown for this warning. Code and distance are unverified. Late warnings may leave too little distance."),
        "road.png",
      ),
      DecelSetting.SCHOOL_ZONE: (
        tr_noop("School Zone Slowdown"),
        tr_noop("Experimental. Assuming 150 m from AVN code 2, modified longitudinal control slows toward 30 km/h. "
                "Either pedal cancels slowdown for this warning. Code and distance are unverified. Late warnings may leave too little distance."),
        "warning.png",
      ),
      DecelSetting.CAMERA: (
        tr_noop("Highway Safety"),
        tr_noop("When both the stock SCC camera warning and navigation speed limit are available, cap the target speed at the limit. "
                "Resume the set speed when the warning ends."),
        "speed_limit.png",
      ),
    }
    self._toggles = {setting: self._decel_toggle(setting, *option) for setting, option in options.items()}
    header = text_item(lambda: tr("Hyundai/Kia"), lambda: tr("Applies on next engagement"))
    self._scroller = Scroller([header, *self._toggles.values()], line_separator=True, spacing=0)

  def show_event(self):
    super().show_event()
    self._scroller.show_event()
    for setting, item in self._toggles.items():
      item.action_item.set_state(setting.enabled(self._params))

  def _render(self, rect):
    self._scroller.render(rect)

  def _decel_toggle(self, setting: DecelSetting, title: str, description: str, icon: str) -> ListItem:
    def save(enabled: bool) -> None:
      try:
        setting.save(self._params, enabled)
      except OSError:
        item.action_item.set_state(setting.enabled(self._params))
        gui_app.push_widget(ConfirmDialog(tr("Could not save {setting}.").format(setting=tr(title)), tr("OK"), cancel_text=""))

    item = toggle_item(lambda: tr(title), lambda: tr(description), initial_state=setting.enabled(self._params), callback=save, icon=icon)
    return item
