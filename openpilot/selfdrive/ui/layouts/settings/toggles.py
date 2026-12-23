from dataclasses import replace

from openpilot.cereal import log
from openpilot.common.params import Params, UnknownKeyName
from openpilot.system.ui.lib.application import gui_app
from openpilot.system.ui.widgets import DialogResult, Widget
from openpilot.system.ui.widgets.confirm_dialog import ConfirmDialog
from openpilot.system.ui.widgets.list_view import ButtonAction, ListItem, button_item, multiple_button_item, toggle_item
from openpilot.system.ui.widgets.option_dialog import MultiOptionDialog
from openpilot.system.ui.widgets.scroller_tici import Scroller
from openpilot.system.ui.lib.multilang import tr, tr_noop
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.selfdrive.ui.layouts.settings.initial_cruise_speed import InitialCruiseSpeedControl
from openpilot.selfdrive.car.scc_following import (STINGER_CAN2_PROFILE, STINGER_STOCK_PROFILE, SccFollowingSettings,
                                                read_scc_settings, uses_scc_following, write_scc_settings)

PERSONALITY_TO_INT = log.LongitudinalPersonality.schema.enumerants
MADS_TOGGLES = ("Mads", "MadsMainCruiseAllowed")
SCC_VEHICLE_LABELS = {
  "auto": tr_noop("Auto detect"),
  STINGER_STOCK_PROFILE: tr_noop("Kia Stinger 2018–20 (factory wiring)"),
  STINGER_CAN2_PROFILE: tr_noop("Kia Stinger 2018–20 (modified wiring)"),
}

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
    self._scc_settings = read_scc_settings(self._params)
    self._scc_source = toggle_item(
      lambda: tr("Enable SCC"), self._scc_source_description,
      initial_state=self._scc_settings.use_scc, callback=self._set_scc_source,
      icon="road.png", enabled=ui_state.is_offroad,
    )
    self._scc_vehicle = ListItem(
      title=lambda: tr("Vehicle Settings"), icon="settings.png",
      description=lambda: tr("Select the profile that matches the vehicle and SCC wiring. Applies next drive."),
      action_item=ButtonAction(lambda: tr("SELECT"), enabled=ui_state.is_offroad),
      callback=self._select_scc_vehicle,
    )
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
      "DisengageOnAccelerator": (
        lambda: tr("Disengage on Accelerator Pedal"),
        DESCRIPTIONS["DisengageOnAccelerator"],
        "disengage_on_accelerator.png",
        False,
      ),
      "Mads": (
        lambda: tr("Enable MADS"),
        tr_noop("Enable Modular Assistive Driving System steering assist for the Stinger."),
        "chffr_wheel.png",
        True,
      ),
      "MadsMainCruiseAllowed": (
        lambda: tr("Enable MADS with Cruise Main"),
        tr_noop("Allow the Cruise Main switch to enable MADS."),
        "chffr_wheel.png",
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

      # Keep the cruise settings together below the accelerator toggle.
      if param == "DisengageOnAccelerator":
        self._toggles["LongitudinalPersonality"] = self._long_personality_setting
        self._toggles["InitialCruiseSpeedKph"] = self._initial_cruise_speed
        self._toggles["SccSource"] = self._scc_source
        self._toggles["SccVehicle"] = self._scc_vehicle
        self._toggles["RainbowPath"] = self._rainbow_path_toggle

    mads_menu = ListItem(title=lambda: tr("MADS Settings"), icon="chffr_wheel.png",
                         action_item=ButtonAction(lambda: tr("OPEN")), callback=lambda: self._show_mads_settings(True))
    mads_back = button_item(lambda: tr("MADS Settings"), lambda: tr("Back"),
                            callback=lambda: self._show_mads_settings(False))
    main_items = [toggle for key, toggle in self._toggles.items() if key not in MADS_TOGGLES]
    main_items.insert(1, mads_menu)
    self._scroller = Scroller(main_items, line_separator=True, spacing=0)
    self._mads_scroller = Scroller([mads_back, *(self._toggles[key] for key in MADS_TOGGLES)], line_separator=True, spacing=0)
    self._mads_settings_open = False

    ui_state.add_engaged_transition_callback(self._update_toggles)

  def _update_state(self):
    if ui_state.sm.updated["selfdriveState"]:
      personality = PERSONALITY_TO_INT[ui_state.sm["selfdriveState"].personality]
      if personality != ui_state.personality and ui_state.started:
        self._long_personality_setting.action_item.set_selected_button(personality)
      ui_state.personality = personality

  def show_event(self):
    super().show_event()
    self._show_mads_settings(False)

  def _show_mads_settings(self, show: bool):
    self._mads_settings_open = show
    (self._mads_scroller if show else self._scroller).show_event()
    self._update_toggles()

  @staticmethod
  def _can_restart_for_mads() -> bool:
    return not (ui_state.engaged or (ui_state.started and ui_state.sm["selfdriveStateSP"].mads.active))

  def _update_toggles(self):
    ui_state.update_params()
    self._scc_settings = read_scc_settings(self._params)
    self._scc_source.action_item.set_state(self._scc_settings.use_scc)
    self._rainbow_path_toggle.action_item.set_state(ui_state.rainbow_path_enabled)
    self._initial_cruise_speed.action_item.refresh()
    self._scc_vehicle.action_item.set_value(lambda: tr(SCC_VEHICLE_LABELS[self._scc_settings.vehicle]))

    if ui_state.CP is not None:
      self._long_personality_setting.action_item.set_enabled(ui_state.has_longitudinal_control)

    # TODO: make a param control list item so we don't need to manage internal state as much here
    # refresh toggles from params to mirror external changes
    for param in self._toggle_defs:
      self._toggles[param].action_item.set_state(self._params.get_bool(param))

    # these toggles need restart, block while engaged
    for toggle_def in self._toggle_defs:
      if self._toggle_defs[toggle_def][3] and toggle_def not in self._locked_toggles:
        enabled = self._can_restart_for_mads if toggle_def == "Mads" else not ui_state.engaged
        self._toggles[toggle_def].action_item.set_enabled(enabled)

  def _render(self, rect):
    (self._mads_scroller if self._mads_settings_open else self._scroller).render(rect)

  def _toggle_callback(self, state: bool, param: str):
    if param == "Mads" and not self._can_restart_for_mads():
      self._toggles[param].action_item.set_state(self._params.get_bool(param))
      return
    self._params.put_bool(param, state, block=True)
    if param == "IsMetric":
      self._update_toggles()

    if self._toggle_defs[param][3]:
      self._params.put_bool("OnroadCycleRequested", True, block=True)

  def _set_longitudinal_personality(self, button_index: int):
    self._params.put("LongitudinalPersonality", button_index, block=True)

  def _scc_source_description(self) -> str:
    if self._scc_settings.use_scc and ui_state.CP is not None and not uses_scc_following(ui_state.CP):
      return tr("Waiting for a matching Stinger profile and factory SCC signals.")
    return tr("Reads factory lead distance and following gap from CAN 0 or CAN 2. Applies next drive.")

  def _save_scc_settings(self, settings: SccFollowingSettings) -> None:
    if ui_state.is_offroad():
      try:
        write_scc_settings(self._params, settings)
        self._scc_settings = settings
      except OSError:
        gui_app.push_widget(ConfirmDialog(tr("Could not save the SCC settings."), tr("OK"), cancel_text=""))
    self._scc_source.action_item.set_state(self._scc_settings.use_scc)

  def _set_scc_source(self, enabled: bool) -> None:
    self._save_scc_settings(replace(self._scc_settings, use_scc=enabled))

  def _set_rainbow_path(self, enabled: bool) -> None:
    try:
      ui_state.set_rainbow_path_enabled(enabled)
    except OSError:
      self._rainbow_path_toggle.action_item.set_state(ui_state.rainbow_path_enabled)
      gui_app.push_widget(ConfirmDialog(tr("Could not save the rainbow path setting."), tr("OK"), cancel_text=""))

  def _select_scc_vehicle(self) -> None:
    if not ui_state.is_offroad():
      return
    choices = {tr(label): key for key, label in SCC_VEHICLE_LABELS.items()}
    current = tr(SCC_VEHICLE_LABELS[self._scc_settings.vehicle])

    def on_select(result: DialogResult) -> None:
      if result == DialogResult.CONFIRM and dialog.selection in choices:
        self._save_scc_settings(replace(self._scc_settings, vehicle=choices[dialog.selection]))

    dialog = MultiOptionDialog(tr("Vehicle Settings"), list(choices), current=current, callback=on_select)
    gui_app.push_widget(dialog)
