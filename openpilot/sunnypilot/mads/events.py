"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""

from openpilot.cereal import custom, log
from opendbc.car.structs import car
from openpilot.selfdrive.selfdrived.events import (Alert, AlertCallbackType, EngagementAlert, ET, Events, ImmediateDisableAlert,
                                                  NoEntryAlert, Priority, wrong_car_mode_alert)
from openpilot.system.ui.lib.multilang import tr_noop

AlertSize = log.SelfdriveState.AlertSize
AlertStatus = log.SelfdriveState.AlertStatus
VisualAlert = car.CarControl.HUDControl.VisualAlert
AudibleAlert = log.SelfdriveState.AudibleAlert
EventNameSP = custom.OnroadEventSP.EventName
EVENT_NAME_SP = {v: k for k, v in EventNameSP.schema.enumerants.items()}


class EventsSP(Events):
  def __init__(self):
    super().__init__(mapping=EVENTS_SP, names=EVENT_NAME_SP, message=custom.OnroadEventSP.Event)


EVENTS_SP: dict[int, dict[str, Alert | AlertCallbackType]] = {
  EventNameSP.lkasEnable: {
    ET.ENABLE: EngagementAlert(AudibleAlert.engage),
  },
  EventNameSP.lkasDisable: {
    ET.USER_DISABLE: EngagementAlert(AudibleAlert.disengage),
  },
  EventNameSP.manualSteeringRequired: {
    ET.USER_DISABLE: Alert(
      tr_noop("Automatic Lane Centering is OFF"),
      tr_noop("Manual Steering Required"),
      AlertStatus.normal, AlertSize.mid,
      Priority.LOW, VisualAlert.none, AudibleAlert.disengage, 1.),
  },
  EventNameSP.manualLongitudinalRequired: {
    ET.WARNING: Alert(
      tr_noop("Smart/Adaptive Cruise Control: OFF"),
      tr_noop("Manual Speed Control Required"),
      AlertStatus.normal, AlertSize.mid,
      Priority.LOW, VisualAlert.none, AudibleAlert.none, 1.),
  },
  EventNameSP.silentLkasEnable: {
    ET.ENABLE: EngagementAlert(AudibleAlert.none),
  },
  EventNameSP.silentLkasDisable: {
    ET.USER_DISABLE: EngagementAlert(AudibleAlert.none),
  },
  EventNameSP.silentBrakeHold: {
    ET.WARNING: EngagementAlert(AudibleAlert.none),
    ET.NO_ENTRY: NoEntryAlert(tr_noop("Brake Hold Active")),
  },
  EventNameSP.silentWrongGear: {
    ET.WARNING: Alert(
      "",
      "",
      AlertStatus.normal, AlertSize.none,
      Priority.LOWEST, VisualAlert.none, AudibleAlert.none, 0.),
    ET.NO_ENTRY: Alert(
      tr_noop("Gear not D"),
      tr_noop("openpilot Unavailable"),
      AlertStatus.normal, AlertSize.mid,
      Priority.LOW, VisualAlert.none, AudibleAlert.none, 0.),
  },
  EventNameSP.silentReverseGear: {
    ET.PERMANENT: Alert(
      tr_noop("Reverse\nGear"),
      "",
      AlertStatus.normal, AlertSize.full,
      Priority.LOWEST, VisualAlert.none, AudibleAlert.none, .2, creation_delay=0.5),
    ET.NO_ENTRY: NoEntryAlert(tr_noop("Reverse Gear")),
  },
  EventNameSP.silentDoorOpen: {
    ET.WARNING: Alert(
      "",
      "",
      AlertStatus.normal, AlertSize.none,
      Priority.LOWEST, VisualAlert.none, AudibleAlert.none, 0.),
    ET.NO_ENTRY: NoEntryAlert(tr_noop("Door Open")),
  },
  EventNameSP.silentSeatbeltNotLatched: {
    ET.WARNING: Alert(
      "",
      "",
      AlertStatus.normal, AlertSize.none,
      Priority.LOWEST, VisualAlert.none, AudibleAlert.none, 0.),
    ET.NO_ENTRY: NoEntryAlert(tr_noop("Seatbelt Unlatched")),
  },
  EventNameSP.silentParkBrake: {
    ET.WARNING: Alert(
      "",
      "",
      AlertStatus.normal, AlertSize.none,
      Priority.LOWEST, VisualAlert.none, AudibleAlert.none, 0.),
    ET.NO_ENTRY: NoEntryAlert(tr_noop("Parking Brake Engaged")),
  },
  EventNameSP.controlsMismatchLateral: {
    ET.IMMEDIATE_DISABLE: ImmediateDisableAlert(tr_noop("Controls Mismatch: Lateral")),
    ET.NO_ENTRY: NoEntryAlert(tr_noop("Controls Mismatch: Lateral")),
  },
  EventNameSP.wrongCarModeAlertOnly: {
    ET.WARNING: wrong_car_mode_alert,
  },
  EventNameSP.pedalPressedAlertOnly: {
    ET.WARNING: NoEntryAlert(tr_noop("Pedal Pressed"))
  },
}
