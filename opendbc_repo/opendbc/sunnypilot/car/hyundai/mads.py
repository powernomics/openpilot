"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""

from opendbc.car import structs
from opendbc.sunnypilot.car.hyundai.values import HyundaiFlagsSP

ButtonType = structs.CarState.ButtonEvent.Type


class MadsCarState:
  def __init__(self, CP_SP):
    self.CP_SP = CP_SP
    self.main_cruise_enabled: bool = False

  @staticmethod
  def get_parser(CP, CP_SP, pt_messages) -> None:
    pass

  def get_main_cruise(self, ret: structs.CarState) -> bool:
    if self.CP_SP.flags & HyundaiFlagsSP.LONGITUDINAL_MAIN_CRUISE_TOGGLEABLE:
      if any(be.type == ButtonType.mainCruise and be.pressed for be in ret.buttonEvents):
        self.main_cruise_enabled = not self.main_cruise_enabled
    else:
      self.main_cruise_enabled = True

    return self.main_cruise_enabled if ret.cruiseState.available else False
