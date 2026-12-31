"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

The Ram 1500 and Camry settings on the comma four (Settings > driving). On the comma 3X they are under Vehicle and Cruise
(settings/vehicle/brands/chrysler.py, settings/cruise.py). Both screens read and write the same files, which the car code
reads when a drive starts, so they can only be changed while parked.
"""
from collections.abc import Callable

from openpilot.selfdrive.ui.mici.widgets.button import BigMultiToggle, BigToggle
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.sunnypilot.selfdrive.car import ram_uturn_fix, toyota_low_speed
from openpilot.sunnypilot.selfdrive.controls.lib.green_go import StopBehavior, read_settings, write_settings
from openpilot.sunnypilot.selfdrive.controls.lib.lead_follow_priority import is_ram_dt_long

STOP_OPTIONS = {StopBehavior.MODEL_DECIDES: "model", StopBehavior.WAIT_FOR_DRIVER: "wait for me"}


def _for_car(check: Callable) -> Callable[[], bool]:
  # the car is unknown until the first start; then only the settings that fit it are shown
  return lambda: ui_state.CP is not None and bool(check(ui_state.CP))


class CarSettingsMici:
  def __init__(self):
    self.uturn_fix = BigToggle("u-turn steering fix", initial_state=ram_uturn_fix.read_enabled(), toggle_callback=ram_uturn_fix.write_enabled,
                               description="Ram 1500 (alpha): prevents \"Steering Assist Temporarily Unavailable\" after a slow turn at full lock.\n" +
                                           "Steering then stays off until about 33 mph, and the screen tells you.\n" +
                                           "Change while parked; applies at the next drive.")
    self.uturn_fix.set_visible(_for_car(ram_uturn_fix.fix_available))

    self.stop_behavior = BigMultiToggle("stop, no car ahead", list(STOP_OPTIONS.values()), select_callback=self._save_stop_behavior,
                                        description="What the truck does after a full stop with no car ahead.\n" +
                                                    "Model: the driving model decides when to go.\n" +
                                                    "Wait for me: holds until you press the gas or Resume.\n" +
                                                    "Change while parked; applies at the next drive.")
    self.stop_behavior.set_visible(_for_car(is_ram_dt_long))

    self.low_speed = BigToggle("stalk below 28 mph", initial_state=toyota_low_speed.read_enabled(), toggle_callback=toyota_low_speed.write_enabled,
                               description="With the car's cruise at 28 mph, push the stalk down to go lower, to 5 mph.\n" +
                                           "Push up to go back to the car's set speed.\n" +
                                           "Change while parked; applies at the next drive.")
    self.low_speed.set_visible(_for_car(toyota_low_speed.cap_available))

    self.items = [self.uturn_fix, self.stop_behavior, self.low_speed]
    for item in self.items:
      item.set_enabled(lambda: ui_state.is_offroad())
    self.refresh()

  def refresh(self):
    self.uturn_fix.set_checked(ram_uturn_fix.read_enabled())
    self.stop_behavior.set_value(STOP_OPTIONS.get(read_settings()[0], STOP_OPTIONS[StopBehavior.MODEL_DECIDES]))
    self.low_speed.set_checked(toyota_low_speed.read_enabled())

  @staticmethod
  def _save_stop_behavior(option: str):
    behavior = next(b for b, name in STOP_OPTIONS.items() if name == option)
    write_settings(behavior, read_settings()[1])
