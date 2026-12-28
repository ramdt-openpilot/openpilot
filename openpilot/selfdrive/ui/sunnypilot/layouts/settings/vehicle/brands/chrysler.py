"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from openpilot.selfdrive.ui.sunnypilot.layouts.settings.vehicle.brands.base import BrandSettings
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.sunnypilot.selfdrive.car.ram_uturn_fix import fix_available, read_enabled, write_enabled
from openpilot.system.ui.lib.multilang import tr, tr_noop
from openpilot.system.ui.sunnypilot.widgets.list_view import toggle_item_sp

UTURN_FIX_DESCRIPTION = tr_noop("Ram 1500 (alpha): prevents \"Steering Assist Temporarily Unavailable\" after a slow turn at full lock, such as a " +
                                "tight U-turn. When you push hard against full lock at low speed, openpilot stops steering, and it stays off until " +
                                "about 33 mph. The screen tells you whenever steering is waiting for that speed. Off by default. Change while " +
                                "parked; applies at the next drive.")


class ChryslerSettings(BrandSettings):
  def __init__(self):
    super().__init__()

    self.uturn_fix = toggle_item_sp(
      lambda: tr("U-Turn Steering Unavailable Fix (Ram 1500)"),
      description=lambda: tr(UTURN_FIX_DESCRIPTION),
      initial_state=read_enabled(),
      callback=write_enabled,
      enabled=lambda: ui_state.is_offroad(),
    )
    self.items = [self.uturn_fix]

  def update_settings(self):
    self.uturn_fix.set_visible(ui_state.CP is None or fix_available(ui_state.CP))
