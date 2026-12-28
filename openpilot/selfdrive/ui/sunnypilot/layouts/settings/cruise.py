"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from enum import IntEnum

from openpilot.selfdrive.ui.sunnypilot.layouts.settings.cruise_sub_layouts.speed_limit_settings import SpeedLimitSettingsLayout
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.multilang import tr, tr_noop
from openpilot.system.ui.sunnypilot.widgets.list_view import toggle_item_sp, option_item_sp, simple_button_item_sp, multiple_button_item_sp
from openpilot.sunnypilot.selfdrive.controls.lib.green_go import StopBehavior, read_settings, write_settings
from openpilot.sunnypilot.selfdrive.controls.lib.lead_follow_priority import is_ram_dt_long
from openpilot.sunnypilot.selfdrive.car.toyota_low_speed import cap_available, read_enabled, write_enabled
from openpilot.system.ui.widgets import Widget
from openpilot.system.ui.widgets.scroller_tici import Scroller


class PanelType(IntEnum):
  CRUISE = 0
  SLA = 1


ICBM_DESC = tr_noop("When enabled, sunnypilot will attempt to manage the built-in cruise control buttons " +
                    "by emulating button presses for limited longitudinal control.")
ICMB_UNAVAILABLE = tr_noop("Intelligent Cruise Button Management is currently unavailable on this platform.")
ICMB_UNAVAILABLE_LONG_AVAILABLE = tr_noop("Disable the sunnypilot Longitudinal Control (alpha) toggle to allow Intelligent Cruise Button Management.")
ICMB_UNAVAILABLE_LONG_UNAVAILABLE = tr_noop("sunnypilot Longitudinal Control is the default longitudinal control for this platform.")

ACC_ENABLED_DESCRIPTION = tr_noop("Enable custom Short & Long press increments for cruise speed increase/decrease.")
ACC_NOLONG_DESCRIPTION = tr_noop("This feature can only be used with sunnypilot longitudinal control enabled.")
ACC_PCMCRUISE_DISABLED_DESCRIPTION = tr_noop("This feature is not supported on this platform due to vehicle limitations.")
ONROAD_ONLY_DESCRIPTION = tr_noop("Start the vehicle to check vehicle compatibility.")

# Ram 1500 long: what the truck does after a full stop with no car ahead (green_go.py). Changes apply at the next drive.
# Go When Clear is on the roadmap, hidden until its red-light margin is shown (green_go.GO_WHEN_CLEAR_AVAILABLE).
RAM_STOP_BUTTONS = [tr_noop("Model"), tr_noop("Wait for Me")]
RAM_STOP_DESCRIPTIONS = {
  StopBehavior.MODEL_DECIDES: tr_noop("Model: the driving model alone decides when to stop and go."),
  StopBehavior.WAIT_FOR_DRIVER: tr_noop("Wait for Me: after every full stop with no car ahead (stop signs and red lights alike) " +
                                        "the truck holds until you press the gas or Resume."),
}
RAM_STOP_NOTE = tr_noop("Behind a car, the car ahead decides. Change while parked; applies at the next drive.")

# Toyota without full-speed cruise (owner's Camry): the car will not set below 28 mph (toyota_low_speed.py).
TOYOTA_LOW_SPEED_DESCRIPTION = tr_noop("With the car's cruise at 28 mph, push the stalk down to go 1 mph lower per press, or hold it for 5 mph steps (down to 5); " +
                                       "press SET while under 28 to hold your current speed. The comma shows the real target. " +
                                       "Push up to go back to the car's set speed. A car ahead, curves and stops still slow the car. " +
                                       "Change while parked; applies at the next drive.")


class CruiseLayout(Widget):
  def __init__(self):
    super().__init__()
    self._current_panel = PanelType.CRUISE
    self._speed_limit_layout = SpeedLimitSettingsLayout(lambda: self._set_current_panel(PanelType.CRUISE))

    items = self._initialize_items()
    self._scroller = Scroller(items, line_separator=True, spacing=0)

  def _initialize_items(self):

    self.icbm_toggle = toggle_item_sp(
      title=tr("Intelligent Cruise Button Management (ICBM) (Alpha)"),
      description="",
      param="IntelligentCruiseButtonManagement")

    self.scc_v_toggle = toggle_item_sp(
      title=tr("Smart Cruise Control - Vision"),
      description=tr("Use vision path predictions to estimate the appropriate speed to drive through turns ahead."),
      param="SmartCruiseControlVision")

    self.scc_m_toggle = toggle_item_sp(
      title=tr("Smart Cruise Control - Map"),
      description=tr("Use map data to estimate the appropriate speed to drive through turns ahead."),
      param="SmartCruiseControlMap")

    self.custom_acc_toggle = toggle_item_sp(
      title=tr("Custom ACC Speed Increments"),
      description="",
      param="CustomAccIncrementsEnabled",
      callback=self._on_custom_acc_toggle)

    self.custom_acc_short_increment = option_item_sp(
      title=tr("Short Press Increment"),
      param="CustomAccShortPressIncrement",
      min_value=1, max_value=10, value_change_step=1,
      inline=True)

    self.custom_acc_long_increment = option_item_sp(
      title=tr("Long Press Increment"),
      param="CustomAccLongPressIncrement",
      value_map={1: 1, 2: 5, 3: 10},
      min_value=1, max_value=3, value_change_step=1,
      inline=True)

    behavior, _ = read_settings()
    self._ram_stop_initial = int(behavior) if behavior in RAM_STOP_DESCRIPTIONS else int(StopBehavior.MODEL_DECIDES)
    self.ram_stop_behavior = multiple_button_item_sp(
      title=lambda: tr("Stop With No Car Ahead"),
      description=self._ram_stop_description,
      buttons=[lambda b=b: tr(b) for b in RAM_STOP_BUTTONS],
      selected_index=self._ram_stop_initial,
      callback=lambda _: self._save_ram_stop(),
      button_width=380)

    self.toyota_low_speed = multiple_button_item_sp(
      title=lambda: tr("Below 28 mph with the Stalk"),
      description=lambda: tr(TOYOTA_LOW_SPEED_DESCRIPTION),
      buttons=[lambda: tr("Off"), lambda: tr("On")],
      selected_index=1 if read_enabled() else 0,
      callback=lambda _: write_enabled(self.toyota_low_speed.action_item.selected_button == 1),
      button_width=250)

    self.sla_settings_button = simple_button_item_sp(
      button_text=lambda: tr("Speed Limit"),
      button_width=800,
      callback=lambda: self._set_current_panel(PanelType.SLA)
    )

    items = [
      self.icbm_toggle,
      self.scc_v_toggle,
      self.scc_m_toggle,
      self.custom_acc_toggle,
      self.custom_acc_short_increment,
      self.custom_acc_long_increment,
      self.ram_stop_behavior,
      self.toyota_low_speed,
      self.sla_settings_button,
    ]
    return items

  def _ram_stop_description(self) -> str:
    # runs while the item is still being built, so it must not need self.ram_stop_behavior
    item = getattr(self, "ram_stop_behavior", None)
    behavior = StopBehavior(item.action_item.selected_button if item is not None else self._ram_stop_initial)
    return tr(RAM_STOP_DESCRIPTIONS.get(behavior, RAM_STOP_DESCRIPTIONS[StopBehavior.MODEL_DECIDES])) + " " + tr(RAM_STOP_NOTE)

  def _save_ram_stop(self):
    _, min_stop = read_settings()
    write_settings(StopBehavior(self.ram_stop_behavior.action_item.selected_button), min_stop)

  def _update_ram_stop_items(self):
    show = ui_state.CP is None or is_ram_dt_long(ui_state.CP)
    self.ram_stop_behavior.set_visible(show)
    self.ram_stop_behavior.action_item.set_enabled(ui_state.is_offroad())
    self.toyota_low_speed.set_visible(ui_state.CP is not None and cap_available(ui_state.CP))
    self.toyota_low_speed.action_item.set_enabled(ui_state.is_offroad())

  def _render(self, rect):
    if self._current_panel == PanelType.SLA:
      self._speed_limit_layout.render(rect)
    else:
      self._scroller.render(rect)

  def show_event(self):
    self._set_current_panel(PanelType.CRUISE)
    self._scroller.show_event()
    self.icbm_toggle.show_description(True)
    self.custom_acc_toggle.show_description(True)
    self.ram_stop_behavior.show_description(True)
    self.toyota_low_speed.show_description(True)

  def _set_current_panel(self, panel: PanelType):
    self._current_panel = panel
    if panel == PanelType.SLA:
      self._speed_limit_layout.show_event()

  def _update_state(self):
    super()._update_state()
    self._update_ram_stop_items()

    if ui_state.CP is not None and ui_state.CP_SP is not None:
      has_icbm = ui_state.has_icbm
      has_long = ui_state.has_longitudinal_control

      if ui_state.CP_SP.intelligentCruiseButtonManagementAvailable and not has_long:
        self.icbm_toggle.action_item.set_enabled(ui_state.is_offroad())
        self.icbm_toggle.set_description(tr(ICBM_DESC))
      else:
        ui_state.params.remove("IntelligentCruiseButtonManagement")
        self.icbm_toggle.action_item.set_enabled(False)

        long_desc = ICMB_UNAVAILABLE
        if has_long:
          if ui_state.CP.alphaLongitudinalAvailable:
            long_desc += " " + ICMB_UNAVAILABLE_LONG_AVAILABLE
          else:
            long_desc += " " + ICMB_UNAVAILABLE_LONG_UNAVAILABLE

        new_desc = "<b>" + tr(long_desc) + "</b>\n\n" + tr(ICBM_DESC)
        if self.icbm_toggle.description != new_desc:
          self.icbm_toggle.set_description(new_desc)
          self.icbm_toggle.show_description(True)

      if has_long or has_icbm:
        self.custom_acc_toggle.action_item.set_enabled(((has_long and not ui_state.CP.pcmCruise) or has_icbm) and ui_state.is_offroad())
        self.scc_v_toggle.action_item.set_enabled(True)
        self.scc_m_toggle.action_item.set_enabled(True)
      else:
        ui_state.params.remove("CustomAccIncrementsEnabled")
        ui_state.params.remove("SmartCruiseControlVision")
        ui_state.params.remove("SmartCruiseControlMap")
        self.custom_acc_toggle.action_item.set_enabled(False)
        self.scc_v_toggle.action_item.set_enabled(False)
        self.scc_m_toggle.action_item.set_enabled(False)

    else:
      has_icbm = has_long = False
      self.icbm_toggle.action_item.set_enabled(False)
      self.icbm_toggle.set_description(tr(ONROAD_ONLY_DESCRIPTION))

    show_custom_acc_desc = False

    if ui_state.is_offroad():
      new_custom_acc_desc = tr(ONROAD_ONLY_DESCRIPTION)
      show_custom_acc_desc = True
    else:
      if has_long or has_icbm:
        if has_long and ui_state.CP is not None and ui_state.CP.pcmCruise:
          new_custom_acc_desc = tr(ACC_PCMCRUISE_DISABLED_DESCRIPTION)
          show_custom_acc_desc = True
        else:
          new_custom_acc_desc = tr(ACC_ENABLED_DESCRIPTION)
      else:
        new_custom_acc_desc = tr(ACC_NOLONG_DESCRIPTION)
        show_custom_acc_desc = True
        self.custom_acc_toggle.action_item.set_state(False)

    if self.custom_acc_toggle.description != new_custom_acc_desc:
      self.custom_acc_toggle.set_description(new_custom_acc_desc)
      if show_custom_acc_desc:
        self.custom_acc_toggle.show_description(True)

    self._on_custom_acc_toggle(self.custom_acc_toggle.action_item.get_state())

  def _on_custom_acc_toggle(self, state):
    self.custom_acc_short_increment.set_visible(state)
    self.custom_acc_long_increment.set_visible(state)
    self.custom_acc_short_increment.action_item.set_enabled(self.custom_acc_toggle.action_item.enabled)
    self.custom_acc_long_increment.action_item.set_enabled(self.custom_acc_toggle.action_item.enabled)
