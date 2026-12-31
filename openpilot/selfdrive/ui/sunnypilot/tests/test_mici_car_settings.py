"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

from opendbc.car.chrysler.values import CAR as RAM
from opendbc.car.toyota.values import CAR as TOYOTA


class TestMiciCarSettings(unittest.TestCase):
  """Without a window: buttons only store fonts and textures when they are built."""

  def setUp(self):
    import raylib_nb as rl
    import openpilot.selfdrive.ui.mici.widgets.button as button
    import openpilot.selfdrive.ui.sunnypilot.mici.layouts.car_settings as cs
    self.cs = cs
    self.offroad = True
    tmp = Path(tempfile.mkdtemp())
    uturn, stop, low = str(tmp / "u.json"), str(tmp / "s.json"), str(tmp / "l.json")
    r_uturn, w_uturn = cs.ram_uturn_fix.read_enabled, cs.ram_uturn_fix.write_enabled
    r_low, w_low = cs.toyota_low_speed.read_enabled, cs.toyota_low_speed.write_enabled
    r_stop, w_stop = cs.read_settings, cs.write_settings
    self.ui = SimpleNamespace(CP=None, is_offroad=lambda: self.offroad)
    for p in (patch.object(cs, "ui_state", self.ui),
              patch.object(button.gui_app, "texture", lambda *a, **k: SimpleNamespace(width=84, height=66)),
              patch.object(button.gui_app, "font", lambda *a, **k: rl.Font()),
              patch.object(cs.ram_uturn_fix, "read_enabled", lambda: r_uturn(uturn)),
              patch.object(cs.ram_uturn_fix, "write_enabled", lambda e: w_uturn(e, uturn)),
              patch.object(cs.toyota_low_speed, "read_enabled", lambda: r_low(low)),
              patch.object(cs.toyota_low_speed, "write_enabled", lambda e: w_low(e, low)),
              patch.object(cs, "read_settings", lambda: r_stop(stop)), patch.object(cs, "write_settings", lambda b, m: w_stop(b, m, stop))):
      p.start()
      self.addCleanup(p.stop)
    self.page = cs.CarSettingsMici()

  def _shown(self):
    return [i for i in self.page.items if i.is_visible]

  def test_only_the_settings_for_this_car(self):
    assert self._shown() == []
    self.ui.CP = SimpleNamespace(carFingerprint=RAM.RAM_1500_5TH_GEN, brand="chrysler", openpilotLongitudinalControl=True, pcmCruise=False)
    assert self._shown() == [self.page.uturn_fix, self.page.stop_behavior]
    self.ui.CP.openpilotLongitudinalControl = False
    assert self._shown() == [self.page.uturn_fix]
    self.ui.CP = SimpleNamespace(carFingerprint=RAM.RAM_HD_5TH_GEN, brand="chrysler", openpilotLongitudinalControl=True, pcmCruise=False)
    assert self._shown() == []
    self.ui.CP = SimpleNamespace(carFingerprint=TOYOTA.TOYOTA_CAMRY, brand="toyota", openpilotLongitudinalControl=True, pcmCruise=True)
    assert self._shown() == [self.page.low_speed]

  def test_defaults_and_taps_are_saved(self):
    page, cs = self.page, self.cs
    assert not page.uturn_fix._checked and page.stop_behavior.value == "model" and not page.low_speed._checked
    for item in page.items:
      item._handle_mouse_release(None)
    assert cs.ram_uturn_fix.read_enabled() and cs.toyota_low_speed.read_enabled()
    assert cs.read_settings()[0] == cs.StopBehavior.WAIT_FOR_DRIVER
    page.refresh()
    assert page.uturn_fix._checked and page.stop_behavior.value == "wait for me" and page.low_speed._checked
    for item in page.items:
      item._handle_mouse_release(None)
    assert not cs.ram_uturn_fix.read_enabled() and not cs.toyota_low_speed.read_enabled()
    assert cs.read_settings()[0] == cs.StopBehavior.MODEL_DECIDES

  def test_locked_while_driving(self):
    assert all(i.enabled for i in self.page.items)
    self.offroad = False
    assert not any(i.enabled for i in self.page.items)


if __name__ == "__main__":
  unittest.main()
