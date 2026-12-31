"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

The steering controller stays v0 unless the driver picks another one (sunnypilot's own default is now v1).
"""
from types import SimpleNamespace
from unittest.mock import patch

from openpilot.sunnypilot.selfdrive.controls import controlsd_ext


def _pick(tuning: str, chosen: float | None) -> str:
  ext = SimpleNamespace(CP=SimpleNamespace(lateralTuning=SimpleNamespace(which=lambda: tuning)), CP_SP=None,
                        params=SimpleNamespace(get=lambda key: {"TorqueControlTune": chosen}[key]))
  with patch.object(controlsd_ext, "LatControlTorqueV0", lambda *a: "v0"):
    return controlsd_ext.ControlsExt.initialize_lateral_control(ext, "v1", None, 0.01)


class TestDefaultTorqueTune:
  def test_v0_when_nothing_is_chosen(self):
    assert _pick("torque", None) == "v0"

  def test_the_drivers_choice_wins(self):
    assert _pick("torque", 0.0) == "v0"
    assert _pick("torque", 1.0) == "v1"

  def test_other_kinds_of_steering_are_untouched(self):
    assert _pick("pid", None) == "v1"
    assert _pick("angle", 0.0) == "v1"
