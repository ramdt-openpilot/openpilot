from types import SimpleNamespace

import pytest

from openpilot.cereal import log
from opendbc.car import structs
from opendbc.car.chrysler.values import CAR
from opendbc.car.toyota.values import CAR as TOYOTA_CAR
from opendbc.sunnypilot.car.chrysler.values_ext import ChryslerFlagsSP
from openpilot.sunnypilot.selfdrive.car.ram_uturn_fix import apply_uturn_fix_flag, read_enabled, write_enabled

EventName = log.OnroadEvent.EventName
FIX = ChryslerFlagsSP.RAM_DT_UTURN_FIX


class TestRamUturnFix:
  def test_off_by_default_and_with_a_bad_file(self, tmp_path):
    path = tmp_path / "s.json"
    assert not read_enabled(str(path))
    for bad in ("", "[]", "{}", '{"enabled": "yes"}', '{"enabled": 1', "null"):
      path.write_text(bad)
      assert not read_enabled(str(path))

  def test_setting_sets_and_clears_only_its_own_flag(self, tmp_path):
    path = str(tmp_path / "s.json")
    CP, CP_SP = SimpleNamespace(carFingerprint=CAR.RAM_1500_5TH_GEN), SimpleNamespace(flags=ChryslerFlagsSP.RAM_HD_ALT_BUTTONS.value)
    write_enabled(True, path)
    assert apply_uturn_fix_flag(CP, CP_SP, path) and CP_SP.flags & FIX
    write_enabled(False, path)
    assert not apply_uturn_fix_flag(CP, CP_SP, path)
    assert CP_SP.flags == ChryslerFlagsSP.RAM_HD_ALT_BUTTONS

  @pytest.mark.parametrize("car", [CAR.RAM_HD_5TH_GEN, CAR.CHRYSLER_PACIFICA_2020, TOYOTA_CAR.TOYOTA_CAMRY])
  def test_other_cars_never_get_it(self, car, tmp_path):
    path = str(tmp_path / "s.json")
    write_enabled(True, path)
    CP_SP = SimpleNamespace(flags=0)
    assert not apply_uturn_fix_flag(SimpleNamespace(carFingerprint=car), CP_SP, path)
    assert CP_SP.flags == 0

  @pytest.mark.parametrize("steering_off", [False, True])
  def test_notice_only_while_steering_is_off(self, steering_off):
    pytest.importorskip("msgq")  # native; runs on the device
    from openpilot.selfdrive.selfdrived.events import Events, below_steer_speed_alert
    from openpilot.sunnypilot.selfdrive.car.car_specific import CarSpecificEventsSP
    CP = structs.CarParams(brand="chrysler", carFingerprint=CAR.RAM_1500_5TH_GEN, minEnableSpeed=-1., minSteerSpeed=0.5)
    CS = structs.CarState(vEgo=5., lowSpeedAlert=steering_off)
    events = Events()
    events.add(EventName.belowSteerSpeed)
    CarSpecificEventsSP(CP, structs.CarParamsSP()).update(CS, events)
    assert events.has(EventName.belowSteerSpeed) == steering_off
    if steering_off:
      assert below_steer_speed_alert(CP, CS, None, False, 0, None).alert_text_1 == "Steering Off: Reach 33 mph to Enable"
      assert below_steer_speed_alert(CP, CS, None, True, 0, None).alert_text_1 == "Steering Off: Reach 53 km/h to Enable"
