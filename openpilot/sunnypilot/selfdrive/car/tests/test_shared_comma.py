from opendbc.car.car_helpers import interfaces
from opendbc.sunnypilot.car.toyota.values import ToyotaFlagsSP
from openpilot.sunnypilot.selfdrive.car.shared_comma import alpha_long_for, apply_inpath_radar_flag

CAMRY = "TOYOTA_CAMRY"
RAM_1500 = "RAM_1500_5TH_GEN"


def _long(candidate: str, fingerprint: dict, alpha_long: bool) -> bool:
  CI = interfaces[candidate]
  CP = CI.get_params(candidate, fingerprint, [], alpha_long, False, docs=False)
  CI.get_params_sp(CP, candidate, fingerprint, [], alpha_long, False, docs=False)
  return CP.openpilotLongitudinalControl


def _fp(extra: dict[int, int] | None = None) -> dict:
  return {0: dict(extra or {}), 1: {}, 2: {}}


class TestSharedComma:
  def test_toyota_needs_flag_file(self, tmp_path):
    flag = tmp_path / "toyota_long_on"
    assert not alpha_long_for(CAMRY, True, str(flag))
    flag.touch()
    assert alpha_long_for(CAMRY, True, str(flag))
    assert not alpha_long_for(CAMRY, False, str(flag))

  def test_other_brands_unchanged(self, tmp_path):
    flag = str(tmp_path / "missing")
    assert alpha_long_for(RAM_1500, True, flag)
    assert not alpha_long_for(RAM_1500, False, flag)
    assert alpha_long_for("MOCK", True, flag)
    assert not alpha_long_for(None, False, flag)

  def test_camry_smartdsu_stays_stock_without_flag(self, tmp_path):
    fp = _fp({0x2FF: 8})
    flag = str(tmp_path / "toyota_long_on")
    assert _long(CAMRY, fp, True)  # baseline: SmartDSU + toggle -> openpilot long
    assert not _long(CAMRY, fp, alpha_long_for(CAMRY, True, flag))
    open(flag, "w").close()
    assert _long(CAMRY, fp, alpha_long_for(CAMRY, True, flag))

  def test_ram_long_unaffected(self, tmp_path):
    flag = str(tmp_path / "toyota_long_on")
    assert _long(RAM_1500, _fp(), alpha_long_for(RAM_1500, True, flag)) == _long(RAM_1500, _fp(), True)
    assert _long(RAM_1500, _fp(), alpha_long_for(RAM_1500, True, flag))

  def test_inpath_radar_needs_its_own_flag(self, tmp_path):
    flag = tmp_path / "toyota_radar_on"
    fp = {0: {0x2FF: 8}, 1: {}, 2: {}}
    CI = interfaces[CAMRY]
    CP = CI.get_params(CAMRY, fp, [], True, False, docs=False)
    CP_SP = CI.get_params_sp(CP, CAMRY, fp, [], True, False, docs=False)
    assert CP.openpilotLongitudinalControl
    assert not apply_inpath_radar_flag(CP, CP_SP, str(flag))
    assert not CP_SP.flags & ToyotaFlagsSP.INPATH_RADAR_TARGET
    flag.touch()
    assert apply_inpath_radar_flag(CP, CP_SP, str(flag))
    assert CP_SP.flags & ToyotaFlagsSP.INPATH_RADAR_TARGET

    # stock long (no SmartDSU): never, even with the flag file
    fp = {0: {}, 1: {}, 2: {}}
    CP = CI.get_params(CAMRY, fp, [], True, False, docs=False)
    CP_SP = CI.get_params_sp(CP, CAMRY, fp, [], True, False, docs=False)
    assert not apply_inpath_radar_flag(CP, CP_SP, str(flag))

    # other cars: never
    CI = interfaces[RAM_1500]
    CP = CI.get_params(RAM_1500, _fp(), [], True, False, docs=False)
    CP_SP = CI.get_params_sp(CP, RAM_1500, _fp(), [], True, False, docs=False)
    assert not apply_inpath_radar_flag(CP, CP_SP, str(flag))
