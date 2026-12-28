"""Enhanced blind spot on the owner's TSS-P Camry (SmartDSU, openpilot long): opt-in via /data/toyota_bsm_on.

Route 00000d74: the Camry's own BSM message 0x3F6 was one constant 1 Hz payload for 68 min, so blind spot needs the
sunnypilot/opendbc#502 polling. These tests check the opt-in plumbing, the flag bits (this fork moved ENHANCED_BSM to
128 because 64 is the in-path radar flag), what openpilot sends, and that a poll reply becomes carState blind spot.
"""
from opendbc.can import CANPacker
from opendbc.car import gen_empty_fingerprint, structs
from opendbc.car.car_helpers import interfaces
from opendbc.car.can_definitions import CanData
from opendbc.sunnypilot.car.interfaces import setup_interfaces
from opendbc.sunnypilot.car.toyota.enhanced_bsm import (BSM_DEBUG_ENABLE_SPEED, LEFT_SIDE, RIGHT_SIDE, EnhancedBsmCarController)
from opendbc.sunnypilot.car.toyota.values import ToyotaFlagsSP, ToyotaSafetyFlagsSP
from openpilot.sunnypilot.selfdrive.car.shared_comma import apply_inpath_radar_flag, enhanced_bsm_options

CAMRY = "TOYOTA_CAMRY"
RAM_1500 = "RAM_1500_5TH_GEN"
DBC = "toyota_nodsu_pt_generated"


def _make(candidate: str, options: list, smart_dsu: bool = True, alpha_long: bool = True):
  fp = gen_empty_fingerprint()
  if smart_dsu:
    fp[0][0x2FF] = 8
  CI = interfaces[candidate]
  CP = CI.get_params(candidate, fp, [], alpha_long, False, docs=False)
  CP_SP = CI.get_params_sp(CP, candidate, fp, [], alpha_long, False, docs=False)
  setup_interfaces(CI, CP, CP_SP, options)
  return CI, CP, CP_SP


class TestToyotaBsmOptIn:
  def test_flag_file_adds_option(self, tmp_path):
    flag = tmp_path / "toyota_bsm_on"
    assert enhanced_bsm_options([{"ToyotaStopAndGoHack": "1"}], str(flag)) == [{"ToyotaStopAndGoHack": "1"}]
    flag.touch()
    opts = enhanced_bsm_options([{"ToyotaStopAndGoHack": "1"}, {"ToyotaEnhancedBsm": "0"}], str(flag))
    assert opts == [{"ToyotaStopAndGoHack": "1"}, {"ToyotaEnhancedBsm": "1"}]

  def test_camry_gets_flag_and_safety_bit(self, tmp_path):
    flag = tmp_path / "toyota_bsm_on"
    _, _, CP_SP = _make(CAMRY, enhanced_bsm_options([], str(flag)))
    assert not CP_SP.flags & ToyotaFlagsSP.ENHANCED_BSM
    assert not CP_SP.safetyParam & ToyotaSafetyFlagsSP.ENHANCED_BSM
    flag.touch()
    _, _, CP_SP = _make(CAMRY, enhanced_bsm_options([], str(flag)))
    assert CP_SP.flags & ToyotaFlagsSP.ENHANCED_BSM
    assert CP_SP.safetyParam & ToyotaSafetyFlagsSP.ENHANCED_BSM

  def test_flag_bits_do_not_collide_with_radar(self, tmp_path):
    assert ToyotaFlagsSP.ENHANCED_BSM != ToyotaFlagsSP.INPATH_RADAR_TARGET
    flag = tmp_path / "toyota_bsm_on"
    flag.touch()
    radar = tmp_path / "toyota_radar_on"
    _, CP, CP_SP = _make(CAMRY, enhanced_bsm_options([], str(flag)))
    assert not apply_inpath_radar_flag(CP, CP_SP, str(radar))  # radar off must not clear blind spot
    assert CP_SP.flags & ToyotaFlagsSP.ENHANCED_BSM
    radar.touch()
    assert apply_inpath_radar_flag(CP, CP_SP, str(radar))
    assert CP_SP.flags & ToyotaFlagsSP.ENHANCED_BSM and CP_SP.flags & ToyotaFlagsSP.INPATH_RADAR_TARGET

  def test_ram_unaffected(self, tmp_path):
    flag = tmp_path / "toyota_bsm_on"
    flag.touch()
    _, _, CP_SP = _make(RAM_1500, enhanced_bsm_options([], str(flag)), smart_dsu=False)
    assert CP_SP.safetyParam == 0 or not CP_SP.safetyParam & ToyotaSafetyFlagsSP.ENHANCED_BSM


class _CS:
  def __init__(self, v):
    self.out = structs.CarState(vEgo=v)


class TestToyotaBsmPolling:
  def test_no_polling_at_low_speed_or_startup(self):
    cc = EnhancedBsmCarController()
    assert [m for f in range(201) for m in cc.update(_CS(10.0), f)] == []
    cc = EnhancedBsmCarController()
    assert [m for f in range(201, 800) for m in cc.update(_CS(1.0), f)] == []

  def test_messages_are_exactly_the_allowed_six(self):
    allowed = {bytes([s]) + b for s in (LEFT_SIDE, RIGHT_SIDE)
               for b in (b"\x02\x10\x60\x00\x00\x00\x00", b"\x02\x10\x01\x00\x00\x00\x00", b"\x02\x21\x69\x00\x00\x00\x00")}
    cc = EnhancedBsmCarController()
    msgs: list[CanData] = []
    for f in range(201, 1400):
      v = BSM_DEBUG_ENABLE_SPEED + 3 if f < 900 else 0.5  # drive, then stop (session closed)
      msgs += cc.update(_CS(v), f)
    assert msgs and all(m.address == 0x750 and m.src == 0 and bytes(m.dat) in allowed for m in msgs)
    kinds = [bytes(m.dat)[2:4] for m in msgs]
    assert kinds.count(b"\x10\x60") == 2 and kinds.count(b"\x10\x01") == 2  # one enable + one disable per side
    polls = [m for m in msgs if bytes(m.dat)[2:4] == b"\x21\x69"]
    assert 45 <= len(polls) <= 70  # every 20 frames per side for ~7 s

  def test_reply_sets_blindspot(self):
    CI, CP, CP_SP = _make(CAMRY, [{"ToyotaEnhancedBsm": "1"}])
    ci = CI(CP, CP_SP)
    packer = CANPacker(DBC)

    def frame(side, d1, d2=0):
      return CanData(*packer.make_can_msg("DEBUG", 0, {"BLINDSPOTSIDE": side, "SERVICE_ID": 0x61, "BLINDSPOTD1": d1, "BLINDSPOTD2": d2}))

    t = 0
    def step(frames):
      nonlocal t
      t += 10_000_000
      cs, _ = ci.update([(t, frames)])
      return cs

    cs = step([frame(LEFT_SIDE, 0)])
    assert not cs.leftBlindspot and not cs.rightBlindspot
    # the car's idle replies from route 00000d76: D2 is a fixed status byte (0x42: 0x8a = 138), not a detection
    for _ in range(150):
      cs = step([frame(0x41, 0, 0x0e), frame(0x42, 0, 0x8a)])
    assert not cs.leftBlindspot and not cs.rightBlindspot
    cs = step([frame(LEFT_SIDE, 50)])
    assert cs.leftBlindspot and not cs.rightBlindspot
    cs = step([frame(RIGHT_SIDE, 20)])  # below the noise floor
    assert not cs.rightBlindspot
    cs = step([frame(RIGHT_SIDE, 48)])
    assert cs.rightBlindspot
    for _ in range(120):  # held ~1 s after the last detection, then clears
      cs = step([])
    assert not cs.leftBlindspot and not cs.rightBlindspot

  def test_sensor_addresses_match_this_car(self):
    # route 00000d77 front camera + owner report: 0x42 is the left sensor, 0x41 the right one on this Camry
    assert (LEFT_SIDE, RIGHT_SIDE) == (0x42, 0x41)
    CI, CP, CP_SP = _make(CAMRY, [{"ToyotaEnhancedBsm": "1"}])
    ci = CI(CP, CP_SP)
    packer = CANPacker(DBC)
    t = 0
    def step(side):
      nonlocal t
      t += 10_000_000
      msg = CanData(*packer.make_can_msg("DEBUG", 0, {"BLINDSPOTSIDE": side, "SERVICE_ID": 0x61, "BLINDSPOTD1": 52, "BLINDSPOTD2": 0}))
      return ci.update([(t, [msg])])[0]
    cs = step(0x42)
    assert cs.leftBlindspot and not cs.rightBlindspot
    ci = CI(CP, CP_SP)
    cs = step(0x41)
    assert cs.rightBlindspot and not cs.leftBlindspot
