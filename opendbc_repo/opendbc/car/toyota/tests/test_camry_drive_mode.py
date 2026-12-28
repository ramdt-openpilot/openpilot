from opendbc.can import CANParser
from opendbc.car.toyota.values import CAR, DBC
from opendbc.car import Bus

# GEAR_PACKET (0x3BC, bus 0) payloads logged on the owner's 2018 Camry (routes 00000d7a, 00000d76, 00000d7d)
NORMAL = bytes.fromhex("0000000000800000")
ECO = bytes.fromhex("0000000000810030")
SPORT = bytes.fromhex("0000000000808010")


def decode(dat):
  cp = CANParser(DBC[CAR.TOYOTA_CAMRY][Bus.pt], [("GEAR_PACKET", float("nan"))], 0)
  cp.update([(int(1e9), [(0x3BC, dat, 0)])])
  g = cp.vl["GEAR_PACKET"]
  return 1 if g["ECON_ON"] else 3 if g["SPORT_ON_2"] else 2  # same mapping as carstate.py


class TestCamryDriveMode:
  def test_logged_payloads(self):
    assert decode(NORMAL) == 2
    assert decode(ECO) == 1
    assert decode(SPORT) == 3

  def test_sport_on_bit2_is_not_used(self):
    # SPORT_ON (bit 2) never changes on this car; the leading byte seen in the logs (0x20, 0x10, 0x08) is the gear
    for lead in (0x20, 0x10, 0x08):
      assert decode(bytes([lead]) + NORMAL[1:]) == 2
