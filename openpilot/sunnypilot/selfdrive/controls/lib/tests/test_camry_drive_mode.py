import numpy as np

from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.longitudinal_planner import get_cruise_accel
from openpilot.sunnypilot.selfdrive.controls.lib.camry_drive_mode import (CamryDriveMode, CAP_RELEASE_RATE, ECO, ECO_MAX_ACCEL,
                                                                          MODE_BP, NORMAL, NORMAL_MAX_ACCEL, SPORT,
                                                                          SPORT_LIFT_SCALE, UNKNOWN)


def run_cruise(mode, v_cruise, v_ego, t_end):
  """Cruise law from 0 accel toward a set speed far above, speed held: the accel it builds up to after t_end."""
  a = 0.0
  for _ in range(int(t_end / DT_MDL)):
    a = get_cruise_accel(v_cruise, v_ego, a, a, DT_MDL, None, CamryDriveMode.j_cruise_up(mode, v_ego))
  return a


class TestCamryDriveMode:
  def test_normal_and_unknown_only_cap_speeding_up(self):
    for mode in (UNKNOWN, NORMAL):
      for v in (0.0, 10.0, 30.0):
        dm = CamryDriveMode(DT_MDL)
        for a in (-3.0, -0.5, 0.0, 0.4):
          assert dm.limit(mode, v, a, a) == a  # braking and gentle pick-up untouched
        assert abs(dm.limit(mode, v, 2.0, 0.0) - np.interp(v, MODE_BP, NORMAL_MAX_ACCEL)) < 1e-6
        assert CamryDriveMode.j_cruise_up(mode, v) is None
      assert CamryDriveMode.lift_scale(mode) == 1.0

  def test_normal_stays_under_the_recorded_kickdowns(self):
    # (mph, request) at the downshifts that went past 3,000 rpm: routes 00000d87, d93, d94
    for mph, a in ((51, 0.83), (48, 1.13), (32, 1.0), (41, 1.5), (23, 1.5), (21, 1.5)):
      assert CamryDriveMode(DT_MDL).limit(NORMAL, mph * 0.44704, a, 0.0) < a - 0.1, (mph, a)

  def test_normal_sits_between_eco_and_sport(self):
    for v in np.arange(0.0, 45.0, 1.0):
      eco, normal, sport = (CamryDriveMode(DT_MDL).limit(m, v, 2.0, 0.0) for m in (ECO, NORMAL, SPORT))
      assert eco < normal < sport == 2.0
    assert all(e < n for e, n in zip(ECO_MAX_ACCEL, NORMAL_MAX_ACCEL, strict=True))

  def test_normal_cap_moves_smoothly_with_speed(self):
    dm, a, v = CamryDriveMode(DT_MDL), 0.0, 0.0
    outs = []
    while v < 30.0:
      a = dm.limit(NORMAL, v, 2.0, a)
      v += a * DT_MDL
      outs.append(a)
    assert np.abs(np.diff(outs)).max() < 0.02

  def test_eco_caps_speeding_up_with_frogpilots_table(self):
    dm = CamryDriveMode(DT_MDL)
    assert dm.limit(ECO, 0.0, 2.0, 0.0) == 1.4
    dm.reset()
    assert abs(dm.limit(ECO, 25.0, 2.0, 0.0) - 0.5) < 1e-6
    dm.reset()
    assert abs(dm.limit(ECO, 40.0, 2.0, 0.0) - 0.4) < 1e-6
    dm.reset()
    assert dm.limit(ECO, 25.0, 0.3, 0.0) == 0.3  # under the cap: untouched

  def test_eco_never_touches_braking(self):
    dm = CamryDriveMode(DT_MDL)
    for v in (0.0, 10.0, 25.0, 40.0):
      for a in (-3.5, -1.0, -0.1, 0.0):
        assert dm.limit(ECO, v, a, 1.5) == a

  def test_switching_to_eco_while_speeding_up_eases_in(self):
    dm = CamryDriveMode(DT_MDL)
    a_prev = 1.5  # speeding up at 1.5 on a highway when Eco is pressed (cap there 0.5)
    outs = []
    for _ in range(int(2.0 / DT_MDL)):
      a_prev = dm.limit(ECO, 25.0, 1.5, a_prev)
      outs.append(a_prev)
    steps = [outs[i] - outs[i + 1] for i in range(len(outs) - 1)]
    assert max(steps) <= CAP_RELEASE_RATE * DT_MDL + 1e-6
    assert abs(outs[-1] - 0.5) < 1e-6

  def test_sport_builds_up_faster_and_lifts_more(self):
    # FrogPilot's Sport table is well above the stock build-up rate in town and meets it from about 56 mph
    for v in (0.0, 5.0, 10.0, 15.0):
      normal = run_cruise(NORMAL, 40.0, v, 0.3)
      sport = run_cruise(SPORT, 40.0, v, 0.3)
      assert sport > normal * 1.2, (v, normal, sport)
    for v in (20.0, 25.0, 30.0, 40.0):
      assert run_cruise(SPORT, 45.0, v, 0.3) >= run_cruise(NORMAL, 45.0, v, 0.3) - 1e-9
    assert CamryDriveMode.lift_scale(SPORT) == SPORT_LIFT_SCALE > 1.0
    assert CamryDriveMode.j_cruise_up(SPORT, 40.0) == 0.6  # same as stock at highway speed

  def test_sport_slows_down_at_the_stock_rate(self):
    # above the set speed: the cruise law's accel falls at the stock rate in every mode
    for v in (10.0, 25.0):
      a_n = a_s = 1.0
      for _ in range(int(0.5 / DT_MDL)):
        a_n = get_cruise_accel(v - 5.0, v, a_n, a_n, DT_MDL, None, None)
        a_s = get_cruise_accel(v - 5.0, v, a_s, a_s, DT_MDL, None, CamryDriveMode.j_cruise_up(SPORT, v))
      assert a_n == a_s

  def test_mode_order_from_a_stop(self):
    # how much accel each mode allows 0.5 s into a pull-away with the model asking for a lot
    res = {}
    for mode in (ECO, NORMAL, SPORT):
      dm = CamryDriveMode(DT_MDL)
      a = 0.0
      for _ in range(int(0.5 / DT_MDL)):
        a_cruise = get_cruise_accel(40.0, 2.0, a, a, DT_MDL, None, CamryDriveMode.j_cruise_up(mode, 2.0))
        a = dm.limit(mode, 2.0, a_cruise, a)
      res[mode] = a
    assert res[ECO] <= res[NORMAL] < res[SPORT]
