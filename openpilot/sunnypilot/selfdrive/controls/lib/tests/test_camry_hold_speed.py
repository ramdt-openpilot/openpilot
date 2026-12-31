import numpy as np

from openpilot.sunnypilot.selfdrive.controls.lib import camry_hold_speed as chs
from openpilot.sunnypilot.selfdrive.controls.lib.camry_hold_speed import CamryHoldSpeed

DT = 0.05
T = np.array([10 * (i / 32) ** 2 for i in range(33)])


def path(v, k=0.0, start=0.0):
  x = v * T
  return x, 0.5 * k * np.maximum(x - start, 0.0) ** 2


def run(h, seconds=8.0, v=31.0, a=-0.2, stop=False, end_v=None, k=0.0, start=0.0, lead=None, blinker=False, right=False):
  x, y = path(v, k, start)
  plan_v = np.linspace(v, v if end_v is None else end_v, 33)
  out = a
  for _ in range(int(seconds / DT)):
    out = h.update(v, a, a, stop, x, y, plan_v, lead is not None, lead[0] if lead else 0.0, lead[1] if lead else 0.0, blinker or right, right)
  return out


class TestCamryHoldSpeed:
  def test_drift_is_lifted(self):
    for a in (0.0, -0.2, -0.5, -0.9):
      assert run(CamryHoldSpeed(DT), a=a) > 0.5

  def test_comes_in_gradually(self):
    assert run(CamryHoldSpeed(DT), seconds=0.2) < 0.0

  def test_real_slowdowns_stay_with_the_model(self):
    assert run(CamryHoldSpeed(DT), a=-0.5, end_v=20.0) == -0.5  # planned to be much slower
    assert run(CamryHoldSpeed(DT), a=-1.8) == -1.8  # firm
    assert run(CamryHoldSpeed(DT), a=-0.4, stop=True) == -0.4

  def test_goes_at_once(self):
    h = CamryHoldSpeed(DT)
    assert run(h) > 0.5
    assert run(h, seconds=DT, a=-0.6, end_v=20.0) == -0.6

  def test_town_speed_unchanged(self):
    assert run(CamryHoldSpeed(DT), v=17.0) == -0.2

  def test_close_car_unchanged(self):
    assert run(CamryHoldSpeed(DT), lead=(60.0, 30.0)) == -0.2
    assert run(CamryHoldSpeed(DT), lead=(60.0, 36.0)) > 0.5  # pulling away
    assert run(CamryHoldSpeed(DT), lead=(150.0, 31.0)) > 0.5  # far

  def test_blinker_holds_off_then_returns(self):
    h = CamryHoldSpeed(DT)
    assert run(h, blinker=True) == -0.2
    assert run(h, seconds=9.0) == -0.2
    assert run(h, seconds=9.0) > 0.5

  def test_no_speeding_up_on_a_straight_off_ramp(self):
    h = CamryHoldSpeed(DT)
    assert run(h, seconds=3.0, right=True) == -0.2
    assert run(h, seconds=9.5) == -0.2  # the model decides right after the blinker
    assert -0.05 < run(h, seconds=19.0) < 0.05  # then the speed is kept, not raised
    assert run(h, seconds=9.0) > 0.5

  def test_off_ramp_slows_even_with_the_blinker_on(self):
    assert run(CamryHoldSpeed(DT), k=1 / 100, start=100.0, right=True) < -1.0

  def test_gentle_bend_keeps_the_speed_but_does_not_raise_it(self):
    h = CamryHoldSpeed(DT)
    assert abs(run(h, k=1.58 / 31 ** 2)) < 0.05
    assert abs(run(h, k=1.7 / 31 ** 2)) < 0.1
    assert run(h, seconds=3.0) < 0.05  # just after it
    assert run(h, seconds=9.0) > 0.5
    assert run(h, k=1.58 / 31 ** 2, blinker=True) == -0.2

  def test_tight_bend_slows(self):
    out = run(CamryHoldSpeed(DT), k=1 / 200, start=120.0)
    assert -chs.A_CURVE_MAX - 1e-6 <= out < -1.0

  def test_bend_braking_is_smooth(self):
    h = CamryHoldSpeed(DT)
    x, y = path(31.0, 1 / 200, 120.0)
    prev = -0.2
    for _ in range(100):
      out = h.update(31.0, -0.2, -0.2, False, x, y, np.full(33, 31.0), False, 0.0, 0.0)
      assert out - prev >= -chs.J_CURVE * DT - 1e-6 or out == -0.2
      prev = out

  def test_never_firmer_than_the_model_on_a_straight(self):
    h = CamryHoldSpeed(DT)
    for a in np.linspace(-3, 1.5, 40):
      assert run(h, seconds=0.5, a=a) >= a

  def test_bad_path_is_ignored(self):
    h = CamryHoldSpeed(DT)
    assert h.update(31.0, -0.2, -0.2, False, [], [], [], False, 0.0, 0.0) == -0.2
    assert h.update(31.0, -0.2, -0.2, False, np.zeros(33), np.zeros(33), np.full(33, 31.0), False, 0.0, 0.0) == -0.2

  def test_reset(self):
    h = CamryHoldSpeed(DT)
    run(h)
    h.reset()
    assert h.gate.x == 0.0 and h.keep.x == 0.0 and h.a_curve is None and h.off_t == 0.0 and h.bend_t == 0.0 and h.exit_t == 0.0
