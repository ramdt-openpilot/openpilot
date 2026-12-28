import math

from openpilot.sunnypilot.selfdrive.controls.lib.camry_accel import LIFT_MAX, CamryAccel, path_lat_accel

DT = 0.05
T = [i * 0.5 for i in range(21)]  # plan times 0-10 s


def plan(v_now, v_end):
  # positions for a plan going from v_now to v_end linearly over 10 s
  xs, x, prev = [], 0.0, 0.0
  for t in T:
    x += (v_now + (v_end - v_now) * (prev + t) / 20.0) * (t - prev)
    xs.append(x)
    prev = t
  return xs


def circle(ss, radius):
  # (x, y) of points at arc lengths ss along a circle of this radius (0 = straight)
  if radius == 0:
    return list(ss), [0.0] * len(ss)
  return [radius * math.sin(s / radius) for s in ss], [radius * (1.0 - math.cos(s / radius)) for s in ss]


def run(c, n, v=11.6, a=0.3, stop=False, curve=0.0, v_end=None, radius=0.0):
  out = None
  for _ in range(n):
    xs, ys = circle(plan(v, v + 5.0 if v_end is None else v_end), radius)
    out = c.update(v, a, stop, curve, xs, ys, T)
  return out


class TestCamryAccel:
  def test_clear_road_lift_like_route_d7c(self):
    # 00000d7c 3.9 min: 26 mph, no lead, model asking +0.15 to +0.5: lifted to about +1, the cruise rule still caps it
    c = CamryAccel(DT)
    assert abs(run(c, 100, a=0.3) - (0.3 + LIFT_MAX)) < 0.02
    assert abs(run(c, 100, a=0.15) - (0.15 + LIFT_MAX * 0.5)) < 0.02

  def test_braking_untouched(self):
    c = CamryAccel(DT)
    run(c, 100, a=0.4)
    for a in (0.0, -0.1, -1.5):
      assert run(c, 1, a=a) == a

  def test_continuous_near_zero(self):
    c = CamryAccel(DT)
    run(c, 100, a=0.4)
    assert run(c, 1, a=0.01) < 0.01 + 0.05

  def test_no_lift_when_stopping_in_a_curve_or_slowing(self):
    for kw in ({'stop': True}, {'curve': -0.3}, {'v_end': 5.0}, {'radius': 100.0}):  # 11.6 m/s on a 100 m curve: 1.35 m/s^2
      c = CamryAccel(DT)
      assert run(c, 100, a=0.3, **kw) == 0.3, kw

  def test_path_bend_measure(self):
    ss = [i * 5.0 for i in range(1, 33)]
    assert path_lat_accel(17.0, *circle(ss, 0)) == 0.0
    assert abs(path_lat_accel(17.0, *circle(ss, 131.0)) - 17.0 ** 2 / 131.0) < 0.3
    assert path_lat_accel(17.0, ss, []) == 0.0  # malformed path: no crash  # 2.2 m/s^2 curve like 00000d7b 9.6

  def test_no_lift_on_a_curve(self):
    c = CamryAccel(DT)
    assert run(c, 100, v=17.0, a=0.3, radius=131.0) == 0.3  # 2.2 m/s^2 at this speed
    c = CamryAccel(DT)
    assert run(c, 100, v=17.0, a=0.3, radius=2000.0) > 0.3 + 0.9 * LIFT_MAX  # gentle bend: 0.14 m/s^2, full lift

  def test_lift_drops_at_once_and_returns_slowly(self):
    c = CamryAccel(DT)
    run(c, 100, a=0.3)
    assert run(c, 1, a=0.3, curve=-0.2) == 0.3  # a curve shows up: gone at once
    first = run(c, 1, a=0.3)
    assert 0.3 < first < 0.3 + 0.2 * LIFT_MAX  # and it comes back gradually
