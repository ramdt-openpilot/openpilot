import numpy as np

from openpilot.sunnypilot.selfdrive.controls.lib.camry_cut_in import CamryCutIn, EASE_MAX, J_ON, J_RELEASE, lane_center

DT = 0.05
X = np.linspace(0., 100., 33)


def road(curve=0.0, prob=0.9):
  """Our lane, 3.5 m wide, bending left with curvature `curve`. Model y is positive to the right."""
  mid = -0.5 * curve * X ** 2
  return lane_center(X, mid - 1.75, mid + 1.75, [prob] * 4, X, mid)


def drive(aside, t_end=6.0, v=20.0, d0=22.0, v_rel=-2.0, a_target=0.3, curve=0.0, lead=lambda t: (False, 0.0), own=lambda t: False,
          gas=lambda t: False, seen=lambda t: True):
  """aside(t): the car's distance from our lane's centre, left positive. Returns the planner's output over time."""
  c, center, out = CamryCutIn(DT), road(curve), []
  for k in range(int(t_end / DT)):
    t = k * DT
    d = d0 + v_rel * t
    y = aside(t) + 0.5 * curve * (d + 1.52) ** 2
    present, lead_d = lead(t)
    cars = [(7, d, y, v_rel)] if seen(t) else []
    out.append(c.update(v, a_target, cars, center, present, lead_d, own(t), gas(t)))
  return np.array(out)


def coming_over(t, side=1):
  return side * max(3.4 - 1.0 * max(t - 1.0, 0.0), 0.0)


class TestCamryCutIn:
  def test_eases_off_early_and_gently_on_both_sides(self):
    for side in (1, -1):
      a = drive(lambda t, s=side: coming_over(t, s))
      first = np.argmax(a < 0.3 - 1e-9) * DT
      assert 1.0 < first < 2.5, first  # before the car is over the line (1.5 s after it starts moving)
      assert -EASE_MAX - 1e-9 <= a.min() < -0.1
      assert np.diff(a).min() >= -J_ON * DT - 1e-9

  def test_car_staying_in_its_lane(self):
    assert np.all(drive(lambda t: 3.4) == 0.3)
    assert np.all(drive(lambda t: 3.1 + 0.25 * np.sin(1.2 * t)) == 0.3)  # wandering

  def test_bend_is_not_a_cut_in(self):
    for curve in (0.004, -0.004):
      assert np.all(drive(lambda t: 3.4, curve=curve, v_rel=-3.0) == 0.3)

  def test_ignored_cars(self):
    assert np.all(drive(coming_over, d0=6.0, v_rel=0.0) == 0.3)  # right beside us
    assert np.all(drive(coming_over, d0=60.0, v_rel=0.0) == 0.3)  # far away
    assert np.all(drive(coming_over, v_rel=2.0) == 0.3)  # pulling away
    assert np.all(drive(coming_over, v=4.0) == 0.3)  # we are crawling
    assert np.all(drive(lambda t: coming_over(t), v_rel=-19.0, d0=39.0, t_end=2.0) == 0.3)  # nearly parked

  def test_never_in_our_own_lane_change(self):
    assert np.all(drive(coming_over, own=lambda t: t < 1.0) == 0.3)

  def test_nearer_lead_in_charge(self):
    assert np.all(drive(coming_over, lead=lambda t: (True, 12.0)) == 0.3)

  def test_hands_over_when_it_is_the_lead(self):
    a = drive(coming_over, lead=lambda t: (t > 2.6, 22.0 - 2.0 * t))
    assert a.min() < 0.0
    assert a[-1] == 0.3
    assert np.diff(a).max() <= J_RELEASE * DT + 1e-9  # no jump back

  def test_gas_wins_at_once(self):
    a = drive(coming_over, gas=lambda t: t > 2.6)
    k = int(2.6 / DT) + 2
    assert a[:k].min() < 0.0 and np.all(a[k:] == 0.3)

  def test_turns_back(self):
    a = drive(lambda t: 3.4 - 1.0 * np.clip(t - 1.0, 0.0, 1.2) + 1.0 * np.clip(t - 2.4, 0.0, 1.2), t_end=8.0)
    assert a.min() > -EASE_MAX - 1e-9 and a[-1] == 0.3

  def test_car_disappears(self):
    a = drive(coming_over, seen=lambda t: t < 2.4)
    assert a.min() < 0.3 and a[-1] == 0.3

  def test_never_softens_the_planner(self):
    assert np.all(drive(coming_over, a_target=-2.0) == -2.0)

  def test_no_radar_and_no_lines(self):
    c = CamryCutIn(DT)
    for _ in range(50):
      assert c.update(20.0, 0.5, [], None, False, 0.0, False, False) == 0.5
      assert c.update(20.0, 0.5, [(1, 20.0, 1.5, 0.0)], None, False, 0.0, False, False) == 0.5

  def test_switch_from_lines_to_path_is_not_movement(self):
    c, out = CamryCutIn(DT), []
    for k in range(80):
      center = road() if k < 40 else lane_center(X, X * 0 - 1.75, X * 0 + 1.75, [0.1] * 4, X, X * 0 - 0.9)
      out.append(c.update(20.0, 0.3, [(1, 20.0, 3.1, -1.0)], center, False, 0.0, False, False))
    assert np.all(np.array(out) == 0.3)
