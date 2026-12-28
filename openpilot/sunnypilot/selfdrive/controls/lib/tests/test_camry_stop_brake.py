import numpy as np

from openpilot.common.realtime import DT_MDL
from openpilot.sunnypilot.selfdrive.controls.lib.camry_stop_brake import (ARM_MIN_D, ARM_TIME, A_ARM_MAX, CamryStopBrake,
                                                                          J_RELEASE, MARGIN, plan_stop_distance)


def plan(v, d_stop):
  """Model plan from here: positions and speeds easing to a stop d_stop ahead (None: no stop, cruising at v)."""
  xs = np.linspace(0.0, max(d_stop, 0.0) if d_stop is not None else v * 10.0, 33)
  if d_stop is None:
    return xs, np.full(33, v)
  return xs, v * np.sqrt(np.clip(1.0 - xs / max(d_stop, 1e-3), 0.0, 1.0))


def late_ramp(t):
  """Like the model's request in route 00000d82 ~16:46: starts gentle, builds ~0.55 m/s^3 (here open loop)."""
  return max(-0.4 - 0.55 * t, -3.0)


def drive(use_stop_brake, v0=13.9, stop_at=57.3, a_car_min=-2.05, tau=0.5, t_end=20.0):
  """Closed loop: car with Toyota's lag and braking ceiling, model stop point fixed in the world. Returns stop position."""
  sb = CamryStopBrake(DT_MDL)
  x, v, a, t = 0.0, v0, 0.0, 0.0
  while t < t_end and v > 0.0:
    ma = late_ramp(t)
    xs, vs = plan(v, stop_at - x)
    cmd, _ = sb.update(v, ma, ma, False, xs, vs, False, 0.0) if use_stop_brake else (ma, False)
    a += (max(cmd, a_car_min) - a) * DT_MDL / tau
    v = max(v + a * DT_MDL, 0.0)
    x += v * DT_MDL
    t += DT_MDL
  return x


class TestCamryStopBrake:
  def test_plan_stop_distance(self):
    xs, vs = plan(10.0, 40.0)
    d = plan_stop_distance(xs, vs)
    assert d is not None and 35.0 < d <= 40.0
    assert plan_stop_distance(*plan(10.0, None)) is None

  def test_no_stop_in_plan_changes_nothing(self):
    sb = CamryStopBrake(DT_MDL)
    for _ in range(100):
      assert sb.update(15.0, -1.0, -1.0, False, *plan(15.0, None), False, 0.0) == (-1.0, False)

  def test_never_brakes_on_its_own(self):
    sb = CamryStopBrake(DT_MDL)
    for _ in range(100):  # a stop in the plan, but the model isn't braking for it
      assert sb.update(13.0, -0.1, -0.1, False, *plan(13.0, 50.0), False, 0.0) == (-0.1, False)
    assert not sb.active

  def test_arms_after_arm_time_and_brakes_firmer(self):
    sb = CamryStopBrake(DT_MDL)
    n = 0
    while not sb.active:
      a, _ = sb.update(13.9, -0.9, -0.9, False, *plan(13.9, 57.0), False, 0.0)
      n += 1
      assert n < 50
    assert abs(n * DT_MDL - ARM_TIME) < 2 * DT_MDL
    for _ in range(20):
      a, _ = sb.update(13.9, -0.9, -0.9, False, *plan(13.9, 57.0), False, 0.0)
    assert a < -1.8  # the steady decel toward MARGIN short of the stop, not the model's -0.9

  def test_never_weaker_than_the_model(self):
    rng = np.random.default_rng(0)
    sb = CamryStopBrake(DT_MDL)
    v, d = 12.0, 50.0
    for _ in range(400):
      ma = float(rng.uniform(-3.0, 0.5))
      a, _ = sb.update(v, ma, ma, False, *plan(v, d), False, 0.0)
      assert a <= ma + 1e-9 or sb.releasing
      v, d = max(v - 0.05, 0.0), max(d - v * DT_MDL, 0.0)

  def test_late_red_light_stops_near_the_models_point_not_far_past(self):
    # Open-loop late ramp through Toyota's lag and ceiling: the worst case. The model only saw the stop 57 m out at
    # 31 mph, so even a steady -2 can't reach MARGIN short; it should stop near the model's point, not ~10 m past.
    stop_at = 57.3
    plain = drive(False, stop_at=stop_at)
    ours = drive(True, stop_at=stop_at)
    assert plain > stop_at + 8.0, plain
    assert ours < stop_at + 1.5, ours

  def test_normal_stop_ends_about_margin_short(self):
    sb = CamryStopBrake(DT_MDL)
    x, v, a = 0.0, 10.0, 0.0
    stop_at = 60.0
    for _ in range(int(20 / DT_MDL)):
      d = stop_at - x
      ma = max(-v ** 2 / (2 * max(d, 0.5)), -3.0)  # the model brakes steadily toward its own point
      cmd, _ = sb.update(v, ma, ma, False, *plan(v, d), False, 0.0)
      a += (max(cmd, -2.05) - a) * DT_MDL / 0.5
      v = max(v + a * DT_MDL, 0.0)
      x += v * DT_MDL
    assert stop_at - MARGIN - 2.0 < x < stop_at - 1.0, x

  def test_lead_owns_the_stop(self):
    sb = CamryStopBrake(DT_MDL)
    for _ in range(60):
      assert sb.update(12.0, -1.0, -1.0, False, *plan(12.0, 40.0), True, 42.0) == (-1.0, False)
    assert not sb.active

  def test_sudden_close_stop_does_not_arm(self):
    sb = CamryStopBrake(DT_MDL)
    v = 15.0
    d = v ** 2 / (2 * (A_ARM_MAX + 0.5)) + MARGIN + v * 0.5  # needs more than A_ARM_MAX
    for _ in range(60):
      assert sb.update(v, -1.0, -1.0, False, *plan(v, d), False, 0.0) == (-1.0, False)

  def test_holds_when_stopped_then_hands_back_when_model_goes(self):
    sb = CamryStopBrake(DT_MDL)
    for _ in range(20):
      sb.update(10.0, -1.0, -1.0, False, *plan(10.0, 40.0), False, 0.0)
    assert sb.active
    for _ in range(40):  # stopped short; model coasting toward its own point
      a, stop = sb.update(0.0, -0.05, -0.05, False, *plan(0.0, 0.0), False, 0.0)
    assert sb.held and stop and a <= -0.5
    a, stop = sb.update(0.0, 0.6, 0.6, False, *plan(0.0, 0.0), False, 0.0)  # light green: model wants to go
    assert (a, stop) == (0.6, False) and not sb.active

  def test_gas_or_moving_hands_back_at_once(self):
    for gas, v in ((True, 0.0), (False, 1.5)):
      sb = CamryStopBrake(DT_MDL)
      for _ in range(20):
        sb.update(10.0, -1.0, -1.0, False, *plan(10.0, 40.0), False, 0.0)
      sb.update(0.0, -0.05, -0.05, False, *plan(0.0, 0.0), False, 0.0)
      assert sb.held
      assert sb.update(v, 0.1, 0.1, False, *plan(max(v, 0.1), 0.0), False, 0.0, gas) == (0.1, False)
      assert not sb.active

  def test_stop_vanishing_while_moving_releases_gradually_and_finishes(self):
    sb = CamryStopBrake(DT_MDL)
    for _ in range(30):
      a, _ = sb.update(12.0, -1.0, -1.0, False, *plan(12.0, 45.0), False, 0.0)
    assert a < -1.5
    prev = a
    outs = []
    for _ in range(100):  # light turned green: no stop in the plan, model speeding up
      a, _ = sb.update(12.0, 0.8, 0.8, False, *plan(12.0, None), False, 0.0)
      outs.append(a)
      assert a - prev <= J_RELEASE * DT_MDL + 1e-6
      prev = a
    assert outs[-1] == 0.8 and not sb.active and not sb.releasing  # reaches the model's (positive) request, not stuck

  def test_lead_pulling_away_does_not_own_the_stop(self):
    # route 00000d85 ~4:02: a car 30 m ahead carried on through the light while the model planned a stop at 63 m
    sb = CamryStopBrake(DT_MDL)
    for _ in range(20):
      sb.update(14.8, -0.8, -0.8, False, *plan(14.8, 62.0), True, 30.0, False, 16.0)
    assert sb.active
    sb = CamryStopBrake(DT_MDL)
    for _ in range(20):  # the same lead slowing for the light (slower than us) still owns it
      sb.update(14.8, -0.8, -0.8, False, *plan(14.8, 62.0), True, 30.0, False, 10.0)
    assert not sb.active

  def test_held_hands_back_on_a_gentle_go(self):
    # route 00000d84 ~9:53: at the green the model eased in at +0.05..0.3 with shouldStop off; the hold kept the car
    # stopped until the owner pressed the gas
    sb = CamryStopBrake(DT_MDL)
    for _ in range(20):
      sb.update(10.0, -1.0, -1.0, False, *plan(10.0, 40.0), False, 0.0)
    for _ in range(40):
      sb.update(0.0, -0.05, -0.05, True, *plan(0.0, 0.0), False, 0.0)
    assert sb.held
    assert sb.update(0.0, 0.03, 0.03, False, *plan(0.0, 0.0), False, 0.0)[0] <= -0.5  # not yet a go request
    a, stop = sb.update(0.0, 0.08, 0.08, False, *plan(0.0, 0.0), False, 0.0)
    assert (a, stop) == (0.08, False) and not sb.active
    sb2 = CamryStopBrake(DT_MDL)  # shouldStop still on: a small positive blip is not a go
    for _ in range(20):
      sb2.update(10.0, -1.0, -1.0, False, *plan(10.0, 40.0), False, 0.0)
    for _ in range(40):
      sb2.update(0.0, -0.05, -0.05, True, *plan(0.0, 0.0), False, 0.0)
    assert sb2.update(0.0, 0.08, 0.08, True, *plan(0.0, 0.0), False, 0.0)[0] <= -0.5 and sb2.held

  def test_close_stop_at_low_speed_is_left_to_the_model(self):
    # route 00000d88 ~26:10: the car ahead turned off and a stop 8 m ahead came into the plan at 7 mph; the model eased
    # to it at -0.7, this asked -1.85 (a jab). A stop closer than ARM_MIN_D when it appears is the model's to finish.
    sb = CamryStopBrake(DT_MDL)
    for _ in range(60):
      assert sb.update(3.3, -0.7, -0.7, False, *plan(3.3, ARM_MIN_D - 4.0), False, 0.0) == (-0.7, False)
    assert not sb.active
    sb = CamryStopBrake(DT_MDL)  # the same stop seen from farther away still arms
    for _ in range(20):
      sb.update(3.3, -0.7, -0.7, False, *plan(3.3, ARM_MIN_D + 4.0), False, 0.0)
    assert sb.active

  def test_model_point_pulled_in_at_the_end_does_not_grab_or_stop_early(self):
    # route 00000d87 ~19:10: in the last 2 s of a red-light stop the model moved its stop point 5 m toward the car;
    # chasing it asked -1.9 at walking pace and stopped ~2 m short of MARGIN short of the point.
    def run(pull_in):
      sb = CamryStopBrake(DT_MDL)
      x, v, a = 0.0, 10.0, 0.0
      stop_at = 60.0
      firmest_slow = 0.0
      for _ in range(int(25 / DT_MDL)):
        d = stop_at - x
        d_seen = d * 0.45 if (pull_in and v < 4.0) else d  # the model reports its point well short once we are slow...
        ma = max(-v ** 2 / (2 * max(d, 0.5)), -3.0) if v > 0.3 else -0.1  # ...while its own request stays gentle (log)
        cmd, _ = sb.update(v, ma, ma, False, *plan(v, d_seen), False, 0.0)
        if 0.5 < v < 4.0:
          firmest_slow = min(firmest_slow, cmd)
        a += (max(cmd, -2.05) - a) * DT_MDL / 0.5
        v = max(v + a * DT_MDL, 0.0)
        x += v * DT_MDL
      return x, firmest_slow
    x_plain, _ = run(False)
    x_pull, firmest = run(True)
    assert x_plain - x_pull < 1.0, (x_plain, x_pull)  # stops within a metre of where it stops with a steady point
    assert firmest > -1.6, firmest  # no grab at walking pace (the model itself asks about -1.1 there)

