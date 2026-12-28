from types import SimpleNamespace

from openpilot.sunnypilot.selfdrive.controls.lib.creep_follow import (
  ARM_GAP, BRAKE_DELAY, CLOSE_FROM, CLOSE_GAP, CLOSE_MAX, CLOSE_WAIT, CREEP_ACCEL, CREEP_SPEED, END_DECEL, FAR_ARM_GAP,
  FOLLOW_MEMORY, LEAD_GO, MAX_TRAVEL, MIN_GAP, RADAR_HOLD, START_GAP, STOP_TIME, CreepFollow, is_camry_long)

DT = 0.05  # DT_MDL


def make_cp(brand="chrysler", fingerprint="RAM_HD_5TH_GEN", long=True):
  return SimpleNamespace(brand=brand, carFingerprint=fingerprint, openpilotLongitudinalControl=long)


def frames(s):
  return int(round(s / DT))


def step(c, n, v=0.0, lead=True, radar=True, d=5.0, vl=0.0, brake=False, a_e2e=-0.05, stop=True):
  out = None
  for _ in range(n):
    out = c.update(v, lead, radar, d, vl, brake, a_e2e, stop)
  return out


def armed_at(d=5.0):
  c = CreepFollow(DT)
  assert step(c, frames(STOP_TIME) + 1, d=d) is None
  return c


def rolls_on_to(c, d):
  """The car ahead rolls on from 5 m to d at 3 m/s while we have not moved yet."""
  gap = 5.0
  while gap < d:
    gap = min(gap + 3.0 * DT, d)
    out = step(c, 1, d=gap, vl=3.0)
  return out


def creep_with_lag(gap0, lead_profile, t_end=20.0, lag=BRAKE_DELAY):
  """Closed loop with a car that does what it was asked `lag` seconds later (the Toyota's brake delay), and a lead
  moving per lead_profile(t) -> speed. Returns (final gap, closest gap while moving, distance we moved)."""
  c = armed_at(gap0)
  x = v = t = 0.0
  xl = gap0
  queue = [0.0] * int(round(lag / DT))
  closest = gap0
  while t < t_end:
    vl = lead_profile(t)
    out = c.update(v, True, True, xl - x, vl, False, -0.05, True)
    queue.append(out[0] if out is not None else -2.0 if v > 0.0 else 0.0)
    a = queue.pop(0)
    v = max(0.0, v + a * DT)
    x += v * DT
    xl += vl * DT
    t += DT
    if v > 0.0:
      closest = min(closest, xl - x)
  return xl - x, closest, x


def follow_to_a_stop(gap, brake=False):
  """Follow a car the radar has, both slowing from 6 m/s, until we stand `gap` behind it."""
  c = CreepFollow(DT)
  n = frames(6)
  for i in range(n):
    v = 6.0 * (1 - i / n)
    assert c.update(v, True, True, gap + v, v, brake and v < 2.0, -0.4, False) is None
  return c


def close_up(gap, lead_profile=lambda t: 0.0, camera=(0.55, 0.75), t_end=40.0, a_e2e=-0.14):
  """Closed loop after follow_to_a_stop. The camera reads short, more so at rest (`camera`: at rest, moving), and the
  radar's car is only the lead while the two agree as in radard. Returns (final gap, closest gap moving, distance moved)."""
  c = follow_to_a_stop(gap)
  x = v = t = 0.0
  xl = closest = gap
  queue = [0.0] * int(round(BRAKE_DELAY / DT))
  while t < t_end:
    vl = lead_profile(t)
    true = xl - x
    cam = true * (camera[1] if v > 0.3 else camera[0])
    radar = abs(true - cam) < max(cam * 0.25, 5.0)
    out = c.update(v, True, radar, true if radar else cam, vl, False, a_e2e, True)
    queue.append(out[0] if out is not None else -2.0 if v > 0.0 else 0.0)
    v = max(0.0, v + queue.pop(0) * DT)
    x += v * DT
    xl += vl * DT
    t += DT
    if v > 0.0:
      closest = min(closest, xl - x)
  return xl - x, closest, x


class TestCloseUp:
  def test_closes_a_wide_gap_like_route_d94(self):
    final, closest, moved = close_up(15.2)
    assert moved > 7.0 and final < CLOSE_GAP + 2.0
    assert closest > CLOSE_GAP - 0.3

  def test_camera_that_stays_short_stops_us_early_never_late(self):
    final, closest, moved = close_up(15.2, camera=(0.55, 0.55))
    assert moved > 0.5 and closest > CLOSE_GAP
    assert final * 0.55 > CLOSE_GAP - 0.5  # not closer than CLOSE_GAP by the camera either

  def test_every_wide_gap_ends_no_closer_than_the_target(self):
    for gap in (CLOSE_FROM + 0.2, 11.0, 13.0, CLOSE_MAX - 0.2):
      for camera in ((1.0, 1.0), (0.8, 0.9), (0.55, 0.75)):
        assert close_up(gap, camera=camera)[1] > CLOSE_GAP - 0.3

  def test_car_ahead_moves_up_and_stops_dead_meanwhile(self):
    final, closest, _ = close_up(13.0, lambda t: 1.0 if 4.0 < t < 7.0 else 0.0, camera=(1.0, 1.0))
    assert closest > CLOSE_GAP - 0.3 and final < CLOSE_GAP + 2.0

  def test_waits_until_both_stand_still(self):
    c = follow_to_a_stop(13.0)
    assert step(c, frames(CLOSE_WAIT) - 3, d=13.0) is None
    assert step(c, 5, d=13.0) is not None

  def test_normal_stop_keeps_its_gap(self):
    for gap in (4.6, 6.9, 8.8):
      assert close_up(gap, camera=(1.0, 1.0))[2] == 0.0

  def test_car_across_the_intersection_never_starts_it(self):
    for v in (0.0, 5.0):  # already standing there, whether we saw it while still driving or not
      c = CreepFollow(DT)
      for i in range(frames(4)):
        step(c, 1, v=v * (1 - i / frames(4)), d=14.0 + v)
      assert step(c, frames(20), d=14.0) is None and c.stop_gap != CLOSE_GAP

  def test_farther_than_the_limit(self):
    assert close_up(CLOSE_MAX + 0.5, camera=(1.0, 1.0))[2] == 0.0

  def test_another_car_takes_its_place(self):
    # ours leaves through the light, the next car the radar or the camera gives stands beyond it
    for gap in (5.0, 8.0, 10.0):
      for radar in (True, False):
        c = follow_to_a_stop(gap)
        assert step(c, frames(STOP_TIME) + 1, d=gap) is None
        assert step(c, frames(20), d=15.0, radar=radar) is None, (gap, radar)
    c = follow_to_a_stop(13.0)
    step(c, 1, lead=False)
    assert step(c, frames(20), d=13.0) is None

  def test_another_car_while_moving_stops_us(self):
    c = armed_at(5.0)
    assert step(c, 1, d=7.0, vl=0.5) == (CREEP_ACCEL, False)
    a, stop = step(c, 1, v=0.8, d=14.0)
    assert a <= -END_DECEL and not stop
    step(c, 1, v=0.2, d=14.0)
    assert step(c, frames(20), v=0.0, d=14.0) is None and not c.armed

  def test_held_by_the_light(self):
    c = follow_to_a_stop(13.0)
    assert step(c, frames(20), d=13.0, a_e2e=-0.45) is None  # 00000d93, 00000d94 8:42: first in line on Chronos

  def test_driver_chose_the_gap(self):
    c = follow_to_a_stop(13.0, brake=True)
    assert step(c, frames(20), d=13.0) is None

  def test_brake_stops_the_close_up_for_good(self):
    c = follow_to_a_stop(13.0)
    assert step(c, frames(CLOSE_WAIT) + 2, d=13.0) is not None
    assert step(c, 1, v=0.5, d=12.5, brake=True) is None
    assert step(c, frames(20), d=12.0) is None


class TestCreepFollow:
  def test_short_stopped_gap_is_raised_to_the_floor(self):
    c = armed_at(2.4)  # route 00000d7b 25.9: stopped 2.4 m behind
    assert c.stop_gap == MIN_GAP
    assert step(c, 1, d=MIN_GAP + START_GAP - 0.1, vl=0.5) is None  # the car ahead must open up past the floor first

  def test_slowing_lead_with_brake_delay_like_route_d7b(self):
    # 00000d7b 25.94: lead crept at up to 1 m/s then slowed to 0.1 m/s; the first version stopped 1.8 m behind
    def lead(t):
      return 1.0 if t < 3.0 else max(0.1, 1.0 - (t - 3.0) * 0.6) if t < 6.0 else 0.0
    final, closest, moved = creep_with_lag(4.0, lead)
    assert moved > 1.0  # it did move up
    assert closest > 4.0 - 0.3 and final > 4.0 - 0.3  # never ends inside the gap it stopped at (car brakes 0.8 s late)
    assert final < 4.0 + 2.5  # and does not hang far back

  def test_lead_stopping_dead_with_brake_delay(self):
    final, closest, _ = creep_with_lag(5.0, lambda t: 1.0 if t < 4.0 else 0.0)
    assert closest > 5.0 - 0.5


  def test_needs_a_full_stop_behind_the_car_first(self):
    c = CreepFollow(DT)
    assert step(c, frames(5), v=1.5, d=8.0, vl=1.0) is None  # still rolling toward the stop: planner as usual
    c = CreepFollow(DT)
    step(c, frames(STOP_TIME) - 3, d=5.0)
    assert step(c, 1, d=7.0, vl=1.0) is None  # the car ahead moved before we had settled: no stopped gap yet
    c = armed_at(5.0)
    assert c.armed and c.stop_gap == 5.0

  def test_keeps_the_gap_we_stopped_at(self):
    c = armed_at(4.9)
    assert step(c, 1, d=4.9 + START_GAP - 0.1, vl=0.5) is None  # a small roll forward does not move us
    a, stop = step(c, 1, d=4.9 + START_GAP + 0.5, vl=1.0)
    assert a == CREEP_ACCEL and not stop  # it moved more: follow, gently
    a, stop = step(c, 1, v=1.0, d=4.9 + 0.5, vl=0.0)  # nearly back at the stopped gap with the car ahead stopped
    assert a < 0.0 and not stop
    a, stop = step(c, 1, v=0.2, d=4.9, vl=0.0)
    assert a < 0.0 and stop  # arrives at the gap: longcontrol brings it to a stop
    assert step(c, 1, v=0.0, d=4.9) is None  # stopped: planner holds as usual
    assert c.armed and c.stop_gap == 4.9  # same gap kept for the next move in this queue

  def test_never_gains_on_the_car_ahead_when_closer_than_the_gap(self):
    c = armed_at(5.0)
    step(c, 1, d=7.0, vl=1.0)
    assert step(c, 1, v=1.5, d=4.8, vl=0.5)[0] < 0.0
    assert step(c, 1, v=1.0, d=4.5, vl=1.0)[0] <= 0.0

  def test_speed_and_accel_capped(self):
    c = armed_at(5.0)
    rolls_on_to(c, 30.0)
    assert step(c, 1, v=0.5, d=30.0, vl=3.5)[0] == CREEP_ACCEL
    assert step(c, 1, v=CREEP_SPEED, d=30.0, vl=3.5)[0] <= 0.0

  def test_only_a_radar_lead_close_behind_which_we_stopped(self):
    for lead, radar, d in ((True, False, 5.0), (False, True, 5.0), (True, True, ARM_GAP + 1.0)):
      c = CreepFollow(DT)
      step(c, frames(3), lead=lead, radar=radar, d=d)
      assert step(c, 5, lead=lead, radar=radar, d=d + 3.0, vl=1.0) is None

  def test_lead_leaving_finishes_with_a_stop(self):
    for kw in ({"lead": False}, {"vl": LEAD_GO + 0.5}):
      c = armed_at(5.0)
      step(c, 1, d=7.0, vl=1.0)
      a, stop = step(c, 1, v=1.5, **{"d": 9.0, "vl": 1.0, **kw})
      assert a <= -END_DECEL and not stop
      a, stop = step(c, 1, v=0.2, **{"d": 9.0, "vl": 1.0, **kw})
      assert a <= -END_DECEL and stop
      assert step(c, 1, v=0.0, d=9.0) is None
      assert not c.armed  # needs a fresh full stop behind a car

  def test_lead_going_and_model_going_hands_back(self):
    c = armed_at(5.0)
    step(c, 1, d=7.0, vl=1.0)
    assert step(c, 1, v=1.5, d=10.0, vl=LEAD_GO + 1.0, a_e2e=1.0, stop=False) is None  # green: normal launch
    assert not c.armed

  def test_model_braking(self):
    c = armed_at(5.0)
    assert step(c, 1, d=7.0, vl=1.0, a_e2e=-0.8) is None  # at a stop: the model sees a reason to stay
    assert step(c, 1, d=7.0, vl=1.0) == (CREEP_ACCEL, False)
    assert step(c, 1, v=1.0, d=7.5, vl=1.0, a_e2e=-1.5) == (-1.5, False)  # moving: finish, as hard as the model asks

  def test_brake_ends_it_until_the_next_stop(self):
    c = armed_at(5.0)
    step(c, 1, d=7.0, vl=1.0)
    assert step(c, 1, v=0.5, d=7.0, vl=1.0, brake=True) is None
    assert step(c, 5, v=0.0, d=8.0, vl=1.0) is None
    assert not c.armed
    step(c, frames(STOP_TIME) + 1, d=6.0)  # stopped behind the car again: the new gap is the one to keep
    assert c.armed and c.stop_gap == 6.0

  def test_travel_capped_per_creep(self):
    c = armed_at(5.0)
    rolls_on_to(c, 12.0)
    moved, v = 0.0, CREEP_SPEED
    while True:
      a, _ = step(c, 1, v=v, d=12.0, vl=CREEP_SPEED)
      if a <= -END_DECEL:
        break
      moved += v * DT
      assert moved < MAX_TRAVEL
    assert MAX_TRAVEL - 2.0 < moved + v * v / (2.0 * END_DECEL) <= MAX_TRAVEL + 0.2  # room to stop inside the allowance

  def test_radar_dropout_keeps_creeping_on_the_camera(self):
    c = armed_at(5.0)
    step(c, 1, d=7.0, vl=1.0)
    for radar in (False, False, True, False):  # flickering radar, the camera still has the car
      a, stop = step(c, frames(RADAR_HOLD) + 2, v=0.5, radar=radar, d=9.0, vl=1.0)
      assert a > -END_DECEL and not stop

  def test_camera_shorter_than_radar_is_used(self):
    c = armed_at(5.0)
    rolls_on_to(c, 12.0)
    a_radar, _ = step(c, 1, v=0.8, d=6.6, vl=0.5)
    c2 = armed_at(5.0)
    rolls_on_to(c2, 12.0)
    step(c2, 1, v=0.8, d=12.0, vl=0.5)
    a_cam, _ = step(c2, 1, v=0.8, radar=False, d=6.6, vl=0.5)  # radar would still say ~12 m: the camera wins
    assert abs(a_cam - a_radar) < 0.05

  def test_rolled_on_while_we_stopped_like_route_d7d(self):
    # crawling 6.2 m behind a car, the model stops us for the light, the car rolls on to 18 m and stops there
    c = CreepFollow(DT)
    assert step(c, frames(2), v=0.4, d=6.2, vl=1.3) is None
    x, xl, v = 0.0, 6.2, 0.0
    moved, closest = False, 99.0
    for i in range(frames(30)):
      t = i * DT
      vl = 1.3 if t < 8.0 else 0.0
      radar = not (12.0 < t < 20.0)  # the radar drops the stopped car for a while
      out = c.update(v, True, radar, (xl - x) if radar else (xl - x) * 0.75, vl, False, -0.03, True)
      a = out[0] if out is not None else (-2.0 if v > 0 else 0.0)
      v = max(0.0, v + a * DT)
      x += v * DT
      xl += vl * DT
      if v > 0:
        moved = True
        closest = min(closest, xl - x)
    assert c.stop_gap == 6.2 and moved
    assert v == 0.0 and 6.0 < xl - x < 9.5, xl - x  # closed back up (the camera's short reading may stop us early)
    assert closest >= 6.2 - 0.3

  def test_far_car_we_never_followed_does_not_arm(self):
    for gap in (12.0, FAR_ARM_GAP - 1.0):
      c = CreepFollow(DT)
      step(c, frames(3), d=gap)  # first in line, a car waiting across the intersection
      assert step(c, 5, d=gap + 3.0, vl=1.0) is None and not c.armed

  def test_follow_memory_expires(self):
    c = CreepFollow(DT)
    step(c, frames(2), v=0.4, d=6.0, vl=1.0)
    step(c, frames(FOLLOW_MEMORY) + 5, v=0.4, d=ARM_GAP + 2.0, vl=1.0)  # a long time farther back
    step(c, frames(3), d=14.0)
    assert not c.armed

  def test_camry_only(self):
    assert is_camry_long(make_cp("toyota", "TOYOTA_CAMRY"))
    assert not is_camry_long(make_cp("toyota", "TOYOTA_CAMRY", long=False))
    assert not is_camry_long(make_cp("toyota", "TOYOTA_RAV4"))
    assert not is_camry_long(make_cp())  # Ram HD
    assert not is_camry_long(make_cp("chrysler", "RAM_1500_5TH_GEN"))
