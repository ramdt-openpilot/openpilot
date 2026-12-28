from openpilot.common.realtime import DT_MDL
from openpilot.sunnypilot.selfdrive.controls.lib.camry_lead_brake import (ARM_TIME, BLANK_TIME, CAM_ARM_AGE, CamryLeadBrake, J_ON,
                                                                          J_RELEASE, STOP_GAP, lead_stop_distance)


def drive(gap0, v0, vl0, a_lead, a_car_min=-2.05, tau=0.5, dead=0.3, t_end=25.0, on_camera=lambda t: False):
  """Closed loop: our car (Toyota's lag and braking ceiling) behind a lead braking at a_lead to a stop. The planner
  itself keeps asking +0.3 (it hasn't reacted yet) until walking pace, then finishes the stop at -1.0.
  on_camera(t): the radar has lost the lead and only the camera sees it, reading its braking low.
  Returns (closest gap, firmest request)."""
  lb = CamryLeadBrake(DT_MDL)
  x, v, a, xl, vl, t = 0.0, v0, 0.3, gap0, vl0, 0.0
  sent = []
  gmin, rmin = gap0, 0.0
  while t < t_end and not (v == 0.0 and vl == 0.0):
    base = 0.3 if v > 1.6 else -1.0
    cam = on_camera(t)
    req = lb.update(v, base, True, not cam, xl - x, vl, a_lead * (0.35 if cam else 1.0) if vl > 0 else 0.0, False)
    rmin = min(rmin, req)
    sent.append(req)
    cmd = sent[-int(dead / DT_MDL) - 1] if len(sent) > dead / DT_MDL else 0.3
    a += (max(cmd, a_car_min) - a) * DT_MDL / tau
    v = max(v + a * DT_MDL, 0.0)
    x += v * DT_MDL
    vl = max(vl + a_lead * DT_MDL, 0.0)
    xl += vl * DT_MDL
    gmin = min(gmin, xl - x)
    t += DT_MDL
  return gmin, rmin


class TestCamryLeadBrake:
  def test_lead_stop_distance(self):
    assert lead_stop_distance(30.0, 0.5, 0.0) == 30.0  # (nearly) stopped
    assert lead_stop_distance(30.0, 10.0, -0.2) is None  # not slowing to a stop
    assert abs(lead_stop_distance(30.0, 10.0, -2.0) - 55.0) < 1e-6

  def test_cruising_or_easing_lead_changes_nothing(self):
    for v_lead, a_lead in ((12.0, 0.0), (12.0, -0.4), (15.0, 0.5)):
      lb = CamryLeadBrake(DT_MDL)
      for _ in range(100):
        assert lb.update(12.0, 0.2, True, True, 30.0, v_lead, a_lead, False) == 0.2
      assert not lb.active

  def test_needs_a_radar_lead(self):
    lb = CamryLeadBrake(DT_MDL)
    for _ in range(60):
      assert lb.update(12.0, 0.2, True, False, 35.0, 11.0, -1.7, False) == 0.2

  def test_arms_after_arm_time_and_never_weaker(self):
    lb = CamryLeadBrake(DT_MDL)
    n = 0
    while not lb.active:
      a = lb.update(12.0, 0.2, True, True, 35.0, 11.0, -1.7, False)
      n += 1
      assert n < 50
      if not lb.active:
        assert a == 0.2
    assert n * DT_MDL >= ARM_TIME - 1e-6
    prev = a
    for _ in range(40):
      a = lb.update(12.0, 0.2, True, True, 35.0, 11.0, -1.7, False)
      assert a <= 0.2 and a >= prev - J_ON * DT_MDL - 1e-6
      prev = a
    assert a < -1.0
    assert lb.update(12.0, -3.0, True, True, 35.0, 11.0, -1.7, False) == -3.0  # a firmer planner target still wins

  def test_logged_pcs_case_stops_well_short(self):
    # route 00000d84 ~1:25: lead 35 m ahead at 11.8 m/s braking ~-1.7 to a stop, us at 12 m/s
    gap, req = drive(35.5, 12.0, 11.8, -1.7)
    assert gap > STOP_GAP - 1.5, gap
    assert req > -2.0, req  # steady, within what the car can deliver

  def test_logged_late_hard_stop_case_is_gentle(self):
    # route 00000d84 ~1:49: SUV 79 m ahead slowing from 11 m/s at ~-1.8, us at 12.8 m/s
    gap, req = drive(79.0, 12.8, 11.0, -1.8)
    assert gap > STOP_GAP - 1.5, gap
    assert req > -1.6, req  # the logged plan needed -2.4 at the end

  def test_highway_radar_blip_does_not_arm(self):
    # route 00000d7f ~46:25: a lead at 28.5 m/s read as braking at -4.3 m/s^2 for a second, its speed unchanged
    lb = CamryLeadBrake(DT_MDL)
    for _ in range(30):
      assert lb.update(30.0, 0.0, True, True, 67.0, 28.5, -4.3, False) == 0.0
    assert not lb.active
    lb = CamryLeadBrake(DT_MDL)  # a slow lead ahead at highway speed still counts (stopped traffic)
    for _ in range(30):
      lb.update(30.0, 0.0, True, True, 120.0, 5.0, -1.5, False)
    assert lb.active

  def test_lead_speeding_up_releases_gradually(self):
    lb = CamryLeadBrake(DT_MDL)
    for _ in range(40):
      a = lb.update(12.0, 0.2, True, True, 35.0, 11.0, -1.7, False)
    prev = a
    for _ in range(100):
      a = lb.update(12.0, 0.4, True, True, 35.0, 11.0, 0.5, False)
      assert a - prev <= J_RELEASE * DT_MDL + 1e-6
      prev = a
    assert a == 0.4 and not lb.active and not lb.releasing

  def test_gas_hands_back_at_once(self):
    lb = CamryLeadBrake(DT_MDL)
    for _ in range(40):
      lb.update(12.0, 0.2, True, True, 35.0, 11.0, -1.7, False)
    assert lb.update(12.0, 0.2, True, True, 35.0, 11.0, -1.7, True) == 0.2
    assert not lb.active and not lb.releasing


def armed(v=12.0, d=35.0, vl=11.0, a=-1.7, frames=40):
  lb = CamryLeadBrake(DT_MDL)
  for _ in range(frames):
    out = lb.update(v, 0.2, True, True, d, vl, a, False)
  assert lb.active
  return lb, out


class TestCameraCarriesOn:
  def test_short_radar_dropout_keeps_braking(self):
    # route 00000d98 ~5:02: radar -> camera for 0.45 s let go of the brakes
    lb, before = armed()
    d, vl = 35.0, 11.0
    for _ in range(9):
      d, vl = d + (vl - 12.0) * DT_MDL, vl - 1.7 * DT_MDL
      assert lb.update(12.0, 0.2, True, False, d - 0.8, vl - 0.3, -0.6, False) <= before + 0.15
      assert lb.active

  def test_flickering_radar_keeps_the_room(self):
    # the whole logged approach: 41 m behind at 13.4 m/s, the lead braking at ~-3 with the radar coming and going
    steady, _ = drive(41.0, 13.4, 12.9, -2.8)
    flicker, _ = drive(41.0, 13.4, 12.9, -2.8, on_camera=lambda t: t > 1.0 and (t % 0.7) < 0.35)
    assert flicker > steady - 1.0, (flicker, steady)

  def test_radar_gone_for_good_camera_finishes_the_stop(self):
    gap, req = drive(35.5, 12.0, 11.8, -1.7, on_camera=lambda t: t > 1.5)
    assert gap > STOP_GAP - 3.0, gap
    assert req > -2.8, req  # worst case: the camera reads a third of the braking until the end, so it firms up late

  def test_camera_cannot_start_a_slowdown_long_after_the_radar(self):
    lb = CamryLeadBrake(DT_MDL)
    for _ in range(20):
      lb.update(12.0, 0.2, True, True, 35.0, 12.0, 0.0, False)
    for _ in range(int(CAM_ARM_AGE / DT_MDL) + 1):
      lb.update(12.0, 0.2, True, False, 35.0, 12.0, 0.0, False)
    for _ in range(60):
      assert lb.update(12.0, 0.2, True, False, 35.0, 11.0, -1.7, False) == 0.2
    assert not lb.active

  def test_another_car_farther_on_lets_go_gradually(self):
    lb, prev = armed()
    for i in range(60):
      a = lb.update(12.0, 0.2, True, False, 60.0, 11.0, -1.7, False)
      assert a - prev <= J_RELEASE * DT_MDL + 1e-6
      prev = a
      if i * DT_MDL > BLANK_TIME + 0.05:
        assert not lb.active
    assert a == 0.2

  def test_camera_loses_it_too_lets_go(self):
    lb, _ = armed()
    lb.update(12.0, 0.2, False, False, 0.0, 0.0, 0.0, False)
    assert lb.active  # a single empty frame
    for _ in range(int(BLANK_TIME / DT_MDL) + 1):
      lb.update(12.0, 0.2, False, False, 0.0, 0.0, 0.0, False)
    assert not lb.active

  def test_radar_glitch_the_camera_disagrees_with_lets_go(self):
    # the radar read hard braking, then dropped out; the camera sees the car still doing its old speed
    lb, _ = armed(vl=11.0, a=-3.5)
    n = 0
    while lb.active:
      lb.update(12.0, 0.2, True, False, 35.0, 11.0, 0.0, False)
      n += 1
      assert n * DT_MDL < 0.8

  def test_lead_pulls_away_on_camera_lets_go(self):
    lb, _ = armed()
    vl = 11.0
    for _ in range(40):
      vl += 1.5 * DT_MDL
      lb.update(12.0, 0.2, True, False, 35.0, vl, 1.5, False)
    assert not lb.active

  def test_gas_on_camera_hands_back_at_once(self):
    lb, _ = armed()
    lb.update(12.0, 0.2, True, False, 35.0, 11.0, -0.6, False)
    assert lb.update(12.0, 0.2, True, False, 35.0, 11.0, -0.6, True) == 0.2
