from openpilot.sunnypilot.selfdrive.controls.lib.lead_follow_priority import (
  E2E_DISCOUNT_MAX, LeadFollowPriority, discount_target, lead_is_close)

DT = 0.05


def run(lfp, n, lead, a_mpc, a_e2e, stop=False):
  out = None
  for _ in range(n):
    out = lfp.update(lead, a_mpc, a_e2e, stop)
  return out


class TestLeadFollowPriority:
  def test_no_lead_no_change(self):
    lfp = LeadFollowPriority(DT)
    for a in (-2.0, -0.5, -0.1, 0.0, 0.8):
      assert run(lfp, 100, False, 0.0, a, True) == (a, True)

  def test_mild_model_brake_discounted_after_rise(self):
    lfp = LeadFollowPriority(DT)
    a, _ = run(lfp, 1, True, 0.0, -0.2)
    assert -0.2 < a < -0.2 + 0.1  # rises slowly
    a, _ = run(lfp, 200, True, 0.0, -0.2)
    assert abs(a - (-0.2 + E2E_DISCOUNT_MAX)) < 1e-3

  def test_hard_model_brake_untouched_and_drops_at_once(self):
    lfp = LeadFollowPriority(DT)
    run(lfp, 200, True, 0.0, -0.1)
    assert run(lfp, 1, True, 0.0, -1.0, True) == (-1.0, True)
    assert run(lfp, 1, True, 0.0, -2.5, True) == (-2.5, True)

  def test_discount_fades_between_soft_and_hard(self):
    assert discount_target(True, -0.3) == E2E_DISCOUNT_MAX
    assert discount_target(True, -1.0) == 0.0
    assert abs(discount_target(True, -0.65) - E2E_DISCOUNT_MAX / 2) < 1e-9
    assert discount_target(False, -0.1) == 0.0

  def test_model_stop_flag_kept_unless_lead_plan_lower(self):
    lfp = LeadFollowPriority(DT)
    # discounted model accel above the lead plan's: the lead plan is followed, the model's stop does not count
    assert run(lfp, 200, True, -0.2, -0.1, True)[1] is False
    # discounted model accel still the lowest: its stop counts
    assert run(lfp, 200, True, 1.0, -0.1, True)[1] is True
    # no lead: always counts
    assert LeadFollowPriority(DT).update(False, -2.0, -0.1, True)[1] is True

  def test_lead_losing_drops_discount_at_once(self):
    lfp = LeadFollowPriority(DT)
    run(lfp, 200, True, 0.0, -0.1)
    assert lfp.update(False, 0.0, -0.1, False) == (-0.1, False)

  def test_lead_is_close(self):
    assert lead_is_close(True, 30.0, 10.0, 12.0)
    assert not lead_is_close(False, 30.0, 10.0, 12.0)
    assert not lead_is_close(True, 80.0, 10.0, 12.0)  # beyond 3 s * 12 + 25 = 61 m
    assert not lead_is_close(True, 30.0, 15.0, 12.0)  # pulling away
    assert lead_is_close(True, 20.0, 0.0, 0.0)  # stopped lead at a stop


class TestRamDtFollowGap:
  def test_steady_headway_matches_factory_at_highway_speed(self):
    from openpilot.sunnypilot.selfdrive.controls.lib.lead_follow_priority import (
      MPC_STOP_DISTANCE, RAM_DT_FACTORY_GAPS, ram_dt_t_follow)
    for v in (20.0, 25.0, 30.0):
      for setting, gap in enumerate(RAM_DT_FACTORY_GAPS, start=1):
        t = ram_dt_t_follow(setting, v)
        assert abs((t * v + MPC_STOP_DISTANCE) / v - gap) < 1e-9  # the MPC's steady distance / speed

  def test_four_distinct_steps_in_order(self):
    from openpilot.sunnypilot.selfdrive.controls.lib.lead_follow_priority import ram_dt_t_follow
    for v in (5.0, 15.0, 25.0, 35.0):
      ts = [ram_dt_t_follow(s, v) for s in (1, 2, 3, 4)]
      assert ts == sorted(ts)
      if v >= 15.0:
        assert len(set(ts)) == 4

  def test_floor_and_unknown(self):
    from openpilot.sunnypilot.selfdrive.controls.lib.lead_follow_priority import (
      T_FOLLOW_MIN, ram_dt_follow_name, ram_dt_t_follow)
    assert ram_dt_t_follow(1, 0.0) == T_FOLLOW_MIN
    assert ram_dt_t_follow(0, 25.0) is None and ram_dt_t_follow(5, 25.0) is None
    assert ram_dt_follow_name(2) == "Standard Close" and ram_dt_follow_name(3) == "Standard" and ram_dt_follow_name(4) == "Relaxed" and ram_dt_follow_name(0) is None
