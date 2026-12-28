from openpilot.sunnypilot.selfdrive.controls.lib.lead_go_hold import LeadGoHold

DT = 0.05


def run(h, t, v=0.0, present=True, d=4.7, vl=0.0, go=False):
  return [h.update(v, present, d, vl, go) for _ in range(round(t / DT))]


class TestLeadGoHold:
  def test_holds_behind_a_standing_lead_until_it_moves(self):
    h = LeadGoHold(DT)
    assert not any(run(h, 0.4))
    assert all(run(h, 60.0, vl=0.06)[5:])  # the most a standing lead read on the owner's truck
    out = run(h, 0.5, vl=0.5)
    assert out[0] and not any(out[1:])  # second frame of real movement

  def test_one_noisy_frame_does_not_release(self):
    h = LeadGoHold(DT)
    run(h, 2.0)
    assert run(h, DT, vl=0.8) == [True]
    assert all(run(h, 2.0))

  def test_gap_growth_releases_when_speed_reads_zero(self):
    h = LeadGoHold(DT)
    run(h, 2.0)
    assert all(run(h, 1.0, d=5.5))
    assert not any(run(h, 1.0, d=6.3))

  def test_lead_that_rolls_and_stops_again_is_held_again(self):
    h = LeadGoHold(DT)
    run(h, 2.0)
    assert not run(h, 0.5, vl=0.6, d=5.2)[-1]
    out = run(h, 2.0, d=5.6)
    assert not out[0] and out[-1]

  def test_lead_creeps_up_at_the_red_then_stands(self):
    # route 00000d8e, 1071-1149 s: closest gap 3.7 m, the lead crept to 5.7 m and stood; the green came 5 s later
    h = LeadGoHold(DT)
    run(h, 5.0, d=3.74)
    assert not run(h, 3.0, d=5.0, vl=0.4)[-1]
    out = run(h, 6.0, d=5.73)
    assert not out[0] and all(out[25:])
    assert not run(h, 0.5, d=5.9, vl=0.6)[-1]  # and it still goes with the lead

  def test_driver_and_moving_and_no_lead(self):
    h = LeadGoHold(DT)
    run(h, 2.0)
    assert not any(run(h, 0.2, go=True))
    assert not any(run(h, 0.9))  # a tap on the gas is not undone at once
    assert not any(run(LeadGoHold(DT), 5.0, v=1.0))
    assert not any(run(LeadGoHold(DT), 5.0, present=False))
    assert not any(run(LeadGoHold(DT), 5.0, d=14.0))  # a car across the intersection

  def test_lead_dropout(self):
    h = LeadGoHold(DT)
    run(h, 2.0)
    assert all(run(h, 0.45, present=False))
    assert not any(run(h, 1.0, present=False)[2:])  # it has left: the plan decides
