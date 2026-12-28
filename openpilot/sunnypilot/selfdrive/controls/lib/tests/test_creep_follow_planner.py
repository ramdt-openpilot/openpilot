# Full planner (real MPC), closed loop at a red light. Needs a built openpilot (run on the device or a full build).
from opendbc.car import structs
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
from openpilot.sunnypilot.selfdrive.controls.lib.tests.test_lane_change_accel import PlannerSm, make_cp

DT = DT_MDL


def frames(s):
  return int(round(s / DT))


def queue_at_red(CP, lead_speed=1.5, lead_move_at=3.0, lead_move_for=2.5, t_end=14.0, lead_gone_at=None):
  """Closed loop at a red light: stopped 4.9 m behind a radar lead, the model keeps its stop flag. The lead creeps
  forward at lead_speed for lead_move_for s, then stops again (or leaves the radar at lead_gone_at)."""
  sm = PlannerSm(v_ego=0.0, v_cruise_kph=77.0, lead_one=None, e2e=-0.05)
  sm['modelV2'].action.shouldStop = True
  sm['modelV2'].position.x = [0.0] * len(sm['modelV2'].position.x)
  sm['modelV2'].velocity.x = [0.0] * len(sm['modelV2'].velocity.x)
  sm['controlsState'].longControlState = 3  # stopping
  planner = LongitudinalPlanner(CP, structs.CarParamsSP(), init_v=0.0)
  ego, v, lead_x, out = 0.0, 0.0, 4.9, 0.0
  rows = []
  for i in range(frames(t_end)):
    t = i * DT
    lv = lead_speed if lead_move_at <= t < lead_move_at + lead_move_for else 0.0
    lead_x += lv * DT
    present = lead_gone_at is None or t < lead_gone_at
    sm.v_ego = float(v)
    cs = sm['carState']
    cs.vEgo, cs.standstill = float(v), bool(v < 0.01)
    sm.lead_one = (float(lead_x - ego), float(lv)) if present else None
    sm.advance(0., 0.)
    sm['radarState'].leadOne.radar = present
    planner.update(sm)
    a, stop = float(planner.output_a_target), bool(planner.output_should_stop)
    # longcontrol: with the stop flag it ramps the output down at 1 m/s^2 per s toward stopAccel (-2), else follows a
    out = max(min(out, 0.0) - 1.0 * DT, -2.0) if stop else a
    v = max(0.0, v + out * DT)
    ego += v * DT
    rows.append((t, v, ego, lead_x - ego, a, stop))
  return rows


STOP_GAP = 4.9  # as on route 00000d7a at 34:37


class TestCreepFollowPlanner:
  def test_camry_moves_up_and_keeps_the_gap_it_stopped_at(self):
    rows = queue_at_red(make_cp("toyota", "TOYOTA_CAMRY"))  # the car ahead moves up 3.75 m
    assert all(r[5] for r in rows if r[0] < 3.0)  # held while the car ahead is still
    assert 0.5 < max(r[1] for r in rows) < 2.1  # moved up at walking pace
    assert 2.5 < rows[-1][2] <= 3.75  # never further than the car ahead moved
    assert abs(rows[-1][3] - STOP_GAP) < 0.6  # back at the gap it pulled up at
    assert min(r[3] for r in rows) > STOP_GAP - 0.5
    assert rows[-1][1] == 0.0 and rows[-1][5]  # stopped again behind it

  def test_long_creep_like_route_d7a(self):
    rows = queue_at_red(make_cp("toyota", "TOYOTA_CAMRY"), lead_speed=1.7, lead_move_for=6.0, t_end=20.0)  # 10.2 m
    assert abs(rows[-1][3] - STOP_GAP) < 0.6
    assert min(r[3] for r in rows) > STOP_GAP - 0.5
    assert rows[-1][1] == 0.0 and rows[-1][5]

  def test_small_roll_forward_does_not_move_us(self):
    rows = queue_at_red(make_cp("toyota", "TOYOTA_CAMRY"), lead_speed=0.5, lead_move_for=1.6)  # 0.8 m
    assert max(r[2] for r in rows) < 0.05

  def test_lead_turning_away_stops_the_creep(self):
    rows = queue_at_red(make_cp("toyota", "TOYOTA_CAMRY"), lead_speed=3.0, lead_move_for=8.0, lead_gone_at=5.0, t_end=12.0)
    assert rows[-1][1] == 0.0 and rows[-1][5]
    assert rows[-1][2] < 5.0  # stopped well short of where the car ahead turned off

  def test_other_cars_unchanged(self):
    # (the Ram 1500 already moves up behind a lead through lead_follow_priority; the Ram HD and other Toyotas do not)
    for cp in (make_cp("toyota", "TOYOTA_RAV4"), make_cp()):
      rows = queue_at_red(cp)
      assert max(r[2] for r in rows) == 0.0
