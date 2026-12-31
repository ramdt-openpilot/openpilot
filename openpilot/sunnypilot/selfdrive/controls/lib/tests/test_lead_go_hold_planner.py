# Full planner (real MPC): a green light with the car ahead still standing, as on route 00000d8b at 447.5 s.
import pytest

from opendbc.car import structs
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
from openpilot.sunnypilot.selfdrive.controls.lib.tests.test_lane_change_accel import PlannerSm, make_cp


def green_behind_lead(CP, hold=True, lead_go_at=3.0, gap=4.7, green_at=1.5, t_end=6.0):
  """At green_at the model asks to go and forecasts the lead pulling away; the lead really moves at lead_go_at."""
  sm = PlannerSm(v_ego=0.0, v_cruise_kph=60.0, lead_one=(gap, 0.0), e2e=-0.05)
  sm['modelV2'].action.shouldStop = True
  sm['carState'].standstill = True
  planner = LongitudinalPlanner(CP, structs.CarParamsSP(), init_v=0.0)
  if not hold:
    planner.lead_go_hold = None
  rows, lead_x, lv = [], gap, 0.0
  for i in range(round(t_end / DT_MDL)):
    t = i * DT_MDL
    if t >= green_at:
      sm['modelV2'].action.shouldStop = False
      sm['modelV2'].action.desiredAcceleration = 0.8
    lv = min(lv + 1.5 * DT_MDL, 10.0) if t >= lead_go_at else 0.0
    lead_x += lv * DT_MDL
    sm.lead_one = (float(lead_x), float(lv))
    sm.advance(0., 0.)
    if t >= green_at:  # the model forecasts the standing lead pulling away
      sm['modelV2'].leadsV3[0].a = [1.8] * len(sm['modelV2'].leadsV3[0].a)
      sm['modelV2'].leadsV3[0].v = [1.8 * x for x in sm['modelV2'].leadsV3[0].t]
    planner.update(sm)
    rows.append((t, float(planner.output_a_target), bool(planner.output_should_stop), lv))
  return rows


class TestLeadGoHoldPlanner:
  @pytest.mark.parametrize("gap", [4.7, 7.5])
  def test_ram_waits_for_the_lead_then_goes(self, gap):
    rows = green_behind_lead(make_cp("chrysler", "RAM_1500_5TH_GEN"), gap=gap)
    assert all(stop and a <= 0.0 for t, a, stop, _ in rows if 0.6 < t < 3.0)
    go = next(t for t, a, stop, _ in rows if t >= 3.0 and not stop)
    assert go - 3.0 < 0.6  # soon after the lead starts
    assert rows[-1][1] > 0.3 and not rows[-1][2]

  def test_without_the_hold_it_goes_first(self):
    # guards that the test above reproduces the problem. Since v2027.001.000 sunnypilot's own MPC ignores the model's
    # forecast within about 6 m of a standing lead, so the 4.7 m of that route no longer shows it; 7.5 m still does.
    rows = green_behind_lead(make_cp("chrysler", "RAM_1500_5TH_GEN"), hold=False, gap=7.5)
    assert any(a > 0.1 and not stop for t, a, stop, _ in rows if 1.5 < t < 3.0)

  @pytest.mark.parametrize("brand,name", [("toyota", "TOYOTA_CAMRY"), ("chrysler", "RAM_HD_5TH_GEN")])
  def test_other_cars_unchanged(self, brand, name):
    assert LongitudinalPlanner(make_cp(brand, name), structs.CarParamsSP(), init_v=0.0).lead_go_hold is None
