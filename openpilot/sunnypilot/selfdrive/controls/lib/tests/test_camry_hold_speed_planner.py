# Full planner (real MPC), closed loop on an open road where the model asks to lose speed. Needs a built openpilot (device).
import numpy as np

from opendbc.car import structs
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.sunnypilot.selfdrive.controls.lib.tests.test_lane_change_accel import PlannerSm, make_cp

T = np.array(ModelConstants.T_IDXS)


def drive(CP, hold=True, v0=30.0, set_v=35.0, e2e=-0.15, slower=0.0, lead=None, t_end=25.0, bend=0.0, ramp=None):
  """slower: how much slower the model's plan ends. lead: (gap, speed), keeps its speed."""
  # ramp: (metres ahead, curvature) of an off-ramp that is straight until there
  s = 0.0
  sm = PlannerSm(v_ego=v0, v_cruise_kph=set_v * 3.6, lead_one=lead, e2e=e2e)
  planner = LongitudinalPlanner(CP, structs.CarParamsSP(), init_v=v0)
  if not hold:
    planner.camry_hold_speed = None
  v, a, gap = v0, 0.0, lead[0] if lead else 0.0
  rows = []
  for t in np.arange(0.0, t_end, DT_MDL):
    sm.v_ego = float(v)
    sm['carState'].vEgo = float(v)
    md = sm['modelV2']
    md.position.x = [float(v * x) for x in T]
    md.position.y = [float(0.5 * bend * (v * x) ** 2 + (0.5 * ramp[1] * max(v * x - ramp[0] + s, 0.0) ** 2 if ramp else 0.0)) for x in T]
    md.velocity.x = [float(max(v - slower * x / 10.0, 0.0)) for x in T]
    if lead:
      sm.lead_one = (float(gap), float(lead[1]))
    sm.advance(0., float(t))
    planner.update(sm)
    a += (float(planner.output_a_target) - a) * DT_MDL / 0.5
    v = max(v + a * DT_MDL, 0.0)
    s += v * DT_MDL
    if lead:
      gap += (lead[1] - v) * DT_MDL
    rows.append((t, v, float(planner.output_a_target), gap, s))
  return np.array(rows)


class TestCamryHoldSpeedPlanner:
  CP = make_cp("toyota", "TOYOTA_CAMRY")

  def test_gets_back_to_the_set_speed(self):
    old, new = drive(self.CP, hold=False), drive(self.CP)
    assert old[-1, 1] < 28.0, old[-1, 1]  # drifts down without it
    assert abs(new[-1, 1] - 35.0) < 1.0 and new[:, 1].max() < 35.7, (new[-1, 1], new[:, 1].max())

  def test_gentle_bend_does_not_lose_speed(self):
    old, new = (drive(self.CP, hold=h, bend=1.65 / 900.0) for h in (False, True))
    assert old[-1, 1] < 28.0 and new[-1, 1] > 29.0, (old[-1, 1], new[-1, 1])

  def test_slows_for_an_off_ramp_by_itself(self):
    new = drive(self.CP, ramp=(400.0, 1 / 100), t_end=17.0, e2e=0.0)
    at = new[min(np.searchsorted(new[:, 4], 400.0), len(new) - 1)]
    assert at[1] < 17.5 and new[:, 2].min() > -3.1, (at, new[:, 2].min())  # 39 mph from 67

  def test_real_slowdown_is_not_held(self):
    old, new = (drive(self.CP, hold=h, e2e=-1.0, slower=12.0, t_end=8.0) for h in (False, True))
    assert np.allclose(old[:, 2], new[:, 2], atol=0.02)

  def test_following_is_unchanged(self):
    old, new = (drive(self.CP, hold=h, e2e=0.3, lead=(50.0, 28.0)) for h in (False, True))
    assert new[:, 3].min() > old[:, 3].min() - 1.0

  def test_only_camry_long_gets_it(self):
    assert LongitudinalPlanner(self.CP, structs.CarParamsSP(), init_v=0.).camry_hold_speed is not None
    assert LongitudinalPlanner(make_cp(), structs.CarParamsSP(), init_v=0.).camry_hold_speed is None
