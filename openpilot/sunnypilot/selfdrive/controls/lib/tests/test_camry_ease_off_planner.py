# Full planner (real MPC), closed loop behind a car that pulls away and brakes again. Needs a built openpilot (device).
import numpy as np

from openpilot.cereal import log
from opendbc.car import structs
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
from openpilot.sunnypilot.selfdrive.controls.lib.tests.test_lane_change_accel import PlannerSm, make_cp

Personality = log.LongitudinalPersonality


def drive(CP, lead_a, ease_off=True, gap0=11.0, v0=3.5, vl0=4.0, t_end=14.0, personality=Personality.standard, e2e=1.3):
  """lead_a(t): the lead's accel. The car answers gas after 0.3 s, and brakes slowly at low speed as the saved drives show."""
  sm = PlannerSm(v_ego=v0, v_cruise_kph=80.0, lead_one=(gap0, vl0), e2e=e2e)
  sm['selfdriveState'].personality = personality
  planner = LongitudinalPlanner(CP, structs.CarParamsSP(), init_v=v0)
  if not ease_off:
    planner.camry_ease_off = None
  gap, v, a, vl, sent, rows = gap0, v0, 0.0, vl0, [], []
  for t in np.arange(0.0, t_end, DT_MDL):
    al = lead_a(t) if vl > 0 or lead_a(t) > 0 else 0.0
    sm.v_ego = float(v)
    sm['carState'].vEgo, sm['carState'].standstill = float(v), bool(v < 0.01)
    sm.lead_one = (float(gap), float(vl))
    sm.advance(0., float(t))
    lead = sm['radarState'].leadOne
    lead.aLeadK, lead.radar = float(al), True
    planner.update(sm)
    sent.append(float(planner.output_a_target))
    braking = sent[-1] < 0 and a < 0.05
    req = sent[max(len(sent) - (12 if braking else 6) - 1, 0)]
    a += (max(req, -2.5) - a) * DT_MDL / (1.1 if req < -0.1 else 0.35)
    v = max(v + a * DT_MDL, 0.0)
    vl = max(vl + al * DT_MDL, 0.0)
    gap += (vl - v) * DT_MDL
    rows.append((t, gap, v, sent[-1]))
  return np.array(rows)


def pull_away_then_brake(t):
  return 1.0 if t < 2.7 else (-1.5 if t < 5.7 else 0.0)


class TestCamryEaseOffPlanner:
  CP = make_cp("toyota", "TOYOTA_CAMRY")

  def test_keeps_more_room_when_the_lead_slows_again(self):
    old, new = drive(self.CP, pull_away_then_brake, ease_off=False), drive(self.CP, pull_away_then_brake)
    assert new[:, 1].min() >= old[:, 1].min() + 1.0, (new[:, 1].min(), old[:, 1].min())
    assert new[:, 3].min() >= old[:, 3].min() - 0.1  # and brakes no harder

  def test_normal_launch_is_about_as_quick(self):
    def launch(t):
      return 1.2 if t < 6 else 0.0

    old, new = drive(self.CP, launch, ease_off=False), drive(self.CP, launch)
    assert new[-1, 2] > old[-1, 2] - 0.7, (new[-1, 2], old[-1, 2])
    assert new[:, 1].max() < old[:, 1].max() + 5.0

  def test_relaxed_leaves_more_room_than_standard(self):
    gaps = [drive(self.CP, lambda t: 0.0, gap0=30.0, v0=13.0, vl0=13.0, t_end=40.0, personality=p)[-1, 1]
            for p in (Personality.standard, Personality.relaxed)]
    assert 2.0 < gaps[1] - gaps[0] < 6.0, gaps

  def test_only_camry_long_gets_it(self):
    assert LongitudinalPlanner(self.CP, structs.CarParamsSP(), init_v=0.).camry_ease_off is not None
    ram = LongitudinalPlanner(make_cp(), structs.CarParamsSP(), init_v=0.)
    assert ram.camry_ease_off is None and ram.mpc.relaxed_t_follow is None
