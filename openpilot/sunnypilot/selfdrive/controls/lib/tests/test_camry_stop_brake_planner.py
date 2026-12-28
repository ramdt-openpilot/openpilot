# Full planner (real MPC), closed loop approaching a red light the model saw late. Needs a built openpilot (device).
from opendbc.car import structs
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
from openpilot.sunnypilot.selfdrive.controls.lib.tests.test_camry_stop_brake import late_ramp, plan
from openpilot.sunnypilot.selfdrive.controls.lib.tests.test_lane_change_accel import PlannerSm, make_cp


def approach_red(CP, stop_brake=True, v0=13.9, stop_at=57.3, t_end=20.0):
  """Model plans a stop stop_at ahead (fixed in the world) and ramps its request late, as on route 00000d82 ~16:46.
  The car follows the planner with Toyota's ~0.5 s lag and -2.05 m/s^2 ceiling. Returns (stop position, min accel)."""
  sm = PlannerSm(v_ego=v0, v_cruise_kph=77.0, lead_one=None, e2e=-0.4)
  planner = LongitudinalPlanner(CP, structs.CarParamsSP(), init_v=v0)
  if not stop_brake:
    planner.camry_stop_brake = None
  x, v, a, t, a_min = 0.0, v0, 0.0, 0.0, 0.0
  while t < t_end and v > 0.0:
    md = sm['modelV2']
    xs, vs = plan(max(v, 0.1), stop_at - x)
    md.position.x, md.velocity.x = [float(p) for p in xs], [float(s) for s in vs]
    md.action.desiredAcceleration = late_ramp(t)
    sm.v_ego = float(v)
    cs = sm['carState']
    cs.vEgo, cs.standstill = float(v), bool(v < 0.01)
    sm.advance(0., t)
    planner.update(sm)
    cmd = float(planner.output_a_target)
    a_min = min(a_min, cmd)
    a += (max(cmd, -2.05) - a) * DT_MDL / 0.5
    v = max(v + a * DT_MDL, 0.0)
    x += v * DT_MDL
    t += DT_MDL
  return x, a_min


class TestCamryStopBrakePlanner:
  def test_camry_stops_near_the_models_point_not_past_it(self):
    cp = make_cp("toyota", "TOYOTA_CAMRY")
    plain, _ = approach_red(cp, stop_brake=False)
    ours, a_min = approach_red(cp)
    assert plain > 57.3 + 8.0, plain
    assert ours < 57.3 + 1.5, ours
    assert a_min >= -3.5

  def test_only_camry_long_gets_it(self):
    assert LongitudinalPlanner(make_cp("toyota", "TOYOTA_CAMRY"), structs.CarParamsSP(), init_v=0.).camry_stop_brake is not None
    assert LongitudinalPlanner(make_cp(), structs.CarParamsSP(), init_v=0.).camry_stop_brake is None
    assert LongitudinalPlanner(make_cp("toyota", "TOYOTA_CAMRY", long=False), structs.CarParamsSP(),
                               init_v=0.).camry_stop_brake is None
