# Full planner (real MPC): the cut-in slowdown is connected, only on the Camry, and survives missing radar data.
from opendbc.car import structs
from opendbc.sunnypilot.car.toyota.values import CUT_IN_TRACK_ID_BASE
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.sunnypilot.selfdrive.controls.lib.tests.test_lane_change_accel import PlannerSm, make_cp


def run(cp, cut_in=True, first_id=CUT_IN_TRACK_ID_BASE, radar_stops=99.0, t_end=3.5):
  sm = PlannerSm(v_ego=20.0, v_cruise_kph=90.0, lead_one=None, e2e=0.4)
  md = sm['modelV2']
  lines = md.init('laneLines', 4)
  for line, y in zip(lines, (-5.25, -1.75, 1.75, 5.25), strict=True):
    line.x, line.y = ModelConstants.X_IDXS, [y] * len(ModelConstants.X_IDXS)
  md.laneLineProbs = [0.9] * 4
  planner = LongitudinalPlanner(cp, structs.CarParamsSP(), init_v=20.0)
  out = []
  for k in range(int(t_end / DT_MDL)):
    t = k * DT_MDL
    sm.advance(0., t)
    sm.logMonoTime['modelV2'] = int((t + 10.0) * 1e9)
    if t < radar_stops:
      sm.logMonoTime['radarTracks'] = int((t + 10.0) * 1e9)
      pt = sm['radarTracks'].init('points', 1)[0]
      pt.trackId, pt.dRel, pt.vRel = first_id, 24.0 - 2.0 * t, -2.0
      pt.yRel = max(3.4 - 1.0 * max(t - 1.0, 0.0), 0.0) if cut_in else 3.4
    planner.update(sm)
    out.append(float(planner.output_a_target))
  return out


class TestCamryCutInPlanner:
  def test_eases_off_only_for_a_car_coming_over(self):
    cp = make_cp("toyota", "TOYOTA_CAMRY")
    base, cut = run(cp, cut_in=False), run(cp)
    assert min(cut) < min(base) - 0.2, (min(cut), min(base))
    assert min(cut) >= -0.85

  def test_ignores_normal_radar_points_and_a_stopped_stream(self):
    cp = make_cp("toyota", "TOYOTA_CAMRY")
    base = run(cp, cut_in=False)
    assert abs(min(run(cp, first_id=5)) - min(base)) < 1e-6
    assert abs(min(run(cp, radar_stops=1.2)) - min(base)) < 1e-6

  def test_only_camry_long_gets_it(self):
    assert LongitudinalPlanner(make_cp("toyota", "TOYOTA_CAMRY"), structs.CarParamsSP(), init_v=0.).camry_cut_in is not None
    assert LongitudinalPlanner(make_cp(), structs.CarParamsSP(), init_v=0.).camry_cut_in is None
    assert LongitudinalPlanner(make_cp("toyota", "TOYOTA_CAMRY", long=False), structs.CarParamsSP(), init_v=0.).camry_cut_in is None
