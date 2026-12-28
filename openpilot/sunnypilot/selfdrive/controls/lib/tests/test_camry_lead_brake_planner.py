# Full planner (real MPC), closed loop behind a lead braking to a stop. Needs a built openpilot (device).
from opendbc.car import structs
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
from openpilot.sunnypilot.selfdrive.controls.lib.tests.test_lane_change_accel import PlannerSm, make_cp


def follow_braking_lead(CP, lead_brake=True, gap0=35.5, v0=12.0, vl0=11.8, a_lead=-1.7, t_end=25.0,
                         on_camera=lambda t: False):
  """Like route 00000d84 ~1:25. The car follows the planner with Toyota's ~0.3 s dead time, ~0.5 s lag and -2.05 m/s^2
  ceiling. on_camera(t): only the camera sees the lead, reading a third of its braking.
  Returns (closest gap, firmest request, request 1.5 s after the lead started braking)."""
  sm = PlannerSm(v_ego=v0, v_cruise_kph=80.0, lead_one=(gap0, vl0), e2e=0.2)
  planner = LongitudinalPlanner(CP, structs.CarParamsSP(), init_v=v0)
  if not lead_brake:
    planner.camry_lead_brake = None
  x, v, a, xl, vl, t = 0.0, v0, 0.0, gap0, vl0, 0.0
  sent, gmin, rmin, r15 = [], gap0, 0.0, None
  while t < t_end and not (v < 0.05 and vl == 0.0):
    sm.v_ego = float(v)
    cs = sm['carState']
    cs.vEgo, cs.standstill = float(v), bool(v < 0.01)
    sm.lead_one = (float(xl - x), float(vl))
    sm.advance(0., t)
    lead = sm['radarState'].leadOne
    cam = on_camera(t)
    lead.aLeadK, lead.radar = float(a_lead * (0.35 if cam else 1.0) if vl > 0 else 0.0), not cam
    planner.update(sm)
    cmd = float(planner.output_a_target)
    rmin = min(rmin, cmd)
    if r15 is None and t >= 1.5:
      r15 = cmd
    sent.append(cmd)
    req = sent[-7] if len(sent) > 6 else 0.0
    a += (max(req, -2.05) - a) * DT_MDL / 0.5
    v = max(v + a * DT_MDL, 0.0)
    x += v * DT_MDL
    vl = max(vl + a_lead * DT_MDL, 0.0)
    xl += vl * DT_MDL
    gmin = min(gmin, xl - x)
    t += DT_MDL
  return gmin, rmin, r15


class TestCamryLeadBrakePlanner:
  def test_brakes_sooner_and_keeps_more_room(self):
    cp = make_cp("toyota", "TOYOTA_CAMRY")
    g_plain, r_plain, r15_plain = follow_braking_lead(cp, lead_brake=False)
    g_ours, r_ours, r15_ours = follow_braking_lead(cp)
    assert r15_ours <= r15_plain - 0.2, (r15_ours, r15_plain)  # firmer early on
    assert g_ours >= g_plain, (g_ours, g_plain)
    assert r_ours >= r_plain - 0.3, (r_ours, r_plain)  # and no harder at the end

  def test_flickering_radar_keeps_the_room(self):
    # route 00000d98 ~5:02: 41 m behind at 13.4 m/s, a hard-braking lead, the radar coming and going
    cp = make_cp("toyota", "TOYOTA_CAMRY")
    case = {'gap0': 41.0, 'v0': 13.4, 'vl0': 12.9, 'a_lead': -2.8}
    g_steady, _, _ = follow_braking_lead(cp, **case)
    g_flicker, r_flicker, _ = follow_braking_lead(cp, **case, on_camera=lambda t: t > 1.0 and (t % 0.7) < 0.35)
    assert g_flicker > g_steady - 1.0, (g_flicker, g_steady)
    assert r_flicker > -3.5, r_flicker

  def test_only_camry_long_gets_it(self):
    assert LongitudinalPlanner(make_cp("toyota", "TOYOTA_CAMRY"), structs.CarParamsSP(), init_v=0.).camry_lead_brake is not None
    assert LongitudinalPlanner(make_cp(), structs.CarParamsSP(), init_v=0.).camry_lead_brake is None
    assert LongitudinalPlanner(make_cp("toyota", "TOYOTA_CAMRY", long=False), structs.CarParamsSP(),
                               init_v=0.).camry_lead_brake is None
