"""
Toyota Camry long: hold the set speed on an open road instead of drifting down with the driving model.

The planner takes the lowest of the lead MPC, the cruise law and the driving model's own accel, which this build always blends
in. On an open road the model mostly asks for about 0, or for some braking, whatever the speed is. Nothing then pulls the car back
to the set speed: it sits below it, or loses speed for minutes (2026-12-30, routes 00000d9d and 00000d9e: 73 to 60, 67 to 43 and
down to 30 mph on a freeway with 80 set, no car ahead, map and vision speed control off).

The model's own plan tells the two apart. In every one of those slowdowns, and in about 25 more in older drives, its accel (down to
-1.3) went with a plan that kept the present speed for the next 10 s. Before real stops from speed the plan ended 8 to 17 m/s slower,
and showed it as early as the accel did. So at road speed, with no car close ahead, the model's accel is lifted and the cruise law
decides, unless
  * its plan ends PLAN_DROP slower than now, or it asks to stop, or brakes harder than A_FIRM;
  * a car is close ahead and not pulling away: following stays exactly as it was;
  * a blinker was on within BLINKER_HOLD: exits stay with the model.
  * the speed is below V_ON: town driving, lights and stop signs stay with the model.
In a gentle bend (LAT_GATE to LAT_KEEP), for BEND_HOLD after it and for EXIT_HOLD after a right blinker (it may be an off-ramp),
the speed is kept but not raised: on a gently curving freeway the model alone went from 68 to 43 mph in two minutes with 83 set and no
car ahead (00000d9e 24:27).
The lift goes at once and comes back over RISE_TAU. It never lifts above HOLD_ACCEL, and the lead MPC, the cruise law, the drive mode's cap,
camry_stop_brake, camry_lead_brake and camry_cut_in still apply after it.

Holding speed also means arriving at bends faster, and the model's slowdown for an interchange bend (00000d9e 17:20) looked no
different from drifting. So this slows for bends itself: from the planned path's curvature, to the speed that keeps the
lateral accel at LAT_MAX, early enough to need no more than A_CURVE_MAX. The path shows a far bend up to half as sharp as it is, so
LAT_MAX is well under what is comfortable (about 2.5).
"""
import numpy as np

from openpilot.common.filter_simple import FirstOrderFilter

V_ON = [18.0, 22.0]  # m/s (40 to 49 mph): no lift / full lift
A_MILD, A_FIRM = -0.9, -1.6  # m/s^2: full lift down to the first, none from the second
PLAN_DROP = [1.5, 3.0]  # m/s slower than now at the end of the plan (10 s): full lift / none
HOLD_ACCEL = 0.6  # m/s^2
CLOSE_T, CLOSE_M = 3.0, 10.0  # s, m: a car nearer than this counts as close...
PULL_AWAY = 2.0  # m/s: ...unless it is this much faster
RISE_TAU = 1.5  # s
EXIT_HOLD = 30.0  # s: no speeding up for this long after a right blinker, which may have been for an off-ramp
BEND_HOLD, BLINKER_HOLD = 4.0, 10.0  # s: no speeding up for this long after a bend / no lift at all after a blinker

LAT_MAX = 2.0  # m/s^2
LAT_GATE = [1.0, 1.6]  # m/s^2 at our speed, anywhere on the path: full lift / none
LAT_KEEP = [1.6, 2.0]  # m/s^2: in a gentle bend the speed is kept, not raised
KEEP_ACCEL = 0.0  # m/s^2
STEP = 10.0  # m: grid for the path; curvature is the heading change over two steps
PATH_USE = 0.75  # share of the path used: its far end shows bends of 2 to 3 /km that are not there (00000d9d 7:00 and 7:51)
MIN_DIST = 25.0  # m: braking distance counted at least, so a bend already reached is not braked for hard
CURVE_LAG = 0.8  # s of travel not counted as braking distance
CURVE_ON, CURVE_OFF = 0.4, 0.2  # m/s^2 needed: starts / ends slowing
A_CURVE_MAX = 3.0  # m/s^2: only reached for a tight ramp at high speed
J_CURVE = 2.5  # m/s^3


def path_curvature(xs, ys):
  """(distance ahead, curvature) along the planned path."""
  x, y = np.asarray(xs, dtype=float), np.asarray(ys, dtype=float)
  if len(x) < 3 or len(x) != len(y) or not np.all(np.diff(x) > 0):
    return np.empty(0), np.empty(0)
  grid = np.arange(0.0, PATH_USE * x[-1], STEP)
  if len(grid) < 4:
    return np.empty(0), np.empty(0)
  heading = np.arctan2(np.diff(np.interp(grid, x, y)), STEP)
  k = np.abs(heading[2:] - heading[:-2]) / (2 * STEP)
  return grid[1:1 + len(k)] + STEP / 2, k


def curve_need(v_ego: float, s, k) -> float:
  """Constant deceleration (positive) that has us at LAT_MAX or less at every point of the path."""
  if not len(k):
    return 0.0
  v2 = LAT_MAX / np.maximum(k, 1e-5)
  return float(np.max((v_ego ** 2 - v2) / (2 * np.maximum(s - v_ego * CURVE_LAG, MIN_DIST))))


class CamryHoldSpeed:
  def __init__(self, dt: float):
    self.dt = dt
    self.gate = FirstOrderFilter(0.0, RISE_TAU, dt)
    self.keep = FirstOrderFilter(0.0, RISE_TAU, dt)
    self.reset()

  def reset(self):
    self.gate.x = self.keep.x = 0.0
    self.off_t = 0.0  # time left without a lift after a blinker
    self.exit_t = 0.0  # time left without speeding up after a right blinker
    self.bend_t = 0.0  # time left without speeding up after a bend
    self.a_curve = None  # the bend's request while slowing for one

  def update(self, v_ego: float, a_model: float, a_e2e: float, e2e_stop: bool, plan_x, plan_y, plan_v,
             lead_present: bool, d_rel: float, v_lead: float, blinker: bool = False, right_blinker: bool = False) -> float:
    """a_model: the model's raw accel. a_e2e: the same after the other adjustments. Returns the e2e accel to use."""
    s, k = path_curvature(plan_x, plan_y)
    lat = v_ego ** 2 * k.max() if len(k) else 0.0
    self.off_t = max(self.off_t - self.dt, BLINKER_HOLD if blinker else 0.0, 0.0)
    self.exit_t = EXIT_HOLD if right_blinker else max(self.exit_t - self.dt, 0.0)
    self.bend_t = BEND_HOLD if lat > LAT_GATE[1] else max(self.bend_t - self.dt, 0.0)
    close = lead_present and d_rel < CLOSE_T * v_ego + CLOSE_M and v_lead < v_ego + PULL_AWAY
    gate = keep = 0.0
    if len(k) and len(plan_v) and not close and not e2e_stop and self.off_t <= 0.0 and v_ego > V_ON[0]:
      gate = float(np.interp(v_ego, V_ON, [0.0, 1.0]))
      gate *= float(np.interp(a_model, [A_FIRM, A_MILD], [0.0, 1.0]))
      gate *= float(np.interp(v_ego - plan_v[-1], PLAN_DROP, [1.0, 0.0]))
      keep = gate * float(np.interp(lat, LAT_KEEP, [1.0, 0.0]))
      gate = 0.0 if self.bend_t > 0.0 or self.exit_t > 0.0 else gate * float(np.interp(lat, LAT_GATE, [1.0, 0.0]))
    self.gate.x = min(self.gate.x, gate)  # gone at once
    self.gate.update(gate)
    self.keep.x = min(self.keep.x, keep)
    self.keep.update(keep)
    out = max(a_e2e, a_e2e + self.gate.x * (HOLD_ACCEL - a_e2e), a_e2e + self.keep.x * (KEEP_ACCEL - a_e2e))

    need = curve_need(v_ego, s, k)
    if self.a_curve is None and need > CURVE_ON and v_ego > V_ON[0]:
      self.a_curve = min(out, 0.0)
    if self.a_curve is not None:
      target = -min(need, A_CURVE_MAX) if need > CURVE_OFF else HOLD_ACCEL
      self.a_curve += float(np.clip(target - self.a_curve, -J_CURVE * self.dt, J_CURVE * self.dt))
      if need <= CURVE_OFF and self.a_curve >= min(out, HOLD_ACCEL):
        self.a_curve = None
      else:
        out = min(out, self.a_curve)
    return out
