"""Camry (Toyota, openpilot long): pick up speed on a clear road instead of crawling at the driving model's gentle request.

The planner takes the lowest of three accels: the lead MPC, the cruise rule (set speed, rise limited by J_CRUISE) and the
driving model's own accel (e2e, which this build always blends in). With no car ahead the model usually wins with a very
gentle request. Route 00000d7c 3.8-4.8 min (owner: "took it forever to get up to speed"): gas released at 26 mph, no lead,
set speed 42: the model asked +0.1 to +0.5 m/s^2 the whole way, 26 to 41 mph took about 60 s; the car delivered what was
asked. The base AccelBoost adds nothing on the relaxed personality, which the owner mostly drives.

When the model is itself asking to speed up, this lifts its value by up to LIFT_MAX, scaled in smoothly with how much it
asks (nothing at 0, full from LIFT_FULL_AT), and only on a clear road:
  * the model's plan runs ahead of the current speed (same gate as AccelBoost: it is not planning a slowdown);
  * no curve slowdown (curve_offset == 0) and the planned path's bend, at the current speed, stays under LAT_ACCEL_OFF
    (measured from the path's own x/y: the model's orientationRate read about 40% low in the curves of 00000d7b);
  * the model is not asking to stop.
The lifted value still goes into the usual min with the lead MPC and the cruise rule, so a car ahead and the set speed
still cap it (and the cruise rule's rise limit keeps the pick-up smooth); Toyota's own ACCEL_MAX (1.5) caps the rest.
It never changes a braking request: below zero the model's value passes through untouched.
"""
import numpy as np

from openpilot.common.filter_simple import FirstOrderFilter

LIFT_MAX = 1.0  # m/s^2 added on top of the model's accel at most
LIFT_FULL_AT = 0.3  # m/s^2: model accel at which the full lift applies (0 at 0, linear between)
PLAN_GATE = [-0.5, 1.0]  # m/s the plan's average speed runs ahead of the current speed: no lift / full lift
LAT_ACCEL_ON, LAT_ACCEL_OFF = 0.4, 1.0  # m/s^2 of lateral accel the planned path would need at our speed: full lift / none
RELEASE_TAU = 1.0  # s: the lift comes back this slowly after a gate closes (it drops at once)


def path_lat_accel(v_ego: float, xs, ys) -> float:
  """Largest lateral accel the planned path would take at the current speed (curvature from heading change per metre)."""
  x, y = np.asarray(xs, dtype=float), np.asarray(ys, dtype=float)
  if len(x) < 3 or len(y) != len(x):
    return 0.0  # no usable path (missing or mismatched fields): no curve seen; the plan-ahead gate still applies
  dx, dy = np.diff(x), np.diff(y)
  heading = np.unwrap(np.arctan2(dy, dx))
  ds = np.hypot(dx, dy)
  kappa = np.abs(np.diff(heading)) / np.maximum((ds[1:] + ds[:-1]) / 2.0, 1.0)
  kappa = kappa[x[1:-1] > 3.0]  # skip the first few metres (noisy)
  return float(kappa.max()) * v_ego ** 2 if len(kappa) else 0.0


class CamryAccel:
  def __init__(self, dt: float):
    self.plan_ahead_filter = FirstOrderFilter(0.0, 0.3, dt, initialized=False)
    self.lift_filter = FirstOrderFilter(0.0, RELEASE_TAU, dt)

  def reset(self):
    self.plan_ahead_filter.initialized = False
    self.lift_filter.x = 0.0

  def update(self, v_ego: float, a_e2e: float, e2e_stop: bool, curve_offset: float, plan_x, plan_y, plan_t,
             lift_scale: float = 1.0) -> float:
    plan_ahead = plan_x[-1] / plan_t[-1] - max(v_ego, 1.0) if len(plan_x) and plan_t[-1] > 0 else PLAN_GATE[0]
    self.plan_ahead_filter.update(plan_ahead)
    lat_accel = path_lat_accel(max(v_ego, 0.0), plan_x, plan_y)
    gate = float(np.interp(self.plan_ahead_filter.x, PLAN_GATE, [0.0, 1.0]))
    gate *= float(np.interp(lat_accel, [LAT_ACCEL_ON, LAT_ACCEL_OFF], [1.0, 0.0]))
    if curve_offset != 0.0 or e2e_stop:
      gate = 0.0
    target = LIFT_MAX * lift_scale * gate * float(np.clip(a_e2e / LIFT_FULL_AT, 0.0, 1.0))
    self.lift_filter.x = min(self.lift_filter.x, target)  # drop at once
    self.lift_filter.update(target)  # come back over ~RELEASE_TAU
    if a_e2e <= 0.0:
      return a_e2e
    return a_e2e + self.lift_filter.x
