"""
Toyota Camry long: come off the gas in time behind a car that pulls away and then slows again.

Route 00000d9c 3:22 (Standard): pulling away behind a car that reached 15 mph and then braked at up to -1.5 m/s^2. The
plan still asked for +1.0 when we were already the faster car, and only went negative 0.9 s later. The Camry answers a
brake request slowly at low speed (72 brake onsets in the saved drives: median 1.8 s to reach -1 m/s^2 at 8-20 mph), so
the full brake request that followed did almost nothing for 1.2 s and the owner had to brake, 4.3 m behind.

So at low speed behind a radar lead, the accel request is capped at what still fits the car ahead once our own request
has taken effect: its speed and ours are both carried LAG ahead, and the cap is a plain follow law on the difference in
speed and the missing distance. It only eases: never below -A_FLOOR (the planner, camry_lead_brake and the driver brake),
and it never raises a request. A car ahead that keeps pulling away leaves the cap above the plan, so launches barely change.
Replayed with the car reacting (20 min of following in 14 Camry drives): it acted 12 times, at most 1 mph slower, never closer.
"""
import numpy as np

LAG = 1.0  # s: how far the lead's speed is carried ahead with its present accel
OWN_LAG = 0.6  # s of our own last request still to come through
TAU_V = 1.5  # s: speed difference to accel
K_D = 0.15  # 1/s^2: missing distance to accel
GAP_ERR = 4.0  # m: at most this much missing distance counts...
GAP_SPARE = 12.0  # m: ...and at most this much spare distance: with room to spare there is time to react later
STOP_DISTANCE = 6.0  # m, as the lead MPC
A_LEAD_MAX = 1.5  # m/s^2: the lead's accel is trusted up to this
A_FLOOR = 0.6  # m/s^2: the most this slows on its own
MIN_V, MAX_V = 2.0, 15.0  # m/s (4 to 34 mph): below, creep-up and stopping logic; above, the brakes answer sooner
MAX_HEADWAY = 3.0  # s, plus STOP_DISTANCE: farther cars don't count
J_ON = 2.5  # m/s^3
J_RELEASE = 1.5  # m/s^3


def ease_cap(v_ego: float, a_prev: float, d_rel: float, v_lead: float, a_lead: float, t_follow: float) -> float:
  v_lead_soon = max(v_lead + float(np.clip(a_lead, -A_LEAD_MAX, A_LEAD_MAX)) * LAG, 0.0)
  v_ego_soon = max(v_ego + a_prev * OWN_LAG, 0.0)
  gap = float(np.clip(d_rel - (STOP_DISTANCE + t_follow * v_ego), -GAP_ERR, GAP_SPARE))
  return max((v_lead_soon - v_ego_soon) / TAU_V + K_D * gap, -A_FLOOR)


class CamryEaseOff:
  def __init__(self, dt: float):
    self.dt = dt
    self.reset()

  def reset(self):
    self.a_out = None  # what this last let through, None when it isn't limiting

  @property
  def active(self) -> bool:
    return self.a_out is not None

  def update(self, v_ego: float, a_target: float, a_prev: float, lead_present: bool, lead_radar: bool, d_rel: float, v_lead: float,
             a_lead: float, t_follow: float, gas_pressed: bool) -> float:
    """a_target: the planner's output so far, a_prev: its final output one step ago. Returns a_target or something lower."""
    if gas_pressed:
      self.reset()
      return a_target
    cap = None
    if lead_present and lead_radar and MIN_V < v_ego < MAX_V and d_rel < STOP_DISTANCE + MAX_HEADWAY * v_ego:
      cap = ease_cap(v_ego, a_prev, d_rel, v_lead, a_lead, t_follow)

    if cap is not None and cap < a_target:
      start = a_target if self.a_out is None else self.a_out
      if self.a_out is None:
        start = max(min(a_target, a_prev), cap)
      self.a_out = max(cap, start - J_ON * self.dt) if cap < start else min(cap, start + J_RELEASE * self.dt)
    elif self.a_out is not None:
      self.a_out += J_RELEASE * self.dt
    if self.a_out is None or self.a_out >= a_target:
      self.a_out = None
      return a_target
    return self.a_out
