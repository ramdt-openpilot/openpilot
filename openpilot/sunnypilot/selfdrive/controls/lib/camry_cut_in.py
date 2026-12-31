"""
Toyota Camry long: ease off early for a car that is moving over into our lane, before it counts as the car ahead.

The radar reports the nearest cars in both neighbouring lanes as well as the one in ours, and keeps the same id for a car
that changes lanes. openpilot only reacts once the camera or the in-path radar slot calls it the lead, typically around the
time the car is already over the line.

This watches each radar car's position across our lane (against the model's lane lines, so bends don't look like a car moving
over). When a close car is coming over at a steady rate and will be over the line within T_IN, it eases off:

  * Gentle on purpose: at most EASE_MAX, so a false alarm feels like lifting off the gas. Real braking stays with the lead
    MPC and camry_lead_brake, which take over as soon as the car is the lead.
  * Only adds braking: the planner takes the lower of this and its own target.
  * Not for cars right beside us (MIN_D): radar positions there jump along the side of the car. Not for cars pulling away,
    not behind a nearer lead, not while we change lanes ourselves (our own move looks the same).
  * Ends when the car is the lead, turns back, disappears, after MAX_TIME, or at once on the gas. One go per car.
"""
from collections import deque

import numpy as np

RADAR_TO_CAMERA = 1.52  # m, as in radard
WINDOW = 0.8  # s of history used for the sideways speed
MIN_SPAN = 0.6  # s
EDGE = 1.9  # m: a car's centre this close to our lane's centre has its side over the line
FROM_SIDE = 2.2  # m: it must have been at least this far aside first
ASIDE_MIN, ASIDE_MAX = 1.3, 3.6  # m: where a car can start this
V_IN_MIN = 0.45  # m/s towards us
V_IN_MAX = 3.0  # m/s: faster than any lane change, bad data
T_IN = 1.2  # s until it is over the line
CONFIRM = 0.15  # s
MIN_D = 7.0  # m
MAX_D = 40.0  # m
HEADWAY = 1.5  # s
V_REL_MAX = 0.9  # m/s: not pulling away
MIN_V = 5.0  # m/s, own speed to start
MIN_V_CAR = 3.0  # m/s
OWN_LC_BLANK = 3.0  # s after our own lane change or blinker
MAX_TIME = 4.0  # s
LOST_TIME = 0.35  # s
EASE_MIN, EASE_MAX = 0.2, 0.8  # m/s^2
GAP_MARGIN = 5.0  # m kept free when working out how hard to ease for a slower car
GAP_BASE, GAP_T = 4.0, 1.0  # m, s: a shorter gap than this adds a little...
GAP_GAIN = 0.04  # ...m/s^2 per metre
J_ON = 1.5  # m/s^3
J_RELEASE = 1.0  # m/s^3
LINE_PROB = 0.4


def lane_center(line_x, left_y, right_y, line_probs, path_x, path_y):
  """Our lane's centre as (x, y, from lines), y positive to the left. Falls back to the model's path without both lines."""
  if len(line_x) and len(line_probs) >= 3 and min(line_probs[1], line_probs[2]) > LINE_PROB:
    return np.asarray(line_x), -(np.asarray(left_y) + np.asarray(right_y)) / 2, True
  if len(path_x):
    return np.asarray(path_x), -np.asarray(path_y), False
  return None


class CamryCutIn:
  def __init__(self, dt: float):
    self.dt = dt
    self.reset()

  def reset(self):
    self.t = 0.0
    self.cars: dict[int, deque] = {}  # track id -> (time, dRel, yRel)
    self.was_aside: dict[int, bool] = {}
    self.done: set[int] = set()
    self.confirm: dict[int, float] = {}
    self.blank_until = 0.0
    self.from_lines = None
    self.target = None  # track id we are easing off for
    self.releasing = False
    self.a_out = 0.0
    self.start_t = self.seen_t = 0.0

  def _motion(self, hist, center):
    """(aside, speed towards our lane's centre) of a car, both positive while it is outside and coming in. None if too short."""
    h = np.array(hist)
    if h[-1, 0] - h[0, 0] < MIN_SPAN - 1e-6:
      return None
    # the whole window against the current centre line: our own turning shows up in both and cancels
    aside = h[:, 2] - np.interp(h[:, 1] + RADAR_TO_CAMERA, center[0], center[1])
    now = float(np.mean(aside[-3:]))
    t = h[:, 0] - h[:, 0].mean()
    slope = float(np.dot(t, aside) / np.dot(t, t))
    return abs(now), -slope * np.sign(now), float(np.max(aside * np.sign(now)))

  def update(self, v_ego: float, a_target: float, cars, center, lead_present: bool, lead_d: float,
             own_lane_change: bool, gas_pressed: bool) -> float:
    """cars: (track id, dRel, yRel, vRel) of every radar car; center: from lane_center(). Returns a_target or something gentler."""
    self.t += self.dt
    if own_lane_change:
      self.blank_until = self.t + OWN_LC_BLANK
    if center is not None and center[2] != self.from_lines:
      self.from_lines = center[2]
      self.cars.clear()  # lines and path don't share a centre: don't read the step as movement

    now = {c[0]: c for c in cars}
    for i in [i for i in self.cars if i not in now]:
      del self.cars[i]
    for d in (self.was_aside, self.confirm):
      for i in [i for i in d if i not in now]:
        del d[i]
    self.done &= now.keys() | ({self.target} if self.target is not None else set())
    for i, d_rel, y_rel, _ in now.values():
      h = self.cars.setdefault(i, deque())
      h.append((self.t, d_rel, y_rel))
      while h[0][0] < self.t - WINDOW - 1e-6:
        h.popleft()
    motion = {i: self._motion(h, center) for i, h in self.cars.items()} if center is not None else {}
    for i, m in motion.items():
      if m is not None and m[2] > FROM_SIDE:
        self.was_aside[i] = True

    if self.target is None and not self.releasing:
      self._try_start(v_ego, a_target, now, motion, lead_present, lead_d, gas_pressed)
    if self.target is not None:
      return self._ease(v_ego, a_target, now, motion, lead_present, lead_d, gas_pressed)
    return self._release(a_target, gas_pressed) if self.releasing else a_target

  def _try_start(self, v_ego, a_target, now, motion, lead_present, lead_d, gas_pressed):
    best = None
    for i, d_rel, _, v_rel in now.values():
      m = motion.get(i)
      ok = (m is not None and self.was_aside.get(i, False) and i not in self.done and not gas_pressed and
            self.t >= self.blank_until and v_ego > MIN_V and v_ego + v_rel > MIN_V_CAR and v_rel < V_REL_MAX and
            MIN_D <= d_rel < min(MAX_D, HEADWAY * v_ego + GAP_BASE) and not (lead_present and lead_d < d_rel + 2.0) and
            ASIDE_MIN < m[0] < ASIDE_MAX and V_IN_MIN < m[1] < V_IN_MAX and (m[0] - EDGE) / m[1] < T_IN)
      self.confirm[i] = self.confirm.get(i, 0.0) + self.dt if ok else 0.0
      if self.confirm[i] >= CONFIRM - 1e-6 and (best is None or d_rel < best[1]):
        best = (i, d_rel)
    if best is not None:
      self.target = best[0]
      self.start_t = self.seen_t = self.t
      self.a_out = a_target

  def _ease(self, v_ego, a_target, now, motion, lead_present, lead_d, gas_pressed):
    car = now.get(self.target)
    m = motion.get(self.target)
    if car is not None:
      self.seen_t = self.t
    is_lead = car is not None and lead_present and lead_d < car[1] + max(3.0, 0.1 * car[1])
    back = m is not None and m[0] > EDGE and m[1] < 0.1
    if (gas_pressed or is_lead or back or self.t - self.seen_t > LOST_TIME or self.t - self.start_t > MAX_TIME or
        self.t < self.blank_until or (car is not None and car[3] > V_REL_MAX + 1.0)):
      self.done.add(self.target)
      self.target = None
      self.releasing = True
      return self._release(a_target, gas_pressed)

    if car is not None:
      _, d_rel, _, v_rel = car
      need = min(v_rel, 0.0) ** 2 / (2 * max(d_rel - GAP_MARGIN, 2.0))
      need += GAP_GAIN * max(GAP_BASE + GAP_T * v_ego - d_rel, 0.0)
      self.a_out = max(-float(np.clip(need, EASE_MIN, EASE_MAX)), self.a_out - J_ON * self.dt)
    return min(a_target, self.a_out)

  def _release(self, a_target: float, gas_pressed: bool) -> float:
    self.a_out += J_RELEASE * self.dt
    if gas_pressed or self.a_out >= a_target:
      self.releasing = False
      return a_target
    return self.a_out
