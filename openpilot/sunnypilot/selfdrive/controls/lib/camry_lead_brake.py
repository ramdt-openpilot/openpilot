"""
Toyota Camry long: start braking early and steadily for a car ahead that is slowing to a stop, instead of a late ramp.

Route 00000d84 ~1:25: the car 35 m ahead braked at about -1.5 to -2 m/s^2 to a stop. The lead MPC kept accelerating
for a second, then built its braking slowly (-0.2, -0.4, -0.7 ... -2.5 over 4 s). Toyota's cruise answers ~0.8 s
late and gives about -2 m/s^2 at most, so by the time the request was firm the car couldn't follow it: Toyota's own
pre-collision warning went off and the owner braked. A constant -1.2 m/s^2 from the moment the lead started braking
would have stopped well short of it. Route 00000d84 ~1:49 (an SUV slowing from 79 m to a stop): the plan stayed near
-0.2 for 3 s, then needed -2.4 at the end, "came up hard" and stopped 2.3 m behind.

So while a radar lead is slowing to a stop (or already stopped), this works out where it will stop from its speed
and deceleration, and asks for the constant deceleration that stops us STOP_GAP behind that point, from the start:

  * Only adds braking: the planner takes the lower of this and its own target, so the MPC/model still win whenever
    they brake harder (a close cut-in, the final metres to the lead MPC's own stopping gap).
  * Arms only with a radar lead that is slowing (aLead <= -LEAD_DECEL_MIN) or nearly stopped, and when the stop it
    needs is at least A_ARM_MIN for ARM_TIME (a lead easing off a little doesn't count). Replayed open loop over six
    logged drives (~2.5 h): it armed for real slowdowns, 2 s before the plan firmed up in the pre-collision case.
  * Not at highway speed with a fast lead (route 00000d7f ~46:25: a radar blip read a lead at 28 m/s as braking at
    -4.3 m/s^2 for a second): only below MAX_V, or when the lead itself is already slow.
  * Firmer braking comes in at J_ON; when the lead speeds up again, leaves, or the driver presses the gas, it hands
    back at J_RELEASE (at once for the gas). Below HAND_BACK_V the normal stopping logic finishes the stop.
  * Keeps going on the camera alone when the radar loses a car it had. Route 00000d98 ~5:02: this armed in time behind
    a car braking at -3.6, but the lead went radar -> camera for 0.45 s and kept flickering, which let go of the brakes
    and restarted ARM_TIME each time: 3.3 s without it, and we ended up 3.1 m behind. The camera must see a car where the
    radar's one should be. It can't start a slowdown on its own, only carry on with one the radar has just seen.
"""
import numpy as np

STOP_GAP = 7.0  # m behind the lead's stopping point (the lead MPC itself stops ~6 m back and finishes the stop)
LAG = 0.3  # s: part of Toyota's response lag, not counted as braking distance
LEAD_DECEL_MIN = 0.5  # m/s^2: the lead must be braking at least this hard (or be nearly stopped)...
LEAD_STOPPED_V = 1.0  # m/s: ...or slower than this
LEAD_DECEL_MAX = 4.0  # m/s^2: cap on the lead deceleration used to predict its stop (radar noise)
A_ARM_MIN = 1.0  # m/s^2: arms when a stop behind the lead needs at least this...
A_RELEASE = 0.5  # m/s^2: ...and hands back once it needs less than this
ARM_TIME = 0.5  # s
MIN_V = 3.0  # m/s: arms above this...
MAX_V = 20.0  # m/s: ...and below this (45 mph)...
SLOW_LEAD_V = 10.0  # m/s: ...unless the lead is already slower than this
HAND_BACK_V = 1.5  # m/s: below this the normal stopping logic finishes
A_MAX_BP = [2.0, 5.0, 10.0]  # m/s
A_MAX_V = [1.5, 2.5, 3.0]  # m/s^2: the most this asks for
CAM_ARM_AGE = 1.0  # s since the radar last had the car: longer than this and the camera can't arm, only continue
CAM_TOL = (4.0, 0.2)  # m, fraction of the distance: camera this close to where the radar's car should be = same car
A_FADE = 1.5  # s: the camera reads a braking car's deceleration late and low, so the radar's last one fades out over this
V_TOL = 2.0  # m/s: camera speed this far above what that deceleration predicts = the car stopped braking, drop it now
BLANK_TIME = 0.3  # s: carry on this long with no matching car at all (single empty frames)
J_ON = 2.5  # m/s^3
J_RELEASE = 1.5  # m/s^3


def lead_stop_distance(d_rel: float, v_lead: float, a_lead: float) -> float | None:
  """Where (ahead of us) a radar lead will come to rest, None if it isn't slowing to a stop."""
  if v_lead < LEAD_STOPPED_V:
    return d_rel
  if a_lead > -LEAD_DECEL_MIN:
    return None
  return d_rel + v_lead ** 2 / (2 * min(-a_lead, LEAD_DECEL_MAX))


def needed_decel(v_ego: float, d_stop: float) -> float:
  """Constant deceleration (positive) that stops us STOP_GAP short of d_stop, allowing for the response lag."""
  d_eff = d_stop - STOP_GAP - v_ego * LAG
  return v_ego ** 2 / (2 * max(d_eff, 0.5))


class CamryLeadBrake:
  def __init__(self, dt: float):
    self.dt = dt
    self.reset()

  def reset(self):
    self.active = False
    self.releasing = False
    self.arm_t = 0.0
    self.a_out = 0.0
    self.track = None  # [distance, speed] of the car the radar had, carried on by the camera
    self.radar_v = self.radar_a = 0.0  # its speed (carried forward) and deceleration, from the radar
    self.age = 0.0  # s since the radar had it
    self.blank_t = 0.0  # s without radar or a matching camera car

  def _follow(self, v_ego: float, present: bool, radar: bool, d_rel: float, v_lead: float, a_lead: float):
    """The car ahead as (distance, speed, accel): the radar's, or the same car seen by the camera. None if neither."""
    if present and radar:
      self.track, self.radar_v, self.radar_a = [d_rel, v_lead], v_lead, a_lead
      self.age = self.blank_t = 0.0
      return d_rel, v_lead, a_lead
    if self.track is None:
      return None

    self.age += self.dt
    self.radar_v = max(self.radar_v + self.radar_a * self.dt, 0.0)
    self.track[0] += (self.track[1] - v_ego) * self.dt
    a_radar = min(self.radar_a, 0.0) * max(1.0 - self.age / A_FADE, 0.0)
    if present and abs(d_rel - self.track[0]) <= max(CAM_TOL[0], CAM_TOL[1] * self.track[0]):
      self.track = [d_rel, v_lead]
      self.blank_t = 0.0
      if v_lead > self.radar_v + V_TOL:
        self.radar_a = a_radar = 0.0
      return d_rel, v_lead, min(a_lead, a_radar)

    self.blank_t += self.dt
    if self.blank_t > BLANK_TIME:
      self.track = None
      return None
    return self.track[0], self.track[1], a_radar

  def update(self, v_ego: float, a_target: float, lead_present: bool, lead_radar: bool, d_rel: float, v_lead: float,
             a_lead: float, gas_pressed: bool) -> float:
    """a_target: the planner's output so far. Returns it, or a firmer one while a lead ahead is slowing to a stop."""
    lead = self._follow(v_ego, lead_present, lead_radar, d_rel, v_lead, a_lead)
    d_stop = lead_stop_distance(*lead) if lead is not None else None
    need = needed_decel(v_ego, d_stop) if d_stop is not None else 0.0

    if not self.active:
      if self.releasing:
        return self._release(a_target, gas_pressed)
      can_arm = (d_stop is not None and self.age <= CAM_ARM_AGE and not gas_pressed and v_ego > MIN_V and
                 (v_ego < MAX_V or lead[1] < SLOW_LEAD_V) and need >= A_ARM_MIN)
      self.arm_t = self.arm_t + self.dt if can_arm else 0.0
      if self.arm_t < ARM_TIME - 1e-6:
        return a_target
      self.active = True
      self.a_out = min(a_target, 0.0)

    if gas_pressed or d_stop is None or need < A_RELEASE or v_ego < HAND_BACK_V:
      self.active = False
      self.arm_t = 0.0
      self.releasing = True
      return self._release(a_target, gas_pressed)

    target = -min(need, float(np.interp(v_ego, A_MAX_BP, A_MAX_V)))
    self.a_out = max(target, self.a_out - J_ON * self.dt)  # firmer comes in at J_ON, less goes at once
    return min(a_target, self.a_out)

  def _release(self, a_target: float, gas_pressed: bool) -> float:
    self.a_out += J_RELEASE * self.dt
    if gas_pressed or self.a_out >= a_target:
      self.reset()
      return a_target
    return self.a_out
