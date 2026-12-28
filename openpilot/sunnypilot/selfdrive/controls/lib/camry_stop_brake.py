"""
Toyota Camry long: brake earlier and steadier for a stop the driving model has planned (red light, stop sign).

Route 00000d82, ~16:46: the model saw the red late (no stop in its plan until 57 m out at 31 mph), then ramped its
brake request gently (-0.4, -0.9, -1.2 ...) and only reached -2.9 in the last seconds. Toyota's cruise (SmartDSU path)
delivers about -2.0 to -2.1 m/s^2 at most and ~0.8 s late, so the end of that ramp could not be followed and the owner
stopped the car himself, in the crosswalk.

The model's planned stop point was steady from the moment it appeared: a constant deceleration to it needed only
~1.8 m/s^2. So once the model is braking for a planned stop, this asks for that constant deceleration toward a point
MARGIN short of the model's, from the start, instead of the late ramp:

  * Never brakes on its own: it arms only while the model is already braking (desiredAcceleration <= ARM_MODEL_ACCEL)
    and its plan has held a stop for ARM_TIME. It only ever asks for MORE braking than the model, never less.
  * Not for a stop behind a car: a radar lead near or short of the planned stop leaves the stop to the normal lead
    logic (and keeps the owner's pulled-up gap, creep_follow.py). A lead pulling away from us (route 00000d85 ~4:02:
    a car 30 m ahead carried on through the light) doesn't own it.
  * It stops MARGIN short of the model's point and holds there until the model clearly wants to go (or its plan no
    longer has a stop), so the model can't then roll it up those metres.
  * Asks at most A_MAX_V (less near the stop, so a late correction doesn't grab). It doesn't arm if a stop already
    needs more than A_ARM_MAX: a sudden close "stop" is more likely a bad plan than a real one (the model's own
    request still applies). Nor for a stop closer than ARM_MIN_D when it appears (route 00000d88 ~26:10: the car
    ahead turned off and a stop sign 8 m ahead came into the plan at 7 mph; the model was easing to it at -0.7 and
    this asked -1.85, a jab): the model finishes a close stop itself.
  * Tracks the model's stop point as a point on the road: dead-reckoned between frames, pulled quickly toward the
    model's when that is farther, only slowly when it is closer. In the last seconds of a stop the model moves its
    point toward the car as the car brakes (route 00000d87 ~19:10: 5 m closer in 2 s), and chasing that point made
    this ask -1.9 at walking pace and stop about 2 m short of its own target, ~4.5 m short of the line in all.
  * Hands back to the model at a limited rate (J_RELEASE), so a stop that vanishes from the plan (light turns green)
    doesn't drop the brakes at once. Once stopped it hands back at once: when the model wants to go, the driver presses
    the gas, or the car is moving again.
"""
import numpy as np

STOP_V = 1.0  # m/s: the plan "stops" at its first point slower than this
ARM_MODEL_ACCEL = -0.3  # m/s^2: the model must already be braking at least this much
ARM_TIME = 0.3  # s the plan must keep a stop (and the model keep braking) before arming
ARM_MIN_V = 2.0  # m/s: only arms above this (4.5 mph)
MARGIN = 3.0  # m short of the model's stop point: the model's point is often in the crosswalk (00000d82, 00000d85)
LAG = 0.2  # s: part of Toyota's response lag, not counted as braking distance
A_ARM_MAX = 2.2  # m/s^2: don't arm when the stop already needs more than this
ARM_MIN_D = 12.0  # m: don't arm for a stop closer than this; the model finishes close stops itself (00000d88 26:10)
A_MAX_BP = [1.0, 3.0, 6.0]  # m/s
A_MAX_V = [1.2, 2.0, 2.5]  # m/s^2: the most this asks for, lower near the stop
LEAD_CLEAR = 10.0  # m: a radar lead closer than the planned stop plus this owns the stop...
LEAD_AWAY_V = 1.0  # m/s: ...unless it is pulling away from us faster than this
D_FILTER_K = 0.3  # per update: how fast the tracked stop point follows the model's when the model's is farther
D_FILTER_K_IN = 0.005  # per update: ...and when it is closer (the model pulls its point in as the car brakes, 00000d87 19:10)
J_ON = 2.5  # m/s^3: how fast the extra braking comes in
J_RELEASE = 1.5  # m/s^3: how fast it hands back to the model while still moving
HOLD_V = 0.5  # m/s: below this the car is stopped (or nearly) and holds short of the model's point
MOVING_V = 1.0  # m/s: once held, moving faster than this again (gas, pulling away) hands back at once
HOLD_ACCEL = -0.5  # m/s^2 asked while holding
GO_ACCEL = 0.3  # m/s^2: model accel that counts as "wants to go"
HELD_GO_ACCEL = 0.05  # m/s^2: once held, any go request with shouldStop off hands back (00000d84 ~9:53: the model
                      # eased in at +0.05..0.3 for 2 s and the hold kept the car stopped until the owner pressed the gas)
GO_TIME = 0.3  # s it must want to go (or have no stop in its plan) before handing back while moving


def plan_stop_distance(xs, vs) -> float | None:
  """Distance along the model's plan to its first point slower than STOP_V, None if the plan doesn't stop."""
  for x, v in zip(xs, vs, strict=False):
    if v < STOP_V:
      return float(x)
  return None


class CamryStopBrake:
  def __init__(self, dt: float):
    self.dt = dt
    self.reset()

  def reset(self):
    self.active = False
    self.held = False
    self.releasing = False
    self.arm_t = 0.0
    self.go_t = 0.0
    self.d = 0.0
    self.a_out = 0.0

  def update(self, v_ego: float, model_accel: float, a_e2e: float, should_stop_e2e: bool, xs, vs,
             lead_present: bool, lead_d: float, gas_pressed: bool = False,
             lead_v: float | None = None) -> tuple[float, bool]:
    """a_e2e/should_stop_e2e: the e2e candidate so far. Returns it, or a firmer one while braking for a planned stop."""
    d_model = plan_stop_distance(xs, vs)
    lead_owns = (d_model is not None and lead_present and lead_d < d_model + LEAD_CLEAR and
                 (lead_v is None or lead_v < v_ego + LEAD_AWAY_V))

    if not self.active:
      if self.releasing:
        return self._release(a_e2e, should_stop_e2e, gas_pressed)

      can_arm = (d_model is not None and d_model >= ARM_MIN_D and not lead_owns and not gas_pressed and
                 v_ego > ARM_MIN_V and model_accel <= ARM_MODEL_ACCEL)
      if can_arm:
        d_eff = d_model - MARGIN - v_ego * LAG
        can_arm = d_eff > 0.5 and v_ego ** 2 / (2 * d_eff) <= A_ARM_MAX
      self.arm_t = self.arm_t + self.dt if can_arm else 0.0
      if self.arm_t < ARM_TIME - 1e-6:
        return a_e2e, should_stop_e2e
      self.active = True
      self.held = False
      self.go_t = 0.0
      self.d = d_model
      self.a_out = min(a_e2e, 0.0)

    # track the stop point: dead-reckoned between updates, pulled toward the model's (slowly when the model's is closer)
    self.d = max(self.d - v_ego * self.dt, 0.0)
    if d_model is not None:
      self.d += (D_FILTER_K if d_model > self.d else D_FILTER_K_IN) * (d_model - self.d)

    wants_go = d_model is None or model_accel > GO_ACCEL
    self.go_t = self.go_t + self.dt if wants_go else 0.0
    self.held = self.held or v_ego < HOLD_V
    held_go = wants_go or (not should_stop_e2e and model_accel > HELD_GO_ACCEL)
    if self.held and (held_go or gas_pressed or v_ego > MOVING_V):
      self.reset()
      return a_e2e, should_stop_e2e
    if lead_owns or gas_pressed or self.go_t >= GO_TIME - 1e-6:
      self.active = False
      self.arm_t = 0.0
      self.releasing = True
      return self._release(a_e2e, should_stop_e2e, gas_pressed)

    if self.held:
      target, stop = HOLD_ACCEL, True
    else:
      d_eff = max(self.d - MARGIN - v_ego * LAG, 0.5)
      target = -min(v_ego ** 2 / (2 * d_eff), float(np.interp(v_ego, A_MAX_BP, A_MAX_V)))
      stop = should_stop_e2e

    # firmer braking comes in at J_ON, less goes at once; never weaker than what the model already asks
    self.a_out = max(target, self.a_out - J_ON * self.dt)
    return min(a_e2e, self.a_out), stop or should_stop_e2e

  def _release(self, a_e2e: float, should_stop_e2e: bool, gas_pressed: bool) -> tuple[float, bool]:
    """Hand back to the model at J_RELEASE (at once if the driver presses the gas)."""
    self.a_out += J_RELEASE * self.dt
    if gas_pressed or self.a_out >= a_e2e:
      self.reset()
      return a_e2e, should_stop_e2e
    return self.a_out, should_stop_e2e
