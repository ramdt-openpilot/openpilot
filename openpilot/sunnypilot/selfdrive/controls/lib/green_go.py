"""Ram 1500 long: pull away about half a second after the light turns green, with no car ahead.

At a red light the driving model's 10 s planned distance stays near zero (under 4 m in route 00000d68). When the
light turns green it jumps to 20-45 m at once, but the model's own stop flag (action.shouldStop) often stays on for
another 1-5 s, and openpilot holds the brake until it clears (d68: two of four stops never cleared before the
driver tapped the gas, 4.2 and 4.8 s after the jump).

GoOnGreen treats a sustained jump as the go signal: stopped for at least MIN_STOPPED, no lead within LEAD_CLEAR,
the planned distance above GO_CUE_DIST for GO_CUE_TIME, and the model not braking. It then drops the model's stop
flag and asks for at least LAUNCH_ACCEL (more if the model asks for more) until the truck passes RELEASE_SPEED. It
does not hand back when the model's flag clears for a frame (d68 at 64.0 s it blinked off and on again). It
cancels at once if the plan shrinks below CANCEL_DIST, the model brakes harder than CANCEL_ACCEL, a lead appears
within LEAD_CLEAR, or the driver brakes. With a lead ahead nothing changes: the lead plan decides when to go.

Minimum stop (owner: "at least 2 or 3 seconds at stop signs but go immediately when a red light turns green"; then 1-2 s):
with no lead within LEAD_CLEAR, every full stop lasts at least MIN_STOPPED, even if the model's own plan says go
sooner. The model cannot tell a stop sign from a light, but the time stopped mostly can: at a stop sign the model
plans to go almost at once, while a red usually holds longer (d68: the greens came 4.1-49 s after stopping). A
green within MIN_STOPPED of stopping goes at MIN_STOPPED.

Stop behaviour setting (owner, 2026-12-11): SETTINGS_FILE (JSON, written by the Cruise settings screen), read when the
planner starts (each drive; the screen only allows changes offroad). A file, not params: this build ships a precompiled
params library, so new param keys would need a native rebuild. It only acts after a full stop with no lead within LEAD_CLEAR; behind a car
the lead plan decides as before.
  0 MODEL_DECIDES (default): nothing added; the driving model alone decides when to stop and go.
  1 WAIT_FOR_DRIVER: hold every such stop (stop signs and red lights alike) until the driver presses the gas or the
    resume / accel button, then hand back to the plan. The hold only adds braking; the driver's controls are unaffected.
  2 GO_WHEN_CLEAR: hold at least min_stop (0.5-3.0 s), then go when the model's path opens (the green-light cue
    above). Not a blind timer: openpilot cannot tell a stop sign from a red light, so a fixed "go after N s" would
    run red lights. With the path cue, a red holds until the path opens at the green; at a stop sign the truck goes
    only if the model's path opens (route 00000d6a, Chronos: at two stop signs it stayed closed until the driver
    pressed the gas), otherwise it waits for the driver as in MODEL_DECIDES.
The old off switch (/data/ram1500_green_go_off) is replaced by MODEL_DECIDES.

GO_WHEN_CLEAR is switched off and hidden from the settings screen (owner, 2026-12-11; roadmap): it overrides the model's
stop flag once the path passes GO_CUE_DIST, and at stops that should hold the path reached 17.9-19.9 m (d6a, d6b, d68:
one 0.1 m from the cue), on about seven stops in all. Too thin a margin to rule out going on a red. read_settings maps
it to MODEL_DECIDES until GO_WHEN_CLEAR_AVAILABLE is set again with more red-light data.

Trade-off of GO_WHEN_CLEAR: after the minimum stop the truck goes when the model's path says go, without the model's
extra pause (stop signs with cross traffic, turns). The driver supervises as always.
"""

import json
import os
from enum import IntEnum

SETTINGS_FILE = "/data/ram1500_stop_settings.json"  # {"behavior": 0-2, "min_stop": seconds}
GO_WHEN_CLEAR_AVAILABLE = False  # roadmap: re-enable only with a red-light margin shown on many more stops


class StopBehavior(IntEnum):
  MODEL_DECIDES = 0
  WAIT_FOR_DRIVER = 1
  GO_WHEN_CLEAR = 2


GO_CUE_DIST = 20.0  # m planned over the next 10 s
GO_CUE_TIME = 0.5  # s the cue must hold
CANCEL_DIST = 10.0  # m
MIN_STOPPED = 1.5  # s default (owner; was 3, then 2): minimum full stop with no lead ahead, and the earliest go-on-green
MIN_STOPPED_RANGE = (0.5, 3.0)  # s, settings screen (owner: up to about 3 s, it delays greens too)
MIN_STOPPED_CHOICES = (0.5, 1.0, 1.5, 2.0, 2.5, 3.0)  # s, settings screen buttons
LEAD_CLEAR = 30.0  # m
LAUNCH_ACCEL = 0.5  # m/s^2
CANCEL_ACCEL = -0.3  # m/s^2
RELEASE_SPEED = 3.0  # m/s
STOPPED_SPEED = 0.3  # m/s


class GoOnGreen:
  def __init__(self, dt: float, behavior: StopBehavior | None = None, min_stopped: float | None = None):
    self.dt = dt
    if behavior is None or min_stopped is None:
      p_behavior, p_min = read_settings()
      behavior = p_behavior if behavior is None else behavior
      min_stopped = p_min if min_stopped is None else min_stopped
    self.behavior = StopBehavior(behavior)
    self.min_stopped = min(max(min_stopped, MIN_STOPPED_RANGE[0]), MIN_STOPPED_RANGE[1])
    self.driver_released = False
    self.stopped_time = 0.0
    self.cue_time = 0.0
    self.active = False

  def reset(self):
    self.stopped_time = 0.0
    self.cue_time = 0.0
    self.active = False
    self.driver_released = False

  def update(self, v_ego: float, plan_dist: float, model_stop: bool, model_accel: float, lead_present: bool,
             lead_d_rel: float, brake_pressed: bool, a_e2e: float, e2e_stop: bool,
             gas_pressed: bool = False, resume_pressed: bool = False) -> tuple[float, bool]:
    """Returns the e2e accel and stop flag to use as the planner's e2e candidate."""
    if self.behavior == StopBehavior.MODEL_DECIDES:
      return a_e2e, e2e_stop
    self.stopped_time = self.stopped_time + self.dt if v_ego < STOPPED_SPEED else 0.0
    lead_close = lead_present and lead_d_rel < LEAD_CLEAR

    if self.behavior == StopBehavior.WAIT_FOR_DRIVER:
      if self.stopped_time == 0.0:
        self.driver_released = False  # moving again: the next stop holds
      elif gas_pressed or resume_pressed:
        self.driver_released = True
      if self.stopped_time > 0.0 and not self.driver_released and not lead_close:
        return min(a_e2e, 0.0), True
      return a_e2e, e2e_stop

    blocked = lead_close or brake_pressed or model_accel < CANCEL_ACCEL

    if self.active:
      if blocked or plan_dist < CANCEL_DIST or v_ego > RELEASE_SPEED:
        self.active = False
        self.cue_time = 0.0
    else:
      cue = plan_dist > GO_CUE_DIST and not blocked and self.stopped_time >= self.min_stopped
      self.cue_time = self.cue_time + self.dt if cue else 0.0
      if self.cue_time >= GO_CUE_TIME - 1e-6:
        self.active = True

    if self.active:
      return max(a_e2e, LAUNCH_ACCEL), False
    if 0.0 < self.stopped_time < self.min_stopped and not lead_close and not brake_pressed:
      return min(a_e2e, 0.0), True  # minimum stop: hold even if the model's plan says go
    return a_e2e, e2e_stop



def read_settings(path: str = SETTINGS_FILE) -> tuple[StopBehavior, float]:
  """The owner's stop behaviour and minimum stop; MODEL_DECIDES and MIN_STOPPED if the file is missing or unreadable."""
  try:
    with open(path) as f:
      d = json.load(f)
    behavior = StopBehavior(int(d.get("behavior", StopBehavior.MODEL_DECIDES)))
    if behavior == StopBehavior.GO_WHEN_CLEAR and not GO_WHEN_CLEAR_AVAILABLE:
      behavior = StopBehavior.MODEL_DECIDES
    min_stopped = float(d.get("min_stop", MIN_STOPPED))
    return behavior, min(max(min_stopped, MIN_STOPPED_RANGE[0]), MIN_STOPPED_RANGE[1])
  except (OSError, ValueError, TypeError, AttributeError):
    return StopBehavior.MODEL_DECIDES, MIN_STOPPED


def write_settings(behavior: StopBehavior, min_stopped: float, path: str = SETTINGS_FILE) -> None:
  """Atomic write, so the planner never reads half a file."""
  tmp = path + ".tmp"
  with open(tmp, "w") as f:
    json.dump({"behavior": int(behavior), "min_stop": float(min_stopped)}, f)
  os.replace(tmp, path)
