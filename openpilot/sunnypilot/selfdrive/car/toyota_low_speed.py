"""Virtual set speed below the 28 mph cruise minimum, driven by the cruise stalk (owner's 2018 Camry, no full-speed range).

On Toyota the car's cruise set speed is openpilot's maximum (pcmCruise), and this Camry will not set below 28 mph on the dash
(PCM_CRUISE_SM.UI_SET_SPEED = 28, internally PCM_CRUISE_2.SET_SPEED = 43 km/h). The car does report every stalk press, even
at 28: PCM_CRUISE.CRUISE_STATE pulses 9 (up) / 10 (down) for ~30 ms (decoded from the owner's drive 00000d6e).

  - dash 28 or more: unchanged; the comma shows the car's set speed
  - down press while the car was already resting at 28: openpilot target 1 mph lower per press (27 ... 5)
  - holding down at 28: like the car above 28 (drive 00000d70: CRUISE_STATE stays 10 for the whole hold, the car steps
    5 mph every 0.72 s): -1 at the press, then the next multiple of 5 below, every 0.72 s, to 5. A down hold that started
    above 28 carries on below 28 once the car has rested at 28 for 0.2 s.
  - SET while moving 5-27 mph: openpilot target = current speed (the car shows 28)
  - up press while below 28: back to the car's set speed (the car steps to 29 on that press)
  - disengage, or the car's set speed above 28: back to normal
It only ever lowers the target: a car ahead, curves and stops still slow the car further (the planner takes the lowest).
On/off in Settings > Cruise ("Below 28 mph with the Stalk"), /data/toyota_low_speed.json, applies at the next drive.
Imperial cluster only (the floor check uses the dash value in mph).
"""
import json
import os
from collections import deque

SETTINGS_FILE = "/data/toyota_low_speed.json"
FLOOR_MPH = 28          # lowest dash set speed on this Camry
MIN_MPH = 5
PCM_ACTIVE, PCM_UP, PCM_DOWN = 8, 9, 10   # PCM_CRUISE.CRUISE_STATE
REST_FRAMES = 20        # dash value 0.2 s before a press (the dash updates ~10 ms before the pulse)
HOLD_FIRST_STEP_FRAMES = 70   # 100 Hz: first 5 mph step 0.70 s into a hold (car: 0.70-0.72 s)
HOLD_STEP_FRAMES = 72         # then every 0.72 s


def read_enabled(path: str = SETTINGS_FILE) -> bool:
  try:
    with open(path) as f:
      d = json.load(f)
    return bool(d.get("enabled", int(d.get("mph", 0)) > 0))   # "mph" = the first version's file
  except (OSError, ValueError, TypeError, AttributeError):
    return False


def write_enabled(enabled: bool, path: str = SETTINGS_FILE) -> None:
  """Atomic write, so a reader never sees half a file."""
  tmp = path + ".tmp"
  with open(tmp, "w") as f:
    json.dump({"enabled": bool(enabled)}, f)
  os.replace(tmp, path)


def cap_available(CP) -> bool:
  return bool(CP.brand == "toyota" and CP.openpilotLongitudinalControl and CP.pcmCruise)


class LowSpeedCap:
  def __init__(self):
    self.cap_mph: int | None = None
    self.prev_status = 0
    self.prev_engaged = False
    self.hold_frames = 0
    self.dash_history: deque[float] = deque(maxlen=REST_FRAMES)

  def _hold_step_due(self) -> bool:
    n = self.hold_frames - HOLD_FIRST_STEP_FRAMES
    return n >= 0 and n % HOLD_STEP_FRAMES == 0

  def update(self, engaged: bool, dash_mph: float, pcm_status: int, v_ego_mph: float) -> int | None:
    """Call every frame. Returns the virtual set speed in mph, or None for the car's own."""
    dash_before = self.dash_history[0] if self.dash_history else dash_mph
    self.dash_history.append(dash_mph)
    edge = pcm_status != self.prev_status
    self.hold_frames = self.hold_frames + 1 if pcm_status == PCM_DOWN else 0
    new_engagement = engaged and not self.prev_engaged
    self.prev_status, self.prev_engaged = pcm_status, engaged

    if not engaged or dash_mph <= 0 or dash_mph > FLOOR_MPH + 0.5:
      self.cap_mph = None
      return None
    if new_engagement:
      self.cap_mph = int(round(v_ego_mph)) if MIN_MPH <= v_ego_mph < FLOOR_MPH - 0.5 else None
    if edge and pcm_status == PCM_UP:
      self.cap_mph = None
    elif edge and pcm_status == PCM_DOWN and dash_before <= FLOOR_MPH + 0.5:
      self.cap_mph = max(MIN_MPH, (self.cap_mph if self.cap_mph is not None else FLOOR_MPH) - 1)
    elif self._hold_step_due() and dash_before <= FLOOR_MPH + 0.5:
      current = self.cap_mph if self.cap_mph is not None else FLOOR_MPH
      self.cap_mph = max(MIN_MPH, ((current - 1) // 5) * 5)
    return self.cap_mph
