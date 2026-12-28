"""Ram 1500 "U-Turn Steering Unavailable Fix" (Settings > Vehicle), off by default.

Below about 8.6 mph this EPS stops steering for openpilot, but the steering request stays on so steering comes back as soon
as the truck speeds up. If the driver then pushes the wheel hard against full lock, the EPS reports a driver override while
the request is still on and sets a fault ("Steering Assist Temporarily Unavailable") that lasts until the truck and comma
have been off (route 00000d8b). With the fix on, openpilot drops the request at once in that case. Cost: the EPS only takes a
new request above about 32 mph (asking at 14.8 mph faulted it, route 00000d8d), so steering is off until then and the
screen says so ("Steering Off: Reach 33 mph to Enable"), also at the start of a drive and after Reverse, which need the same
speed. The car code reads the choice as a CarParamsSP flag, set here when the car starts.
"""
import json
import os

from opendbc.car.chrysler.values import RAM_DT
from opendbc.sunnypilot.car.chrysler.values_ext import ChryslerFlagsSP

SETTINGS_FILE = "/data/ram1500_uturn_fix.json"  # a file, not a param: this build ships a precompiled params library


def read_enabled(path: str = SETTINGS_FILE) -> bool:
  try:
    with open(path) as f:
      return json.load(f).get("enabled") is True
  except (OSError, ValueError, TypeError, AttributeError):
    return False


def write_enabled(enabled: bool, path: str = SETTINGS_FILE) -> None:
  """Atomic write, so a reader never sees half a file."""
  tmp = path + ".tmp"
  with open(tmp, "w") as f:
    json.dump({"enabled": bool(enabled)}, f)
  os.replace(tmp, path)


def fix_available(CP) -> bool:
  return CP.carFingerprint in RAM_DT


def apply_uturn_fix_flag(CP, CP_SP, path: str = SETTINGS_FILE) -> bool:
  if not fix_available(CP):
    return False
  if read_enabled(path):
    CP_SP.flags |= ChryslerFlagsSP.RAM_DT_UTURN_FIX.value
    return True
  CP_SP.flags &= ~ChryslerFlagsSP.RAM_DT_UTURN_FIX.value
  return False
