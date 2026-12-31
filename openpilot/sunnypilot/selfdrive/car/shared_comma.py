"""One comma shared between the owner's Ram 1500 and Toyota Camry.

AlphaLongitudinalEnabled is a single device-wide toggle. The Ram build needs it on, and on a Toyota with a
SmartDSU/CAN filter the same toggle hands gas and brake to openpilot. Toyota longitudinal therefore also needs
its own flag file, so the Camry stays on stock ACC until it has been validated (docs 02/07: T0.5, G-T02, G-T06).
Fails closed: with no flag file, a Toyota gets alpha_long=False. Every other brand is unchanged.
Enable (offroad):  touch /data/toyota_long_on      Disable:  rm /data/toyota_long_on

The Camry's radar in-path target (0x680) is a second, separate opt-in on top of Toyota long, so it can be
tested on its own after the braking fix:  touch /data/toyota_radar_on   /   rm /data/toyota_radar_on

Enhanced blind spot (sunnypilot/opendbc#502) for Toyotas whose BSM ECUs only report on request (the TSS-P Camry's 0x3F6
is a constant 1 Hz status, route 00000d74). openpilot polls the left/right BSM ECUs on 0x750 (sub-addresses 0x41/0x42)
above ~7 mph; the panda allows exactly those six diagnostic frames, and only with this option. Opt-in, offroad:
touch /data/toyota_bsm_on   /   rm /data/toyota_bsm_on. Passed in as the ToyotaEnhancedBsm option (a file, not a param:
this build ships a precompiled params library).
"""
import os

from opendbc.car.toyota.values import CAR as TOYOTA_CAR
from opendbc.sunnypilot.car.toyota.values import ToyotaFlagsSP

TOYOTA_LONG_FLAG = "/data/toyota_long_on"
TOYOTA_RADAR_FLAG = "/data/toyota_radar_on"
TOYOTA_BSM_FLAG = "/data/toyota_bsm_on"
TOYOTA_PLATFORMS = frozenset(str(platform) for platform in TOYOTA_CAR)


def alpha_long_for(candidate: str | None, alpha_long_param: bool, flag_path: str = TOYOTA_LONG_FLAG) -> bool:
  if not alpha_long_param:
    return False
  if candidate in TOYOTA_PLATFORMS and not os.path.exists(flag_path):
    return False
  return True


def inpath_radar_for(CP, CP_SP, flag_path: str = TOYOTA_RADAR_FLAG) -> bool:
  """Camry TSS-P + SmartDSU under openpilot long, and the owner's radar flag file present."""
  return (CP.carFingerprint == TOYOTA_CAR.TOYOTA_CAMRY and CP.openpilotLongitudinalControl and
          bool(CP_SP.flags & ToyotaFlagsSP.SMART_DSU) and os.path.exists(flag_path))


def apply_inpath_radar_flag(CP, CP_SP, flag_path: str = TOYOTA_RADAR_FLAG) -> bool:
  if inpath_radar_for(CP, CP_SP, flag_path):
    CP_SP.flags |= ToyotaFlagsSP.INPATH_RADAR_TARGET.value
    return True
  CP_SP.flags &= ~ToyotaFlagsSP.INPATH_RADAR_TARGET.value
  return False


def enhanced_bsm_options(params_list: list, flag_path: str = TOYOTA_BSM_FLAG) -> list:
  """Add the ToyotaEnhancedBsm option for opendbc when the owner's flag file is present. opendbc applies it to
  Toyotas only (and never to SecOC cars), so this is harmless on the Ram. Without the file the on-screen toggle decides."""
  if os.path.exists(flag_path):
    params_list = [p for p in params_list if "ToyotaEnhancedBsm" not in p] + [{"ToyotaEnhancedBsm": "1"}]
  return params_list
