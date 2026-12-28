"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""

from collections import namedtuple
from enum import IntFlag

from opendbc.car import structs

ButtonType = structs.CarState.ButtonEvent.Type
Button = namedtuple('Button', ['event_type', 'can_addr', 'can_msg', 'values'])


def get_buttons(cruise_btns_msg="CRUISE_BUTTONS"):
  return [
    Button(ButtonType.accelCruise, cruise_btns_msg, "ACC_Accel", [1]),
    Button(ButtonType.decelCruise, cruise_btns_msg, "ACC_Decel", [1]),
    Button(ButtonType.cancel, cruise_btns_msg, "ACC_Cancel", [1]),
    Button(ButtonType.resumeCruise, cruise_btns_msg, "ACC_Resume", [1]),
  ]


# Ram 1500 (DT): the EPS only takes LKAS once the truck passes this speed, then keeps steering down to its own
# cut-out (about 7 mph on later EPS firmware). These EPS firmware versions take it from 0.
RAM_DT_LKAS_ARM_SPEED = 14.5  # m/s
RAM_DT_EPS_FW_ARM_FROM_ZERO = (b"68273275AF", b"68273275AG", b"68312176AE", b"68312176AG")


def ram_dt_lkas_arm_speed(car_fw) -> float:
  if any(fw.ecu == 'eps' and fw.fwVersion in RAM_DT_EPS_FW_ARM_FROM_ZERO for fw in car_fw):
    return 0.
  return RAM_DT_LKAS_ARM_SPEED


class ChryslerSafetyFlagsSP:
  RAM_HD_ALT_BUTTONS = 1


class ChryslerFlagsSP(IntFlag):
  NO_MIN_STEERING_SPEED = 1
  RAM_HD_ALT_BUTTONS = 2
  RAM_DT_UTURN_FIX = 4  # setting, off by default: drop the LKAS request when the driver overrides an idle EPS
