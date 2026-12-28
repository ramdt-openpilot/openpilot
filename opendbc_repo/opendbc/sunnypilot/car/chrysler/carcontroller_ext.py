from opendbc.car import structs
from opendbc.car.interfaces import CarStateBase
from opendbc.car.chrysler.values import RAM_DT
from opendbc.sunnypilot.car.chrysler.values_ext import ChryslerFlagsSP, ram_dt_lkas_arm_speed

GearShifter = structs.CarState.GearShifter


class CarControllerExt:
  def __init__(self, CP: structs.CarParams, CP_SP: structs.CarParamsSP):
    self.CP = CP
    self.CP_SP = CP_SP
    # Ram 1500: the LKAS arming speed comes from the EPS firmware, not from minEnableSpeed. With openpilot
    # longitudinal, minEnableSpeed is -1 (gas/brake engage from a stop), and using it here meant LKAS never armed.
    self.ram_dt_lkas_arm_speed = ram_dt_lkas_arm_speed(CP.carFw)

  def get_lkas_control_bit(self, CS: CarStateBase, CC: structs.CarControl, lkas_control_bit: bool) -> bool:
    if self.CP_SP.flags & ChryslerFlagsSP.NO_MIN_STEERING_SPEED:
      lkas_control_bit = CC.latActive
    elif self.CP.carFingerprint in RAM_DT:
      arm_speed = self.ram_dt_lkas_arm_speed
      if arm_speed <= CS.out.vEgo <= arm_speed + 0.5:
        lkas_control_bit = True
      if arm_speed >= 14.5 and CS.out.gearShifter != GearShifter.drive:
        lkas_control_bit = False
      # Setting "U-Turn Steering Unavailable Fix" (off by default):
      # Stop requesting LKAS while the driver overrides an EPS that is not steering for us (below about 8.6 mph).
      # Route 00000d8b, 840 s: wheel held at full lock (562 deg) at 1 mph, the EPS raised Driver_Override, the request
      # stayed on, and 0.66 s later the EPS set DASM_FAULT, which held until the end of the drive. In 84 minutes with the
      # request on (9 drives) that was the only time both were on; full lock without both never faulted.
      # LKAS then re-arms at the arming speed only. Do not request it earlier: a new request at 14.8 mph after such a drop
      # set DASM_FAULT 0.02 s later, latched past 32 mph and a shift through Reverse (route 00000d8d, 2026-12-22).
      if self.CP_SP.flags & ChryslerFlagsSP.RAM_DT_UTURN_FIX and arm_speed >= 14.5:
        if CS.ram_dt_eps_override:
          lkas_control_bit = False
        # Tell the driver whenever steering waits for the arming speed: after such a drop, at the start and after Reverse.
        CS.ram_dt_steering_off = not lkas_control_bit and CS.out.gearShifter == GearShifter.drive

    return lkas_control_bit
