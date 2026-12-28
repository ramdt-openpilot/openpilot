from opendbc.can import CANDefine, CANParser
from opendbc.car import Bus, create_button_events, structs
from opendbc.car.chrysler.chryslercan import CRUISE_BUTTON_SIGNALS, DAS_4_SIGNALS, RamDtPersonalitySync, ram_dt_distance_setting
from opendbc.car.chrysler.values import CUSW_CARS, DBC, STEER_THRESHOLD, RAM_CARS, RAM_DT, ChryslerFlags
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.interfaces import CarStateBase

from opendbc.sunnypilot.car.chrysler.carstate_ext import CarStateExt
from opendbc.sunnypilot.car.chrysler.mads import MadsCarState

ButtonType = structs.CarState.ButtonEvent.Type


class CarState(CarStateBase, MadsCarState, CarStateExt):
  def __init__(self, CP, CP_SP):
    CarStateBase.__init__(self, CP, CP_SP)
    MadsCarState.__init__(self, CP, CP_SP)
    CarStateExt.__init__(self, CP, CP_SP)
    self.CP = CP
    # Ram 1500 openpilot long: stock emergency brake edge, and the one-frame cancel it raises.
    self.stock_aeb_prev = False
    self.stock_aeb_cancel_prev = False
    # Latched like the panda's chrysler_stock_aeb: set by an emergency frame, cleared when the DASM's request is off.
    self.stock_aeb_latched = False
    # The DASM's latest DAS_3 counter and brake-prefill bit (bus 2), for openpilot's own DAS_3.
    self.das3_stock_counter = 0
    self.stock_brk_prep = False
    can_define = CANDefine(DBC[CP.carFingerprint][Bus.pt])

    self.auto_high_beam = 0
    self.button_counter = 0
    self.lkas_car_model = -1

    if CP.carFingerprint in RAM_CARS:
      self.shifter_values = can_define.dv["Transmission_Status"]["Gear_State"]
    else:
      self.shifter_values = can_define.dv["GEAR"]["PRNDL"]

    self.distance_button = 0
    # Ram 1500 long: openpilot's follow bars (set by the car controller from hudControl) and the sync to the truck's.
    self.op_distance_bars = 0
    self.personality_sync = RamDtPersonalitySync()
    # Signal values of each real wheel-button frame received this cycle, oldest first. Ram HD long
    # re-sends them to the stock ACC module (the panda does not forward them there).
    self.cruise_button_frames = []
    # Ram 1500 long: every DASM DAS_4 frame received since the last update (signal values), for the cluster copy.
    self.das4_frames = []
    self.stock_acc_active = False
    self.stock_acc_available = False
    # Ram 1500: the driver is overriding the EPS while its LKAS is not steering (see carcontroller_ext.py)
    self.ram_dt_eps_override = False
    self.ram_dt_steering_off = False  # set by the controller (U-turn fix on): in Drive, steering waits for the arming speed

  def update(self, can_parsers) -> tuple[structs.CarState, structs.CarStateSP]:
    cp = can_parsers[Bus.pt]
    cp_cam = can_parsers[Bus.cam]

    if self.CP.carFingerprint in CUSW_CARS:
      return self.update_cusw(cp, cp_cam)

    ret = structs.CarState()
    ret_sp = structs.CarStateSP()

    prev_distance_button = self.distance_button
    self.distance_button = cp.vl[self.cruise_btns]["ACC_Distance_Dec"]

    # lock info
    ret.doorOpen = any([cp.vl["BCM_1"]["DOOR_OPEN_FL"],
                        cp.vl["BCM_1"]["DOOR_OPEN_FR"],
                        cp.vl["BCM_1"]["DOOR_OPEN_RL"],
                        cp.vl["BCM_1"]["DOOR_OPEN_RR"]])
    ret.seatbeltUnlatched = cp.vl["ORC_1"]["SEATBELT_DRIVER_UNLATCHED"] == 1

    # brake pedal
    ret.brakePressed = cp.vl["ESP_1"]['Brake_Pedal_State'] == 1  # Physical brake pedal switch

    # gas pedal
    ret.gasPressed = cp.vl["ECM_5"]["Accelerator_Position"] > 1e-5

    # car speed
    if self.CP.carFingerprint in RAM_CARS:
      ret.vEgoRaw = cp.vl["ESP_8"]["Vehicle_Speed"] * CV.KPH_TO_MS
      ret.gearShifter = self.parse_gear_shifter(self.shifter_values.get(cp.vl["Transmission_Status"]["Gear_State"], None))
    else:
      ret.vEgoRaw = (cp.vl["SPEED_1"]["SPEED_LEFT"] + cp.vl["SPEED_1"]["SPEED_RIGHT"]) / 2.
      ret.gearShifter = self.parse_gear_shifter(self.shifter_values.get(cp.vl["GEAR"]["PRNDL"], None))
    ret.vEgo, ret.aEgo = self.update_speed_kf(ret.vEgoRaw)
    ret.standstill = not ret.vEgoRaw > 0.001

    # button presses
    ret.leftBlinker, ret.rightBlinker = self.update_blinker_from_stalk(200, cp.vl["STEERING_LEVERS"]["TURN_SIGNALS"] == 1,
                                                                       cp.vl["STEERING_LEVERS"]["TURN_SIGNALS"] == 2)
    ret.genericToggle = cp.vl["STEERING_LEVERS"]["HIGH_BEAM_PRESSED"] == 1

    # steering wheel
    ret.steeringAngleDeg = cp.vl["STEERING"]["STEERING_ANGLE"] + cp.vl["STEERING"]["STEERING_ANGLE_HP"]
    ret.steeringRateDeg = cp.vl["STEERING"]["STEERING_RATE"]
    ret.steeringTorque = cp.vl["EPS_2"]["COLUMN_TORQUE"]
    ret.steeringTorqueEps = cp.vl["EPS_2"]["EPS_TORQUE_MOTOR"]
    ret.steeringPressed = abs(ret.steeringTorque) > STEER_THRESHOLD

    # cruise state
    cp_cruise = cp_cam if self.CP.carFingerprint in RAM_CARS else cp

    # Raw stock DAS_3 (bus 2 for RAM). available is used as-is, with no hold: the panda
    # (mads.h) exits lateral on the same falling ACC_AVAILABLE edge, so they have to agree.
    # It is also what our own DAS_3 ACC_AVAILABLE bit is built from. Do not derive it from
    # ESP_1 ACC_Enabled, which only echoes our DAS_3.
    self.stock_acc_available = cp_cruise.vl["DAS_3"]["ACC_AVAILABLE"] == 1
    # The controller cancels stock ACC from this, without treating it as engaged.
    self.stock_acc_active = cp_cruise.vl["DAS_3"]["ACC_ACTIVE"] == 1
    # Stock ACC still sees forwarded buttons and can set ACC_ACTIVE on bus 2.
    # That frame is not what the powertrain follows while we transmit DAS_3.
    # Reporting it as enabled makes selfdrived cancel and raise cruiseMismatch.
    ret.cruiseState.enabled = False if self.CP.openpilotLongitudinalControl else self.stock_acc_active
    ret.cruiseState.available = self.stock_acc_available
    ret.cruiseState.speed = cp_cruise.vl["DAS_4"]["ACC_SET_SPEED_KPH"] * CV.KPH_TO_MS
    ret.cruiseState.nonAdaptive = cp_cruise.vl["DAS_4"]["ACC_STATE"] in (1, 2)  # 1 NormalCCOn and 2 NormalCCSet
    ret.cruiseState.standstill = cp_cruise.vl["DAS_3"]["ACC_STANDSTILL"] == 1
    ret.accFaulted = cp_cruise.vl["DAS_3"]["ACC_FAULTED"] != 0

    # Ram 1500, openpilot long: the DASM's emergency brake request arrives in its own DAS_3 (route 00000d62).
    # Same test as the panda (chrysler.h, chrysler_stock_aeb). While it holds, the panda forwards the DASM's
    # DAS_3 and the controller stops sending ours.
    # Every frame received since the last update is checked in order (vl_all), so one emergency frame followed by
    # a normal one in the same update is not missed. The latch holds through any milder request (a hold or taper
    # after the emergency) and clears only when the request is fully off, as in the panda.
    stock_aeb_started = False
    if self.CP.carFingerprint in RAM_DT and self.CP.openpilotLongitudinalControl:
      das_3_all = cp_cruise.vl_all["DAS_3"]
      for req, decel, cbp in zip(das_3_all["ACC_DECEL_REQ"], das_3_all["ACC_DECEL"], das_3_all["COLLISION_BRK_PREP"], strict=True):
        if req > 1 or decel < -5.0 or cbp == 1:
          stock_aeb_started |= not self.stock_aeb_latched
          self.stock_aeb_latched = True
        elif req == 0 and decel > 3.99 and cbp == 0:  # 3.9943 m/s^2 (raw 4093) is the no-brake value
          self.stock_aeb_latched = False
      ret.stockAeb = self.stock_aeb_latched
      self.das3_stock_counter = int(cp_cruise.vl["DAS_3"]["COUNTER"])
      self.stock_brk_prep = cp_cruise.vl["DAS_3"]["ACC_BRK_PREP"] == 1
      das_4_all = cp_cruise.vl_all["DAS_4"]
      self.das4_frames = [{sig: das_4_all[sig][i] for sig in DAS_4_SIGNALS} for i in range(len(das_4_all["ACC_STATE"]))]
    # When an emergency starts, act as if Cancel was pressed: openpilot gas/brake disengages and waits for
    # Resume, while MADS keeps steering (mads.py drops buttonCancel after the engage state machine has run).
    # The panda clears controls_allowed on the same frame. One-frame press, so it fires once per event.
    stock_aeb_cancel = stock_aeb_started and not self.stock_aeb_cancel_prev
    self.stock_aeb_prev = ret.stockAeb

    if self.CP.carFingerprint in RAM_CARS:
      # Auto High Beam isn't Located in this message on chrysler or jeep currently located in 729 message
      self.auto_high_beam = cp_cam.vl["DAS_6"]['AUTO_HIGH_BEAM_ON']
      ret.steerFaultTemporary = cp.vl["EPS_3"]["DASM_FAULT"] == 1
      if self.CP.carFingerprint in RAM_DT:
        self.ram_dt_eps_override = cp.vl["EPS_3"]["Driver_Override"] == 1 and cp.vl["EPS_3"]["Activation_Status"] == 0
        ret.lowSpeedAlert = self.ram_dt_steering_off
    else:
      ret.steerFaultTemporary = cp.vl["EPS_2"]["LKAS_TEMPORARY_FAULT"] == 1
      ret.steerFaultPermanent = cp.vl["EPS_2"]["LKAS_STATE"] == 4

    # blindspot sensors
    if self.CP.flags & ChryslerFlags.HAS_BSM:
      ret.leftBlindspot = cp.vl["BSM_1"]["LEFT_STATUS"] == 1
      ret.rightBlindspot = cp.vl["BSM_1"]["RIGHT_STATUS"] == 1

    self.lkas_car_model = cp_cam.vl["DAS_6"]["CAR_MODEL"]
    self.button_counter = cp.vl[self.cruise_btns]["COUNTER"]
    btn_all = cp.vl_all[self.cruise_btns]
    self.cruise_button_frames = [{sig: btn_all[sig][i] for sig in CRUISE_BUTTON_SIGNALS} for i in range(len(btn_all["COUNTER"]))]

    MadsCarState.update_mads(self, ret, can_parsers)
    CarStateExt.update_ext(self, ret, ret_sp, can_parsers)

    if self.CP.openpilotLongitudinalControl and self.CP.carFingerprint in RAM_DT:
      # Ram 1500 long: both distance buttons reach the DASM, which keeps the truck's 4-step setting (the cluster
      # bars). openpilot follows that setting instead of counting closer-button presses (G-R24).
      setting = ram_dt_distance_setting(cp_cruise.vl["DAS_4"])
      ret_sp.followDistanceSetting = 0 if setting is None else setting + 1  # the planner sets the gap from it
      sync = self.personality_sync.update(setting, self.op_distance_bars)
      distance_events = [structs.CarState.ButtonEvent(pressed=False, type=ButtonType.gapAdjustCruise)] if sync else []
    else:
      distance_events = create_button_events(self.distance_button, prev_distance_button, {1: ButtonType.gapAdjustCruise})

    ret.buttonEvents = [
      *distance_events,
      *create_button_events(self.lkas_button, self.prev_lkas_button, {1: ButtonType.lkas}),
      *self.button_events,
      *create_button_events(stock_aeb_cancel, self.stock_aeb_cancel_prev, {1: ButtonType.cancel}),
    ]
    self.stock_aeb_cancel_prev = stock_aeb_cancel

    return ret, ret_sp

  def update_button_enable(self, buttonEvents: list[structs.CarState.ButtonEvent]):
    # Stock ACC enables from accel/decel. Resume is the other engage button on these trucks,
    # and safety enters controls_allowed on its falling edge too.
    if self.CP.openpilotLongitudinalControl and not self.CP.pcmCruise:
      for b in buttonEvents:
        if b.type in (ButtonType.accelCruise, ButtonType.decelCruise, ButtonType.resumeCruise) and not b.pressed:
          return True
      return False
    return super().update_button_enable(buttonEvents)

  def update_cusw(self, cp, cp_cam):
    ret = structs.CarState()
    ret_sp = structs.CarStateSP()

    ret.doorOpen = any([cp.vl["DOORS"]["DOOR_OPEN_FL"],
                        cp.vl["DOORS"]["DOOR_OPEN_FR"],
                        cp.vl["DOORS"]["DOOR_OPEN_RL"],
                        cp.vl["DOORS"]["DOOR_OPEN_RR"]])
    ret.seatbeltUnlatched = bool(cp.vl["SEATBELT_STATUS"]["SEATBELT_DRIVER_UNLATCHED"])

    ret.brakePressed = bool(cp.vl["BRAKE_3"]["DRIVER_BRAKE_SWITCH"])
    ret.gasPressed = cp.vl["ACCEL_GAS"]["GAS_HUMAN"] > 0

    ret.espDisabled = bool(cp.vl["TRACTION_BUTTON"]["TRACTION_OFF"])

    ret.vEgoRaw = cp.vl["BRAKE_1"]["VEHICLE_SPEED"]
    ret.vEgo, ret.aEgo = self.update_speed_kf(ret.vEgoRaw)
    ret.standstill = not ret.vEgoRaw > 0.001
    self.parse_wheel_speeds(ret,
      cp.vl["WHEEL_SPEEDS_FRONT"]["WHEEL_SPEED_FL"],
      cp.vl["WHEEL_SPEEDS_REAR"]["WHEEL_SPEED_RR"],
      cp.vl["WHEEL_SPEEDS_REAR"]["WHEEL_SPEED_RL"],
      cp.vl["WHEEL_SPEEDS_FRONT"]["WHEEL_SPEED_FR"],
      unit=1,
    )

    ret.leftBlinker = cp.vl["STEERING_LEVERS"]["TURN_SIGNALS"] == 1
    ret.rightBlinker = cp.vl["STEERING_LEVERS"]["TURN_SIGNALS"] == 2
    ret.steeringAngleDeg = cp.vl["STEERING"]["STEER_ANGLE"]
    ret.gearShifter = self.parse_gear_shifter(self.shifter_values.get(cp.vl["GEAR"]["PRNDL"], None))

    ret.cruiseState.speed = cp.vl["ACC_HUD"]["ACC_SET_SPEED_KMH"] * CV.KPH_TO_MS
    ret.cruiseState.available = bool(cp.vl["ACC_CONTROL"]["ACC_MAIN_ON"])
    ret.cruiseState.enabled = bool(cp.vl["ACC_CONTROL"]["ACC_ACTIVE"])

    ret.steeringTorque = cp.vl["EPS_STATUS"]["TORQUE_DRIVER"]
    ret.steeringTorqueEps = cp.vl["EPS_STATUS"]["TORQUE_MOTOR"]
    ret.steeringPressed = abs(ret.steeringTorque) > STEER_THRESHOLD
    ret.steerFaultPermanent = bool(cp.vl["EPS_STATUS"]["LKAS_FAULT"])

    if self.CP.flags & ChryslerFlags.HAS_BSM:
      ret.leftBlindspot = bool(cp.vl["BSM_LEFT"]["LEFT_DETECTED"])
      ret.rightBlindspot = bool(cp.vl["BSM_RIGHT"]["RIGHT_DETECTED"])

    self.lkas_car_model = cp_cam.vl["DAS_6"]["CAR_MODEL"]

    return ret, ret_sp

  @staticmethod
  def get_can_parsers(CP, CP_SP):
    return {
      Bus.pt: CANParser(DBC[CP.carFingerprint][Bus.pt], [], 0),
      Bus.cam: CANParser(DBC[CP.carFingerprint][Bus.pt], [], 2),
    }
