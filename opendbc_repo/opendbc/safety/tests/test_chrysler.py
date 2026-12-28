#!/usr/bin/env python3
import unittest

from opendbc.car.chrysler.values import ChryslerSafetyFlags
from opendbc.sunnypilot.car.chrysler.values_ext import ChryslerSafetyFlagsSP
from opendbc.car.structs import CarParams
from opendbc.safety.tests.libsafety import libsafety_py
import opendbc.safety.tests.common as common
class TestChryslerSafety(common.CarSafetyTest, common.MotorTorqueSteeringSafetyTest):
  DBC = "chrysler_pacifica_2017_hybrid_generated"
  SAFETY_MODEL = CarParams.SafetyModel.chrysler

  TX_MSGS = [[0x23B, 0], [0x292, 0], [0x2A6, 0], [0x2D9, 0]]
  RELAY_MALFUNCTION_ADDRS = {0: (0x292, 0x2A6, 0x2D9)}
  FWD_BLACKLISTED_ADDRS = {2: [0x292, 0x2A6, 0x2D9]}

  MAX_RATE_UP = 3
  MAX_RATE_DOWN = 3
  MAX_TORQUE_LOOKUP = [0], [261]
  MAX_RT_DELTA = 112
  MAX_TORQUE_ERROR = 80

  LKAS_ACTIVE_VALUE = 1

  DAS_BUS = 0

  def _button_msg(self, cancel=False, resume=False, accel=False, decel=False):
    values = {"ACC_Cancel": cancel, "ACC_Resume": resume, "ACC_Accel": accel, "ACC_Decel": decel}
    return self.packer.make_can_msg_safety("CRUISE_BUTTONS", self.DAS_BUS, values)

  def _pcm_status_msg(self, enable):
    values = {"ACC_ACTIVE": enable}
    return self.packer.make_can_msg_safety("DAS_3", self.DAS_BUS, values)

  def _speed_msg(self, speed):
    values = {"SPEED_LEFT": speed, "SPEED_RIGHT": speed}
    return self.packer.make_can_msg_safety("SPEED_1", 0, values)

  def _user_gas_msg(self, gas):
    values = {"Accelerator_Position": gas}
    return self.packer.make_can_msg_safety("ECM_5", 0, values)

  def _user_brake_msg(self, brake):
    values = {"Brake_Pedal_State": 1 if brake else 0}
    return self.packer.make_can_msg_safety("ESP_1", 0, values)

  def _torque_meas_msg(self, torque):
    values = {"EPS_TORQUE_MOTOR": torque}
    return self.packer.make_can_msg_safety("EPS_2", 0, values)

  def _torque_cmd_msg(self, torque, steer_req=1):
    values = {"STEERING_TORQUE": torque, "LKAS_CONTROL_BIT": self.LKAS_ACTIVE_VALUE if steer_req else 0}
    return self.packer.make_can_msg_safety("LKAS_COMMAND", 0, values)

  def test_buttons(self):
    for controls_allowed in (True, False):
      self.safety.set_controls_allowed(controls_allowed)

      # resume/accel/decel only while controls allowed
      self.assertEqual(controls_allowed, self._tx(self._button_msg(resume=True)))
      self.assertEqual(controls_allowed, self._tx(self._button_msg(accel=True)))
      self.assertEqual(controls_allowed, self._tx(self._button_msg(decel=True)))

      # can always cancel
      self.assertTrue(self._tx(self._button_msg(cancel=True)))

      # invalid: more than one button pressed
      combos = [
        # 2 buttons
        {"cancel": True, "resume": True},
        {"cancel": True, "accel": True},
        {"cancel": True, "decel": True},
        {"resume": True, "accel": True},
        {"resume": True, "decel": True},
        {"accel": True, "decel": True},

        # 3 buttons
        {"cancel": True, "resume": True, "accel": True},
        {"cancel": True, "resume": True, "decel": True},
        {"cancel": True, "accel": True, "decel": True},
        {"resume": True, "accel": True, "decel": True},

        # all 4 buttons
        {"cancel": True, "resume": True, "accel": True, "decel": True},
      ]

      for combo in combos:
        with self.subTest(combo=combo):
          self.assertFalse(self._tx(self._button_msg(**combo)))

  def _lkas_button_msg(self, enabled):
    values = {"TOGGLE_LKAS": enabled}
    return self.packer.make_can_msg_safety("TRACTION_BUTTON", 0, values)

  def _ignore_frequency_check_msgs(self):
    return [self._lkas_button_msg(False)]


class ChryslerRamButtonFilterBase:
  """Ram HD and Ram 1500 wheel buttons, as seen by the DASM on bus 2.

  Long off: stock forwarding (bus 0 -> 2), and only a cancel (or a set button while controls are
  allowed) may be sent. Long on: the panda no longer forwards the buttons to the DASM, and
  openpilot sends every real frame itself with accel/decel/resume cleared.
  """

  BUTTON_ADDR = 0x23A
  OTHER_BUTTON_ADDR = 0x23B
  BUTTON_BUS = 0
  SET_MASK = 0x1C  # ACC_Accel | ACC_Decel | ACC_Resume

  def _button_bytes(self, byte0, byte1=0):
    return common.make_msg(2, self.BUTTON_ADDR, 3, bytes([byte0, byte1, 0]))

  def test_buttons_forwarded_to_dasm_unless_long(self):
    blocked = self.FILTER_ACTIVE
    self.assertEqual(-1 if blocked else 2, self.safety.safety_fwd_hook(self.BUTTON_BUS, self.BUTTON_ADDR))
    # the DASM side is never blocked, and the other button address (HD only) is always stock forwarded
    self.assertEqual(0, self.safety.safety_fwd_hook(2, self.BUTTON_ADDR))
    if self.OTHER_BUTTON_ADDR is not None:
      self.assertEqual(2, self.safety.safety_fwd_hook(0, self.OTHER_BUTTON_ADDR))
      self.assertEqual(0, self.safety.safety_fwd_hook(2, self.OTHER_BUTTON_ADDR))

  def test_buttons_on_dasm_bus_flag_relay_malfunction_only_when_long(self):
    self._rx(common.make_msg(2, self.BUTTON_ADDR, 3))
    self.assertEqual(self.FILTER_ACTIVE, self.safety.get_relay_malfunction())

  def test_filtered_frames_tx_rules(self):
    # Every byte 0 value, with and without controls allowed, on bus 2.
    for controls_allowed in (True, False):
      self.safety.set_controls_allowed(controls_allowed)
      for byte0 in range(256):
        for byte1 in (0x00, 0x01, 0xF0, 0xF1):
          with self.subTest(controls_allowed=controls_allowed, byte0=byte0, byte1=byte1):
            set_cleared = (byte0 & self.SET_MASK) == 0
            single_set = byte0 in (0x04, 0x08, 0x10)
            expected = (byte0 == 0x01) or (self.FILTER_ACTIVE and set_cleared) or (single_set and controls_allowed)
            self.assertEqual(expected, self._tx(self._button_bytes(byte0, byte1)))

  def test_filtered_frames_wrong_bus_or_length_rejected(self):
    for bus in (0, 1):
      self.assertFalse(self._tx(common.make_msg(bus, self.BUTTON_ADDR, 3, b"\x00\x00\x00")))
    self.assertFalse(self._tx(common.make_msg(2, self.BUTTON_ADDR, 8)))
    self.assertFalse(self._tx(common.make_msg(2, self.BUTTON_ADDR, 2, b"\x00\x00")))


class TestChryslerRamDTSafety(ChryslerRamButtonFilterBase, TestChryslerSafety):
  DBC = "chrysler_ram_dt_generated"
  FILTER_ACTIVE = False
  BUTTON_ADDR = 0xB1
  OTHER_BUTTON_ADDR = None

  SAFETY_PARAM = ChryslerSafetyFlags.RAM_DT

  TX_MSGS = [[0xB1, 2], [0xA6, 0], [0xFA, 0]]
  RELAY_MALFUNCTION_ADDRS = {0: (0xA6, 0xFA)}
  FWD_BLACKLISTED_ADDRS = {2: [0xA6, 0xFA]}

  MAX_RATE_UP = 6
  MAX_RATE_DOWN = 6
  MAX_TORQUE_LOOKUP = [0], [350]

  DAS_BUS = 2

  LKAS_ACTIVE_VALUE = 2

  def _speed_msg(self, speed):
    values = {"Vehicle_Speed": speed}
    return self.packer.make_can_msg_safety("ESP_8", 0, values)

  def _lkas_button_msg(self, enabled):
    values = {"LKAS_Button": enabled}
    return self.packer.make_can_msg_safety("Center_Stack_2", 0, values)


class TestChryslerRamHDSafety(ChryslerRamButtonFilterBase, TestChryslerSafety):
  DBC = "chrysler_ram_hd_generated"
  FILTER_ACTIVE = False

  SAFETY_PARAM = ChryslerSafetyFlags.RAM_HD

  TX_MSGS = [[0x275, 0], [0x276, 0], [0x23A, 2]]
  RELAY_MALFUNCTION_ADDRS = {0: (0x276, 0x275)}
  FWD_BLACKLISTED_ADDRS = {2: [0x275, 0x276]}

  MAX_TORQUE_LOOKUP = [0], [361]
  MAX_RATE_UP = 14
  MAX_RATE_DOWN = 14
  MAX_RT_DELTA = 182

  DAS_BUS = 2

  LKAS_ACTIVE_VALUE = 2

  def _speed_msg(self, speed):
    values = {"Vehicle_Speed": speed}
    return self.packer.make_can_msg_safety("ESP_8", 0, values)

  def _lkas_button_msg(self, enabled):
    values = {"LKAS_Button": enabled}
    return self.packer.make_can_msg_safety("Center_Stack_2", 0, values)


class TestChryslerRamHDAltButtonSafety(TestChryslerRamHDSafety):
  TX_MSGS = [[0x275, 0], [0x276, 0], [0x23B, 2]]
  BUTTON_ADDR = 0x23B
  OTHER_BUTTON_ADDR = 0x23A

  def setUp(self):
    # Base setUp reapplies _safety_param_sp, so the alt-button flag has to live there.
    self._safety_param_sp = ChryslerSafetyFlagsSP.RAM_HD_ALT_BUTTONS
    libsafety_py.libsafety.set_current_safety_param_sp(self._safety_param_sp)
    super().setUp()

  def _button_msg(self, cancel=False, resume=False, accel=False, decel=False):
    values = {"ACC_Cancel": cancel, "ACC_Resume": resume, "ACC_Accel": accel, "ACC_Decel": decel}
    return self.packer.make_can_msg_safety("CRUISE_BUTTONS_ALT", self.DAS_BUS, values)


class ChryslerLongitudinalSafetyBase:
  """openpilot longitudinal: engine torque for accel, ACC_DECEL (m/s^2) for brake.

  Stock ACC does not engage. Resume, accel and decel do, on the falling edge,
  and only while ACC main (DAS_3 ACC_AVAILABLE) is on. Cancel, and the brake
  pedal, disengage. Gas is an override: controls_allowed stays
  set so lateral can continue. The torque request must then be inactive, or the
  stock coast placeholder (about -90 Nm, ACC still active, max and fuel-shutoff bits off).
  Positive torque is not combined with a friction-brake request. Negative torque is.
  """

  # -120 Nm is the safety floor. Deepest stock request was -98 Nm.
  MIN_ENGINE_TORQUE = -120.0
  MAX_ENGINE_TORQUE = 500.0
  INACTIVE_ENGINE_TORQUE = 0.0
  MIN_POSSIBLE_ENGINE_TORQUE = -500.0
  MAX_POSSIBLE_ENGINE_TORQUE = 1547.5

  MIN_DECEL = -3.5
  MAX_DECEL = 0.0
  # Raw 4093. 4.0 packs to 4094, which this truck does not send.
  INACTIVE_DECEL = 3.9943
  MIN_POSSIBLE_DECEL = -16.0
  MAX_POSSIBLE_DECEL = 4.01

  BUTTON_MSG = "CRUISE_BUTTONS"
  LONG_BUS = 0
  # Top of the gas-override coast band (Nm).
  OVERRIDE_TORQUE_MAX = -50.0
  # GR_MAX_REQ the stock HD module sends with a hard brake. The 1500 overrides it with 0.
  HARD_BRAKE_GR = 4

  def test_disable_control_allowed_from_cruise(self):
    pass

  def test_enable_control_allowed_from_cruise(self):
    pass

  def test_cruise_engaged_prev(self):
    pass

  def _rx_button_msg(self, cancel=False, resume=False, accel=False, decel=False):
    values = {"ACC_Cancel": cancel, "ACC_Resume": resume, "ACC_Accel": accel, "ACC_Decel": decel}
    return self.packer.make_can_msg_safety(self.BUTTON_MSG, 0, values)

  def _torque_msg(self, torque):
    commanding = torque != self.INACTIVE_ENGINE_TORQUE
    values = {
      "ENGINE_TORQUE_REQUEST": torque,
      "ENGINE_TORQUE_REQUEST_MAX": 1 if commanding else 0,
      "ACC_ACTIVE": 1 if commanding else 0,
      "ACC_DECEL": self.INACTIVE_DECEL,
      "ACC_DECEL_REQ": 0,
      "DISABLE_FUEL_SHUTOFF": 1 if commanding else 0,
    }
    return self.packer.make_can_msg_safety("DAS_3", self.LONG_BUS, values)

  def _decel_msg(self, decel):
    braking = decel != self.INACTIVE_DECEL
    values = {
      "ENGINE_TORQUE_REQUEST": self.INACTIVE_ENGINE_TORQUE,
      "ENGINE_TORQUE_REQUEST_MAX": 1 if braking else 0,
      "ACC_ACTIVE": 1 if braking else 0,
      "ACC_DECEL": decel,
      "ACC_DECEL_REQ": 1 if braking else 0,
      "DISABLE_FUEL_SHUTOFF": 1 if braking else 0,
    }
    return self.packer.make_can_msg_safety("DAS_3", self.LONG_BUS, values)

  def _das5_msg(self, wheel_torque=-7767, wheel_active=0, set_speed=0, fcw_state=1, fcw_distance=3, stock_tail=True):
    values = {
      "WHEEL_TORQUE_REQUEST": wheel_torque,
      "WHEEL_TORQUE_REQUEST_ACTIVE": wheel_active,
      "FCW_STATE": fcw_state,
      "FCW_DISTANCE": fcw_distance,
      "SET_SPEED_KPH": set_speed,
      "COUNTER": 0,
    }
    addr, dat, _ = self.packer.make_can_msg("DAS_5", self.LONG_BUS, values)
    dat = bytearray(dat)
    if stock_tail:
      dat[6] = 0
      dat[7] = 0xFF
    return libsafety_py.make_CANPacket(addr, self.LONG_BUS, bytes(dat))

  def _das4_msg(self, fcw_brake=0, acc_state=4, set_speed_kph=0, fcw_disabled=1):
    values = {
      "FCW_BRAKE_ENABLED": fcw_brake,
      "FCW_BRAKE_DISABLED": fcw_disabled,
      "ACC_STATE": acc_state,
      "ACC_SET_SPEED_KPH": set_speed_kph,
    }
    if getattr(self, "RAM_HD_ICON", False):
      icon = {4: 8, 3: 2}.get(acc_state, 1)  # Ram HD needs a cluster icon nibble (byte 5 low nibble)
      values.update({"ACC_HUD_MODE": icon >> 2, "ACC_DISTANCE_CONFIG_2": icon & 3})
    return self.packer.make_can_msg_safety("DAS_4", self.LONG_BUS, values)

  def test_torque_limits(self):
    self._generic_limit_safety_check(self._torque_msg, self.MIN_ENGINE_TORQUE, self.MAX_ENGINE_TORQUE,
                                     self.MIN_POSSIBLE_ENGINE_TORQUE, self.MAX_POSSIBLE_ENGINE_TORQUE,
                                     test_delta=1, inactive_value=self.INACTIVE_ENGINE_TORQUE)

  def test_decel_limits(self):
    self._generic_limit_safety_check(self._decel_msg, self.MIN_DECEL, self.MAX_DECEL,
                                     self.MIN_POSSIBLE_DECEL, self.MAX_POSSIBLE_DECEL,
                                     test_delta=0.1, inactive_value=self.INACTIVE_DECEL)

  def _das3(self, **kwargs):
    values = {
      "ENGINE_TORQUE_REQUEST": 0,
      "ENGINE_TORQUE_REQUEST_MAX": 0,
      "ACC_ACTIVE": 0,
      "ACC_DECEL": self.INACTIVE_DECEL,
      "ACC_DECEL_REQ": 0,
      "DISABLE_FUEL_SHUTOFF": 0,
      "GR_MAX_REQ": 0,
    }
    values.update(kwargs)
    return self.packer.make_can_msg_safety("DAS_3", self.LONG_BUS, values)

  def test_no_positive_torque_with_brake(self):
    # Positive torque stacked on ACC_DECEL can accelerate into a stop. Reject it.
    # Stock does send about -80 Nm together with the friction brake. Allow that.
    self.safety.set_controls_allowed(True)
    self.assertFalse(self._tx(self._das3(
      ACC_ACTIVE=1, ENGINE_TORQUE_REQUEST=100, ENGINE_TORQUE_REQUEST_MAX=1,
      ACC_DECEL=-1.0, ACC_DECEL_REQ=1, DISABLE_FUEL_SHUTOFF=1,
    )))
    self.assertTrue(self._tx(self._das3(
      ACC_ACTIVE=1, ENGINE_TORQUE_REQUEST=-80, ENGINE_TORQUE_REQUEST_MAX=1,
      ACC_DECEL=-2.5, ACC_DECEL_REQ=1, DISABLE_FUEL_SHUTOFF=1, GR_MAX_REQ=self.HARD_BRAKE_GR,
    )))
    self.assertTrue(self._tx(self._das3(
      ACC_ACTIVE=1, ENGINE_TORQUE_REQUEST=-80, ENGINE_TORQUE_REQUEST_MAX=1,
      ACC_DECEL=-0.4, ACC_DECEL_REQ=1, DISABLE_FUEL_SHUTOFF=1, GR_MAX_REQ=0,
    )))
    # GR_MAX_REQ was 4 only while the hard brake was active, and never any other value.
    self.assertFalse(self._tx(self._das3(
      ACC_ACTIVE=1, ENGINE_TORQUE_REQUEST=100, ENGINE_TORQUE_REQUEST_MAX=1,
      DISABLE_FUEL_SHUTOFF=1, GR_MAX_REQ=4,
    )))
    self.assertFalse(self._tx(self._das3(
      ACC_ACTIVE=1, ENGINE_TORQUE_REQUEST=-80, ENGINE_TORQUE_REQUEST_MAX=1,
      ACC_DECEL=-2.5, ACC_DECEL_REQ=1, DISABLE_FUEL_SHUTOFF=1, GR_MAX_REQ=2,
    )))

  def test_stock_decel_sentinel(self):
    # Stock no-brake value is 3.9943 m/s^2 (raw 4093). 4.0 packs to a different raw.
    for allowed in (True, False):
      self.safety.set_controls_allowed(allowed)
      self.assertTrue(self._tx(self._decel_msg(3.9943)))
      self.assertFalse(self._tx(self._decel_msg(4.0)))

  def test_stock_coast_torque_allowed(self):
    # Deepest stock request was -98 Nm. -120 is the floor. 937 Nm stays outside
    # every cap. 532.5 Nm is outside the 500 Nm cap and inside the Ram HD 740 Nm cap.
    self.safety.set_controls_allowed(True)
    self.assertTrue(self._tx(self._torque_msg(-98)))
    self.assertTrue(self._tx(self._torque_msg(-120)))
    self.assertFalse(self._tx(self._torque_msg(-121)))
    self.assertEqual(self._tx(self._torque_msg(532.5)), 532.5 <= self.MAX_ENGINE_TORQUE)
    self.assertTrue(self._tx(self._torque_msg(self.MAX_ENGINE_TORQUE)))
    self.assertFalse(self._tx(self._torque_msg(self.MAX_ENGINE_TORQUE + 1)))
    self.assertFalse(self._tx(self._torque_msg(937)))
    self.safety.set_controls_allowed(False)
    self.assertFalse(self._tx(self._torque_msg(-98)))

  def test_fuel_shutoff_bit_only_while_allowed(self):
    self.safety.set_controls_allowed(True)
    self.assertTrue(self._tx(self._torque_msg(152)))
    self.safety.set_controls_allowed(False)
    values = {
      "ENGINE_TORQUE_REQUEST": 0,
      "ACC_DECEL": self.INACTIVE_DECEL,
      "DISABLE_FUEL_SHUTOFF": 1,
    }
    self.assertFalse(self._tx(self.packer.make_can_msg_safety("DAS_3", self.LONG_BUS, values)))

  def test_gas_override_blocks_longitudinal(self):
    self.safety.set_controls_allowed(True)
    self._rx(self._user_gas_msg(1))
    # Lateral engagement stays. The planner command does not: either a fully
    # inactive frame, or the stock override (ACC on, coast torque, max bit off).
    self.assertTrue(self.safety.get_controls_allowed())
    self.assertFalse(self.safety.get_longitudinal_allowed())
    self.assertFalse(self._tx(self._torque_msg(100)))
    self.assertFalse(self._tx(self._decel_msg(-1.0)))
    self.assertTrue(self._tx(self._torque_msg(self.INACTIVE_ENGINE_TORQUE)))
    self.assertTrue(self._tx(self._das3(
      ACC_ACTIVE=1, ENGINE_TORQUE_REQUEST=-90, ENGINE_TORQUE_REQUEST_MAX=0,
      DISABLE_FUEL_SHUTOFF=0,
    )))
    self.assertTrue(self._tx(self._das3(
      ACC_ACTIVE=1, ENGINE_TORQUE_REQUEST=self.OVERRIDE_TORQUE_MAX, ENGINE_TORQUE_REQUEST_MAX=0,
    )))
    self.assertTrue(self._tx(self._das3(
      ACC_ACTIVE=1, ENGINE_TORQUE_REQUEST=-120, ENGINE_TORQUE_REQUEST_MAX=0,
    )))
    # The max bit, fuel-shutoff disable, positive torque, and a friction brake
    # all drop during the override. The ECM follows the pedal, not this request.
    self.assertFalse(self._tx(self._das3(
      ACC_ACTIVE=1, ENGINE_TORQUE_REQUEST=-90, ENGINE_TORQUE_REQUEST_MAX=1,
    )))
    self.assertFalse(self._tx(self._das3(
      ACC_ACTIVE=1, ENGINE_TORQUE_REQUEST=-90, DISABLE_FUEL_SHUTOFF=1,
    )))
    self.assertFalse(self._tx(self._das3(
      ACC_ACTIVE=1, ENGINE_TORQUE_REQUEST=self.OVERRIDE_TORQUE_MAX + 1, ENGINE_TORQUE_REQUEST_MAX=0,
    )))
    self.assertFalse(self._tx(self._das3(
      ACC_ACTIVE=1, ENGINE_TORQUE_REQUEST=200, ENGINE_TORQUE_REQUEST_MAX=0,
    )))
    self._rx(self._user_gas_msg(0))
    self.assertTrue(self.safety.get_longitudinal_allowed())
    self.assertTrue(self._tx(self._torque_msg(100)))

  def test_cancel_disengages(self):
    self.safety.set_controls_allowed(True)
    self._rx(self._rx_button_msg(cancel=True))
    self.assertFalse(self.safety.get_controls_allowed())

  def _acc_main_msg(self, main_on):
    # Stock DAS_3, on the bus the ACC module transmits. Bit 20 is ACC main.
    values = {"ACC_AVAILABLE": 1 if main_on else 0}
    return self.packer.make_can_msg_safety("DAS_3", self.DAS_BUS, values)

  def test_enable_on_falling_edge(self):
    for kwargs in ({"resume": True}, {"accel": True}, {"decel": True}):
      with self.subTest(kwargs=kwargs):
        self.safety.set_controls_allowed(False)
        self.safety.set_acc_main_on(True)
        self._rx(self._rx_button_msg())
        self._rx(self._rx_button_msg(**kwargs))
        self.assertFalse(self.safety.get_controls_allowed())
        self._rx(self._rx_button_msg())
        self.assertTrue(self.safety.get_controls_allowed())

  def test_button_engage_rejected_with_main_off(self):
    self.safety.set_controls_allowed(False)
    self.safety.set_acc_main_on(False)
    self._rx(self._rx_button_msg())
    self._rx(self._rx_button_msg(decel=True))
    self._rx(self._rx_button_msg())
    self.assertFalse(self.safety.get_controls_allowed())

    self._rx(self._acc_main_msg(True))
    self.assertTrue(self.safety.get_acc_main_on())
    self._rx(self._rx_button_msg(decel=True))
    self.assertFalse(self.safety.get_controls_allowed())
    self._rx(self._rx_button_msg())
    self.assertTrue(self.safety.get_controls_allowed())

  def test_acc_main_on_rising_edge_enables_mads_lateral(self):
    self.safety.set_mads_params(True, False, False)
    self.assertFalse(self.safety.get_controls_allowed_lateral())
    self._rx(self._acc_main_msg(False))
    self.assertFalse(self.safety.get_acc_main_on())
    self.assertFalse(self.safety.get_controls_allowed_lateral())
    self._rx(self._acc_main_msg(True))
    self.assertTrue(self.safety.get_acc_main_on())
    self.assertTrue(self.safety.get_controls_allowed_lateral())

    self.safety.set_mads_params(False, False, False)
    self._rx(self._acc_main_msg(False))
    self._rx(self._acc_main_msg(True))
    self.assertTrue(self.safety.get_acc_main_on())
    self.assertFalse(self.safety.get_controls_allowed_lateral())

  def test_rising_edge_does_not_enable(self):
    self.safety.set_controls_allowed(False)
    self._rx(self._rx_button_msg())
    self._rx(self._rx_button_msg(resume=True))
    self.assertFalse(self.safety.get_controls_allowed())

  def test_stock_acc_does_not_enable(self):
    self._rx(self._pcm_status_msg(False))
    self.assertFalse(self.safety.get_controls_allowed())
    self._rx(self._pcm_status_msg(True))
    self.assertFalse(self.safety.get_controls_allowed())

  def test_wheel_torque_inactive_only(self):
    self.safety.set_controls_allowed(True)
    # Stock inactive is raw 0 (-7767 Nm), not the 0 Nm encoding.
    self.assertTrue(self._tx(self._das5_msg(-7767, 0, set_speed=88)))
    self.assertFalse(self._tx(self._das5_msg(0, 0)))
    self.assertFalse(self._tx(self._das5_msg(100, 1)))
    self.assertFalse(self._tx(self._das5_msg(-7767, 1)))
    self.assertFalse(self._tx(self._das5_msg(-7767, 0, stock_tail=False)))
    self.assertFalse(self._tx(self._das5_msg(-7767, 0, fcw_state=0)))

  def test_fcw_brake_rejected(self):
    self.safety.set_controls_allowed(True)
    for state in (0, 3, 4):
      self.assertTrue(self._tx(self._das4_msg(0, acc_state=state, set_speed_kph=89)))
    self.assertFalse(self._tx(self._das4_msg(0, acc_state=2, set_speed_kph=89)))
    self.assertFalse(self._tx(self._das4_msg(1, acc_state=4, set_speed_kph=89)))
    self.assertFalse(self._tx(self._das4_msg(0, acc_state=4, fcw_disabled=0)))

  RAM_HD_ICON = False  # Ram HD: DAS_4 byte 5 low nibble carries the cluster ACC icon

  def test_das4_byte5_icon(self):
    # Every byte 5 value, engaged and ready frames. Ram HD: upper nibble 0x8 (FCW_BRAKE_DISABLED) and icon nibble
    # 1 (off), 2-5 (ready) or 8-11 (engaged, no lead). 0 (the old value), 6-7 and the lead icons 12-15 are blocked.
    # Every other platform keeps byte 5 == 0x80.
    self.safety.set_controls_allowed(True)
    for acc_state in (0, 3, 4):
      addr, dat, bus = self.packer.make_can_msg("DAS_4", self.LONG_BUS, {"FCW_BRAKE_DISABLED": 1, "ACC_STATE": acc_state,
                                                                         "ACC_SET_SPEED_KPH": 89, "ACC_SET_SPEED_MPH": 55})
      for b5 in range(256):
        with self.subTest(acc_state=acc_state, b5=hex(b5)):
          frame = bytearray(dat)
          frame[5] = b5
          frame[7] = 0xFE
          if self.RAM_HD_ICON:
            want = (b5 >> 4) == 0x8 and ((1 <= (b5 & 0xF) <= 5) or (8 <= (b5 & 0xF) <= 11))
          else:
            want = b5 == 0x80
          self.assertEqual(self._tx(libsafety_py.make_CANPacket(addr, bus, bytes(frame))), want)

  def test_unvalidated_das3_bits_rejected(self):
    self.safety.set_controls_allowed(True)
    for extra in ({"ACC_BRK_PREP": 1}, {"COLLISION_BRK_PREP": 1}, {"GR_MAX_REQ": 1},
                  {"ACC_STANDSTILL": 1}, {"ACC_GO": 1}):
      with self.subTest(extra=extra):
        values = {
          "ENGINE_TORQUE_REQUEST": 0,
          "ACC_DECEL": self.INACTIVE_DECEL,
          **extra,
        }
        self.assertFalse(self._tx(self.packer.make_can_msg_safety("DAS_3", self.LONG_BUS, values)))


class TestChryslerLongitudinalSafety(ChryslerLongitudinalSafetyBase, TestChryslerSafety):
  TX_MSGS = [[0x23B, 0], [0x292, 0], [0x2A6, 0], [0x2D9, 0], [0x1F4, 0], [0x1F5, 0], [0x271, 0]]
  RELAY_MALFUNCTION_ADDRS = {0: (0x292, 0x2A6, 0x2D9, 0x1F4, 0x1F5, 0x271)}
  FWD_BLACKLISTED_ADDRS = {2: [0x292, 0x2A6, 0x2D9, 0x1F4, 0x1F5, 0x271]}
  SAFETY_PARAM = ChryslerSafetyFlags.LONG


class TestChryslerRamDTLongitudinalSafety(ChryslerLongitudinalSafetyBase, TestChryslerRamDTSafety):
  # Ram 1500 local prototype: DAS_3 (0x99) is replaced. DAS_4 (0xE8) is only ever a copy of the DASM's, changed in
  # the engaged display alone, so its FCW fields reach the truck unchanged. DAS_5 (0xA3) is the DASM's, forwarded.
  TX_MSGS = [[0xB1, 2], [0xA6, 0], [0xFA, 0], [0x99, 0], [0xE8, 0]]
  # The wheel buttons (0xB1, bus 0) are not forwarded to the DASM on bus 2 in long: openpilot re-sends them.
  # DAS_4 (0xE8): openpilot sends copies of the DASM's, which is blocked while they flow.
  RELAY_MALFUNCTION_ADDRS = {0: (0xA6, 0xFA, 0x99, 0xE8), 2: (0xB1,)}
  FWD_BLACKLISTED_ADDRS = {0: [0xB1], 2: [0xA6, 0xFA, 0x99, 0xE8]}
  SAFETY_PARAM = ChryslerSafetyFlags.RAM_DT | ChryslerSafetyFlags.LONG
  FILTER_ACTIVE = True

  # DAS_4 / DAS_5 frames built from the byte values the owner's 1500 DASM sends (route 00000d5f--7f80326e91, bus 2).
  STOCK_DAS4 = (bytes.fromhex("063a2460400e00fe"), bytes.fromhex("0000002030040007"))
  STOCK_DAS5 = (bytes.fromhex("14000000000008ff"), bytes.fromhex("14403a00000008ff"))

  def test_wheel_torque_inactive_only(self):
    # Replaced by test_das4_das5_never_sent: openpilot has no DAS_5 on the 1500.
    pass

  def test_fcw_brake_rejected(self):
    pass

  def test_das4_byte5_icon(self):
    pass

  HARD_BRAKE_GR = 0

  def test_gear_limit_never_sent(self):
    # The 1500's DASM never set GR_MAX_REQ (~20,000 braking frames, stops to -3.97 m/s^2 included).
    self.safety.set_controls_allowed(True)
    for decel in (-0.5, -2.0, -2.5, -3.5):
      for gr in range(1, 16):
        with self.subTest(decel=decel, gr=gr):
          self.assertFalse(self._tx(self._das3(ACC_ACTIVE=1, ENGINE_TORQUE_REQUEST=-45, ENGINE_TORQUE_REQUEST_MAX=1,
                                               ACC_DECEL=decel, ACC_DECEL_REQ=1, DISABLE_FUEL_SHUTOFF=1, GR_MAX_REQ=gr)))
      self.assertTrue(self._tx(self._das3(ACC_ACTIVE=1, ENGINE_TORQUE_REQUEST=-45, ENGINE_TORQUE_REQUEST_MAX=1,
                                          ACC_DECEL=decel, ACC_DECEL_REQ=1, DISABLE_FUEL_SHUTOFF=1, GR_MAX_REQ=0)))

  def test_standstill_bits_as_the_dasm_sends_them(self):
    # Ram 1500 (RAM_DT_STANDSTILL_BITS): ACC_STANDSTILL only with the friction brake requested, ACC_GO only with it
    # released, never both, and only while openpilot may command. HD and Pacifica: never (test_unvalidated_das3_bits_rejected).
    hold = dict(ACC_ACTIVE=1, ENGINE_TORQUE_REQUEST=-45, ENGINE_TORQUE_REQUEST_MAX=1, ACC_DECEL=-2.0, ACC_DECEL_REQ=1,
                DISABLE_FUEL_SHUTOFF=1)
    drive = dict(ACC_ACTIVE=1, ENGINE_TORQUE_REQUEST=25, ENGINE_TORQUE_REQUEST_MAX=1, ACC_DECEL=self.INACTIVE_DECEL,
                 ACC_DECEL_REQ=0, DISABLE_FUEL_SHUTOFF=1)
    for allowed in (True, False):
      self.safety.set_controls_allowed(allowed)
      for base, name in ((hold, "hold"), (drive, "drive")):
        for ss in (0, 1):
          for go in (0, 1):
            with self.subTest(allowed=allowed, base=name, standstill=ss, go=go):
              want = allowed and ((ss, go) == (0, 0) or (name == "hold" and (ss, go) == (1, 0)) or
                                  (name == "drive" and (ss, go) == (0, 1)))
              self.assertEqual(want, self._tx(self._das3(**base, ACC_STANDSTILL=ss, ACC_GO=go)))
    # not without ACC_ACTIVE
    self.safety.set_controls_allowed(True)
    self.assertFalse(self._tx(self._das3(ENGINE_TORQUE_REQUEST=0, ACC_DECEL=self.INACTIVE_DECEL, ACC_GO=1)))
    # not while the gas pedal overrides (the stock override frame, otherwise allowed, is refused with either bit)
    self.safety.set_controls_allowed(True)
    self._rx(self._user_gas_msg(1))
    override = dict(ACC_ACTIVE=1, ENGINE_TORQUE_REQUEST=-90, ENGINE_TORQUE_REQUEST_MAX=0, DISABLE_FUEL_SHUTOFF=0)
    self.assertTrue(self._tx(self._das3(**override)))
    self.assertFalse(self._tx(self._das3(**override, ACC_GO=1)))
    self.assertFalse(self._tx(self._das3(**override, ACC_STANDSTILL=1)))

  def test_das5_never_sent_das4_only_as_copy(self):
    # No DASM DAS_4 seen yet: nothing to copy, so every DAS_4 is refused. DAS_5 is never ours.
    for allowed in (True, False):
      self.safety.set_controls_allowed(allowed)
      for addr, frames in ((0xE8, self.STOCK_DAS4), (0xA3, self.STOCK_DAS5)):
        for dat in frames:
          with self.subTest(allowed=allowed, addr=hex(addr), dat=dat.hex()):
            self.assertFalse(self._tx(libsafety_py.make_CANPacket(addr, 0, dat)))
      # The packer-built HD-style frames are rejected too.
      self.assertFalse(self._tx(self._das4_msg(0, acc_state=4, set_speed_kph=89)))
      self.assertFalse(self._tx(self._das5_msg(-7767, 0, set_speed=88)))

  def test_stock_das5_forwarded(self):
    self.assertEqual(0, self.safety.safety_fwd_hook(2, 0xA3))

  # DASM DAS_4 frames from the owner's drives (bus 2): state 3 ready with icon 2 + setting, state 4 engaged.
  DAS4_READY = [bytes.fromhex(h) for h in ("003a2420300400fe", "00000020300200fe", "00271820300500fe", "00281920300300fe")]
  DAS4_ENGAGED_LEAD = bytes.fromhex("00251760400c0005")
  DAS4_OFF = bytes.fromhex("00000020000100fe")

  def _rx_das4(self, dat):
    self.assertTrue(self._rx(libsafety_py.make_CANPacket(0xE8, 2, dat)))

  def _tx_das4(self, dat):
    return self._tx(libsafety_py.make_CANPacket(0xE8, 0, bytes(dat)))

  @staticmethod
  def _engaged(dasm, lead_m=None, kph=0x40, mph=0x28):
    setting = (dasm[5] & 0x0F) - 2
    d = bytearray(dasm)
    d[1], d[2] = kph, mph
    d[4] = (d[4] & 0x8F) | 0x40
    d[3] = (d[3] | 0x40) if lead_m is not None else (d[3] & 0xBF)
    d[5] = (d[5] & 0xF0) | ((12 if lead_m is not None else 8) + setting)
    d[7] = lead_m if lead_m is not None else 0xFE
    return d

  def test_das4_exact_copy_always_allowed(self):
    for allowed in (True, False):
      self.safety.set_controls_allowed(allowed)
      for dat in (*self.DAS4_READY, self.DAS4_ENGAGED_LEAD, self.DAS4_OFF):
        with self.subTest(allowed=allowed, dat=dat.hex()):
          self._rx_das4(dat)
          self.assertTrue(self._tx_das4(dat))

  def test_das4_copy_of_last_two_frames_only(self):
    a, b, c = self.DAS4_READY[:3]
    for dat in (a, b, c):
      self._rx_das4(dat)
    self.assertTrue(self._tx_das4(c))
    self.assertTrue(self._tx_das4(b))
    self.assertFalse(self._tx_das4(a))

  def test_das4_any_other_bit_refused(self):
    # A copy that does not show "engaged" must be the DASM's frame bit for bit; an engaged copy may differ only in
    # ACC_STATE, the set speeds, the lead flag, the icon nibble and byte 7. Every other single-bit change is refused.
    free_engaged = {(1, b) for b in range(8)} | {(2, b) for b in range(8)} | {(7, b) for b in range(8)} | \
                   {(3, 6), (4, 4), (4, 5), (4, 6)} | {(5, b) for b in range(4)}
    for allowed in (True, False):
      self.safety.set_controls_allowed(allowed)
      for dasm in self.DAS4_READY:
        self._rx_das4(dasm)
        self._rx_das4(dasm)
        for base, free in ((bytes(dasm), set()), (self._engaged(dasm, lead_m=25), free_engaged)):
          for byte in range(8):
            for bit in range(8):
              if (byte, bit) in free:
                continue
              d = bytearray(base)
              d[byte] ^= 1 << bit
              with self.subTest(allowed=allowed, dasm=dasm.hex(), base=bytes(base).hex(), byte=byte, bit=bit):
                self.assertFalse(self._tx_das4(d))

  def test_das4_engaged_copy(self):
    for dasm in self.DAS4_READY:
      setting = (dasm[5] & 0x0F) - 2
      self._rx_das4(dasm)
      self._rx_das4(dasm)  # both remembered frames are this one
      for lead_m in (None, 5, 25, 120):
        with self.subTest(dasm=dasm.hex(), lead_m=lead_m):
          ours = self._engaged(dasm, lead_m)
          self.safety.set_controls_allowed(False)
          self.assertFalse(self._tx_das4(ours))  # only while openpilot is engaged
          self.safety.set_controls_allowed(True)
          self.assertTrue(self._tx_das4(ours))
          # the icon must be 12 + the DASM's setting with a lead, 8 + setting without
          for icon in range(16):
            d = bytearray(ours)
            d[5] = (d[5] & 0xF0) | icon
            want = icon == ((12 if lead_m is not None else 8) + setting)
            self.assertEqual(want, self._tx_das4(d), icon)
          if lead_m is None:
            d = bytearray(ours)
            d[7] = 30
            self.assertFalse(self._tx_das4(d))  # no lead shown: no distance either
    # ACC off at the DASM (icon 1): nothing may be shown engaged
    self.safety.set_controls_allowed(True)
    self._rx_das4(self.DAS4_OFF)
    self._rx_das4(self.DAS4_OFF)
    d = bytearray(self.DAS4_OFF)
    d[4] = 0x40
    for icon in range(16):
      d[5] = (d[5] & 0xF0) | icon
      self.assertFalse(self._tx_das4(d))

  def test_das4_handed_back_when_copies_stop(self):
    dasm = self.DAS4_READY[0]
    for _ in range(5):  # copies flowing: the DASM's DAS_4 is blocked
      self._rx_das4(dasm)
      self.assertTrue(self._tx_das4(dasm))
      self.assertEqual(-1, self.safety.safety_fwd_hook(2, 0xE8))
    for i in range(1, 6):  # copies stop: forwarded again from the third DASM frame
      self.assertEqual(-1 if i <= 3 else 0, self.safety.safety_fwd_hook(2, 0xE8), i)
      self._rx_das4(dasm)
    self.assertTrue(self._tx_das4(dasm))
    self.assertEqual(-1, self.safety.safety_fwd_hook(2, 0xE8))

  # The DASM's emergency brake request (route 00000d62, 2026-12-09) rides in its own DAS_3: ACC_ACTIVE 0,
  # ACC_DECEL_REQ 4 at -12.0 m/s^2, then REQ 3 at -9.0 m/s^2. Stock ACC only uses REQ 0/1 and never went below -3.98.
  def _stock_das3(self, **kwargs):
    # The DASM keeps its own counter sequence, apart from the DAS_3 frames openpilot sends on bus 0.
    self._stock_das3_counter = (getattr(self, "_stock_das3_counter", -1) + 1) % 16
    values = {"ACC_AVAILABLE": 1, "ACC_ACTIVE": 1, "ACC_DECEL": self.INACTIVE_DECEL, "ACC_DECEL_REQ": 0,
              "COUNTER": self._stock_das3_counter}
    values.update(kwargs)
    return self.packer.make_can_msg_safety("DAS_3", 2, values)

  def _our_braking_das3(self):
    return self._das3(ACC_ACTIVE=1, ENGINE_TORQUE_REQUEST=-45, ENGINE_TORQUE_REQUEST_MAX=1,
                      ACC_DECEL=-2.0, ACC_DECEL_REQ=1, DISABLE_FUEL_SHUTOFF=1, GR_MAX_REQ=0)

  def test_stock_aeb_passthrough(self):
    aeb_frames = (
      dict(ACC_ACTIVE=0, ACC_DECEL=-12.0, ACC_DECEL_REQ=4),   # recorded, first 0.36 s
      dict(ACC_ACTIVE=0, ACC_DECEL=-9.0, ACC_DECEL_REQ=3),    # recorded, to the stop
      dict(ACC_ACTIVE=1, ACC_DECEL=-2.0, ACC_DECEL_REQ=2),    # request level alone
      dict(ACC_ACTIVE=0, ACC_DECEL=-6.0, ACC_DECEL_REQ=1),    # decel alone
      dict(ACC_ACTIVE=1, ACC_DECEL=self.INACTIVE_DECEL, COLLISION_BRK_PREP=1),  # backstop bit alone
    )
    for allowed in (True, False):
      for aeb in aeb_frames:
        with self.subTest(allowed=allowed, aeb=aeb):
          self.safety.set_controls_allowed(allowed)
          self.assertTrue(self._tx(self._das3()))  # openpilot is running (it sends a DAS_3 every 20 ms)
          # Normal stock frame: ours replaces it.
          self.assertTrue(self._rx(self._stock_das3()))
          self.assertEqual(-1, self.safety.safety_fwd_hook(2, 0x99))
          self.assertEqual(allowed, self._tx(self._our_braking_das3()))
          # Emergency frame: the DASM's is forwarded, ours is refused, whatever controls_allowed says.
          self.assertTrue(self._rx(self._stock_das3(**aeb)))
          self.assertEqual(0, self.safety.safety_fwd_hook(2, 0x99))
          self.assertFalse(self._tx(self._our_braking_das3()))
          self.assertFalse(self._tx(self._das3()))
          # Back to normal: blocked again. openpilot gas/brake stays off until the driver re-engages.
          self.assertTrue(self._rx(self._stock_das3()))
          self.assertEqual(-1, self.safety.safety_fwd_hook(2, 0x99))
          self.assertFalse(self.safety.get_controls_allowed())
          self.assertFalse(self._tx(self._our_braking_das3()))

  def test_stock_aeb_ends_long_keeps_mads_lateral(self):
    # Like stock ACC after its emergency brake: gas/brake ends and waits for Resume; MADS steering stays.
    for mads in (True, False):
      with self.subTest(mads=mads):
        self._reset_safety_hooks()
        self.safety.set_mads_params(mads, False, False)
        self.assertTrue(self._rx(self._stock_das3(ACC_AVAILABLE=0, ACC_ACTIVE=0)))
        self.assertTrue(self._rx(self._stock_das3()))
        self.safety.set_controls_allowed(True)
        self.assertEqual(mads, self.safety.get_controls_allowed_lateral())

        self.assertTrue(self._rx(self._stock_das3(ACC_ACTIVE=0, ACC_DECEL=-12.0, ACC_DECEL_REQ=4)))
        self.assertFalse(self.safety.get_controls_allowed())
        self.assertEqual(mads, self.safety.get_controls_allowed_lateral())
        # Resume pressed while the emergency request is still on: the next emergency frame takes it back.
        self._rx(self._rx_button_msg(resume=True))
        self._rx(self._rx_button_msg())
        self.assertTrue(self._rx(self._stock_das3(ACC_ACTIVE=0, ACC_DECEL=-9.0, ACC_DECEL_REQ=3)))
        self.assertFalse(self.safety.get_controls_allowed())

        # Event over: nothing re-engages by itself.
        for _ in range(10):
          self.assertTrue(self._rx(self._stock_das3()))
        self.assertFalse(self.safety.get_controls_allowed())
        self.assertFalse(self._tx(self._our_braking_das3()))
        self.assertEqual(mads, self.safety.get_controls_allowed_lateral())
        # One Resume press (falling edge) brings openpilot gas/brake back.
        self._rx(self._rx_button_msg(resume=True))
        self._rx(self._rx_button_msg())
        self.assertTrue(self.safety.get_controls_allowed())
        self.assertTrue(self._tx(self._our_braking_das3()))

  def test_stock_acc_braking_is_not_aeb(self):
    # Hardest stock ACC braking in the fleet and both owner drives: about -4.0 m/s^2 with REQ 1.
    self.safety.set_controls_allowed(True)
    for decel in (-0.5, -2.75, -3.98, -4.5, -4.99):
      with self.subTest(decel=decel):
        self.assertTrue(self._rx(self._stock_das3(ACC_DECEL=decel, ACC_DECEL_REQ=1)))
        self.assertEqual(-1, self.safety.safety_fwd_hook(2, 0x99))
        self.assertTrue(self._tx(self._our_braking_das3()))

  def test_stock_aeb_cleared_on_init(self):
    self.assertTrue(self._rx(self._stock_das3(ACC_ACTIVE=0, ACC_DECEL=-12.0, ACC_DECEL_REQ=4)))
    self.assertEqual(0, self.safety.safety_fwd_hook(2, 0x99))
    self._reset_safety_hooks()
    self.assertEqual(-1, self.safety.safety_fwd_hook(2, 0x99))

  def test_stock_aeb_latched_until_request_off(self):
    # After the emergency frames the DASM may hold or taper with milder requests (a -2.0 m/s^2 standstill hold,
    # or a decel above -5). Those must keep reaching the truck: the pass-through ends only when the request is off.
    self.safety.set_controls_allowed(True)
    self.assertTrue(self._rx(self._stock_das3(ACC_ACTIVE=0, ACC_DECEL=-9.0, ACC_DECEL_REQ=3)))
    for hold in (dict(ACC_DECEL=-2.0, ACC_DECEL_REQ=1), dict(ACC_DECEL=-4.5, ACC_DECEL_REQ=1),
                 dict(ACC_DECEL=-1.0, ACC_DECEL_REQ=0), dict(ACC_DECEL=self.INACTIVE_DECEL, ACC_DECEL_REQ=1)):
      with self.subTest(hold=hold):
        self.assertTrue(self._rx(self._stock_das3(ACC_ACTIVE=0, **hold)))
        self.assertEqual(0, self.safety.safety_fwd_hook(2, 0x99))
        self.assertFalse(self._tx(self._das3()))
        self.assertFalse(self.safety.get_controls_allowed())
    # Request fully off (REQ 0 and the no-brake value). openpilot sent nothing during the event, so the DASM's
    # frames keep reaching the truck until openpilot's next frame takes DAS_3 back: no gap after the event.
    self.assertTrue(self._rx(self._stock_das3(ACC_ACTIVE=0)))
    self.assertEqual(0, self.safety.safety_fwd_hook(2, 0x99))
    self.assertTrue(self._tx(self._das3()))
    self.assertEqual(-1, self.safety.safety_fwd_hook(2, 0x99))

  def test_das3_handed_back_when_openpilot_goes_quiet(self):
    # openpilot sends a DAS_3 every 20 ms while it runs. If 5 DASM frames (100 ms) pass without an allowed one
    # (openpilot stalled, or its frames refused), the DASM's DAS_3 reaches the truck again and gas/brake ends.
    ours = dict(ACC_ACTIVE=1, ENGINE_TORQUE_REQUEST=60, ENGINE_TORQUE_REQUEST_MAX=1, DISABLE_FUEL_SHUTOFF=1)
    self.safety.set_controls_allowed(True)
    for _ in range(20):  # normal running: one of ours per DASM frame
      self.assertTrue(self._rx(self._stock_das3()))
      self.assertEqual(-1, self.safety.safety_fwd_hook(2, 0x99))
      self.assertTrue(self._tx(self._das3(**ours)))
    for i in range(1, 8):  # openpilot goes quiet
      self.assertEqual(-1 if i <= 5 else 0, self.safety.safety_fwd_hook(2, 0x99), i)
      self.assertTrue(self._rx(self._stock_das3()))
      self.assertEqual(i < 5, self.safety.get_controls_allowed(), i)
    # openpilot is back: its next frame takes DAS_3 back, but gas/brake waits for the driver to re-engage
    self.assertFalse(self._tx(self._das3(**ours)))
    self.assertTrue(self._tx(self._das3()))
    self.assertEqual(-1, self.safety.safety_fwd_hook(2, 0x99))
    self.assertTrue(self._rx(self._stock_das3()))
    self.assertEqual(-1, self.safety.safety_fwd_hook(2, 0x99))

  def test_refused_das3_counts_as_quiet(self):
    # Frames the panda refuses never reach the truck, so they do not keep the DASM's DAS_3 blocked.
    self.safety.set_controls_allowed(True)
    self.assertTrue(self._tx(self._das3()))
    for i in range(1, 8):
      self.assertEqual(-1 if i <= 5 else 0, self.safety.safety_fwd_hook(2, 0x99), i)
      self.assertTrue(self._rx(self._stock_das3()))
      self.assertFalse(self._tx(self._das3(ACC_FAULTED=1)))

  def test_quiet_from_start_forwards_dasm(self):
    # Before openpilot's first DAS_3 (startup), the DASM's frames reach the truck after 5 frames, not never.
    for i in range(1, 8):
      self.assertEqual(-1 if i <= 5 else 0, self.safety.safety_fwd_hook(2, 0x99), i)
      self.assertTrue(self._rx(self._stock_das3()))

  def test_stock_aeb_firmware_order(self):
    # The firmware decides forwarding before it runs rx on a frame. The first emergency frame is therefore still
    # blocked (the one-frame, 20 ms lag in doc 07), and the first fully-off frame is still forwarded.
    fwd = self.safety.safety_fwd_hook
    self.assertTrue(self._rx(self._stock_das3()))
    self.assertEqual(-1, fwd(2, 0x99))                                              # first emergency frame: blocked
    self.assertTrue(self._rx(self._stock_das3(ACC_ACTIVE=0, ACC_DECEL=-12.0, ACC_DECEL_REQ=4)))
    self.assertEqual(0, fwd(2, 0x99))                                               # second: forwarded
    self.assertTrue(self._rx(self._stock_das3(ACC_ACTIVE=0, ACC_DECEL=-9.0, ACC_DECEL_REQ=3)))
    self.assertEqual(0, fwd(2, 0x99))                                               # first off frame: forwarded
    self.assertTrue(self._rx(self._stock_das3(ACC_ACTIVE=0)))
    self.assertEqual(-1, fwd(2, 0x99))                                              # next: blocked, ours resumes

  def test_brake_prefill_copied_only_from_dasm(self):
    # ACC_BRK_PREP (bit 49) is the DASM's "ready the brakes" bit. It shows up ahead of ordinary firm ACC braking
    # (owner drives) and 100 ms before the recorded emergency. openpilot may copy it, only while the DASM sets it.
    self.safety.set_controls_allowed(True)
    ours = dict(ACC_ACTIVE=1, ENGINE_TORQUE_REQUEST=-45, ENGINE_TORQUE_REQUEST_MAX=1, ACC_DECEL=-2.0,
                ACC_DECEL_REQ=1, DISABLE_FUEL_SHUTOFF=1, GR_MAX_REQ=0)
    self.assertTrue(self._rx(self._stock_das3()))
    self.assertFalse(self._tx(self._das3(ACC_BRK_PREP=1, **ours)))
    # The DASM asks for prefill during normal braking: not an emergency, ours still replaces it, and may carry the bit.
    self.assertTrue(self._rx(self._stock_das3(ACC_DECEL=-2.5, ACC_DECEL_REQ=1, ACC_BRK_PREP=1)))
    self.assertEqual(-1, self.safety.safety_fwd_hook(2, 0x99))
    self.assertTrue(self.safety.get_controls_allowed())
    self.assertTrue(self._tx(self._das3(ACC_BRK_PREP=1, **ours)))
    # The collision prep bit is never ours, prefill or not.
    self.assertFalse(self._tx(self._das3(COLLISION_BRK_PREP=1, **ours)))
    self.assertFalse(self._tx(self._das3(ACC_BRK_PREP=1, COLLISION_BRK_PREP=1, **ours)))
    # Still allowed for two more DASM frames without it (frames built just before it cleared), then refused.
    for allowed in (True, True, False):
      self.assertTrue(self._rx(self._stock_das3(ACC_DECEL=-2.5, ACC_DECEL_REQ=1)))
      self.assertEqual(allowed, self._tx(self._das3(ACC_BRK_PREP=1, **ours)))
    self.assertTrue(self._tx(self._das3(**ours)))
    # Cleared on init.
    self.assertTrue(self._rx(self._stock_das3(ACC_BRK_PREP=1)))
    self._reset_safety_hooks()
    self.safety.set_controls_allowed(True)
    self.assertFalse(self._tx(self._das3(ACC_BRK_PREP=1, **ours)))


class TestChryslerRamHDLongitudinalSafety(ChryslerLongitudinalSafetyBase, TestChryslerRamHDSafety):
  TX_MSGS = [[0x275, 0], [0x276, 0], [0x23A, 2], [0x1F4, 0], [0x1F5, 0], [0x271, 0]]
  # The wheel buttons (0x23A, bus 0) are not forwarded to the DASM on bus 2 in long: openpilot re-sends them.
  RELAY_MALFUNCTION_ADDRS = {0: (0x276, 0x275, 0x1F4, 0x1F5, 0x271), 2: (0x23A,)}
  FWD_BLACKLISTED_ADDRS = {0: [0x23A], 2: [0x275, 0x276, 0x1F4, 0x1F5, 0x271]}
  SAFETY_PARAM = ChryslerSafetyFlags.RAM_HD | ChryslerSafetyFlags.LONG
  FILTER_ACTIVE = True
  RAM_HD_ICON = True
  # (740 + 500) / 0.25 = 4960. Pacifica and Ram 1500 stay at 500 Nm.
  MAX_ENGINE_TORQUE = 740.0

  def test_quiet_openpilot_changes_nothing(self):
    # The DAS_3 hand-back is 1500 only: on the HD, DASM frames without ours leave blocking and controls as they were.
    self.safety.set_controls_allowed(True)
    for _ in range(20):
      self._rx(self.packer.make_can_msg_safety("DAS_3", 2, {"ACC_AVAILABLE": 1}))
      self.assertEqual(-1, self.safety.safety_fwd_hook(2, 0x1F4))
    self.assertTrue(self.safety.get_controls_allowed())

  def test_emergency_shaped_stock_das3_changes_nothing(self):
    # The 1500 pass-through is gated to the 1500: on the HD, an emergency-shaped DASM DAS_3 leaves everything as is.
    self.safety.set_controls_allowed(True)
    ours = dict(ACC_ACTIVE=1, ENGINE_TORQUE_REQUEST=-45, ENGINE_TORQUE_REQUEST_MAX=1, ACC_DECEL=-2.0,
                ACC_DECEL_REQ=1, DISABLE_FUEL_SHUTOFF=1, GR_MAX_REQ=0)
    for aeb in (dict(ACC_DECEL=-12.0, ACC_DECEL_REQ=4), dict(ACC_DECEL=-9.0, ACC_DECEL_REQ=3), dict(COLLISION_BRK_PREP=1)):
      with self.subTest(aeb=aeb):
        self._rx(self.packer.make_can_msg_safety("DAS_3", 2, {"ACC_AVAILABLE": 1, "ACC_ACTIVE": 0, **aeb}))
        self.assertTrue(self.safety.get_controls_allowed())
        self.assertTrue(self._tx(self._das3(**ours)))
        self.assertEqual(-1, self.safety.safety_fwd_hook(2, 0x1F4))  # HD DAS_3 stays blocked (ours replaces it)
    # Prefill is never ours on the HD, even when its DASM sets it.
    self._rx(self.packer.make_can_msg_safety("DAS_3", 2, {"ACC_AVAILABLE": 1, "ACC_BRK_PREP": 1}))
    self.assertFalse(self._tx(self._das3(ACC_BRK_PREP=1, **ours)))

class TestChryslerRamHDAltButtonLongitudinalSafety(TestChryslerRamHDLongitudinalSafety):
  TX_MSGS = [[0x275, 0], [0x276, 0], [0x23B, 2], [0x1F4, 0], [0x1F5, 0], [0x271, 0]]
  RELAY_MALFUNCTION_ADDRS = {0: (0x276, 0x275, 0x1F4, 0x1F5, 0x271), 2: (0x23B,)}
  FWD_BLACKLISTED_ADDRS = {0: [0x23B], 2: [0x275, 0x276, 0x1F4, 0x1F5, 0x271]}
  BUTTON_MSG = "CRUISE_BUTTONS_ALT"
  BUTTON_ADDR = 0x23B
  OTHER_BUTTON_ADDR = 0x23A

  def setUp(self):
    self._safety_param_sp = ChryslerSafetyFlagsSP.RAM_HD_ALT_BUTTONS
    libsafety_py.libsafety.set_current_safety_param_sp(self._safety_param_sp)
    super().setUp()

  def _button_msg(self, cancel=False, resume=False, accel=False, decel=False):
    values = {"ACC_Cancel": cancel, "ACC_Resume": resume, "ACC_Accel": accel, "ACC_Decel": decel}
    return self.packer.make_can_msg_safety("CRUISE_BUTTONS_ALT", self.DAS_BUS, values)


if __name__ == "__main__":
  unittest.main()
