#ifndef SAFETY_MODES_CHRYSLER_H
#define SAFETY_MODES_CHRYSLER_H

#include "opendbc/safety/declarations.h"
#include "opendbc/safety/modes/chrysler_common.h"

// Chrysler Pacifica/Jeep addresses
#define CHRYSLER_EPS_2            0x220  // EPS driver input torque
#define CHRYSLER_ESP_1            0x140  // Brake pedal and vehicle speed
#define CHRYSLER_ESP_8            0x11C  // Brake pedal and vehicle speed
#define CHRYSLER_ECM_5            0x22F  // Throttle position sensor
#define CHRYSLER_DAS_3            0x1F4  // ACC state, engine-torque and decel from DASM
#define CHRYSLER_DAS_4            0x1F5  // ACC / FCW display from DASM
#define CHRYSLER_DAS_5            0x271  // ACC display and wheel-torque request from DASM
#define CHRYSLER_DAS_6            0x2A6  // LKAS HUD and auto headlight control from DASM
#define CHRYSLER_LKAS_COMMAND     0x292  // LKAS controls from DASM
#define CHRYSLER_CRUISE_BUTTONS   0x23B  // Cruise control buttons
#define CHRYSLER_CRUISE_BUTTONS_ALT  0x000U  // Placeholder, does not exist
#define CHRYSLER_LKAS_HEARTBIT    0x2D9  // LKAS HEARTBIT from DASM
#define CHRYSLER_TRACTION_BUTTON  0x330U // Traction control button
#define CHRYSLER_Center_Stack_2   0x000  // Placeholder, does not exist

// RAM DT addresses
#define CHRYSLER_RAM_DT_EPS_2            0x31
#define CHRYSLER_RAM_DT_ESP_1            0x83
#define CHRYSLER_RAM_DT_ESP_8            0x79
#define CHRYSLER_RAM_DT_ECM_5            0x9D
#define CHRYSLER_RAM_DT_DAS_3            0x99
#define CHRYSLER_RAM_DT_DAS_4            0xE8
#define CHRYSLER_RAM_DT_DAS_5            0xA3
#define CHRYSLER_RAM_DT_DAS_6            0xFA
#define CHRYSLER_RAM_DT_LKAS_COMMAND     0xA6
#define CHRYSLER_RAM_DT_CRUISE_BUTTONS   0xB1
#define CHRYSLER_RAM_DT_CRUISE_BUTTONS_ALT  0x00U  // Placeholder, does not exist
#define CHRYSLER_RAM_DT_LKAS_HEARTBIT    0x00  // Placeholder, does not exist
#define CHRYSLER_RAM_DT_TRACTION_BUTTON  0x00  // Placeholder, does not exist
#define CHRYSLER_RAM_DT_Center_Stack_2   0x28AU

// RAM HD addresses
#define CHRYSLER_RAM_HD_EPS_2            0x220
#define CHRYSLER_RAM_HD_ESP_1            0x140
#define CHRYSLER_RAM_HD_ESP_8            0x11C
#define CHRYSLER_RAM_HD_ECM_5            0x22F
#define CHRYSLER_RAM_HD_DAS_3            0x1F4
#define CHRYSLER_RAM_HD_DAS_4            0x1F5
#define CHRYSLER_RAM_HD_DAS_5            0x271
#ifdef ALLOW_DEBUG
#define CHRYSLER_RAM_HD_DAS_6            0x275
#endif
#define CHRYSLER_RAM_HD_LKAS_COMMAND     0x276
#define CHRYSLER_RAM_HD_CRUISE_BUTTONS   0x23A
#define CHRYSLER_RAM_HD_CRUISE_BUTTONS_ALT  0x23BU  // Cruise control buttons for Ram HD alt buttons
#define CHRYSLER_RAM_HD_LKAS_HEARTBIT    0x00  // Placeholder, does not exist
#define CHRYSLER_RAM_HD_TRACTION_BUTTON  0x00  // Placeholder, does not exist
#define CHRYSLER_RAM_HD_Center_Stack_2   0x28AU

#ifdef ALLOW_DEBUG
#define CHRYSLER_RAM_HD_COMMON_TX_MSGS                       \
  {CHRYSLER_RAM_HD_LKAS_COMMAND, 0, 8, .check_relay = true}, \
  {CHRYSLER_RAM_HD_DAS_6, 0, 8, .check_relay = true},
#endif

typedef struct {
  uint32_t EPS_2;
  uint32_t ESP_1;
  uint32_t ESP_8;
  uint32_t ECM_5;
  uint32_t DAS_3;
  uint32_t DAS_4;
  uint32_t DAS_5;
  uint32_t LKAS_COMMAND;
  uint32_t CRUISE_BUTTONS;
  uint32_t CRUISE_BUTTONS_ALT;
} ChryslerAddrs;

static bool chrysler_longitudinal = false;
// Ram 1500 long state lives in SafetyState (declarations.h) so each redundant safety copy keeps its own.
// safety.chrysler_stock_aeb: the DASM's emergency brake request rides in its own DAS_3, the message openpilot replaces.
// Set from the DASM's DAS_3 (bus 2); while set, that DAS_3 is forwarded to the truck and openpilot's is blocked.
// Latched: it stays set until the DASM's request is fully off, so a hold or taper after the emergency frames
// (anything milder than the signature) still reaches the truck instead of being cut off mid-event.
// safety.chrysler_stock_brk_prep_frames: DASM frames left in which openpilot's DAS_3 may copy the DASM's ACC_BRK_PREP (brake prefill).
// Reloaded on every DASM frame with the bit set; the hold covers openpilot frames built just before it cleared.
// safety.chrysler_das3_missed: DASM DAS_3 frames received since openpilot's last allowed DAS_3. openpilot sends one every 20 ms
// whenever it runs, engaged or not. At CHRYSLER_DAS3_SILENT the DASM's DAS_3 is forwarded again (the truck is never
// left without a DAS_3 if openpilot stops or its frames are refused) and openpilot's gas/brake ends.
// safety.chrysler_stock_das4/_count: the DASM's last two DAS_4 frames (cluster ACC display, FCW fields). openpilot sends a copy of each,
// changed only in the engaged state, icon, set speed and lead distance; the copy must match one of these two.
// safety.chrysler_das4_missed: DASM DAS_4 frames since openpilot's last allowed copy. At CHRYSLER_DAS4_SILENT the DASM's DAS_4 is forwarded again.
// Driver cruise buttons are on bus 0. Ram HD trucks use either 0x23A or 0x23B.
static uint32_t chrysler_cruise_button_addr = 0U;

static const ChryslerAddrs *chrysler_get_addrs(void) {
  static const ChryslerAddrs chrysler_addrs = {
    .EPS_2 = CHRYSLER_EPS_2,
    .ESP_1 = CHRYSLER_ESP_1,
    .ESP_8 = CHRYSLER_ESP_8,
    .ECM_5 = CHRYSLER_ECM_5,
    .DAS_3 = CHRYSLER_DAS_3,
    .DAS_4 = CHRYSLER_DAS_4,
    .DAS_5 = CHRYSLER_DAS_5,
    .LKAS_COMMAND = CHRYSLER_LKAS_COMMAND,
    .CRUISE_BUTTONS = CHRYSLER_CRUISE_BUTTONS,
    .CRUISE_BUTTONS_ALT = CHRYSLER_CRUISE_BUTTONS_ALT,
  };
  static const ChryslerAddrs chrysler_ram_dt_addrs = {
    .EPS_2 = CHRYSLER_RAM_DT_EPS_2,
    .ESP_1 = CHRYSLER_RAM_DT_ESP_1,
    .ESP_8 = CHRYSLER_RAM_DT_ESP_8,
    .ECM_5 = CHRYSLER_RAM_DT_ECM_5,
    .DAS_3 = CHRYSLER_RAM_DT_DAS_3,
    .DAS_4 = CHRYSLER_RAM_DT_DAS_4,
    .DAS_5 = CHRYSLER_RAM_DT_DAS_5,
    .LKAS_COMMAND = CHRYSLER_RAM_DT_LKAS_COMMAND,
    .CRUISE_BUTTONS = CHRYSLER_RAM_DT_CRUISE_BUTTONS,
    .CRUISE_BUTTONS_ALT = CHRYSLER_RAM_DT_CRUISE_BUTTONS_ALT,
  };
  static const ChryslerAddrs chrysler_ram_hd_addrs = {
    .EPS_2 = CHRYSLER_RAM_HD_EPS_2,
    .ESP_1 = CHRYSLER_RAM_HD_ESP_1,
    .ESP_8 = CHRYSLER_RAM_HD_ESP_8,
    .ECM_5 = CHRYSLER_RAM_HD_ECM_5,
    .DAS_3 = CHRYSLER_RAM_HD_DAS_3,
    .DAS_4 = CHRYSLER_RAM_HD_DAS_4,
    .DAS_5 = CHRYSLER_RAM_HD_DAS_5,
    .LKAS_COMMAND = CHRYSLER_RAM_HD_LKAS_COMMAND,
    .CRUISE_BUTTONS = CHRYSLER_RAM_HD_CRUISE_BUTTONS,
    .CRUISE_BUTTONS_ALT = CHRYSLER_RAM_HD_CRUISE_BUTTONS_ALT,
  };
  return (safety_setup.chrysler_platform == CHRYSLER_RAM_DT) ? &chrysler_ram_dt_addrs :
         ((safety_setup.chrysler_platform == CHRYSLER_RAM_HD) ? &chrysler_ram_hd_addrs : &chrysler_addrs);
}

// Cruise-button bits in byte 0. Matches the DBC (ACC_Cancel/Accel/Decel/Resume).
#define CHRYSLER_BTN_CANCEL  1U
#define CHRYSLER_BTN_ACCEL   4U
#define CHRYSLER_BTN_DECEL   8U
#define CHRYSLER_BTN_RESUME  16U
#define CHRYSLER_BTN_ENABLE  (CHRYSLER_BTN_ACCEL | CHRYSLER_BTN_DECEL | CHRYSLER_BTN_RESUME)

// DAS_3 ENGINE_TORQUE_REQUEST: 13-bit Motorola at bit 4, 0.25 Nm, offset -500.
// 2000 = 0 Nm, sent when ACC is not engaged.
// 1520 = -120 Nm. Deepest stock request was -98 Nm; -120 leaves a little room.
// 1800 = -50 Nm, top of the gas-override coast band (stock sits near -90).
// 4000 = 500 Nm. Ram HD long uses 4960 = 740 Nm: (740 + 500) / 0.25.
// 937 Nm stock kicks stay outside both caps. The negative floor is unchanged.
#define CHRYSLER_TORQUE_INACTIVE      2000
#define CHRYSLER_TORQUE_MIN           1520
#define CHRYSLER_TORQUE_OVERRIDE_MAX  1800
#define CHRYSLER_TORQUE_MAX           4000
#define CHRYSLER_TORQUE_MAX_RAM_HD    4960
// DAS_3 ACC_DECEL: 12-bit Motorola at bit 19, 0.004885 m/s^2, offset -16.
// Packer: -3.5 -> 2559, 0.0 -> 3275.
// Stock "no brake" is raw 4093 = 3.9943 m/s^2, not the 4.0 that packs to 4094.
#define CHRYSLER_DECEL_MIN        2559
#define CHRYSLER_DECEL_MAX        3275
#define CHRYSLER_DECEL_INACTIVE   4093
// Emergency signature in the DASM's DAS_3, from the one recorded 1500 event (route 00000d62, 2026-12-09):
// ACC_DECEL_REQ 4 then 3 (stock ACC only ever uses 0 or 1, in 2.76M fleet frames and both owner drives),
// ACC_DECEL -12.0 then -9.0 m/s^2 (stock ACC never went below -3.98). Any one of these counts:
//   ACC_DECEL_REQ > 1, ACC_DECEL below -5.0 m/s^2, or COLLISION_BRK_PREP (never seen set, kept as a backstop).
#define CHRYSLER_AEB_DECEL_RAW    2252  // (-5.0 + 16) / 0.004885
#define CHRYSLER_BRK_PREP_HOLD    3U    // DASM DAS_3 frames (20 ms each)
#define CHRYSLER_DAS3_SILENT      5U    // DASM DAS_3 frames (20 ms each) without one of openpilot's: hand back
#define CHRYSLER_DAS4_SILENT      3U    // DASM DAS_4 frames (60 ms each) without one of openpilot's copies: hand back
// DAS_5 on this 2020 HD: wheel torque inactive is raw 0 (bytes 4-5 = 00 00),
// which decodes to -7767 Nm. FCW idle is FCW_STATE=1, FCW_DISTANCE=3 (byte 0 = 0x1C).
// Counter stays 0 and the last byte stays 0xFF. There is no Chrysler CRC on DAS_5.
#define CHRYSLER_DAS5_FCW_IDLE    0x1CU
#define CHRYSLER_DAS5_CHECK_BYTE  0xFFU

static uint8_t chrysler_get_counter(const CANPacket_t *msg) {
  // High nibble of the byte before the checksum. 8-byte msgs: byte 6, same as upstream.
  // 3-byte cruise buttons (longitudinal RX checks): byte 1.
  const unsigned int counter_byte = GET_LEN(msg) - 2U;
  return (uint8_t)(msg->data[counter_byte] >> 4U);
}

static void chrysler_rx_hook(const CANPacket_t *msg) {
  if (chrysler_longitudinal && (safety_setup.chrysler_platform == CHRYSLER_RAM_DT) && msg_matches(msg, CHRYSLER_RAM_DT_DAS_4, 2U)) {
    for (int i = 0; i < 8; i++) {
      safety.chrysler_stock_das4[1][i] = safety.chrysler_stock_das4[0][i];
      safety.chrysler_stock_das4[0][i] = msg->data[i];
    }
    if (safety.chrysler_stock_das4_count < 2U) {
      safety.chrysler_stock_das4_count++;
    }
    if (safety.chrysler_das4_missed < 255U) {
      safety.chrysler_das4_missed++;
    }
  }

  // Measured EPS torque
  if (msg_matches(msg, chrysler_get_addrs()->EPS_2, 0U)) {
    int torque_meas_new = from_offset(GET_BYTES_BE(msg, 4, 2) & 0x7FFU, 1024);
    update_sample(&safety.torque_meas, torque_meas_new);
  }

  // ACC main (DAS_3 bit 20, ACC_AVAILABLE) in both modes. MADS enables lateral on
  // the rising edge, so LONG mode has to see it too. Stock ACC_ACTIVE is only
  // trusted when openpilot is not the longitudinal controller.
  const unsigned int das_3_bus = (safety_setup.chrysler_platform == CHRYSLER_PACIFICA) ? 0U : 2U;
  if (msg_matches(msg, chrysler_get_addrs()->DAS_3, das_3_bus)) {
    safety.acc_main_on = GET_BIT(msg, 20U);
    if (chrysler_longitudinal && (safety_setup.chrysler_platform == CHRYSLER_RAM_DT)) {
      const uint8_t stock_decel_req = (uint8_t)((msg->data[4] >> 4) & 0x7U);
      const int stock_decel = ((msg->data[2] & 0x0FU) << 8) | msg->data[3];
      const bool stock_collision_prep = GET_BIT(msg, 48U);
      const bool stock_emergency = (stock_decel_req > 1U) || (stock_decel < CHRYSLER_AEB_DECEL_RAW) ||
                                   stock_collision_prep;
      // Fully off: no brake request and the no-brake value (raw 4093, or above it).
      const bool stock_request_off = (stock_decel_req == 0U) && (stock_decel >= CHRYSLER_DECEL_INACTIVE) &&
                                     !stock_collision_prep;
      if (stock_emergency) {
        safety.chrysler_stock_aeb = true;
      } else if (stock_request_off) {
        safety.chrysler_stock_aeb = false;
      } else {
        // a milder request after the emergency: keep forwarding the DASM until it lets go
      }
      if (safety.chrysler_das3_missed < 255U) {
        safety.chrysler_das3_missed++;
      }
      if (safety.chrysler_das3_missed >= CHRYSLER_DAS3_SILENT) {
        exit_controls();
      }
      if (GET_BIT(msg, 49U)) {
        safety.chrysler_stock_brk_prep_frames = CHRYSLER_BRK_PREP_HOLD;
      } else if (safety.chrysler_stock_brk_prep_frames > 0U) {
        safety.chrysler_stock_brk_prep_frames--;
      } else {
        // no prefill from the DASM
      }
      // Like stock ACC, which drops out after its emergency brake: openpilot gas/brake ends and needs the
      // driver to re-engage (Resume, Set+ or Set-). MADS lateral (controls_allowed_lateral) is not touched.
      if (safety.chrysler_stock_aeb) {
        exit_controls();
      }
    }
    if (!chrysler_longitudinal) {
      bool cruise_engaged = GET_BIT(msg, 21U);
      pcm_cruise_check(cruise_engaged);
    }
  }

  if (chrysler_longitudinal) {
    // Falling edge of resume/accel/decel enters, and only while cruise main is on,
    // matching openpilot. Cancel exits. Gas does not clear controls_allowed;
    // get_longitudinal_allowed() blocks actuation. Brake exits in generic_rx_checks.
    if (msg_matches(msg, chrysler_cruise_button_addr, 0U)) {
      const uint8_t raw_btn = msg->data[0];
      const bool cancel = (raw_btn & CHRYSLER_BTN_CANCEL) != 0U;
      const uint8_t cruise_button = cancel ? (uint8_t)CHRYSLER_BTN_CANCEL : (uint8_t)(raw_btn & CHRYSLER_BTN_ENABLE);

      if (cancel) {
        exit_controls();
      }

      // cruise_button_prev is the shared int from safety.h: compare as int (MISRA 10.4).
      const bool falling_enable = !cancel &&
                                  (cruise_button != safety.cruise_button_prev) &&
                                  ((safety.cruise_button_prev == CHRYSLER_BTN_ACCEL) ||
                                   (safety.cruise_button_prev == CHRYSLER_BTN_DECEL) ||
                                   (safety.cruise_button_prev == CHRYSLER_BTN_RESUME));
      if (falling_enable && safety.acc_main_on) {
        enter_controls();
      }
      safety.cruise_button_prev = cruise_button;
    }
  }

  // TODO: use the same message for both
  // update vehicle moving
  if ((safety_setup.chrysler_platform != CHRYSLER_PACIFICA) && msg_matches(msg, chrysler_get_addrs()->ESP_8, 0U)) {
    safety.vehicle_moving = GET_BYTES_BE(msg, 4, 2) != 0U;
  }
  if ((safety_setup.chrysler_platform == CHRYSLER_PACIFICA) && msg_matches(msg, 514U, 0U)) {
    uint32_t speed_l = GET_BYTES_BE(msg, 0, 2) >> 4;
    uint32_t speed_r = GET_BYTES_BE(msg, 2, 2) >> 4;
    safety.vehicle_moving = (speed_l | speed_r) != 0U;
  }

  // exit controls on rising edge of gas press
  if (msg_matches(msg, chrysler_get_addrs()->ECM_5, 0U)) {
    safety.gas_pressed = msg->data[0U] != 0U;
  }

  // exit controls on rising edge of brake press
  if (msg_matches(msg, chrysler_get_addrs()->ESP_1, 0U)) {
    safety.brake_pressed = ((msg->data[0U] & 0xFU) >> 2U) == 1U;
  }

  if ((safety_setup.chrysler_platform == CHRYSLER_PACIFICA) && msg_matches(msg, CHRYSLER_TRACTION_BUTTON, 0U)) {
    safety.mads_button_press = GET_BIT(msg, 53U) ? MADS_BUTTON_PRESSED : MADS_BUTTON_NOT_PRESSED;
  }

  if ((safety_setup.chrysler_platform != CHRYSLER_PACIFICA) && (msg->bus == 0U)) {
    if (msg->addr == CHRYSLER_RAM_DT_Center_Stack_2) {
      safety.mads_button_press = GET_BIT(msg, 57U) ? MADS_BUTTON_PRESSED : MADS_BUTTON_NOT_PRESSED;
    }
  }
}

// Ram 1500 long: is `msg` an allowed copy of the DASM DAS_4 frame `s`? Bytes 0 and 6, byte 3 but bit 6, byte 4 but
// ACC_STATE and the byte 5 high nibble (FCW_BRAKE_DISABLED among them) are always the DASM's. A copy that shows ACC
// engaged while the DASM's frame does not may change only ACC_STATE (to 4), the set speeds (bytes 1-2) and the lead
// display, as the DASM sends it engaged: with a lead, byte 3 bit 6 set, icon 12 + the DASM's distance setting and
// the distance in byte 7; without, bit 6 clear, icon 8 + setting and byte 7 0xFE. Only while openpilot is engaged.
// Any other copy is the DASM's frame unchanged.
static bool chrysler_das4_copy_of(const CANPacket_t *msg, const uint8_t s[8]) {
  bool ok = (msg->data[0] == s[0]) && (msg->data[6] == s[6]) && ((msg->data[3] & 0xBFU) == (s[3] & 0xBFU)) &&
            ((msg->data[4] & 0x8FU) == (s[4] & 0x8FU)) && ((msg->data[5] & 0xF0U) == (s[5] & 0xF0U));
  const uint8_t state = (msg->data[4] >> 4) & 0x7U;
  const uint8_t stock_state = (s[4] >> 4) & 0x7U;
  if ((state == 4U) && (stock_state != 4U)) {
    const uint8_t stock_icon = s[5] & 0x0FU;
    const uint8_t icon = msg->data[5] & 0x0FU;
    bool setting_known = true;
    uint8_t setting = 0U;
    if ((stock_icon >= 2U) && (stock_icon <= 5U)) {
      setting = stock_icon - 2U;
    } else if (stock_icon >= 8U) {
      setting = stock_icon & 0x3U;
    } else {
      setting_known = false;  // ACC off (icon 1): nothing to show engaged
    }
    const bool lead_shown = GET_BIT(msg, 30U);
    ok = ok && safety.controls_allowed && setting_known &&
         ((lead_shown && (icon == (12U + setting))) || (!lead_shown && (icon == (8U + setting)) && (msg->data[7] == 0xFEU)));
  } else {
    ok = ok && (msg->data[1] == s[1]) && (msg->data[2] == s[2]) && (msg->data[3] == s[3]) &&
         (msg->data[4] == s[4]) && (msg->data[5] == s[5]) && (msg->data[7] == s[7]);
  }
  return ok;
}

static bool chrysler_tx_hook(const CANPacket_t *msg) {
  const TorqueSteeringLimits CHRYSLER_STEERING_LIMITS = {
    .max_torque = 261,
    .max_rt_delta = 112,
    .max_rate_up = 3,
    .max_rate_down = 3,
    .max_torque_error = 80,
    .type = TorqueMotorLimited,
  };

  const TorqueSteeringLimits CHRYSLER_RAM_DT_STEERING_LIMITS = {
    .max_torque = 350,
    .max_rt_delta = 112,
    .max_rate_up = 6,
    .max_rate_down = 6,
    .max_torque_error = 80,
    .type = TorqueMotorLimited,
  };

  const TorqueSteeringLimits CHRYSLER_RAM_HD_STEERING_LIMITS = {
    .max_torque = 361,
    .max_rt_delta = 182,
    .max_rate_up = 14,
    .max_rate_down = 14,
    .max_torque_error = 80,
    .type = TorqueMotorLimited,
  };

  bool tx = true;

  // STEERING
  if (msg->addr == chrysler_get_addrs()->LKAS_COMMAND) {
    int start_byte = (safety_setup.chrysler_platform == CHRYSLER_PACIFICA) ? 0 : 1;
    int desired_torque = from_offset(GET_BYTES_BE(msg, start_byte, 2) & 0x7FFU, 1024);

    const TorqueSteeringLimits limits = (safety_setup.chrysler_platform == CHRYSLER_PACIFICA) ? CHRYSLER_STEERING_LIMITS :
                                        (safety_setup.chrysler_platform == CHRYSLER_RAM_DT) ? CHRYSLER_RAM_DT_STEERING_LIMITS : CHRYSLER_RAM_HD_STEERING_LIMITS;

    bool steer_req = (safety_setup.chrysler_platform == CHRYSLER_PACIFICA) ? GET_BIT(msg, 4U) : ((msg->data[3] & 0x7U) == 2U);
    if (steer_torque_cmd_checks(desired_torque, steer_req, limits)) {
      tx = false;
    }
  }

  // Longitudinal actuation on DAS_3. Two 2020 HD stock-ACC logs
  // (00000a3e--51571a2b07 and 00000a3f--f3c4bf6816):
  // coast and braking both use a negative torque request, friction braking is
  // ACC_DECEL down to about -2.75 m/s^2, and a gas pedal keeps ACC engaged while
  // the request sits near -90 Nm. Ram HD may command up to 740 Nm. Other
  // platforms stay at 500 Nm. A 937 Nm stock kick is still not allowed.
  if (msg->addr == chrysler_get_addrs()->DAS_3) {
    const int torque_max = (safety_setup.chrysler_platform == CHRYSLER_RAM_HD) ? CHRYSLER_TORQUE_MAX_RAM_HD : CHRYSLER_TORQUE_MAX;
    const LongitudinalLimits CHRYSLER_LONG_LIMITS = {
      .max_gas = torque_max,
      .min_gas = CHRYSLER_TORQUE_MIN,
      .inactive_gas = CHRYSLER_TORQUE_INACTIVE,
      .max_accel = CHRYSLER_DECEL_MAX,
      .min_accel = CHRYSLER_DECEL_MIN,
      .inactive_accel = CHRYSLER_DECEL_INACTIVE,
    };

    const int torque = ((msg->data[0] & 0x1FU) << 8) | msg->data[1];
    const int decel = ((msg->data[2] & 0x0FU) << 8) | msg->data[3];
    const bool torque_req = GET_BIT(msg, 7U);
    const bool acc_active = GET_BIT(msg, 21U);
    const bool fuel_shutoff_disable = (msg->data[2] & 0x80U) != 0U;
    const uint8_t decel_req = (uint8_t)((msg->data[4] >> 4) & 0x7U);
    const uint8_t gr_max = msg->data[4] & 0x0FU;
    const bool torque_inactive = torque == CHRYSLER_LONG_LIMITS.inactive_gas;
    const bool decel_inactive = decel == CHRYSLER_LONG_LIMITS.inactive_accel;
    const bool torque_positive = torque > CHRYSLER_LONG_LIMITS.inactive_gas;
    // Pedal down while cruise is still engaged. Longitudinal commands are blocked,
    // but stock does not drop ACC: it parks the request in a coast band.
    const bool gas_override = safety.controls_allowed && safety.gas_pressed && !get_longitudinal_allowed();

    bool violation = false;
    // Ram 1500: the DASM's emergency DAS_3 is being forwarded. Nothing of ours may compete with it.
    violation |= safety.chrysler_stock_aeb;
    violation |= (msg->data[2] & 0x40U) != 0U;   // unused bit 22
    const bool standstill_bit = GET_BIT(msg, 5U);  // ACC_STANDSTILL
    const bool go_bit = GET_BIT(msg, 6U);          // ACC_GO
    if (safety_setup.chrysler_platform == CHRYSLER_RAM_DT) {
      // Ram 1500, as its DASM sends them (route 00000d5f, every factory-ACC stop): ACC_STANDSTILL while it holds a
      // stop with the friction brake, ACC_GO for 0.4 s with the brake released as it drives off. Never together, and
      // only with ACC active while openpilot may command.
      violation |= standstill_bit && ((decel_req != 1U) || !acc_active || !get_longitudinal_allowed());
      violation |= go_bit && ((decel_req != 0U) || !acc_active || !get_longitudinal_allowed());
    } else {
      violation |= standstill_bit || go_bit;     // never observed on the HD
    }
    violation |= (msg->data[4] & 0x80U) != 0U;   // unused
    violation |= msg->data[5] != 0U;             // ACC_FAULTED
    violation |= (msg->data[6] & 0x0DU) != 0U;   // COLLISION_BRK_PREP and unused bits 50-51: never ours
    // ACC_BRK_PREP (brake prefill, bit 49): Ram 1500 only, and only while the DASM itself asks for prefill.
    // Owner decision 2026-12-10, for independent review: prefill readies the brakes and commands no decel.
    const bool brk_prep = GET_BIT(msg, 49U);
    violation |= brk_prep && ((safety_setup.chrysler_platform != CHRYSLER_RAM_DT) || (safety.chrysler_stock_brk_prep_frames == 0U));
    violation |= decel_req > 1U;
    // Stock gear limit during the hard brake was 4, and 0 the rest of the time.
    violation |= (gr_max != 0U) && (gr_max != 4U);
    // Ram 1500: the DASM never sets the gear limit (route 00000d5f/00000d62 braking, hard stops included).
    violation |= (safety_setup.chrysler_platform == CHRYSLER_RAM_DT) && (gr_max != 0U);
    violation |= (gr_max == 4U) && decel_inactive;

    if (gas_override) {
      const bool inactive_frame = torque_inactive && decel_inactive && !acc_active && !torque_req &&
                                  (decel_req == 0U) && !fuel_shutoff_disable && (gr_max == 0U);
      const bool override_frame = decel_inactive && !torque_req && acc_active && (decel_req == 0U) &&
                                  !fuel_shutoff_disable && (gr_max == 0U) &&
                                  (torque >= CHRYSLER_TORQUE_MIN) && (torque <= CHRYSLER_TORQUE_OVERRIDE_MAX);
      violation |= !(inactive_frame || override_frame);
    } else {
      violation |= longitudinal_gas_checks(torque, CHRYSLER_LONG_LIMITS);
      violation |= longitudinal_accel_checks(decel, CHRYSLER_LONG_LIMITS);
      // Positive torque stacked on the friction brake can accelerate into a stop.
      // Negative torque with ACC_DECEL is how this truck brakes (about -80 Nm).
      violation |= torque_positive && !decel_inactive;
      violation |= !decel_inactive && !acc_active;
      // decel_req is nonzero exactly while the friction brake is active
      const bool decel_requested = decel_req != 0U;
      violation |= decel_requested == decel_inactive;
      // While ACC is actually commanding, the max bit and the fuel-shutoff bit match it.
      // Gas override is the exception, handled above: ACC stays on and both bits drop.
      violation |= torque_req != acc_active;
      if (!get_longitudinal_allowed()) {
        violation |= fuel_shutoff_disable;
        violation |= acc_active;
      }
    }

    if (violation) {
      tx = false;
    }
    if (tx && (safety_setup.chrysler_platform == CHRYSLER_RAM_DT)) {
      safety.chrysler_das3_missed = 0U;
    }
  }

  // Ram 1500: openpilot's DAS_4 must be a copy of one of the DASM's last two DAS_4 frames (chrysler_das4_copy_of).
  if ((safety_setup.chrysler_platform == CHRYSLER_RAM_DT) && (msg->addr == (uint32_t)CHRYSLER_RAM_DT_DAS_4)) {
    bool copy = false;
    for (uint8_t i = 0U; i < safety.chrysler_stock_das4_count; i++) {
      copy = copy || chrysler_das4_copy_of(msg, safety.chrysler_stock_das4[i]);
    }
    if (copy) {
      safety.chrysler_das4_missed = 0U;
    } else {
      tx = false;
    }
  }

  // DAS_5 wheel torque is unused. Stock inactive is raw 0 (bytes 4-5 = 00 00), not 0 Nm.
  // Byte 0 is the logged FCW idle pattern. Byte 3 echoes vehicle speed. No CRC: the
  // counter nibble is 0 and the last byte is 0xFF. Any other wheel-torque encoding is rejected.
  if (msg->addr == chrysler_get_addrs()->DAS_5) {
    bool violation = false;
    violation |= msg->data[0] != CHRYSLER_DAS5_FCW_IDLE;
    violation |= msg->data[1] != 0U;
    violation |= msg->data[2] != 0U;
    violation |= msg->data[4] != 0U;
    violation |= msg->data[5] != 0U;
    violation |= msg->data[6] != 0U;
    violation |= msg->data[7] != CHRYSLER_DAS5_CHECK_BYTE;
    if (violation) {
      tx = false;
    }
  }

  // DAS_4 is the cluster. Set speed is bytes 1-2. ACC_STATE on this truck is 0, 3, or 4.
  // FCW_BRAKE_DISABLED is 1 in every logged frame. FCW_BRAKE_ENABLED (byte 3) stays 0.
  // Ram HD and Pacifica only: the Ram 1500's DAS_4 is a copy of the DASM's, checked above.
  if ((safety_setup.chrysler_platform != CHRYSLER_RAM_DT) && (msg->addr == chrysler_get_addrs()->DAS_4)) {
    bool violation = false;
    violation |= msg->data[0] != 0U;
    violation |= msg->data[3] != 0U;
    violation |= (msg->data[4] != 0x00U) && (msg->data[4] != 0x30U) && (msg->data[4] != 0x40U);
    if (safety_setup.chrysler_platform == CHRYSLER_RAM_HD) {
      // Ram HD: byte 5 low nibble is the cluster ACC icon, as the DASM sends it: 1 off, 2-5 ready, 8-11 engaged.
      const uint8_t icon = msg->data[5] & 0x0FU;
      violation |= (msg->data[5] & 0xF0U) != 0x80U;
      violation |= !(((icon >= 1U) && (icon <= 5U)) || ((icon >= 8U) && (icon <= 11U)));
    } else {
      violation |= msg->data[5] != 0x80U;
    }
    violation |= msg->data[6] != 0U;
    if (violation) {
      tx = false;
    }
  }

  // FORCE CANCEL: only the cancel button press is allowed
  if ((msg->addr == chrysler_get_addrs()->CRUISE_BUTTONS) || (msg->addr == chrysler_get_addrs()->CRUISE_BUTTONS_ALT)) {
    const bool is_cancel = msg->data[0] == 1U;
    const bool is_accel = msg->data[0] == 0x04U;
    const bool is_decel = msg->data[0] == 0x08U;
    const bool is_resume = msg->data[0] == 0x10U;
    // Ram HD and Ram 1500 long: the wheel buttons are not forwarded to the DASM (see the fwd block in the
    // TX list), so openpilot re-sends every real frame with accel/decel/resume cleared. Any such frame
    // cannot engage stock ACC (cancel, on/off, distance and idle frames pass). Frames with a SET bit set
    // follow the rules above.
    const bool ram_long = chrysler_longitudinal &&
                          ((safety_setup.chrysler_platform == CHRYSLER_RAM_HD) || (safety_setup.chrysler_platform == CHRYSLER_RAM_DT));
    const bool set_cleared = ram_long && ((msg->data[0] & CHRYSLER_BTN_ENABLE) == 0U);
    const bool allowed = is_cancel || set_cleared || ((is_resume || is_accel || is_decel) && safety.controls_allowed);
    if (!allowed) {
      tx = false;
    }
  }

  return tx;
}

// Ram 1500 long: block the DASM's DAS_3 (ours replaces it) except while it carries an emergency request, or
// while openpilot has sent no allowed DAS_3 for CHRYSLER_DAS3_SILENT DASM frames (openpilot stopped: hand back).
// The decision uses the previous DAS_3 frame (forwarding runs before the rx hook), so the first emergency
// frame is held back and the hand-over lags by one frame, 20 ms. Same scheme as Tesla's stock AEB pass-through.
static bool chrysler_fwd_hook(int bus_num, int addr) {
  bool block_msg = false;
  if (chrysler_longitudinal && (safety_setup.chrysler_platform == CHRYSLER_RAM_DT) && (bus_num == 2) &&
      (addr == (int)CHRYSLER_RAM_DT_DAS_3)) {
    block_msg = !safety.chrysler_stock_aeb && (safety.chrysler_das3_missed < CHRYSLER_DAS3_SILENT);
  }
  // The DASM's DAS_4 is blocked while openpilot sends copies of it, and forwarded again when they stop.
  if (chrysler_longitudinal && (safety_setup.chrysler_platform == CHRYSLER_RAM_DT) && (bus_num == 2) &&
      (addr == (int)CHRYSLER_RAM_DT_DAS_4)) {
    block_msg = safety.chrysler_das4_missed < CHRYSLER_DAS4_SILENT;
  }
  return block_msg;
}

static safety_config chrysler_init(uint16_t param) {
  const uint32_t CHRYSLER_PARAM_RAM_DT = 1U;  // set for Ram DT platform
  safety.chrysler_stock_aeb = false;
  safety.chrysler_stock_brk_prep_frames = 0U;
  safety.chrysler_das3_missed = 0U;
  safety.chrysler_stock_das4_count = 0U;
  safety.chrysler_das4_missed = 0U;

  // Longitudinal is unvalidated. Same gate as other experimental long modes:
  // only a non-release panda (ALLOW_DEBUG) honors the flag. Stock behavior is unchanged.
#ifdef ALLOW_DEBUG
  const uint32_t CHRYSLER_PARAM_LONGITUDINAL = 4U;
  chrysler_longitudinal = GET_FLAG(param, CHRYSLER_PARAM_LONGITUDINAL);
#else
  chrysler_longitudinal = false;
#endif

  static const RxCheck chrysler_ram_dt_rx_checks[] = {
    {.msg = {{CHRYSLER_RAM_DT_EPS_2, 0, 8, 100U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{CHRYSLER_RAM_DT_ESP_1, 0, 8, 50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{CHRYSLER_RAM_DT_ESP_8, 0, 8, 50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{CHRYSLER_RAM_DT_ECM_5, 0, 8, 50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{CHRYSLER_RAM_DT_DAS_3, 2, 8, 50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{CHRYSLER_RAM_DT_Center_Stack_2, 0, 8, 1U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true, .ignore_frequency_check = true}, { 0 }, { 0 }}},
  };

  static const RxCheck chrysler_rx_checks[] = {
    {.msg = {{CHRYSLER_EPS_2, 0, 8, 100U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{CHRYSLER_ESP_1, 0, 8, 50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{514, 0, 8, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{CHRYSLER_ECM_5, 0, 8, 50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{CHRYSLER_DAS_3, 0, 8, 50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{CHRYSLER_TRACTION_BUTTON, 0, 8, 1U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true, .ignore_frequency_check = true}, { 0 }, { 0 }}},
  };

  static const CanMsg CHRYSLER_TX_MSGS[] = {
    {CHRYSLER_CRUISE_BUTTONS, 0, 3, .check_relay = false},
    {CHRYSLER_LKAS_COMMAND, 0, 6, .check_relay = true},
    {CHRYSLER_DAS_6, 0, 8, .check_relay = true},
    {CHRYSLER_LKAS_HEARTBIT, 0, 5, .check_relay = true},
  };

  static const CanMsg CHRYSLER_RAM_DT_TX_MSGS[] = {
    {CHRYSLER_RAM_DT_CRUISE_BUTTONS, 2, 3, .check_relay = false},
    {CHRYSLER_RAM_DT_LKAS_COMMAND, 0, 8, .check_relay = true},
    {CHRYSLER_RAM_DT_DAS_6, 0, 8, .check_relay = true},
  };

#ifdef ALLOW_DEBUG
  // Buttons engage longitudinal. DAS_3 is still received so ACC main (bit 20) can
  // enable MADS lateral. Stock ACC_ACTIVE on that message is not trusted.
  static const RxCheck chrysler_long_rx_checks[] = {
    {.msg = {{CHRYSLER_EPS_2, 0, 8, 100U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{CHRYSLER_ESP_1, 0, 8, 50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{514, 0, 8, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{CHRYSLER_ECM_5, 0, 8, 50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{CHRYSLER_DAS_3, 0, 8, 50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{CHRYSLER_CRUISE_BUTTONS, 0, 3, 50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{CHRYSLER_TRACTION_BUTTON, 0, 8, 1U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true, .ignore_frequency_check = true}, { 0 }, { 0 }}},
  };

  static const RxCheck chrysler_ram_dt_long_rx_checks[] = {
    {.msg = {{CHRYSLER_RAM_DT_EPS_2, 0, 8, 100U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{CHRYSLER_RAM_DT_ESP_1, 0, 8, 50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{CHRYSLER_RAM_DT_ESP_8, 0, 8, 50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{CHRYSLER_RAM_DT_ECM_5, 0, 8, 50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{CHRYSLER_RAM_DT_DAS_3, 2, 8, 50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{CHRYSLER_RAM_DT_CRUISE_BUTTONS, 0, 3, 50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{CHRYSLER_RAM_DT_Center_Stack_2, 0, 8, 1U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true, .ignore_frequency_check = true}, { 0 }, { 0 }}},
    // The DASM's DAS_4 (~17 Hz, no counter or checksum), read so openpilot's copies can be checked against it.
    // Frequency checked like any safety signal: if the DASM stops sending it, the rx checks fail and openpilot's
    // controls end; no copy can pass without a recent DASM frame either.
    {.msg = {{CHRYSLER_RAM_DT_DAS_4, 2, 8, 17U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
  };

  static const RxCheck chrysler_ram_hd_rx_checks[] = {
    {.msg = {{CHRYSLER_RAM_HD_EPS_2, 0, 8, 100U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{CHRYSLER_RAM_HD_ESP_1, 0, 8, 50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{CHRYSLER_RAM_HD_ESP_8, 0, 8, 50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{CHRYSLER_RAM_HD_ECM_5, 0, 8, 50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{CHRYSLER_RAM_HD_DAS_3, 2, 8, 50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{CHRYSLER_RAM_HD_Center_Stack_2, 0, 8, 1U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true, .ignore_frequency_check = true}, { 0 }, { 0 }}},
  };

  static const RxCheck chrysler_ram_hd_long_rx_checks[] = {
    {.msg = {{CHRYSLER_RAM_HD_EPS_2, 0, 8, 100U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{CHRYSLER_RAM_HD_ESP_1, 0, 8, 50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{CHRYSLER_RAM_HD_ESP_8, 0, 8, 50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{CHRYSLER_RAM_HD_ECM_5, 0, 8, 50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{CHRYSLER_RAM_HD_DAS_3, 2, 8, 50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{CHRYSLER_RAM_HD_CRUISE_BUTTONS, 0, 3, 50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{CHRYSLER_RAM_HD_Center_Stack_2, 0, 8, 1U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true, .ignore_frequency_check = true}, { 0 }, { 0 }}},
  };

  static const RxCheck chrysler_ram_hd_alt_long_rx_checks[] = {
    {.msg = {{CHRYSLER_RAM_HD_EPS_2, 0, 8, 100U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{CHRYSLER_RAM_HD_ESP_1, 0, 8, 50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{CHRYSLER_RAM_HD_ESP_8, 0, 8, 50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{CHRYSLER_RAM_HD_ECM_5, 0, 8, 50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{CHRYSLER_RAM_HD_DAS_3, 2, 8, 50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{CHRYSLER_RAM_HD_CRUISE_BUTTONS_ALT, 0, 3, 50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{CHRYSLER_RAM_HD_Center_Stack_2, 0, 8, 1U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true, .ignore_frequency_check = true}, { 0 }, { 0 }}},
  };

  static const CanMsg CHRYSLER_LONG_TX_MSGS[] = {
    {CHRYSLER_CRUISE_BUTTONS, 0, 3, .check_relay = false},
    {CHRYSLER_LKAS_COMMAND, 0, 6, .check_relay = true},
    {CHRYSLER_DAS_6, 0, 8, .check_relay = true},
    {CHRYSLER_LKAS_HEARTBIT, 0, 5, .check_relay = true},
    {CHRYSLER_DAS_3, 0, 8, .check_relay = true},
    {CHRYSLER_DAS_4, 0, 8, .check_relay = true},
    {CHRYSLER_DAS_5, 0, 8, .check_relay = true},
  };

  // Ram 1500 (DT): only DAS_3 is replaced. DAS_4 and DAS_5 are not transmitted and stay forwarded from the
  // DASM unchanged: on the 1500 they carry FCW_BRAKE_ENABLED=1, FCW distance and bits the DBC does not name,
  // and the HD rules below (FCW brake disabled, fixed bytes) reject every stock 1500 frame. LOCAL PROTOTYPE.
  // The wheel buttons (bus 0) are not forwarded to the DASM on bus 2, as on the HD: check_relay blocks the
  // forward and flags a relay malfunction if the message ever shows up on bus 2. openpilot re-sends them
  // with the SET bits cleared, so stock ACC cannot engage alongside openpilot.
  static const CanMsg CHRYSLER_RAM_DT_LONG_TX_MSGS[] = {
    {CHRYSLER_RAM_DT_CRUISE_BUTTONS, 2, 3, .check_relay = true},
    {CHRYSLER_RAM_DT_LKAS_COMMAND, 0, 8, .check_relay = true},
    {CHRYSLER_RAM_DT_DAS_6, 0, 8, .check_relay = true},
    // Not statically blocked: chrysler_fwd_hook blocks the DASM's DAS_3 except during its emergency requests.
    {CHRYSLER_RAM_DT_DAS_3, 0, 8, .check_relay = true, .disable_static_blocking = true},
    // openpilot's copy of the DASM's DAS_4 (cluster ACC display). chrysler_fwd_hook blocks the DASM's while copies flow.
    {CHRYSLER_RAM_DT_DAS_4, 0, 8, .check_relay = true, .disable_static_blocking = true},
  };

  const uint32_t CHRYSLER_PARAM_RAM_HD = 2U;  // set for Ram HD platform
  const uint16_t CHRYSLER_PARAM_SP_RAM_HD_ALT_BUTTONS = 1U;
  bool enable_ram_hd = GET_FLAG(param, CHRYSLER_PARAM_RAM_HD);
  bool ram_hd_alt_buttons = GET_FLAG(safety_setup.current_safety_param_sp, CHRYSLER_PARAM_SP_RAM_HD_ALT_BUTTONS);
#endif

  safety_config ret;

  bool enable_ram_dt = GET_FLAG(param, CHRYSLER_PARAM_RAM_DT);

  if (enable_ram_dt) {
    safety_setup.chrysler_platform = CHRYSLER_RAM_DT;
    chrysler_cruise_button_addr = CHRYSLER_RAM_DT_CRUISE_BUTTONS;
#ifdef ALLOW_DEBUG
    if (chrysler_longitudinal) {
      ret = BUILD_SAFETY_CFG(chrysler_ram_dt_long_rx_checks, CHRYSLER_RAM_DT_LONG_TX_MSGS);
    } else {
      ret = BUILD_SAFETY_CFG(chrysler_ram_dt_rx_checks, CHRYSLER_RAM_DT_TX_MSGS);
    }
#else
    ret = BUILD_SAFETY_CFG(chrysler_ram_dt_rx_checks, CHRYSLER_RAM_DT_TX_MSGS);
#endif
#ifdef ALLOW_DEBUG
  } else if (enable_ram_hd) {
    static const CanMsg CHRYSLER_RAM_HD_TX_MSGS[] = {
      CHRYSLER_RAM_HD_COMMON_TX_MSGS
      {CHRYSLER_RAM_HD_CRUISE_BUTTONS, 2, 3, .check_relay = false},
    };

    static const CanMsg CHRYSLER_RAM_HD_ALT_BUTTONS_TX_MSGS[] = {
      CHRYSLER_RAM_HD_COMMON_TX_MSGS
      {CHRYSLER_RAM_HD_CRUISE_BUTTONS_ALT, 2, 3, .check_relay = false},
    };

    // Long: the wheel buttons (bus 0) are not forwarded to the DASM on bus 2. check_relay blocks the
    // forward and flags a relay malfunction if the message ever shows up on bus 2. openpilot re-sends
    // them with the SET bits cleared.
    static const CanMsg CHRYSLER_RAM_HD_LONG_TX_MSGS[] = {
      CHRYSLER_RAM_HD_COMMON_TX_MSGS
      {CHRYSLER_RAM_HD_CRUISE_BUTTONS, 2, 3, .check_relay = true},
      {CHRYSLER_RAM_HD_DAS_3, 0, 8, .check_relay = true},
      {CHRYSLER_RAM_HD_DAS_4, 0, 8, .check_relay = true},
      {CHRYSLER_RAM_HD_DAS_5, 0, 8, .check_relay = true},
    };

    static const CanMsg CHRYSLER_RAM_HD_ALT_BUTTONS_LONG_TX_MSGS[] = {
      CHRYSLER_RAM_HD_COMMON_TX_MSGS
      {CHRYSLER_RAM_HD_CRUISE_BUTTONS_ALT, 2, 3, .check_relay = true},
      {CHRYSLER_RAM_HD_DAS_3, 0, 8, .check_relay = true},
      {CHRYSLER_RAM_HD_DAS_4, 0, 8, .check_relay = true},
      {CHRYSLER_RAM_HD_DAS_5, 0, 8, .check_relay = true},
    };

    safety_setup.chrysler_platform = CHRYSLER_RAM_HD;
    chrysler_cruise_button_addr = ram_hd_alt_buttons ? CHRYSLER_RAM_HD_CRUISE_BUTTONS_ALT : CHRYSLER_RAM_HD_CRUISE_BUTTONS;
    if (chrysler_longitudinal) {
      if (ram_hd_alt_buttons) {
        SET_RX_CHECKS(chrysler_ram_hd_alt_long_rx_checks, ret);
        SET_TX_MSGS(CHRYSLER_RAM_HD_ALT_BUTTONS_LONG_TX_MSGS, ret);
      } else {
        SET_RX_CHECKS(chrysler_ram_hd_long_rx_checks, ret);
        SET_TX_MSGS(CHRYSLER_RAM_HD_LONG_TX_MSGS, ret);
      }
    } else {
      SET_RX_CHECKS(chrysler_ram_hd_rx_checks, ret);
      if (ram_hd_alt_buttons) {
        SET_TX_MSGS(CHRYSLER_RAM_HD_ALT_BUTTONS_TX_MSGS, ret);
      } else {
        SET_TX_MSGS(CHRYSLER_RAM_HD_TX_MSGS, ret);
      }
    }
#endif
  } else {
    safety_setup.chrysler_platform = CHRYSLER_PACIFICA;
    chrysler_cruise_button_addr = CHRYSLER_CRUISE_BUTTONS;
#ifdef ALLOW_DEBUG
    if (chrysler_longitudinal) {
      ret = BUILD_SAFETY_CFG(chrysler_long_rx_checks, CHRYSLER_LONG_TX_MSGS);
    } else {
      ret = BUILD_SAFETY_CFG(chrysler_rx_checks, CHRYSLER_TX_MSGS);
    }
#else
    ret = BUILD_SAFETY_CFG(chrysler_rx_checks, CHRYSLER_TX_MSGS);
#endif
  }
  return ret;
}

static const safety_hooks chrysler_hooks = {
  .init = chrysler_init,
  .rx = chrysler_rx_hook,
  .tx = chrysler_tx_hook,
  .fwd = chrysler_fwd_hook,
  .get_counter = chrysler_get_counter,
  .get_checksum = chrysler_get_checksum,
  .compute_checksum = chrysler_compute_checksum,
};

#endif  // SAFETY_MODES_CHRYSLER_H
