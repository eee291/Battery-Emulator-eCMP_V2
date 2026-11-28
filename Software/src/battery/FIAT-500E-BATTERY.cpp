#include "FIAT-500E-BATTERY.h"
#include "../communication/can/comm_can.h"
#include "../datalayer/datalayer.h"
#include "../datalayer/datalayer_extended.h"
#include "../devboard/utils/events.h"

static inline uint16_t be16(const uint8_t* d, uint8_t i) {
  return static_cast<uint16_t>((static_cast<uint16_t>(d[i]) << 8) | d[i + 1]);
}

static inline bool timer_due(unsigned long now, unsigned long& next_ms, unsigned long period_ms) {
  if (static_cast<long>(now - next_ms) >= 0) {
    next_ms += period_ms;
    if (static_cast<long>(now - next_ms) >= static_cast<long>(period_ms)) {
      next_ms = now + period_ms;
    }
    return true;
  }
  return false;
}

static void log_reset_step(String& log, const char* label, const CAN_frame& rx) {
  char buf[32];
  if (rx.data.u8[1] == 0x7F) {
    snprintf(buf, sizeof(buf), "%s:NRC(%02X) ", label, rx.data.u8[3]);
  } else {
    snprintf(buf, sizeof(buf), "%s:OK(%02X) ", label, rx.data.u8[1]);
  }
  log += buf;
}

// Verified from Crc_CalculateCRC8 @ 0x80023C28 & inner loop @ 0x8002C518:
// SAE J1850 CRC-8: Poly = 0x1D (MSB-first), Init = 0xFF, XorOut = 0xFF, no Data ID
// Counter rollover: mod 16 (& 0x0F), MaxDeltaCounter = 1
uint8_t Fiat500eBattery::crc8_sae_j1850(const uint8_t* data, uint8_t len) {
  uint8_t crc = 0xFF;
  for (uint8_t i = 0; i < len; i++) {
    crc ^= data[i];
    for (uint8_t b = 0; b < 8; b++) {
      crc = (crc & 0x80) ? static_cast<uint8_t>((crc << 1) ^ 0x1D) : static_cast<uint8_t>(crc << 1);
    }
  }
  return static_cast<uint8_t>(crc ^ 0xFF);
}

// Verified from ComSignal table @ 0x0FC4F8 & checks @ 0x800C0262 / 0x80089310:
// - B1[1:0] (0x0FF, 2b): cmd (0=0x0C fallback, 1=0x09 Open/Idle, 3=0x03 Close)
// - B1[2]   (0x102, 1b) & B1[3] (0x0FE, 1b): complement check bits ((cmd ^ 3) & 3)
// - B2[7:5] (0x100, 3b): Vehicle State (1=Standby in Idle/Precharge, 2=Drive in Closed Hold)
// - B3[7:0]: HCP_OperatingMode (MUST BE 0x02 = RUN, verified at 0x800C0262!)
// - B5[7:4] (0x101, 4b): Counter; B5[0] = 1 (prevents 0x80087EB8 zero-drop)
// - B6[7:0] (0x0FD, 8b): CRC-8 over Bytes 0..5
void Fiat500eBattery::pack_and_sign_1d8(uint8_t cmd_2bit, uint8_t state_b2_hi3, uint8_t counter) {
  uint8_t cmd_b1 = static_cast<uint8_t>((cmd_2bit & 0x03) | (((cmd_2bit ^ 0x03) & 0x03) << 2));
  TX_1D8.data.u8[0] = 0x00;
  TX_1D8.data.u8[1] = cmd_b1;
  TX_1D8.data.u8[2] = static_cast<uint8_t>((state_b2_hi3 & 0x07) << 5);
  TX_1D8.data.u8[3] = 0x02;  // HCP RUN Mode (Fixes U0594-00, checked by 0x800C0262!)
  TX_1D8.data.u8[4] = 0x00;
  TX_1D8.data.u8[5] = static_cast<uint8_t>(((counter & 0x0F) << 4) | 0x01);  // Low bit non-zero
  TX_1D8.data.u8[6] = crc8_sae_j1850(TX_1D8.data.u8, 6);
  TX_1D8.data.u8[7] = 0x00;
}

// Verified from ComSignal table @ 0x0FC4F8 (signals 0x0E6..0x0E9):
// Only Byte 6 and Byte 7 of 0x340 are unpacked by the BPCM (Bytes 0..5 are unused):
// - B6[2:0] (0x0E7, 3b): PIM1 mode (1 = Standby, 2 = Active/Drive in Closed Hold)
// - B6[3]   (0x0E8, 1b): PIM1 active boolean (1 only in Closed Hold, 0 in Idle/Precharge)
// - B6[7:4] (0x0E9, 4b): Counter
// - B7[7:0] (0x0E6, 8b): CRC-8 over Bytes 0..6
void Fiat500eBattery::apply_e2e_340(uint8_t counter, bool hv_bus_active) {
  uint8_t mode_3b = hv_bus_active ? 0x02 : 0x01;
  uint8_t act_1b = hv_bus_active ? 0x08 : 0x00;
  TX_340.data.u8[6] = static_cast<uint8_t>(mode_3b | act_1b | ((counter & 0x0F) << 4));
  TX_340.data.u8[7] = crc8_sae_j1850(TX_340.data.u8, 7);
}

// Verified from ComSignal table @ 0x0FC4F8 (signals 0x0F7..0x0FC):
// Only Bytes 4..7 of 0x3D2 are unpacked by the BPCM (Bytes 0..3 are unused):
// - B4[7:5] (0x0FC, 3b): PIM2 state (1 = 0x20 Standby in Idle/Precharge, 2 = 0x40 Drive in Closed Hold; never 7!)
// - B4[3]   (0x0F9, 1b): PIM2 active boolean (0x08 in Closed Hold, 0x00 in Idle/Precharge)
// - B4[0]+B5[7:0] (0x0FA, 9b): PIM2 9-bit value (0 in Idle; PackV - 175 in Precharge/Closed Hold)
// - B6[1:0] (0x0F8, 2b): PIM2 status (0x01)
// - B6[7:4] (0x0FB, 4b): Counter
// - B7[7:0] (0x0F7, 8b): CRC-8 over Bytes 0..6
void Fiat500eBattery::apply_e2e_3d2(uint8_t counter, bool hv_bus_active) {
  bool req_close = (cmd_state == CMD_PRECHARGE_REQ || cmd_state == CMD_CLOSED_HOLD);

  uint16_t v9 = 0;
  if (req_close) {
    uint16_t pack_v = (hv_voltage_150_raw > 0) ? static_cast<uint16_t>((hv_voltage_150_raw + 1800) / 10) : 381;
    v9 = (pack_v > 175) ? static_cast<uint16_t>((pack_v - 175) & 0x01FF) : 0;
  }

  uint8_t pim_st_hi3 = hv_bus_active ? (2U << 5) : (1U << 5);  // 0x40 in Closed Hold, 0x20 in Idle/Precharge
  uint8_t pim_act_b3 = hv_bus_active ? 0x08U : 0x00U;
  uint8_t v9_hi1 = static_cast<uint8_t>((v9 >> 8) & 0x01U);

  TX_3D2.data.u8[4] = static_cast<uint8_t>(pim_st_hi3 | pim_act_b3 | v9_hi1);
  TX_3D2.data.u8[5] = static_cast<uint8_t>(v9 & 0xFFU);
  TX_3D2.data.u8[6] = static_cast<uint8_t>(0x01U | ((counter & 0x0F) << 4));
  TX_3D2.data.u8[7] = crc8_sae_j1850(TX_3D2.data.u8, 7);
}

void Fiat500eBattery::apply_e2e_3fd(uint8_t counter) {
  TX_3FD.data.u8[6] = static_cast<uint8_t>((TX_3FD.data.u8[6] & 0xF0) | (counter & 0x0F));
  TX_3FD.data.u8[7] = crc8_sae_j1850(TX_3FD.data.u8, 7);
}

void Fiat500eBattery::snoop_uds_dtc_response(const CAN_frame& rx) {
  if (rx.ID != UDS_RSP_ID || rx.DLC < 2) {
    return;
  }
  uint8_t pci = rx.data.u8[0] & 0xF0;
  if (pci == 0x00) {
    uint8_t l = rx.data.u8[0] & 0x0F;
    if (l == 1 && rx.data.u8[1] == 0x54) {
      dtc_clear_log = "CLR:OK(54)";
      has_hvil_dtc = false;
      has_crash_or_weld_dtc = false;
      has_iso_dtc = false;
      snoop_len = 0;
      return;
    }
    if (l >= 3 && rx.data.u8[1] == 0x7F && rx.data.u8[2] == 0x14) {
      char buf[32];
      if (rx.data.u8[3] == 0x78) {
        snprintf(buf, sizeof(buf), "CLR:PENDING(78)...");
      } else {
        snprintf(buf, sizeof(buf), "CLR:NRC(%02X)", rx.data.u8[3]);
      }
      dtc_clear_log = buf;
      return;
    }
    if (l >= 3 && l <= 7 && rx.data.u8[1] == 0x59 && rx.data.u8[2] == 0x02) {
      memcpy(snoop_buf, &rx.data.u8[1], l);
      snoop_len = l;
      snoop_idx = l;
    } else {
      return;
    }
  } else if (pci == 0x10) {
    uint16_t l = static_cast<uint16_t>(((rx.data.u8[0] & 0x0F) << 8) | rx.data.u8[1]);
    if (l >= 3 && rx.data.u8[2] == 0x59 && rx.data.u8[3] == 0x02) {
      snoop_len = (l > sizeof(snoop_buf)) ? sizeof(snoop_buf) : l;
      memcpy(snoop_buf, &rx.data.u8[2], 6);
      snoop_idx = 6;
    } else {
      snoop_len = 0;
    }
    return;
  } else if (pci == 0x20 && snoop_len > 0) {
    if (snoop_idx < sizeof(snoop_buf)) {
      uint16_t rem = (snoop_len > snoop_idx) ? (snoop_len - snoop_idx) : 0;
      uint16_t space = sizeof(snoop_buf) - snoop_idx;
      uint8_t n = 7;
      if (rem < n)
        n = static_cast<uint8_t>(rem);
      if (space < n)
        n = static_cast<uint8_t>(space);
      if (n > 0) {
        memcpy(&snoop_buf[snoop_idx], &rx.data.u8[1], n);
        snoop_idx += n;
      }
    }
  } else {
    return;
  }

  if (snoop_len >= 3 && snoop_idx >= snoop_len) {
    bool hvil = false, crash_weld = false, iso = false;
    for (uint16_t i = 3; i + 3 < snoop_len; i += 4) {
      uint16_t code16 = static_cast<uint16_t>((static_cast<uint16_t>(snoop_buf[i]) << 8) | snoop_buf[i + 1]);
      uint8_t st = snoop_buf[i + 3];
      if ((st & 0x09) != 0) {
        if (code16 == 0x0A0A || code16 == 0x0A0C || code16 == 0x0A0D ||
            (code16 >= 0x1AE2 && code16 <= 0x1AE4) || (code16 >= 0x1E73 && code16 <= 0x1E76))
          hvil = true;
        if (code16 == 0x167B || code16 == 0xA73C || code16 == 0x9CE9 || code16 == 0x0AA1 || code16 == 0x0AA4 ||
            code16 == 0x0A95)
          crash_weld = true;
        if (code16 == 0x1E1B || code16 == 0x0AA6 || code16 == 0x0AA7)
          iso = true;
      }
    }
    has_hvil_dtc = hvil;
    has_crash_or_weld_dtc = crash_weld;
    has_iso_dtc = iso;
    snoop_len = 0;
    snoop_idx = 0;
  }
}

void Fiat500eBattery::setup(void) {
  strncpy(datalayer.system.info.battery_protocol, Name, 63);
  datalayer.system.info.battery_protocol[63] = '\0';

  datalayer_battery->info.number_of_cells = NUMBER_OF_CELLS;
  datalayer_battery->info.total_capacity_Wh = NOMINAL_CAPACITY_WH;
  datalayer_battery->info.max_design_voltage_dV = MAX_PACK_VOLTAGE_DV;
  datalayer_battery->info.min_design_voltage_dV = MIN_PACK_VOLTAGE_DV;
  datalayer_battery->info.max_cell_voltage_mV = MAX_CELL_VOLTAGE_MV;
  datalayer_battery->info.min_cell_voltage_mV = MIN_CELL_VOLTAGE_MV;
  datalayer_battery->info.max_cell_voltage_deviation_mV = MAX_CELL_DEVIATION_MV;
  datalayer_battery->info.chemistry = battery_chemistry_enum::NMC;

  datalayer.system.status.battery_allows_contactor_closing = false;

  setup_uds(UDS_REQ_ID, UDS_RSP_ID);
#if FIAT500E_POLL_CELL_DIDS
#if FIAT500E_PACK_VARIANT == 1
  static const uint16_t pid_scan_list[] = {0xA100, 0xA101, 0xA102, 0xA103, 0xA104,
                                           0xA105, 0xA106, 0xA107, 0xA108, 0xA029};
#else
  static const uint16_t pid_scan_list[] = {0xA100, 0xA101, 0xA102, 0xA103, 0xA104,
                                           0xA105, 0xA106, 0xA107, 0xA029};
#endif
#else
  static const uint16_t pid_scan_list[] = {0xA029};
#endif
  set_pid_scan_list(pid_scan_list, sizeof(pid_scan_list) / sizeof(pid_scan_list[0]));
}

uint16_t Fiat500eBattery::handle_pid(uint16_t pid, uint32_t value, const uint8_t* data, uint16_t length) {
  (void)value;
  if (pid >= 0xA100 && pid <= 0xA108 && data != nullptr) {
    uint8_t base = static_cast<uint8_t>((pid - 0xA100) * 12);
    for (uint8_t i = 0; i < 12 && (base + i) < NUMBER_OF_CELLS; i++) {
      if (static_cast<uint16_t>(i * 2 + 1) < length) {
        uint16_t mv = be16(data, static_cast<uint8_t>(i * 2));
        if (mv >= 2500 && mv <= 4500) {
          cellvoltages_mV[base + i] = mv;
        }
      }
    }
    return 0;
  }

  if (pid == 0xA029 && data != nullptr && length >= 1) {
    if (data[0] > 0) {
      soh_pptt = static_cast<uint16_t>((static_cast<uint32_t>(data[0]) * 10000UL) / 255UL);
      uds_soh_seen = true;
    }
    if (length >= 7) {
      uds_cap_nom_dAh = be16(data, 3);
      uds_cap_rem_dAh = be16(data, 5);
    }
    return 0;
  }

  return 0;
}

void Fiat500eBattery::handle_incoming_can_frame(CAN_frame rx_frame) {
  if (rx_frame.ID == UDS_RSP_ID && rx_frame.DLC >= 2) {
    snoop_uds_dtc_response(rx_frame);
  }

  if (!user_request_bms_reset) {
    if (handle_incoming_uds_can_frame(rx_frame)) {
      return;
    }
  }

  switch (rx_frame.ID) {
    case ID_BPCM_HV_150:
      datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE;
      if (rx_frame.DLC == 8) {
        memcpy(raw_150, rx_frame.data.u8, 8);
        hv_mode_150 = rx_frame.data.u8[0] & 0x03;
        hv_current_150_raw = static_cast<uint16_t>(((rx_frame.data.u8[1] & 0x3F) << 8) | rx_frame.data.u8[2]);
        hv_voltage_150_raw = static_cast<uint16_t>(((rx_frame.data.u8[3] & 0x0F) << 8) | rx_frame.data.u8[4]);
        hv_state_150 = rx_frame.data.u8[5] & 0x1F;
        hv_150_seen = true;
        contactors_closed = (hv_state_150 != BPCM_CONT_OPEN_IDLE && hv_state_150 != 0);
      }
      return;

    case ID_BPCM_CELLV_220:
      datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE;
      if (rx_frame.DLC == 8) {
        bcast_cell_v_220_mV[0] = static_cast<uint16_t>(((rx_frame.data.u8[0] & 0x1F) << 8) | rx_frame.data.u8[1]);
        bcast_cell_v_220_mV[1] = static_cast<uint16_t>(((rx_frame.data.u8[2] & 0x1F) << 8) | rx_frame.data.u8[3]);
        bcast_cell_v_220_mV[2] = static_cast<uint16_t>(((rx_frame.data.u8[4] & 0x1F) << 8) | rx_frame.data.u8[5]);
      }
      return;

    case ID_BPCM_CURRLIM_2C6:
      datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE;
      if (rx_frame.DLC == 8) {
        curr_lim_2c6_dA[0] = static_cast<uint16_t>(((rx_frame.data.u8[0] & 0x0F) << 8) | rx_frame.data.u8[1]);
        curr_lim_2c6_dA[1] = static_cast<uint16_t>(((rx_frame.data.u8[4] & 0x0F) << 8) | rx_frame.data.u8[5]);
      }
      return;

    case ID_BPCM_LIMITS_305:
      datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE;
      if (rx_frame.DLC == 8) {
        for (uint8_t i = 0; i < 6; i++) {
          limit_305_raw[i] = rx_frame.data.u8[1 + i];
        }
        limits_305_seen = true;
      }
      return;

    case ID_BPCM_SOC_306:
      datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE;
      if (rx_frame.DLC == 8) {
        soh_306_b2_raw = rx_frame.data.u8[2];
        soc_coarse_raw = rx_frame.data.u8[4];
        soc_display_raw = rx_frame.data.u8[5];
        soc_fine_raw = static_cast<uint16_t>(((rx_frame.data.u8[6] & 0x0F) << 8) | rx_frame.data.u8[7]);
      }
      return;

    case ID_BPCM_TEMPS_307:
      datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE;
      if (rx_frame.DLC == 8) {
        const uint8_t byte_map[5] = {0, 1, 4, 5, 6};
        for (uint8_t i = 0; i < 5; i++) {
          uint8_t raw = rx_frame.data.u8[byte_map[i]];
          if (raw > 0 && raw < 0xFF) {
            temps_307_c[i] = static_cast<int8_t>(static_cast<int16_t>(raw) - 40);
            temps_307_valid[i] = true;
          }
        }
      }
      return;

    case ID_BPCM_PACKV_356:
      datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE;
      if (rx_frame.DLC == 8) {
        uint16_t c1 = static_cast<uint16_t>(((rx_frame.data.u8[0] & 0x0F) << 8) | rx_frame.data.u8[1]);
        uint16_t c2 = static_cast<uint16_t>(((rx_frame.data.u8[6] & 0x0F) << 8) | rx_frame.data.u8[7]);
        uint16_t p1 = static_cast<uint16_t>(((rx_frame.data.u8[2] & 0x01) << 8) | rx_frame.data.u8[3]);
        uint16_t p2 = static_cast<uint16_t>(((rx_frame.data.u8[4] & 0x01) << 8) | rx_frame.data.u8[5]);
        bcast_cell_v_356_mV[0] = (c1 > 0 && c1 <= 3000) ? static_cast<uint16_t>(c1 + 1500) : 0;
        bcast_cell_v_356_mV[1] = (c2 > 0 && c2 <= 3000) ? static_cast<uint16_t>(c2 + 1500) : 0;
        bcast_pack_v_356_V[0] = (p1 > 0 && p1 < 511) ? static_cast<uint16_t>(p1 + 175) : 0;
        bcast_pack_v_356_V[1] = (p2 > 0 && p2 < 511) ? static_cast<uint16_t>(p2 + 175) : 0;
      }
      return;

    case UDS_RSP_ID:
      datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE;
      if (user_request_bms_reset && rx_frame.DLC >= 2) {
        uint8_t sid = rx_frame.data.u8[1];
        if (sid == 0x7F && rx_frame.DLC >= 4 && rx_frame.data.u8[3] == 0x78) {
          bms_reset_step_ticks = 0;
          return;
        }
        bool is_nrc = (sid == 0x7F);
        if (bms_reset_sm == 1 && (sid == 0x50 || is_nrc)) {
          log_reset_step(reset_log, "1003", rx_frame);
          bms_reset_sm = 2;
          bms_reset_step_ticks = 0;
        } else if (bms_reset_sm == 3 && (sid == 0x54 || is_nrc)) {
          log_reset_step(reset_log, "14FF", rx_frame);
          if (sid == 0x54) {
            has_hvil_dtc = false;
            has_crash_or_weld_dtc = false;
            has_iso_dtc = false;
          }
          bms_reset_sm = 4;
          bms_reset_step_ticks = 0;
        } else if (bms_reset_sm == 5 && (sid == 0x51 || is_nrc)) {
          log_reset_step(reset_log, "1103", rx_frame);
          user_request_bms_reset = false;
          bms_reset_sm = 0;
          bms_reset_ticks = 0;
          bms_reset_step_ticks = 0;
          cmd_state = CMD_IDLE;
          state_entered_ms = 0;
          closed_confirmed_ms = 0;
        }
      }
      return;

    case ID_BPCM_0E0:
    case ID_BPCM_107:
    case ID_BPCM_151:
    case ID_BPCM_SAFETY_1D0:
    case ID_BPCM_2C3:
    case ID_BPCM_2C4:
    case ID_BPCM_312:
    case ID_BPCM_352:
    case ID_BPCM_353:
    case ID_BPCM_354:
    case ID_BPCM_3E8:
    case ID_BPCM_3EA:
    case ID_BPCM_3EB:
    case ID_BPCM_3EC:
    case ID_BPCM_3ED:
    case ID_BPCM_NM_63F:
      datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE;
      return;

    default:
      break;
  }
}

void Fiat500eBattery::transmit_can(unsigned long currentMillis) {
  static unsigned long first_rx_ms = 0;

  if (datalayer_battery->status.CAN_battery_still_alive == 0) {
    first_rx_ms = 0;
    cmd_state = CMD_IDLE;
    state_entered_ms = 0;
    closed_confirmed_ms = 0;
    next_tx_10ms = 0;
    if (currentMillis - previousMillis100 >= INTERVAL_100_MS) {
      previousMillis100 = currentMillis;
      counter_1d8 = (counter_1d8 + 1) & 0x0F;
      pack_and_sign_1d8(1, 1, counter_1d8);
      transmit_can_frame(&TX_1D8);
    }
    return;
  }

  if (first_rx_ms == 0) {
    first_rx_ms = currentMillis;
  }
  if (currentMillis - first_rx_ms < 600) {
    return;
  }

  // --- Contactor Command State Machine ---
  bool want_open = (datalayer.system.status.system_status == FAULT) || user_request_bms_reset ||
                   has_hvil_dtc || has_crash_or_weld_dtc || has_iso_dtc;
  if (want_open) {
    if (cmd_state != CMD_IDLE) {
      cmd_state = CMD_IDLE;
      state_entered_ms = currentMillis;
      closed_confirmed_ms = 0;
    }
  } else {
    if (state_entered_ms == 0) {
      state_entered_ms = currentMillis;
    }
    unsigned long elapsed = currentMillis - state_entered_ms;
    switch (cmd_state) {
      case CMD_IDLE:
        closed_confirmed_ms = 0;
        if (elapsed >= 3000) {
          cmd_state = CMD_WAKE_EDGE;
          state_entered_ms = currentMillis;
        }
        break;
      case CMD_WAKE_EDGE:
        if (elapsed >= 150) {
          cmd_state = CMD_PRECHARGE_REQ;
          state_entered_ms = currentMillis;
          closed_confirmed_ms = 0;
        }
        break;
      case CMD_PRECHARGE_REQ:
        if (contactors_closed) {
          if (closed_confirmed_ms == 0) {
            closed_confirmed_ms = currentMillis;
          } else if (currentMillis - closed_confirmed_ms >= 180) {
            cmd_state = CMD_CLOSED_HOLD;
            state_entered_ms = currentMillis;
          }
        } else if (elapsed >= 3000) {
          cmd_state = CMD_IDLE;
          state_entered_ms = currentMillis;
        }
        break;
      case CMD_CLOSED_HOLD:
        if (!contactors_closed && elapsed >= 500) {
          cmd_state = CMD_IDLE;
          state_entered_ms = currentMillis;
        } else if (contactors_closed) {
          state_entered_ms = currentMillis;
        }
        break;
    }
  }

  bool hv_bus_active = (cmd_state == CMD_CLOSED_HOLD);

  if (!user_request_bms_reset) {
    transmit_uds_can(currentMillis);
  }

  // --- 250 ms BMS Safe Clear + Soft Reset State Machine (10 03 -> 14 FF FF FF -> 11 03) ---
  if (user_request_bms_reset && (currentMillis - previousMillis250 >= INTERVAL_250_MS)) {
    previousMillis250 = currentMillis;
    bms_reset_step_ticks++;

    if (bms_reset_sm == 0) {
      if (bms_reset_ticks == 0) {
        reset_log = "BMSRST: ";
      }
      if (bms_reset_ticks >= 4) {
        transmit_can_frame(&UDS_DIAG_EXT);
        bms_reset_sm = 1;
        bms_reset_step_ticks = 0;
      }
    } else if (bms_reset_sm == 2) {
      transmit_can_frame(&UDS_CLEAR_DTC);
      bms_reset_sm = 3;
      bms_reset_step_ticks = 0;
    } else if (bms_reset_sm == 4) {
      transmit_can_frame(&UDS_ECU_RESET_SOFT);
      bms_reset_sm = 5;
      bms_reset_step_ticks = 0;
    } else if (bms_reset_sm == 5 && bms_reset_step_ticks >= 2) {
      reset_log += "1103:SENT ";
      user_request_bms_reset = false;
      bms_reset_sm = 0;
      bms_reset_ticks = 0;
      bms_reset_step_ticks = 0;
      cmd_state = CMD_IDLE;
      state_entered_ms = 0;
      closed_confirmed_ms = 0;
    }

    if (user_request_bms_reset && (++bms_reset_ticks > 48 || bms_reset_step_ticks > 16)) {
      reset_log += "TIMEOUT";
      user_request_bms_reset = false;
      bms_reset_sm = 0;
      bms_reset_ticks = 0;
      bms_reset_step_ticks = 0;
      cmd_state = CMD_IDLE;
      state_entered_ms = 0;
    }
  }

#if FIAT500E_SIMULATE_VEHICLE
  if (next_tx_10ms == 0) {
    next_tx_10ms = currentMillis;
    next_tx_20ms_e2e_a = currentMillis + 4;
    next_tx_20ms_e2e_b = currentMillis + 14;
    next_tx_20ms_misc = currentMillis + 8;
    next_tx_100ms_a = currentMillis + 22;
    next_tx_100ms_b = currentMillis + 42;
    next_tx_100ms_c = currentMillis + 62;
    next_tx_100ms_d = currentMillis + 82;
    next_tx_500ms_nm = currentMillis + 50;
  }

  // Priority 1 — 10 ms: 0x1D8 (E2E) + 0x1D7
  if (timer_due(currentMillis, next_tx_10ms, 10)) {
    counter_1d8 = (counter_1d8 + 1) & 0x0F;
    bool req_close = (cmd_state == CMD_PRECHARGE_REQ || cmd_state == CMD_CLOSED_HOLD);

    // 1 = Open/Idle (0x09), 3 = Close (0x03)
    uint8_t cmd_2bit = req_close ? 3 : 1;
    // Vehicle State (B2[7:5]): 1 (0x20 Standby) in Idle/Precharge, 2 (0x40 Drive) only when Closed!
    uint8_t veh_st = hv_bus_active ? 2 : 1;

    if (req_close) {
      tx_close_req_count++;
    }
    pack_and_sign_1d8(cmd_2bit, veh_st, counter_1d8);
    transmit_can_frame(&TX_1D8);

    // Verified from 0x0FC4F8: only Byte 0 bits 6..7 are read!
    TX_1D7.data.u8[0] = req_close ? 0xC0 : 0x40;
    transmit_can_frame(&TX_1D7);
  }

  // Priority 2a — 20 ms E2E frames: 0x340 (PIM1) + 0x3FD (ESC)
  if (timer_due(currentMillis, next_tx_20ms_e2e_a, 20)) {
    counter_340 = (counter_340 + 1) & 0x0F;
    apply_e2e_340(counter_340, hv_bus_active);
    transmit_can_frame(&TX_340);
    counter_3fd = (counter_3fd + 1) & 0x0F;
    apply_e2e_3fd(counter_3fd);
    transmit_can_frame(&TX_3FD);
  }

  // Priority 2b — 20 ms E2E frame: 0x3D2 (PIM2) + 0x15A (Key/Power mode)
  if (timer_due(currentMillis, next_tx_20ms_e2e_b, 20)) {
    counter_3d2 = (counter_3d2 + 1) & 0x0F;
    apply_e2e_3d2(counter_3d2, hv_bus_active);
    transmit_can_frame(&TX_3D2);

    bool req_close = (cmd_state == CMD_PRECHARGE_REQ || cmd_state == CMD_CLOSED_HOLD);
    TX_15A.data.u8[0] = 0x02;
    TX_15A.data.u8[1] = req_close ? 0x33 : 0x11;
    transmit_can_frame(&TX_15A);
  }

  // Priority 3 — 20 ms non-E2E: 0x108 + 0x301 (VCU_1) + 0x3D1 (HCP_3) + 0x0B4 (BCM_1)
  if (timer_due(currentMillis, next_tx_20ms_misc, 20)) {
    transmit_can_frame(&TX_108);
#if FIAT500E_SEND_EXTRA_IDS
    transmit_can_frame(&TX_301);  // Clears Timeout 0x05 (U0293/U1885)
#endif
    transmit_can_frame(&TX_3D1);  // Sent at 20ms to prevent Timeout 0x72 (U0293/U1885)!
#if FIAT500E_SEND_0B4
    transmit_can_frame(&TX_0B4);  // Clears Timeout 0x79 & satisfies Channel B (U1486)
#endif
  }

  // Priority 4 — 100 ms slots
  if (timer_due(currentMillis, next_tx_100ms_a, 100)) {
    transmit_can_frame(&TX_212);
    transmit_can_frame(&TX_38C);
    transmit_can_frame(&TX_084);  // Satisfies Channel A crash status (U1486)
  }
  if (timer_due(currentMillis, next_tx_100ms_b, 100)) {
    transmit_can_frame(&TX_39E);
  }
  if (timer_due(currentMillis, next_tx_100ms_c, 100)) {
    transmit_can_frame(&TX_3E0);
    transmit_can_frame(&TX_3EE);  // Clears Timeout 0x81 (U0293/U1885)
  }
  if (timer_due(currentMillis, next_tx_100ms_d, 100)) {
    transmit_can_frame(&TX_5A8);
#if FIAT500E_SEND_EXTRA_IDS
    transmit_can_frame(&TX_5EE);  // Clears Timeout 0x71
#endif
  }

  // Priority 5 — 500 ms CAN Network Management keep-alive (0x655)
#if FIAT500E_SEND_EXTRA_IDS
  if (timer_due(currentMillis, next_tx_500ms_nm, 500)) {
    transmit_can_frame(&TX_655);
  }
#endif
#endif
}

void Fiat500eBattery::update_values() {
  if (soc_fine_raw > 0 && soc_fine_raw <= SOC_FINE_FULL_SCALE) {
    datalayer_battery->status.real_soc =
        static_cast<uint16_t>((static_cast<uint32_t>(soc_fine_raw) * 10000UL) / SOC_FINE_FULL_SCALE);
  } else if (soc_coarse_raw > 0) {
    datalayer_battery->status.real_soc =
        static_cast<uint16_t>((static_cast<uint32_t>(soc_coarse_raw) * 10000UL) / 255UL);
  }

  if (!uds_soh_seen && soh_306_b2_raw > 0 && soh_306_b2_raw <= 250) {
    soh_pptt = static_cast<uint16_t>(5000 + static_cast<uint16_t>(soh_306_b2_raw) * 20);
  }
  datalayer_battery->status.soh_pptt = soh_pptt;
  datalayer_battery->status.remaining_capacity_Wh = static_cast<uint32_t>(
      (static_cast<double>(datalayer_battery->status.real_soc) / 10000.0) *
      static_cast<double>(datalayer_battery->info.total_capacity_Wh));

  for (int i = NUMBER_OF_CELLS; i < MAX_AMOUNT_CELLS; i++) {
    datalayer_battery->status.cell_voltages_mV[i] = 0;
  }

  uint32_t sum_cells_mV = 0;
  uint8_t valid_cells = 0;
  uint16_t vmin = 0xFFFF;
  uint16_t vmax = 0;
  for (int i = 0; i < NUMBER_OF_CELLS; i++) {
    uint16_t mv = cellvoltages_mV[i];
    if (mv >= 2500 && mv <= 4500) {
      datalayer_battery->status.cell_voltages_mV[i] = mv;
      sum_cells_mV += mv;
      valid_cells++;
      if (mv < vmin)
        vmin = mv;
      if (mv > vmax)
        vmax = mv;
    } else {
      datalayer_battery->status.cell_voltages_mV[i] = 0;
    }
  }
  if (valid_cells > 0 && vmin != 0xFFFF) {
    datalayer_battery->status.cell_min_voltage_mV = vmin;
    datalayer_battery->status.cell_max_voltage_mV = vmax;
  } else if (bcast_cell_v_220_mV[0] >= 2500 && bcast_cell_v_220_mV[0] <= 4500 &&
             bcast_cell_v_220_mV[1] >= 2500 && bcast_cell_v_220_mV[1] <= 4500) {
    datalayer_battery->status.cell_min_voltage_mV =
        (bcast_cell_v_220_mV[0] <= bcast_cell_v_220_mV[1]) ? bcast_cell_v_220_mV[0] : bcast_cell_v_220_mV[1];
    datalayer_battery->status.cell_max_voltage_mV =
        (bcast_cell_v_220_mV[0] >= bcast_cell_v_220_mV[1]) ? bcast_cell_v_220_mV[0] : bcast_cell_v_220_mV[1];
  } else {
    datalayer_battery->status.cell_min_voltage_mV = 3700;
    datalayer_battery->status.cell_max_voltage_mV = 3700;
  }

  if (hv_150_seen && hv_voltage_150_raw > 0 && hv_voltage_150_raw <= 3310) {
    datalayer_battery->status.voltage_dV = static_cast<uint16_t>(hv_voltage_150_raw + HV_VOLT_150_OFFSET_DV);
  } else if (valid_cells > 0 && sum_cells_mV > 0) {
    uint32_t est_pack_mV = (sum_cells_mV / valid_cells) * static_cast<uint32_t>(NUMBER_OF_CELLS);
    datalayer_battery->status.voltage_dV = static_cast<uint16_t>(est_pack_mV / 100);
  } else if (datalayer_battery->status.voltage_dV == 0) {
    datalayer_battery->status.voltage_dV = 3700;
  }

  if (hv_150_seen && contactors_closed && hv_current_150_raw >= 1 && hv_current_150_raw <= 10241) {
    int32_t curr_dA = static_cast<int32_t>(hv_current_150_raw) - HV_CURR_150_OFFSET_DA;
    datalayer_battery->status.current_dA = static_cast<int16_t>(curr_dA);
  } else {
    datalayer_battery->status.current_dA = 0;
  }
  datalayer_battery->status.active_power_W =
      (static_cast<int32_t>(datalayer_battery->status.voltage_dV) *
       static_cast<int32_t>(datalayer_battery->status.current_dA)) /
      100;

  if (!contactors_closed) {
    datalayer_battery->status.max_discharge_power_W = 0;
    datalayer_battery->status.max_charge_power_W = 0;
  } else {
    uint32_t p_dis_W =
        (limits_305_seen && limit_305_raw[0] <= 250) ? static_cast<uint32_t>(limit_305_raw[0]) * 500UL : 0;
    uint32_t p_chg_W =
        (limits_305_seen && limit_305_raw[1] <= 250) ? static_cast<uint32_t>(limit_305_raw[1]) * 500UL : 0;
    if (p_dis_W == 0 && curr_lim_2c6_dA[0] > 0 && curr_lim_2c6_dA[0] < 4095) {
      p_dis_W = (static_cast<uint32_t>(curr_lim_2c6_dA[0]) *
                 static_cast<uint32_t>(datalayer_battery->status.voltage_dV)) /
                100UL;
    }
    if (p_chg_W == 0 && curr_lim_2c6_dA[1] > 0 && curr_lim_2c6_dA[1] < 4095) {
      p_chg_W = (static_cast<uint32_t>(curr_lim_2c6_dA[1]) *
                 static_cast<uint32_t>(datalayer_battery->status.voltage_dV)) /
                100UL;
    }
    datalayer_battery->status.max_discharge_power_W = p_dis_W;
    datalayer_battery->status.max_charge_power_W = p_chg_W;
  }

  int8_t tmin = 127;
  int8_t tmax = -40;
  bool found_temp = false;
  for (uint8_t i = 0; i < 5; i++) {
    if (temps_307_valid[i]) {
      found_temp = true;
      if (temps_307_c[i] < tmin)
        tmin = temps_307_c[i];
      if (temps_307_c[i] > tmax)
        tmax = temps_307_c[i];
    }
  }
  if (found_temp) {
    datalayer_battery->status.temperature_min_dC = static_cast<int16_t>(tmin) * 10;
    datalayer_battery->status.temperature_max_dC = static_cast<int16_t>(tmax) * 10;
  } else {
    datalayer_battery->status.temperature_min_dC = 200;
    datalayer_battery->status.temperature_max_dC = 200;
  }

  datalayer.system.status.battery_allows_contactor_closing =
      contactors_closed && !has_hvil_dtc && !has_crash_or_weld_dtc && !has_iso_dtc;

  if (has_hvil_dtc) {
    set_event(EVENT_HVIL_FAILURE, 1);
  } else {
    clear_event(EVENT_HVIL_FAILURE);
  }
}

String Fiat500eBattery::get_uds_info_html() {
  String content;
  content.reserve(3200);

  content += "<h3>Fiat 500e (2020+) BPCM Status [" + String(BUILD_TAG) + "]</h3>";

  content += "<h4>Emulator Contactor Cmd State: ";
  switch (cmd_state) {
    case CMD_IDLE:
      content += "IDLE (Open)";
      break;
    case CMD_WAKE_EDGE:
      content += "WAKE EDGE";
      break;
    case CMD_PRECHARGE_REQ:
      content += "PRECHARGE REQ (0x1D8)";
      break;
    case CMD_CLOSED_HOLD:
      content += "CLOSED HOLD (0x1D8)";
      break;
  }
  content += " | Close TX: " + String(tx_close_req_count) + "</h4>";

  content += "<h4>BPCM Physical Contactor State (0x150): ";
  if (hv_state_150 == BPCM_CONT_OPEN_IDLE) {
    content += "OPEN / IDLE (0x08)";
  } else {
    content += "0x" + String(hv_state_150, HEX);
  }
  content += " | Closed: " + String(contactors_closed ? "YES" : "NO") + "</h4>";

  if (has_hvil_dtc) {
    content += "<h4><b>FAULT: HVIL Interlock Open (P0A0A / P0A0C)! Close HVIL loop to enable contactors.</b></h4>";
  }
  if (has_crash_or_weld_dtc) {
    content += "<h4><b>WARNING: Crash or Contactor Weld DTC active!</b></h4>";
  }
  if (has_iso_dtc) {
    content += "<h4><b>WARNING: HV Isolation Fault DTC active!</b></h4>";
  }

  float v150 = (hv_voltage_150_raw <= 3310) ? (hv_voltage_150_raw + 1800) / 10.0f : -1.0f;
  float i150 = (hv_current_150_raw >= 1 && hv_current_150_raw <= 10241)
                   ? (static_cast<int32_t>(hv_current_150_raw) - HV_CURR_150_OFFSET_DA) / 10.0f
                   : 0.0f;
  char raw150_str[32];
  snprintf(raw150_str, sizeof(raw150_str), "%02X %02X %02X %02X %02X %02X %02X %02X",
           raw_150[0], raw_150[1], raw_150[2], raw_150[3], raw_150[4], raw_150[5], raw_150[6], raw_150[7]);
  content += "<h4>0x150 HV Stack: " + String(v150, 1) + " V | " + String(i150, 1) + " A (Mode=" + String(hv_mode_150) +
             ", State=0x" + String(hv_state_150, HEX) + ") [" + String(raw150_str) + "]</h4>";
  content += "<h4>0x220 Live Cell mV: " + String(bcast_cell_v_220_mV[0]) + " / " + String(bcast_cell_v_220_mV[1]) +
             " / " + String(bcast_cell_v_220_mV[2]) + " mV</h4>";
  content += "<h4>0x2C6 Current Limits: " + String(curr_lim_2c6_dA[0] / 10.0f, 1) + " A / " +
             String(curr_lim_2c6_dA[1] / 10.0f, 1) + " A</h4>";
  content += "<h4>0x305 Power Limits (kW): " + String(limit_305_raw[0] * 0.5f, 1) + ", " +
             String(limit_305_raw[1] * 0.5f, 1) + ", " + String(limit_305_raw[2] * 0.5f, 1) + ", " +
             String(limit_305_raw[3] * 0.5f, 1) + ", " + String(limit_305_raw[4] * 0.5f, 1) + ", " +
             String(limit_305_raw[5] * 0.5f, 1) + "</h4>";
  content += "<h4>0x306 SOC: Fine=" + String(soc_fine_raw) + "/4095 | Coarse=" + String(soc_coarse_raw) +
             "/255 | Display=" + String(soc_display_raw) + "/255 | B2=" + String(soh_306_b2_raw) + "</h4>";
  content += "<h4>0x356 Cutoff Limits: PackV=" + String(bcast_pack_v_356_V[0]) + "V/" + String(bcast_pack_v_356_V[1]) +
             "V | Cell=" + String(bcast_cell_v_356_mV[0]) + "mV/" + String(bcast_cell_v_356_mV[1]) + "mV</h4>";
  content += "<h4>SOH (UDS 0xA029 / 0x306): " + String(soh_pptt / 100.0f, 2) + "%";
  if (uds_cap_nom_dAh > 0) {
    content += " | Capacity: " + String(uds_cap_rem_dAh / 10.0f, 1) + " / " + String(uds_cap_nom_dAh / 10.0f, 1) + " Ah";
  }
  content += "</h4>";
  content += "<h4>Last DTC Clear Reply: " + dtc_clear_log + "</h4>";
  content += "<h4>Last Reset Log: " + reset_log + "</h4>";
  content += "<h4>Use BMS Reset to run Extended Session (10 03) + Clear DTC (14 FF) + Soft Reset (11 03).</h4>";

  return content;
}