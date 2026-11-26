#include "FIAT-500E-BATTERY.h"
#include "../communication/can/comm_can.h"
#include "../datalayer/datalayer.h"
#include "../datalayer/datalayer_extended.h"
#include "../devboard/utils/events.h"

static inline uint16_t be16(const uint8_t* d, uint8_t i) {
  return static_cast<uint16_t>((static_cast<uint16_t>(d[i]) << 8) | d[i + 1]);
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

// Verified CAN E2E CRC-8 from Crc_CalculateCRC8 @ 0x80023C28:
// SAE J1850 CRC-8: Poly = 0x1D (MSB-first), Init = 0xFF, XorOut = 0xFF, no DataID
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

void Fiat500eBattery::pack_and_sign_1d8(uint8_t cmd_b1_lo2, bool flag1_b2, bool flag2_b3, uint8_t state_b2_hi3,
                                        uint8_t counter) {
  TX_1D8.data.u8[1] = static_cast<uint8_t>((cmd_b1_lo2 & 0x03) | (flag1_b2 ? 0x04 : 0x00) | (flag2_b3 ? 0x08 : 0x00));
  TX_1D8.data.u8[2] = static_cast<uint8_t>((state_b2_hi3 & 0x07) << 5);
  TX_1D8.data.u8[5] = static_cast<uint8_t>((TX_1D8.data.u8[5] & 0x0F) | ((counter & 0x0F) << 4));
  TX_1D8.data.u8[6] = crc8_sae_j1850(TX_1D8.data.u8, 6);
}

void Fiat500eBattery::apply_e2e_340(uint8_t counter) {
  TX_340.data.u8[6] = static_cast<uint8_t>((TX_340.data.u8[6] & 0x0F) | ((counter & 0x0F) << 4));
  TX_340.data.u8[7] = crc8_sae_j1850(TX_340.data.u8, 7);
}

void Fiat500eBattery::apply_e2e_3d2(uint8_t counter) {
  TX_3D2.data.u8[6] = static_cast<uint8_t>((TX_3D2.data.u8[6] & 0x0F) | ((counter & 0x0F) << 4));
  TX_3D2.data.u8[7] = crc8_sae_j1850(TX_3D2.data.u8, 7);
}

void Fiat500eBattery::apply_e2e_3fd(uint8_t counter) {
  TX_3FD.data.u8[6] = static_cast<uint8_t>((TX_3FD.data.u8[6] & 0xF0) | (counter & 0x0F));
  TX_3FD.data.u8[7] = crc8_sae_j1850(TX_3FD.data.u8, 7);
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

  datalayer.system.status.battery_allows_contactor_closing = true;

  // UDS: send requests to 0x7E7, accept replies from BPCM on 0x7EF (fiat_500e_dtc.json)
  setup_uds(UDS_REQ_ID, UDS_RSP_ID);
#if FIAT500E_POLL_CELL_DIDS
#if FIAT500E_PACK_VARIANT == 1
  static const uint16_t pid_scan_list[] = {0xA100, 0xA101, 0xA102, 0xA103, 0xA104,
                                           0xA105, 0xA106, 0xA107, 0xA108, 0xA029};
#else
  static const uint16_t pid_scan_list[] = {0xA100, 0xA101, 0xA102, 0xA103, 0xA104,
                                           0xA105, 0xA106, 0xA107, 0xA029};
#endif
  set_pid_scan_list(pid_scan_list, sizeof(pid_scan_list) / sizeof(pid_scan_list[0]));
#endif
}

uint16_t Fiat500eBattery::handle_pid(uint16_t pid, uint32_t value, const uint8_t* data, uint16_t length) {
  (void)value;
  // Verified 0x800ABB60: 24 bytes = 12x u16 BE in 1 mV/bit (0xFFFF = invalid)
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

  // Verified 0x800A5348: 7-byte DID; B0 (data[0]) is uint8 scaled 100/255 %/bit
  if (pid == 0xA029 && data != nullptr && length >= 1) {
    if (data[0] > 0) {
      soh_pptt = static_cast<uint16_t>((static_cast<uint32_t>(data[0]) * 10000UL) / 255UL);
      uds_soh_seen = true;
    }
    return 0;
  }

  return 0;
}

void Fiat500eBattery::handle_incoming_can_frame(CAN_frame rx_frame) {
  // Pause Car-TX for 50 ms whenever 0x7EF starts a multi-frame ISO-TP reply (Playbook 2.3 / ECMP-V2 pattern)
  if (rx_frame.ID == UDS_RSP_ID && rx_frame.DLC >= 2 && (rx_frame.data.u8[0] & 0xF0) == 0x10) {
    isotp_quiet_until_ms = millis() + 50;
  }

  // Let UdsCanBattery handle 0x7EF PID/DTC replies unless a manual BMS soft reset is active
  if (!user_request_bms_reset) {
    if (handle_incoming_uds_can_frame(rx_frame)) {
      return;
    }
  }

  switch (rx_frame.ID) {
    case ID_BPCM_HV_150:  // 0x8009F8A0: I = raw*0.1 - 512.1A, V = raw*0.1 + 180.0V (internal stack voltage)
      datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE;
      if (rx_frame.DLC == 8) {
        hv_mode_150 = rx_frame.data.u8[0] & 0x03;
        hv_current_150_raw = static_cast<uint16_t>(((rx_frame.data.u8[1] & 0x3F) << 8) | rx_frame.data.u8[2]);
        hv_voltage_150_raw = static_cast<uint16_t>(((rx_frame.data.u8[3] & 0x0F) << 8) | rx_frame.data.u8[4]);
        hv_state_150 = rx_frame.data.u8[5] & 0x1F;
        hv_150_seen = true;

        // Firmware 0x8009F4F0 contactor sequencer state in B5 bits [4:3]:
        //   1 (0x08) = Open / Idle
        //   3 (0x18) = Precharging
        //   2 (0x10) = Closed / Active
        uint8_t cont_seq = (hv_state_150 >> 3) & 0x03;
        contactors_closed = (cont_seq == 2);
      }
      return;

    case ID_BPCM_CELLV_220:  // 0x800A92B0: 3x 13-bit live cell voltages in mV (Min / Max / Avg)
      datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE;
      if (rx_frame.DLC == 8) {
        bcast_cell_v_220_mV[0] = static_cast<uint16_t>(((rx_frame.data.u8[0] & 0x1F) << 8) | rx_frame.data.u8[1]);
        bcast_cell_v_220_mV[1] = static_cast<uint16_t>(((rx_frame.data.u8[2] & 0x1F) << 8) | rx_frame.data.u8[3]);
        bcast_cell_v_220_mV[2] = static_cast<uint16_t>(((rx_frame.data.u8[4] & 0x1F) << 8) | rx_frame.data.u8[5]);
      }
      return;

    case ID_BPCM_CURRLIM_2C6:  // 0x80090FB8: 2x 12-bit current limits (0.1 A/bit)
      datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE;
      if (rx_frame.DLC == 8) {
        curr_lim_2c6_dA[0] = static_cast<uint16_t>(((rx_frame.data.u8[0] & 0x0F) << 8) | rx_frame.data.u8[1]);
        curr_lim_2c6_dA[1] = static_cast<uint16_t>(((rx_frame.data.u8[4] & 0x0F) << 8) | rx_frame.data.u8[5]);
      }
      return;

    case ID_BPCM_LIMITS_305:  // 0x800A40F0: 6x power limits * 500 W (0..125 kW)
      datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE;
      if (rx_frame.DLC == 8) {
        for (uint8_t i = 0; i < 6; i++) {
          limit_305_raw[i] = rx_frame.data.u8[1 + i];
        }
        limits_305_seen = true;
      }
      return;

    case ID_BPCM_SOC_306:  // 0x800AE638: B2/B3 = 0.2%/bit+50, B4/B5 = 100/255%/bit, B6..7 = 100/4095%/bit
      datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE;
      if (rx_frame.DLC == 8) {
        soh_306_b2_raw = rx_frame.data.u8[2];
        soc_coarse_raw = rx_frame.data.u8[4];
        soc_display_raw = rx_frame.data.u8[5];
        soc_fine_raw = static_cast<uint16_t>(((rx_frame.data.u8[6] & 0x0F) << 8) | rx_frame.data.u8[7]);
      }
      return;

    case ID_BPCM_TEMPS_307:  // 0x800A02C0: 5x temps = raw - 40 degC (0 = -40C sentinel, 0xFF = SNA)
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

    case ID_BPCM_PACKV_356:  // 0x800A4270: Max cutoff limits (CellV = raw+1500 mV, PackV = raw+175 V)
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
      if (user_request_bms_reset && rx_frame.DLC >= 3) {
        uint8_t sid = rx_frame.data.u8[1];
        if (sid == 0x7F && rx_frame.DLC >= 4 && rx_frame.data.u8[3] == 0x78) {
          return;  // ResponsePending: keep waiting
        }
        bool is_nrc = (sid == 0x7F);
        if (bms_reset_sm == 1 && (sid == 0x50 || is_nrc)) {
          log_reset_step(reset_log, "1003", rx_frame);
          bms_reset_sm = 2;
        } else if (bms_reset_sm == 3 && (sid == 0x51 || is_nrc)) {
          log_reset_step(reset_log, "1103", rx_frame);
          user_request_bms_reset = false;
          bms_reset_sm = 0;
          bms_reset_ticks = 0;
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
  // Playbook 2.2: Wait-for-RX guard (1 gentle wake frame / 100ms when pack is silent) + 600ms passive boot listen
  if (datalayer_battery->status.CAN_battery_still_alive == 0) {
    first_rx_ms = 0;
    cmd_state = CMD_IDLE;
    state_entered_ms = 0;
    closed_confirmed_ms = 0;
    if (currentMillis - previousMillis100 >= INTERVAL_100_MS) {
      previousMillis100 = currentMillis;
      counter_1d8 = (counter_1d8 + 1) & 0x0F;
      pack_and_sign_1d8(0, false, false, 0, counter_1d8);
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

  // --- Contactor Command State Machine (ECMP-V2 pattern, Playbook 3.3 / 3.4) ---
  bool want_open = (datalayer.system.status.system_status == FAULT) || user_request_bms_reset;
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

  // Run UdsCanBattery DTC & optional PID polling when no manual BMS soft reset is active
  if (!user_request_bms_reset) {
    transmit_uds_can(currentMillis);
  }

  // --- 250 ms BMS Soft Reset State Machine (10 03 -> 11 03 only; Clear DTCs is handled separately by UdsCanBattery) ---
  if (user_request_bms_reset && (currentMillis - previousMillis250 >= INTERVAL_250_MS)) {
    previousMillis250 = currentMillis;
    if (bms_reset_sm == 0) {
      if (bms_reset_ticks == 0) {
        reset_log = "BMSRST: ";
      }
      if (bms_reset_ticks >= 4) {  // ~1s clean CMD_IDLE before starting UDS reset
        transmit_can_frame(&UDS_DIAG_EXT);
        bms_reset_sm = 1;
      }
    } else if (bms_reset_sm == 2) {
      transmit_can_frame(&UDS_ECU_RESET_SOFT);
      bms_reset_sm = 3;
    } else if (bms_reset_sm == 3) {
      reset_log += "1103:SENT ";
      user_request_bms_reset = false;
      bms_reset_sm = 0;
      bms_reset_ticks = 0;
      cmd_state = CMD_IDLE;
      state_entered_ms = 0;
      closed_confirmed_ms = 0;
    }

    if (user_request_bms_reset && ++bms_reset_ticks > 40) {
      reset_log += "TIMEOUT";
      user_request_bms_reset = false;
      bms_reset_sm = 0;
      bms_reset_ticks = 0;
      cmd_state = CMD_IDLE;
      state_entered_ms = 0;
    }
  }

#if FIAT500E_SIMULATE_VEHICLE
  if (currentMillis < isotp_quiet_until_ms) {
    return;
  }

  // Playbook 2.1: 5 ms Micro-Slice Scheduler (max 3 Car-TX frames per 5 ms tick!)
  if (currentMillis - previousMillis5 >= 5) {
    previousMillis5 = currentMillis;
    slice_5ms = static_cast<uint8_t>((slice_5ms + 1) % 200);

    // 10 ms: 0x1D8 (SAE J1850 E2E Contactor Enable) + 0x1D7
    if ((slice_5ms % 2) == 0) {
      counter_1d8 = (counter_1d8 + 1) & 0x0F;
      // Firmware 0x80089310 expects bits[3:0] = 0x03 (cmd=3, flags=0) to request close
      bool req_close = (cmd_state == CMD_PRECHARGE_REQ || cmd_state == CMD_CLOSED_HOLD);
      uint8_t cmd_val = req_close ? 3 : 0;  // B1[1:0]
      uint8_t veh_st = (cmd_state == CMD_CLOSED_HOLD) ? 2 : (cmd_state == CMD_PRECHARGE_REQ) ? 1 : 0;
      pack_and_sign_1d8(cmd_val, false, false, veh_st, counter_1d8);
      transmit_can_frame(&TX_1D8);
      transmit_can_frame(&TX_1D7);
    }

    // 20 ms: 0x15A + 0x0B4 + 0x108
    if ((slice_5ms % 4) == 1) {
      transmit_can_frame(&TX_15A);
      transmit_can_frame(&TX_0B4);
      transmit_can_frame(&TX_108);
    }

    // 100 ms staggered slots
    switch (slice_5ms % 20) {
      case 3:
        counter_340 = (counter_340 + 1) & 0x0F;
        apply_e2e_340(counter_340);
        transmit_can_frame(&TX_340);
        transmit_can_frame(&TX_212);
        break;
      case 7:
        counter_3fd = (counter_3fd + 1) & 0x0F;
        apply_e2e_3fd(counter_3fd);
        transmit_can_frame(&TX_3FD);
        transmit_can_frame(&TX_38C);
        break;
      case 11:
        counter_3d2 = (counter_3d2 + 1) & 0x0F;
        apply_e2e_3d2(counter_3d2);
        transmit_can_frame(&TX_3D2);
        transmit_can_frame(&TX_39E);
        transmit_can_frame(&TX_3D1);
        break;
      case 15:
        transmit_can_frame(&TX_3E0);
        transmit_can_frame(&TX_3EE);
        transmit_can_frame(&TX_5A8);
        break;
      default:
        break;
    }
  }
#endif
}

void Fiat500eBattery::update_values() {
  // 1. SOC (0..10000): verified 0x306 full scale = 4095 (0x800AE638)
  if (soc_fine_raw > 0 && soc_fine_raw <= SOC_FINE_FULL_SCALE) {
    datalayer_battery->status.real_soc =
        static_cast<uint16_t>((static_cast<uint32_t>(soc_fine_raw) * 10000UL) / SOC_FINE_FULL_SCALE);
  } else if (soc_coarse_raw > 0) {
    datalayer_battery->status.real_soc =
        static_cast<uint16_t>((static_cast<uint32_t>(soc_coarse_raw) * 10000UL) / 255UL);
  }

  // 2. SOH & Energy capacity (prefer UDS 0xA029, fallback to 0x306 B2 = 0.2%/bit + 50%)
  if (!uds_soh_seen && soh_306_b2_raw > 0 && soh_306_b2_raw <= 250) {
    soh_pptt = static_cast<uint16_t>(5000 + static_cast<uint16_t>(soh_306_b2_raw) * 20);
  }
  datalayer_battery->status.soh_pptt = soh_pptt;
  datalayer_battery->status.remaining_capacity_Wh = static_cast<uint32_t>(
      (static_cast<double>(datalayer_battery->status.real_soc) / 10000.0) *
      static_cast<double>(datalayer_battery->info.total_capacity_Wh));

  // 3. Per-cell voltages (UDS primary, broadcast 0x220 live min/max fallback)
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
    // Mirror the 3 broadcast cell readings into slots 0..2 when UDS cell polling is disabled
    datalayer_battery->status.cell_voltages_mV[0] = bcast_cell_v_220_mV[0];
    datalayer_battery->status.cell_voltages_mV[1] = bcast_cell_v_220_mV[1];
    if (bcast_cell_v_220_mV[2] >= 2500 && bcast_cell_v_220_mV[2] <= 4500) {
      datalayer_battery->status.cell_voltages_mV[2] = bcast_cell_v_220_mV[2];
    }
  } else {
    datalayer_battery->status.cell_min_voltage_mV = 3700;
    datalayer_battery->status.cell_max_voltage_mV = 3700;
  }

  // 4. Pack Voltage (0.1 V): 0x150 measures internal battery stack voltage directly (raw*0.1 + 180.0V)
  if (hv_150_seen && hv_voltage_150_raw > 200 && hv_voltage_150_raw <= 3310) {
    datalayer_battery->status.voltage_dV = static_cast<uint16_t>(hv_voltage_150_raw + HV_VOLT_150_OFFSET_DV);
  } else if (valid_cells > 0 && sum_cells_mV > 0) {
    uint32_t est_pack_mV = (sum_cells_mV / valid_cells) * static_cast<uint32_t>(NUMBER_OF_CELLS);
    datalayer_battery->status.voltage_dV = static_cast<uint16_t>(est_pack_mV / 100);
  } else if (bcast_cell_v_220_mV[0] >= 2500 && bcast_cell_v_220_mV[0] <= 4500) {
    uint32_t est_pack_mV = static_cast<uint32_t>(bcast_cell_v_220_mV[0]) * static_cast<uint32_t>(NUMBER_OF_CELLS);
    datalayer_battery->status.voltage_dV = static_cast<uint16_t>(est_pack_mV / 100);
  } else if (datalayer_battery->status.voltage_dV == 0) {
    datalayer_battery->status.voltage_dV = 3700;
  }

  // 5. Pack Current (0.1 A): verified 0x150 = raw*0.1 - 512.1 A (valid 1..10241; 0x3FFF = SNA)
  if (hv_150_seen && hv_current_150_raw >= 1 && hv_current_150_raw <= 10241) {
    int32_t curr_dA = static_cast<int32_t>(hv_current_150_raw) - HV_CURR_150_OFFSET_DA;
    datalayer_battery->status.current_dA = static_cast<int16_t>(curr_dA);
  } else {
    datalayer_battery->status.current_dA = 0;
  }
  datalayer_battery->status.active_power_W =
      (static_cast<int32_t>(datalayer_battery->status.voltage_dV) *
       static_cast<int32_t>(datalayer_battery->status.current_dA)) /
      100;

  // 6. Power Limits (W): prefer 0x305 (500 W/bit); fallback to 0x2C6 current limits * pack voltage
  uint32_t p_discharge = 0;
  uint32_t p_charge = 0;
  if (limits_305_seen) {
    p_discharge = (limit_305_raw[0] <= 250) ? static_cast<uint32_t>(limit_305_raw[0]) * 500UL : 0;
    p_charge = (limit_305_raw[1] <= 250) ? static_cast<uint32_t>(limit_305_raw[1]) * 500UL : 0;
  }
  if (p_discharge == 0 && curr_lim_2c6_dA[0] > 0 && curr_lim_2c6_dA[0] < 2047) {
    p_discharge =
        (static_cast<uint32_t>(curr_lim_2c6_dA[0]) * static_cast<uint32_t>(datalayer_battery->status.voltage_dV)) /
        100UL;
  }
  if (p_charge == 0 && curr_lim_2c6_dA[1] > 0 && curr_lim_2c6_dA[1] < 2560) {
    p_charge =
        (static_cast<uint32_t>(curr_lim_2c6_dA[1]) * static_cast<uint32_t>(datalayer_battery->status.voltage_dV)) /
        100UL;
  }
  datalayer_battery->status.max_discharge_power_W = p_discharge;
  datalayer_battery->status.max_charge_power_W = p_charge;

  // 7. Temperatures (0.1 degC): verified 0x307 = raw - 40 degC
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
}

String Fiat500eBattery::get_uds_info_html() {
  String content;
  content.reserve(2600);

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
  content += "</h4>";

  uint8_t cont_seq = (hv_state_150 >> 3) & 0x03;
  content += "<h4>BPCM Physical Contactor State (0x150): ";
  if (cont_seq == 1) {
    content += "OPEN / IDLE (0x08)";
  } else if (cont_seq == 3) {
    content += "PRECHARGING (0x18)";
  } else if (cont_seq == 2) {
    content += "CLOSED / ACTIVE (0x10)";
  } else {
    content += "Raw=0x" + String(hv_state_150, HEX);
  }
  content += " | Closed: " + String(contactors_closed ? "YES" : "NO") + "</h4>";

  float v150 = (hv_voltage_150_raw <= 3310) ? (hv_voltage_150_raw + 1800) / 10.0f : -1.0f;
  float i150 = (hv_current_150_raw >= 1 && hv_current_150_raw <= 10241)
                   ? (static_cast<int32_t>(hv_current_150_raw) - 5121) / 10.0f
                   : 0.0f;
  content += "<h4>0x150 HV Stack: " + String(v150, 1) + " V | " + String(i150, 1) + " A (Mode=" + String(hv_mode_150) +
             ", State=0x" + String(hv_state_150, HEX) + ")</h4>";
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
  content += "<h4>SOH (UDS 0xA029 / 0x306): " + String(soh_pptt / 100.0f, 2) + "%</h4>";
  content += "<h4>Last Reset Log: " + reset_log + "</h4>";
  content += "<h4>Press Open Contactors before running BMS Reset.</h4>";

  return content;
}