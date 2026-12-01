#include "ECMP-BATTERY.h"
#include <Arduino.h>
#include "../communication/can/comm_can.h"
#include "../datalayer/datalayer.h"
#include "../datalayer/datalayer_extended.h"
#include "../devboard/utils/events.h"

// ============================================================================
// MINIMAL CAR-TX SWITCHES
// With all 4 commented out, ONLY 6 core frames are transmitted (~57 fps, zero 10ms frames!):
//   0x27A (50ms), 0x342 (40ms), 0x448 (100ms), 0x382 (100ms), 0x552 (1000ms), 0x786 (1000ms)
// Uncomment one group at a time ONLY if contactors refuse to close or drop to Level 3!
// ============================================================================
//#define TX_ADD_VCU_EXTRA     // +8 VCU frames (398, 3E2, 402, 422, 458, 482, 4D1, 4F1)
//#define TX_ADD_OBC           // +4 OBC frames (441, 531, 541, 551)
//#define TX_ADD_MCU_CMM       // +3 MCU/CMM frames (1F8, 186, 526)
//#define TX_ADD_LEGACY_EXTRA  // +15 extra 600e frames (17B, 12D, 2E2, 428, 0A6, 281, 31D, 31E, 501, 586, 0AE, 591, 5A6, 5C6, 55F)

// Universal Stellantis eCMP v2 / STLA 4-bit PSA nibble-sum checksum
static void apply_psa_checksum(CAN_frame& frame, uint8_t byte_idx, uint8_t counter, bool cnt_in_high_nibble) {
  uint8_t cnt = counter & 0x0F;
  int sum = ((frame.ID >> 8) & 0xF) + ((frame.ID >> 4) & 0xF) + (frame.ID & 0xF) + cnt;
  for (uint8_t i = 0; i < frame.DLC; i++) {
    if (i == byte_idx) {
      continue;
    }
    sum += (frame.data.u8[i] >> 4) + (frame.data.u8[i] & 0xF);
  }
  uint8_t chk = static_cast<uint8_t>((0xF - (sum & 0xF)) & 0xF);
  frame.data.u8[byte_idx] = cnt_in_high_nibble ? static_cast<uint8_t>((cnt << 4) | chk)
                                               : static_cast<uint8_t>((chk << 4) | cnt);
}

void EcmpBattery::set_variant(uint8_t cells, uint8_t temp_sensors) {
  if (cells >= 80 && cells <= MAX_CELLS && cells <= MAX_AMOUNT_CELLS) {
    number_of_cells = cells;
    datalayer_battery->info.number_of_cells = cells;
    datalayer_battery->info.max_design_voltage_dV = (static_cast<uint32_t>(cells) * MAX_CELL_VOLTAGE_MV) / 100;
    datalayer_battery->info.min_design_voltage_dV = (static_cast<uint32_t>(cells) * MIN_CELL_VOLTAGE_MV) / 100;
    for (uint8_t i = cells; i < MAX_CELLS; i++) {
      cellvoltages[i] = 0;
    }
  }
  if (temp_sensors > 0 && temp_sensors <= 56) {
    number_of_temp_sensors = temp_sensors;
    for (uint8_t i = temp_sensors; i < 56; i++) {
      celltemp_valid[i] = false;
    }
  }
}

void EcmpBattery::log_uds_step(const char* label, uint8_t sid, const uint8_t* data, uint16_t len) {
  char buf[32];
  if (sid == 0x7F && len >= 3) {
    snprintf(buf, sizeof(buf), "%s:NRC(%02X) ", label, data[2]);
  } else if (sid == 0x71 && len >= 5 && data[1] == 0x03) {
    snprintf(buf, sizeof(buf), "%s:OK(%02X) ", label, data[4]);
  } else {
    snprintf(buf, sizeof(buf), "%s:%02X ", label, sid);
  }
  reset_log += buf;
}

void EcmpBattery::queue_uds_reset(PendingReset type) {
  if (uds_reset_active) {
    return;
  }
  pending_reset = type;
  uds_reset_active = true;
  reset_wait_start_ms = millis();
  routine_poll_count = 0;
  switch (type) {
    case RESET_CONTACTOR: reset_log = "CONT: "; break;
    case RESET_CRASH: reset_log = "CRASH: "; break;
    case RESET_ISOLATION: reset_log = "ISO: "; break;
    case RESET_BMS: reset_log = "BMSRST: "; break;
    default: reset_log = ""; break;
  }
}

void EcmpBattery::finish_uds_reset(bool clear_jdd_list) {
  if (clear_jdd_list) {
    jdd_dtc_count = 0;
  }
  uds_reset_active = false;
  pending_reset = RESET_NONE;
  routine_poll_count = 0;
  cmd_state = CMD_IDLE;
  state_entered_ms = 0;
  closed_confirmed_ms = 0;
}

void EcmpBattery::update_values() {
  if (HV_BATT_SOC <= 1000) {
    datalayer_battery->status.real_soc = HV_BATT_SOC * 10;
  }

  // Real SOH: prefer verified UDS 0xDF49 (0.1%), fallback to broadcast 0x5B5 second 12 bits (* 0.03%)
  if (pid_soh_pack > 0 && pid_soh_pack <= 1000) {
    datalayer_battery->status.soh_pptt = pid_soh_pack * 10;
  } else if (soh_5b5_pptt > 0 && soh_5b5_pptt <= 10000) {
    datalayer_battery->status.soh_pptt = soh_5b5_pptt;
  }

  if (HV_BATT_SOE_MAX > 100 && HV_BATT_SOE_MAX <= 2000) {
    datalayer_battery->info.total_capacity_Wh = static_cast<uint32_t>(HV_BATT_SOE_MAX) * 100;
  }
  if (HV_BATT_SOE_HD > 0 && HV_BATT_SOE_HD < 0x3FF0) {
    datalayer_battery->status.remaining_capacity_Wh = static_cast<uint32_t>(HV_BATT_SOE_HD) * 10;
  } else {
    datalayer_battery->status.remaining_capacity_Wh = static_cast<uint32_t>(
        (static_cast<double>(datalayer_battery->status.real_soc) / 10000.0) *
        datalayer_battery->info.total_capacity_Wh);
  }

  uint8_t num_cells = number_of_cells;
  if (num_cells > MAX_CELLS) {
    num_cells = MAX_CELLS;
  }
  for (uint8_t i = num_cells; i < MAX_AMOUNT_CELLS; i++) {
    datalayer_battery->status.cell_voltages_mV[i] = 0;
  }

  uint32_t sum_cells_mV = 0;
  uint8_t valid_cell_count = 0;
  uint16_t min_cell_mv = 0xFFFF;
  uint16_t max_cell_mv = 0;

  for (uint8_t i = 0; i < num_cells; i++) {
    uint16_t mv = cellvoltages[i];
    if (mv > 3000 && mv <= 4500) {
      datalayer_battery->status.cell_voltages_mV[i] = mv;
      sum_cells_mV += mv;
      valid_cell_count++;
      if (mv < min_cell_mv) min_cell_mv = mv;
      if (mv > max_cell_mv) max_cell_mv = mv;
    } else {
      datalayer_battery->status.cell_voltages_mV[i] = 0;
    }
  }

  if (CELL_MIN_MV_5A3 > 3000 && CELL_MAX_MV_5A3 >= CELL_MIN_MV_5A3 && CELL_MAX_MV_5A3 <= 4500) {
    datalayer_battery->status.cell_min_voltage_mV = CELL_MIN_MV_5A3;
    datalayer_battery->status.cell_max_voltage_mV = CELL_MAX_MV_5A3;
  } else if (valid_cell_count > 0 && min_cell_mv != 0xFFFF) {
    datalayer_battery->status.cell_min_voltage_mV = min_cell_mv;
    datalayer_battery->status.cell_max_voltage_mV = max_cell_mv;
  } else {
    datalayer_battery->status.cell_min_voltage_mV = 3700;
    datalayer_battery->status.cell_max_voltage_mV = 3700;
  }

  if (CONTACTORS_STATE == 2 && HV_BATT_REAL_VOLT_HD > 2800) {
    datalayer_battery->status.voltage_dV = HV_BATT_REAL_VOLT_HD;
  } else if (num_cells > 0 && valid_cell_count > 0 && sum_cells_mV > 0) {
    uint32_t est_pack_mV = (sum_cells_mV / valid_cell_count) * num_cells;
    datalayer_battery->status.voltage_dV = static_cast<uint16_t>(est_pack_mV / 100);
  } else if (num_cells > 0 && CELL_MIN_MV_5A3 > 3000 && CELL_MAX_MV_5A3 > 3000) {
    uint32_t avg_mv = (static_cast<uint32_t>(CELL_MIN_MV_5A3) + CELL_MAX_MV_5A3) / 2;
    datalayer_battery->status.voltage_dV = static_cast<uint16_t>((avg_mv * num_cells) / 100);
  } else if (datalayer_battery->status.voltage_dV == 0) {
    datalayer_battery->status.voltage_dV = 3700;
  }

  datalayer_battery->status.current_dA = -HV_BATT_REAL_CURR_HD;
  datalayer_battery->status.active_power_W =
      (static_cast<int32_t>(datalayer_battery->status.voltage_dV) *
       static_cast<int32_t>(datalayer_battery->status.current_dA)) / 100;

  // Keep power limits 0 W until pack variant (96S vs 102S) is identified by 0x583
  if (number_of_cells == 0) {
    datalayer_battery->status.max_charge_power_W = 0;
    datalayer_battery->status.max_discharge_power_W = 0;
  } else {
    uint32_t max_chg_W = 0;
    if (HV_BATT_STABLE_CH_POWER_HD < 10000) {
      max_chg_W = static_cast<uint32_t>(10000 - HV_BATT_STABLE_CH_POWER_HD) * 100;
    } else if (HV_BATT_NOM_CH_POWER_HD < 10000) {
      max_chg_W = static_cast<uint32_t>(10000 - HV_BATT_NOM_CH_POWER_HD) * 100;
    }
    uint32_t max_disch_W = static_cast<uint32_t>(HV_BATT_NOMINAL_DISCH_POWER_HD) * 100;
    if (max_disch_W == 0) {
      max_disch_W = static_cast<uint32_t>(HV_BATT_PEAK_DISCH_POWER_HD) * 100;
    }
    datalayer_battery->status.max_charge_power_W = max_chg_W;
    datalayer_battery->status.max_discharge_power_W = max_disch_W;
  }

  uint8_t num_temps = number_of_temp_sensors;
  if (num_temps == 0 || num_temps > 56) {
    num_temps = 56;
  }
  int8_t min_t = 127;
  int8_t max_t = -40;
  bool found_temp = false;
  for (uint8_t i = 0; i < num_temps; i++) {
    if (celltemp_valid[i]) {
      if (celltemps[i] == 25 && TEMPERATURE_MINIMUM_C < 18) {
        continue;
      }
      found_temp = true;
      if (celltemps[i] < min_t) min_t = celltemps[i];
      if (celltemps[i] > max_t) max_t = celltemps[i];
    }
  }
  if (found_temp) {
    datalayer_battery->status.temperature_min_dC = static_cast<int16_t>(min_t) * 10;
    datalayer_battery->status.temperature_max_dC = static_cast<int16_t>(max_t) * 10;
  } else {
    datalayer_battery->status.temperature_min_dC = static_cast<int16_t>(TEMPERATURE_MINIMUM_C) * 10;
    datalayer_battery->status.temperature_max_dC = static_cast<int16_t>(TEMPERATURE_MINIMUM_C) * 10;
  }

  if (HV_BATT_FC_INSU_MINUS_RES > 0 || HV_BATT_FC_INSU_PLUS_RES > 0) {
    uint16_t insu = HV_BATT_FC_INSU_MINUS_RES;
    if (HV_BATT_FC_INSU_PLUS_RES > 0 && (insu == 0 || HV_BATT_FC_INSU_PLUS_RES < insu)) {
      insu = HV_BATT_FC_INSU_PLUS_RES;
    }
    datalayer_battery->status.insulation_resistance_kOhm = insu;
    datalayer_battery->status.insulation_resistance_available = true;
  }

  if (CONTACTOR_OPENING_REASON == 5 || CONTACTOR_OPENING_REASON == 6) {
    set_event(EVENT_HVIL_FAILURE, CONTACTOR_OPENING_REASON, battery_index);
  } else {
    clear_event(EVENT_HVIL_FAILURE, battery_index);
  }

  if (pid_12v < 11000) {
    set_event(EVENT_12V_LOW, 11, battery_index);
  } else {
    clear_event(EVENT_12V_LOW, battery_index);
  }
}

template <typename T>
inline String& operator<<(String& str, const T& value) {
  str += value;
  return str;
}

String EcmpBattery::get_uds_info_html() {
  String content;
  content.reserve(4000);

#define H4_COND(label, val, na_val, unit) \
  content << "<h4>" << label << ": " << (val == na_val ? "N/A" : String(val)) << unit << "</h4>"
#define H4_BOOL(label, flag) content << "<h4>" << label << ": " << (flag ? "Yes" : "No") << "</h4>"

  content << "<h3>Stellantis eCMP v2 / STLA (TBMU) Status</h3>";

  content << "<h4>TX Profile: Core6";
#ifdef TX_ADD_VCU_EXTRA
  content << " +VCU";
#endif
#ifdef TX_ADD_OBC
  content << " +OBC";
#endif
#ifdef TX_ADD_MCU_CMM
  content << " +MCU";
#endif
#ifdef TX_ADD_LEGACY_EXTRA
  content << " +LEGACY";
#endif
  content << "</h4>";

  content << "<h4>Emulator Contactor Cmd State: ";
  switch (cmd_state) {
    case CMD_IDLE: content << "IDLE (Open)"; break;
    case CMD_WAKE_EDGE: content << "WAKE EDGE (0x342/0x27A)"; break;
    case CMD_PRECHARGE_REQ: content << "PRECHARGE REQ (0x448=0x60)"; break;
    case CMD_CLOSED_HOLD: content << "CLOSED HOLD (0x448=0x20)"; break;
  }
  content << "</h4>";

  content << "<h4>BMS Contactor State (0x4F4): ";
  switch (CONTACTORS_STATE) {
    case 0: content << "Open"; break;
    case 1: content << "Precharge"; break;
    case 2: content << "Closed"; break;
    default: content << "Unknown (" << String(CONTACTORS_STATE) << ")";
  }
  content << "</h4>";

  content << "<h4>TBMU Fault Type (0x373): ";
  switch (TBMU_FAULT_TYPE) {
    case 0: content << "No fault"; break;
    case 1: content << "Level 1: Warning Lamp"; break;
    case 2: content << "Level 2: Stop Lamp"; break;
    case 3: content << "Level 3: Stop Lamp + Contactor Opening"; break;
    case 4: content << "Level 4: Stop Lamp + Active Discharge"; break;
    case 5: content << "Level 5: Powertrain Inhibition"; break;
    default: content << "Code " << String(TBMU_FAULT_TYPE);
  }
  content << "</h4>";

  content << "<h4>Live BMS Faults (0x774) [" << String(jdd_dtc_count) << "]: ";
  if (jdd_dtc_count > 0) {
    const char prefixes[4] = {'P', 'C', 'B', 'U'};
    char dtc_buf[16];
    for (uint8_t i = 0; i < jdd_dtc_count; i++) {
      uint8_t b0 = (jdd_dtcs[i] >> 16) & 0xFF;
      uint8_t b1 = (jdd_dtcs[i] >> 8) & 0xFF;
      uint8_t ftb = jdd_dtcs[i] & 0xFF;
      snprintf(dtc_buf, sizeof(dtc_buf), "%c%X%X%02X-%02X",
               prefixes[(b0 >> 6) & 0x03], (b0 >> 4) & 0x03, b0 & 0x0F, b1, ftb);
      if (i > 0) content << ", ";
      content << dtc_buf;
    }
  } else {
    content << "None";
  }
  content << "</h4>";

  content << "<h4>Last Reset Log: " << reset_log << "</h4>";

  content << "<h4>Contactor Opening Reason (0x583): ";
  switch (CONTACTOR_OPENING_REASON) {
    case 0: content << "No error"; break;
    case 1: content << "Crash!"; break;
    case 2: content << "12V undervoltage"; break;
    case 3: content << "12V overvoltage"; break;
    case 4: content << "Battery temperature"; break;
    case 5: content << "Interlock line open"; break;
    case 6: content << "e-Service plug disconnected"; break;
    default: content << "Unknown (" << String(CONTACTOR_OPENING_REASON) << ")";
  }
  content << "</h4>";

  H4_BOOL("Crash Memorized (0x4F4)", HV_BATT_CRASH_MEMORIZED);
  content << "<h4>Real SOH — 0x5B5: " << String(soh_5b5_pptt / 100.0f, 2)
          << "% | UDS Pack (0xDF49): " << (pid_soh_pack ? String(pid_soh_pack / 10.0f, 1) + "%" : "N/A")
          << " | Min Cell (0xDF44): " << (pid_soh_min_cell ? String(pid_soh_min_cell / 10.0f, 1) + "%" : "N/A")
          << "</h4>";
  content << "<h4>HV Link Voltage (0x373 / 0x353): " << String(HV_BATT_REAL_VOLT_HD / 10.0f, 1)
          << " V / " << String(HV_BATT_COP_VOLTAGE / 10.0f, 1) << " V</h4>";
  content << "<h4>BMS Current (0x373): " << String(HV_BATT_REAL_CURR_HD / 10.0f, 1) << " A</h4>";
  content << "<h4>Pack Variant (0x583): "
          << (number_of_cells ? String(number_of_cells) + "S / " + String(number_of_temp_sensors) + " temps"
                              : String("Not identified yet (0 W allowed)"))
          << "</h4>";
  content << "<h4>Max/Min Cell (0x5A3): #" << String(CELL_MAX_IDX_5A3) << " " << String(CELL_MAX_MV_5A3)
          << " mV / #" << String(CELL_MIN_IDX_5A3) << " " << String(CELL_MIN_MV_5A3) << " mV</h4>";
  content << "<h4>SOE (0x3B4): " << String(HV_BATT_SOE_HD * 10) << " / " << String(HV_BATT_SOE_MAX * 100) << " Wh</h4>";
  content << "<h4>Insulation (0x574): - " << String(HV_BATT_FC_INSU_MINUS_RES)
          << " / + " << String(HV_BATT_FC_INSU_PLUS_RES) << "</h4>";

  H4_COND("UDS 12V Supply", pid_12v, 255, " mV");
  H4_COND("UDS Contactor Status", pid_contactor_status, 255, "");
  H4_COND("UDS Reason Open", pid_reason_open, 255, "");
  H4_COND("UDS Weld Check", pid_welding_detection, 255, "");
  H4_COND("UDS Wire Crash", pid_wire_crash, 255, "");
  H4_COND("UDS HVIL State", pid_hvil_state, 255, "");
  H4_COND("UDS BMS State", pid_bms_state, 255, "");

  H4_BOOL("Alert Battery", ALERT_BATT);
  H4_BOOL("Alert Low SOC", ALERT_LOW_SOC);
  H4_BOOL("Alert High SOC", ALERT_HIGH_SOC);
  H4_BOOL("Alert Overcharge", ALERT_OVERCHARGE);
  H4_BOOL("Alert Temp Diff", ALERT_TEMP_DIFF);
  H4_BOOL("Alert High Temp", ALERT_HIGH_TEMP);
  H4_BOOL("Alert Overvoltage", ALERT_OVERVOLTAGE);
  H4_BOOL("Alert Cell Overvoltage", ALERT_CELL_OVERVOLTAGE);
  H4_BOOL("Alert Cell Undervoltage", ALERT_CELL_UNDERVOLTAGE);
  H4_BOOL("Alert Cell Poor Consistency", ALERT_CELL_POOR_CONSIST);

  content << "<h4>Press Open Contactors before running diagnostic reset commands below:</h4>";

#undef H4_COND
#undef H4_BOOL
  return content;
}

void EcmpBattery::handle_incoming_can_frame(CAN_frame rx_frame) {
  // Pause Car-TX for 50ms whenever 0x694 starts a multi-frame ISO-TP reply (e.g., Read DTC 59 02)
  if (rx_frame.ID == 0x694 && rx_frame.DLC >= 2 && (rx_frame.data.u8[0] & 0xF0) == 0x10) {
    isotp_quiet_until_ms = millis() + 50;
  }

  // All 0x694 UDS traffic is handled cleanly by UdsCanBattery (PIDs, Read/Erase DTC, and reset sequences)
  if (rx_frame.ID == 0x694) {
    handle_incoming_uds_can_frame(rx_frame);
    return;
  }

  switch (rx_frame.ID) {
    case 0x334: {
      if (rx_frame.DLC == 8 && HV_BATT_SOC <= 1000 && number_of_cells > 0) {
        uint8_t mux = rx_frame.data.u8[0] >> 3;
        uint64_t val56 = (static_cast<uint64_t>(rx_frame.data.u8[1]) << 48) |
                         (static_cast<uint64_t>(rx_frame.data.u8[2]) << 40) |
                         (static_cast<uint64_t>(rx_frame.data.u8[3]) << 32) |
                         (static_cast<uint64_t>(rx_frame.data.u8[4]) << 24) |
                         (static_cast<uint64_t>(rx_frame.data.u8[5]) << 16) |
                         (static_cast<uint64_t>(rx_frame.data.u8[6]) << 8) |
                         (static_cast<uint64_t>(rx_frame.data.u8[7]));
        for (uint8_t k = 0; k < 4; k++) {
          uint16_t idx = mux * 4 + k;
          if (idx < number_of_cells && idx < MAX_CELLS) {
            uint16_t mv = static_cast<uint16_t>((val56 >> (42 - 14 * k)) & 0x3FFF);
            if (mv > 3000 && mv <= 4500) {
              cellvoltages[idx] = mv;
            }
          }
        }
      }
      break;
    }

    case 0x3F4: {
      if (rx_frame.DLC == 8 && HV_BATT_SOC <= 1000 && number_of_temp_sensors > 0) {
        uint8_t mux = (rx_frame.data.u8[0] & 0xE0) >> 5;
        for (uint8_t k = 0; k < 7; k++) {
          uint8_t idx = mux * 7 + k;
          uint8_t raw = rx_frame.data.u8[1 + k];
          if (idx < number_of_temp_sensors && idx < 56 && raw < 0xFA && raw != 0x28) {
            if (raw == 0x41 && TEMPERATURE_MINIMUM_C < 18) {
              continue;
            }
            celltemps[idx] = static_cast<int8_t>(static_cast<int16_t>(raw) - 40);
            celltemp_valid[idx] = true;
          }
        }
      }
      break;
    }

    case 0x353:
      if (rx_frame.DLC >= 5) {
        HV_BATT_COP_VOLTAGE = (rx_frame.data.u8[1] << 5) | (rx_frame.data.u8[2] >> 3);
        HV_BATT_COP_CURRENT =
            static_cast<int16_t>((rx_frame.data.u8[3] << 8) | rx_frame.data.u8[4]) >> 3;
      }
      break;

    case 0x373:  // Critical live voltage, current & fault severity frame
      datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE;
      if (rx_frame.DLC == 8) {
        HV_BATT_REAL_CURR_HD = static_cast<int16_t>((rx_frame.data.u8[1] << 8) | rx_frame.data.u8[2]);
        HV_BATT_REAL_VOLT_HD = ((rx_frame.data.u8[3] & 0x3F) << 8) | rx_frame.data.u8[4];
        TBMU_FAULT_TYPE = (rx_frame.data.u8[7] & 0xE0) >> 5;
      }
      break;

    case 0x4F4:  // Critical live SOC & contactor state frame
      datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE;
      if (rx_frame.DLC == 8) {
        HV_BATT_SOC = (rx_frame.data.u8[1] << 2) | (rx_frame.data.u8[2] >> 6);
        CONTACTORS_STATE = (rx_frame.data.u8[2] & 0x30) >> 4;
        HV_BATT_CRASH_MEMORIZED = ((rx_frame.data.u8[2] & 0x08) >> 3) != 0;
      }
      break;

    case 0x3B4:
      if (rx_frame.DLC == 8) {
        uint16_t soe_hd = ((rx_frame.data.u8[4] & 0x03) << 12) | (rx_frame.data.u8[5] << 4) |
                          ((rx_frame.data.u8[6] & 0xF0) >> 4);
        uint16_t soe_max = ((rx_frame.data.u8[6] & 0x07) << 8) | rx_frame.data.u8[7];
        if (soe_hd > 0 && soe_hd < 0x3FF0) {
          HV_BATT_SOE_HD = soe_hd;
        }
        if (soe_max > 100 && soe_max <= 2000) {
          HV_BATT_SOE_MAX = soe_max;
        }
      }
      break;

    case 0x414:
      if (rx_frame.DLC >= 3) {
        HV_BATT_REAL_POWER_HD =
            static_cast<int16_t>((rx_frame.data.u8[1] << 8) | rx_frame.data.u8[2]) >> 1;
      }
      break;

    case 0x554:
      if (rx_frame.DLC == 8) {
        HV_BATT_PEAK_DISCH_POWER_HD = (rx_frame.data.u8[1] << 6) | (rx_frame.data.u8[2] >> 2);
        HV_BATT_PEAK_CH_POWER_HD =
            ((rx_frame.data.u8[2] & 0x03) << 12) | (rx_frame.data.u8[3] << 4) | (rx_frame.data.u8[4] >> 4);
        HV_BATT_NOM_CH_POWER_HD =
            ((rx_frame.data.u8[4] & 0x0F) << 10) | (rx_frame.data.u8[5] << 2) | (rx_frame.data.u8[6] >> 6);
      }
      break;

    case 0x4D4:  // Critical live charge/discharge power limits frame
      datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE;
      if (rx_frame.DLC == 8) {
        HV_BATT_STABLE_CH_POWER_HD = (rx_frame.data.u8[1] << 6) | (rx_frame.data.u8[2] >> 2);
        HV_BATT_STABLE_DISCH_POWER_HD =
            ((rx_frame.data.u8[2] & 0x03) << 12) | (rx_frame.data.u8[3] << 4) | (rx_frame.data.u8[4] >> 4);
        HV_BATT_NOMINAL_DISCH_POWER_HD =
            ((rx_frame.data.u8[4] & 0x0F) << 10) | (rx_frame.data.u8[5] << 2) | (rx_frame.data.u8[6] >> 6);
      }
      break;

    case 0x314:
      if (rx_frame.DLC >= 3) {
        MIN_ALLOW_DISCHRG_VOLTAGE = (rx_frame.data.u8[1] << 3) | (rx_frame.data.u8[2] >> 5);
      }
      break;

    case 0x574:
      if (rx_frame.DLC >= 7) {
        HV_BATT_FC_INSU_MINUS_RES = (rx_frame.data.u8[0] << 5) | (rx_frame.data.u8[1] >> 3);
        HV_BATT_FC_VHL_INSU_PLUS_RES =
            ((rx_frame.data.u8[1] & 0x07) << 10) | (rx_frame.data.u8[2] << 2) | ((rx_frame.data.u8[3] & 0xC0) >> 6);
        HV_BATT_ONLY_INSU_MINUS_RES = ((rx_frame.data.u8[3] & 0x3F) << 7) | (rx_frame.data.u8[4] >> 1);
        HV_BATT_FC_INSU_PLUS_RES =
            ((rx_frame.data.u8[4] & 0x01) << 12) | (rx_frame.data.u8[5] << 4) | (rx_frame.data.u8[6] >> 4);
      }
      break;

    case 0x583:
      if (rx_frame.DLC >= 7) {
        if (rx_frame.data.u8[2] < 0xFA) {
          TEMPERATURE_MINIMUM_C = static_cast<int8_t>(static_cast<int16_t>(rx_frame.data.u8[2]) - 40);
        }
        ALERT_BATT = (rx_frame.data.u8[3] & 0x80) != 0;
        ALERT_TEMP_DIFF = (rx_frame.data.u8[3] & 0x40) != 0;
        ALERT_HIGH_TEMP = (rx_frame.data.u8[3] & 0x20) != 0;
        ALERT_OVERVOLTAGE = (rx_frame.data.u8[3] & 0x10) != 0;
        ALERT_LOW_SOC = (rx_frame.data.u8[3] & 0x08) != 0;
        ALERT_HIGH_SOC = (rx_frame.data.u8[3] & 0x04) != 0;
        ALERT_CELL_OVERVOLTAGE = (rx_frame.data.u8[3] & 0x02) != 0;
        ALERT_CELL_UNDERVOLTAGE = (rx_frame.data.u8[3] & 0x01) != 0;
        ALERT_SOC_JUMP = (rx_frame.data.u8[4] & 0x80) != 0;
        ALERT_CELL_POOR_CONSIST = (rx_frame.data.u8[4] & 0x40) != 0;
        ALERT_OVERCHARGE = (rx_frame.data.u8[4] & 0x20) != 0;
        CONTACTOR_OPENING_REASON = (rx_frame.data.u8[4] & 0x1C) >> 2;
        set_variant(rx_frame.data.u8[6], rx_frame.data.u8[5]);
      }
      break;

    case 0x5A3:
      if (rx_frame.DLC == 8) {
        CELL_MAX_IDX_5A3 = rx_frame.data.u8[2];
        CELL_MAX_MV_5A3 = ((rx_frame.data.u8[3] << 8) | rx_frame.data.u8[4]) >> 2;
        CELL_MIN_IDX_5A3 = rx_frame.data.u8[5];
        CELL_MIN_MV_5A3 = ((rx_frame.data.u8[6] << 8) | rx_frame.data.u8[7]) >> 2;
      }
      break;

    case 0x5B5:
      if (rx_frame.DLC >= 3) {
        uint16_t raw_soh_c = ((rx_frame.data.u8[1] & 0x0F) << 8) | rx_frame.data.u8[2];
        if (raw_soh_c > 0 && raw_soh_c < 0xFF0) {
          uint32_t pptt = static_cast<uint32_t>(raw_soh_c) * 3;
          soh_5b5_pptt = (pptt > 10000) ? 10000 : static_cast<uint16_t>(pptt);
        }
      }
      break;

    case 0x774: {
      if (rx_frame.DLC >= 4 && rx_frame.data.u8[0] == 0x99 && rx_frame.data.u8[1] != 0xFF) {
        uint32_t dtc24 = (static_cast<uint32_t>(rx_frame.data.u8[1]) << 16) |
                         (static_cast<uint32_t>(rx_frame.data.u8[2]) << 8) |
                         rx_frame.data.u8[3];
        bool exists = false;
        for (uint8_t i = 0; i < jdd_dtc_count; i++) {
          if (jdd_dtcs[i] == dtc24) {
            exists = true;
            break;
          }
        }
        if (!exists && jdd_dtc_count < MAX_JDD_DTCS) {
          jdd_dtcs[jdd_dtc_count++] = dtc24;
        }
      }
      break;
    }

    default:
      break;
  }
}

uint16_t EcmpBattery::handle_pid(uint16_t pid, uint32_t value, const uint8_t* data, uint16_t length) {
  switch (pid) {
    case PID_WELD_CHECK: pid_welding_detection = value; break;
    case PID_CONT_REASON_OPEN: pid_reason_open = value; break;
    case PID_CONTACTOR_STATUS: pid_contactor_status = value; break;
    case PID_INSULATION_NEG: pid_insulation_res_neg = value; break;
    case PID_INSULATION_POS: pid_insulation_res_pos = value; break;
    case PID_INSULATION_RES: pid_insulation_res = value; break;
    case PID_WIRE_CRASH: pid_wire_crash = value; break;
    case PID_12V: pid_12v = value; break;
    case PID_HVIL_STATE: pid_hvil_state = value; break;
    case PID_BMS_STATE: pid_bms_state = value; break;
    case PID_DATE_OF_MANUFACTURE: pid_date_of_manufacture = value; break;
    case PID_SOH_PACK:
      if (value > 0 && value <= 1000) pid_soh_pack = value;
      break;
    case PID_SOH_MIN_CELL:
      if (value > 0 && value <= 1000) pid_soh_min_cell = value;
      break;
    default:
      break;
  }
  return 0;
}

void EcmpBattery::on_uds_sequence_step(uint16_t state, uint8_t sid, const uint8_t* data, uint16_t len) {
  const uint8_t ext_session = Session::ExtendedSession;
  const uint8_t def_session = Session::DefaultSession;

  switch (state) {
    // ==================== 4-in-1 CONTACTOR RESET ====================
    case STATE_CONT_SESSION:
      if (sid == 0) {
        send_sequence_message(STATE_CONT_SESSION, SID::DiagnosticSessionControl, &ext_session, 1);
      } else {
        log_uds_step("1003", sid, data, len);
        if (sid == 0x50) {
          const uint8_t cmd[] = {RoutineAction::Start, 0xDD, 0x35};
          send_sequence_message(STATE_CONT_DD35_START, SID::RoutineControl, cmd, sizeof(cmd));
        } else {
          const uint8_t clear_all[] = {0xFF, 0xFF, 0xFF};
          send_sequence_message(STATE_CONT_CLEAR_DTC, SID::ClearDiagnosticInformation, clear_all, sizeof(clear_all),
                                CLEAR_DTC_TIMEOUT_TICKS);
        }
      }
      break;

    case STATE_CONT_DD35_START:
      if (sid == 0x71) {
        routine_poll_count = 0;
        const uint8_t poll[] = {0x03, 0xDD, 0x35};
        send_sequence_message(STATE_CONT_DD35_POLL, SID::RoutineControl, poll, sizeof(poll));
      } else {
        log_uds_step("DD35", sid, data, len);
        const uint8_t cmd[] = {RoutineAction::Start, 0xDD, 0x0B};
        send_sequence_message(STATE_CONT_DD0B_START, SID::RoutineControl, cmd, sizeof(cmd));
      }
      break;

    case STATE_CONT_DD35_POLL:
      if (sid == 0x71 && len >= 5 && data[4] == 0x01 && ++routine_poll_count < 25) {
        const uint8_t poll[] = {0x03, 0xDD, 0x35};
        send_sequence_message(STATE_CONT_DD35_POLL, SID::RoutineControl, poll, sizeof(poll));
      } else {
        log_uds_step("DD35", sid, data, len);
        const uint8_t cmd[] = {RoutineAction::Start, 0xDD, 0x0B};
        send_sequence_message(STATE_CONT_DD0B_START, SID::RoutineControl, cmd, sizeof(cmd));
      }
      break;

    case STATE_CONT_DD0B_START: {
      log_uds_step("DD0B", sid, data, len);
      const uint8_t cmd[] = {RoutineAction::Start, 0xDF, 0xFC};
      send_sequence_message(STATE_CONT_DFFC_START, SID::RoutineControl, cmd, sizeof(cmd));
      break;
    }

    case STATE_CONT_DFFC_START:
      if (sid == 0x71) {
        routine_poll_count = 0;
        const uint8_t poll[] = {0x03, 0xDF, 0xFC};
        send_sequence_message(STATE_CONT_DFFC_POLL, SID::RoutineControl, poll, sizeof(poll));
      } else {
        log_uds_step("DFFC", sid, data, len);
        send_sequence_message(STATE_CONT_DEFAULT, SID::DiagnosticSessionControl, &def_session, 1);
      }
      break;

    case STATE_CONT_DFFC_POLL:
      if (sid == 0x71 && len >= 5 && data[4] == 0x01 && ++routine_poll_count < 25) {
        const uint8_t poll[] = {0x03, 0xDF, 0xFC};
        send_sequence_message(STATE_CONT_DFFC_POLL, SID::RoutineControl, poll, sizeof(poll));
      } else {
        log_uds_step("DFFC", sid, data, len);
        send_sequence_message(STATE_CONT_DEFAULT, SID::DiagnosticSessionControl, &def_session, 1);
      }
      break;

    case STATE_CONT_DEFAULT: {
      log_uds_step("1001", sid, data, len);
      const uint8_t clear_all[] = {0xFF, 0xFF, 0xFF};
      send_sequence_message(STATE_CONT_CLEAR_DTC, SID::ClearDiagnosticInformation, clear_all, sizeof(clear_all),
                            CLEAR_DTC_TIMEOUT_TICKS);
      break;
    }

    case STATE_CONT_CLEAR_DTC:
      log_uds_step("14FF", sid, data, len);
      finish_uds_reset(true);
      break;

    // ==================== CRASH RESET (DF 60) ====================
    case STATE_CRASH_SESSION:
      if (sid == 0) {
        send_sequence_message(STATE_CRASH_SESSION, SID::DiagnosticSessionControl, &ext_session, 1);
      } else {
        log_uds_step("1003", sid, data, len);
        if (sid == 0x50) {
          const uint8_t cmd[] = {RoutineAction::Start, 0xDF, 0x60};
          send_sequence_message(STATE_CRASH_DF60_START, SID::RoutineControl, cmd, sizeof(cmd));
        } else {
          finish_uds_reset(false);
        }
      }
      break;

    case STATE_CRASH_DF60_START:
      if (sid == 0x71) {
        routine_poll_count = 0;
        const uint8_t poll[] = {0x03, 0xDF, 0x60};
        send_sequence_message(STATE_CRASH_DF60_POLL, SID::RoutineControl, poll, sizeof(poll));
      } else {
        log_uds_step("DF60", sid, data, len);
        send_sequence_message(STATE_CRASH_DEFAULT, SID::DiagnosticSessionControl, &def_session, 1);
      }
      break;

    case STATE_CRASH_DF60_POLL:
      if (sid == 0x71 && len >= 5 && data[4] == 0x01 && ++routine_poll_count < 25) {
        const uint8_t poll[] = {0x03, 0xDF, 0x60};
        send_sequence_message(STATE_CRASH_DF60_POLL, SID::RoutineControl, poll, sizeof(poll));
      } else {
        log_uds_step("DF60", sid, data, len);
        send_sequence_message(STATE_CRASH_DEFAULT, SID::DiagnosticSessionControl, &def_session, 1);
      }
      break;

    case STATE_CRASH_DEFAULT:
      log_uds_step("1001", sid, data, len);
      finish_uds_reset(false);
      break;

    // ==================== ISOLATION RESET (DF 46) ====================
    case STATE_ISO_SESSION:
      if (sid == 0) {
        send_sequence_message(STATE_ISO_SESSION, SID::DiagnosticSessionControl, &ext_session, 1);
      } else {
        log_uds_step("1003", sid, data, len);
        if (sid == 0x50) {
          const uint8_t cmd[] = {RoutineAction::Start, 0xDF, 0x46};
          send_sequence_message(STATE_ISO_DF46_START, SID::RoutineControl, cmd, sizeof(cmd));
        } else {
          finish_uds_reset(false);
        }
      }
      break;

    case STATE_ISO_DF46_START:
      if (sid == 0x71) {
        routine_poll_count = 0;
        const uint8_t poll[] = {0x03, 0xDF, 0x46};
        send_sequence_message(STATE_ISO_DF46_POLL, SID::RoutineControl, poll, sizeof(poll));
      } else {
        log_uds_step("DF46", sid, data, len);
        send_sequence_message(STATE_ISO_DEFAULT, SID::DiagnosticSessionControl, &def_session, 1);
      }
      break;

    case STATE_ISO_DF46_POLL:
      if (sid == 0x71 && len >= 5 && data[4] == 0x01 && ++routine_poll_count < 25) {
        const uint8_t poll[] = {0x03, 0xDF, 0x46};
        send_sequence_message(STATE_ISO_DF46_POLL, SID::RoutineControl, poll, sizeof(poll));
      } else {
        log_uds_step("DF46", sid, data, len);
        send_sequence_message(STATE_ISO_DEFAULT, SID::DiagnosticSessionControl, &def_session, 1);
      }
      break;

    case STATE_ISO_DEFAULT:
      log_uds_step("1001", sid, data, len);
      finish_uds_reset(false);
      break;

    // ==================== SOFT BMS RESET (11 03) ====================
    case STATE_BMS_SESSION:
      if (sid == 0) {
        send_sequence_message(STATE_BMS_SESSION, SID::DiagnosticSessionControl, &ext_session, 1);
      } else {
        log_uds_step("1003", sid, data, len);
        if (sid == 0x50) {
          const uint8_t soft_reset = 0x03;
          send_sequence_message(STATE_BMS_RESET_1103, static_cast<SID>(0x11), &soft_reset, 1);
        } else {
          finish_uds_reset(false);
        }
      }
      break;

    case STATE_BMS_RESET_1103:
      log_uds_step("1103", sid, data, len);
      finish_uds_reset(true);
      break;

    default:
      finish_uds_reset(false);
      break;
  }
}

void EcmpBattery::on_uds_sequence_timeout(uint16_t state) {
  reset_log += "TIMEOUT(" + String(state) + ")";
  finish_uds_reset(false);
}

void EcmpBattery::transmit_can(unsigned long currentMillis) {
  static bool auto_weld_reset_done = false;
  static uint8_t slice_5ms = 0;  // 0..199 (1000ms cycle)
#ifdef TX_ADD_LEGACY_EXTRA
  static uint8_t sec_counter = 0;
#endif
  static unsigned long first_rx_ms = 0;

  if (datalayer_battery->status.CAN_battery_still_alive == 0) {
    first_rx_ms = 0;
    if (currentMillis - previousMillis100 >= INTERVAL_100_MS) {
      previousMillis100 = currentMillis;
      transmit_can_frame(&TX_786);
    }
    return;
  }

  if (first_rx_ms == 0) {
    first_rx_ms = currentMillis;
  }
  if (currentMillis - first_rx_ms < 600) {
    return;
  }

  // Auto-clear a false weld latch once physical output voltage is proven < 20 V
  if (cmd_state == CMD_IDLE && CONTACTORS_STATE == 0 &&
      HV_BATT_REAL_VOLT_HD < 200 && HV_BATT_COP_VOLTAGE < 200 &&
      pid_welding_detection != 0 && pid_welding_detection != NOT_SAMPLED_YET &&
      !auto_weld_reset_done && !uds_reset_active) {
    auto_weld_reset_done = true;
    queue_uds_reset(RESET_CONTACTOR);
  }

  // Launch queued UDS reset after 1.0 s in clean CMD_IDLE
  if (pending_reset != RESET_NONE && (currentMillis - reset_wait_start_ms) >= 1000) {
    uint16_t start_state = STATE_CONT_SESSION;
    switch (pending_reset) {
      case RESET_CONTACTOR: start_state = STATE_CONT_SESSION; break;
      case RESET_CRASH: start_state = STATE_CRASH_SESSION; break;
      case RESET_ISOLATION: start_state = STATE_ISO_SESSION; break;
      case RESET_BMS: start_state = STATE_BMS_SESSION; break;
      default: break;
    }
    if (start_sequence(start_state)) {
      pending_reset = RESET_NONE;
    } else if ((currentMillis - reset_wait_start_ms) >= 5000) {
      reset_log += "BUSY_TIMEOUT";
      finish_uds_reset(false);
    }
  }

  // Contactor permission: matches Jonny's Fiat 500e guard (inverter + no fault + variant known + no reset)
  bool allow_close = datalayer.system.status.inverter_allows_contactor_closing &&
                     (datalayer.system.status.system_status != FAULT) &&
                     (number_of_cells != 0) &&
                     !uds_reset_active;

  if (!allow_close) {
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
        if (elapsed >= 3000 && datalayer_battery->status.CAN_battery_still_alive > 0 &&
            HV_BATT_REAL_VOLT_HD < 200 && HV_BATT_COP_VOLTAGE < 200) {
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
        if (CONTACTORS_STATE == 2) {
          if (closed_confirmed_ms == 0) {
            closed_confirmed_ms = currentMillis;
          } else if (currentMillis - closed_confirmed_ms >= 180) {
            cmd_state = CMD_CLOSED_HOLD;
            state_entered_ms = currentMillis;
          }
        } else {
          closed_confirmed_ms = 0;
          if (elapsed >= 3000) {
            cmd_state = CMD_IDLE;
            state_entered_ms = currentMillis;
          }
        }
        break;

      case CMD_CLOSED_HOLD:
        if (CONTACTORS_STATE == 0) {
          if (elapsed >= 500) {
            cmd_state = CMD_IDLE;
            state_entered_ms = currentMillis;
          }
        } else {
          state_entered_ms = currentMillis;
        }
        break;
    }
  }

  bool hv_bus_active = (cmd_state == CMD_CLOSED_HOLD) ||
                       (cmd_state == CMD_IDLE && HV_BATT_REAL_VOLT_HD > 200);
  (void)hv_bus_active;

  // Base UdsCanBattery drives all PIDs, Read/Erase DTC, and custom reset sequences cleanly
  transmit_uds_can(currentMillis);

  // Keep bus quiet for 50ms whenever 0x694 is streaming a multi-frame ISO-TP reply (Read DTC)
  if (currentMillis < isotp_quiet_until_ms) {
    return;
  }

  // 5 ms Micro-Slice Scheduler (Core 6 frames by default: 27A, 342, 448, 382, 552, 786)
  if (currentMillis - previousMillis10 >= 5) {
    previousMillis10 = currentMillis;
    slice_5ms = (slice_5ms + 1) % 200;

    if ((slice_5ms & 1) == 0) {
      counter_10ms = (counter_10ms + 1) & 0x0F;

#ifdef TX_ADD_MCU_CMM
      if (hv_bus_active) {
        TX_186.data = {0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x43, 0x80};
        TX_1F8.data = {0x00, 0x00, 0xA0, 0x14, 0x7F, 0xFC, 0x01, 0x00};
      } else if (cmd_state == CMD_PRECHARGE_REQ && (CONTACTORS_STATE >= 1 || (currentMillis - state_entered_ms) >= 80)) {
        TX_186.data = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x43, 0x80};
        TX_1F8.data = {0x00, 0xA2, 0x94, 0x50, 0x7F, 0xFC, 0x01, 0x00};
      } else {
        TX_186.data = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
        TX_1F8.data = {0x00, 0xA2, 0x94, 0x50, 0x7F, 0xFC, 0x01, 0x00};
      }
      apply_psa_checksum(TX_1F8, 0, counter_10ms, false);
      apply_psa_checksum(TX_186, 0, counter_10ms, false);
      transmit_can_frame(&TX_1F8);
      transmit_can_frame(&TX_186);
#endif

      if ((slice_5ms % 4) == 2) {
#ifdef TX_ADD_LEGACY_EXTRA
        counter_20ms = (counter_20ms + 1) & 0x0F;
        apply_psa_checksum(TX_12D, 0, counter_20ms, true);
        transmit_can_frame(&TX_12D);
        transmit_can_frame(&TX_2E2);
#endif
      } else if ((slice_5ms % 8) == 0) {
        // CORE #1 (40 ms): 0x342 VCU Powertrain Ready
        counter_40ms = (counter_40ms + 1) & 0x0F;
        if (cmd_state == CMD_IDLE) {
          TX_342.data = {0x00, 0x00, 0x01, 0x28, 0x00, 0x00, 0x00, 0x80};
        } else if (cmd_state == CMD_WAKE_EDGE || cmd_state == CMD_PRECHARGE_REQ) {
          TX_342.data = {0x00, 0x00, 0x41, 0x28, 0x00, 0x00, 0x00, 0x80};
        } else {
          TX_342.data = {0x00, 0x64, 0x41, 0x28, 0x00, 0x00, 0x00, 0x80};
        }
        apply_psa_checksum(TX_342, 0, counter_40ms, false);
        transmit_can_frame(&TX_342);
      } else if ((slice_5ms % 8) == 4) {
#ifdef TX_ADD_LEGACY_EXTRA
        apply_psa_checksum(TX_428, 0, counter_40ms, false);
        transmit_can_frame(&TX_428);
#endif
      }
    } else {
#ifdef TX_ADD_LEGACY_EXTRA
      apply_psa_checksum(TX_17B, 7, counter_10ms, true);
      transmit_can_frame(&TX_17B);
#endif

      if ((slice_5ms % 10) == 5) {
        // CORE #2 (50 ms): 0x27A Wakeup / Ignition State
        if (cmd_state == CMD_IDLE) {
          TX_27A.data = {0x4E, 0x10, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
        } else if (cmd_state == CMD_WAKE_EDGE) {
          if ((currentMillis - state_entered_ms) < 75) {
            TX_27A.data = {0x8E, 0x14, 0x00, 0x00, 0x20, 0x00, 0x00, 0x00};
          } else {
            TX_27A.data = {0x8E, 0x34, 0x00, 0x00, 0x20, 0x00, 0x00, 0x00};
          }
        } else if (cmd_state == CMD_PRECHARGE_REQ) {
          TX_27A.data = {0x8E, 0x34, 0x00, 0x00, 0x20, 0x00, 0x00, 0x00};
        } else {
          TX_27A.data = {0x4F, 0x58, 0x00, 0x00, 0x24, 0x00, 0x00, 0x00};
        }
        transmit_can_frame(&TX_27A);
      }

      uint8_t odd_slot = (slice_5ms / 2) % 10;
      switch (odd_slot) {
        case 0:
          // CORE #3 (100 ms): 0x448 Primary HV Contactor Command
          counter_100ms = (counter_100ms + 1) & 0x0F;
          if (cmd_state == CMD_IDLE || cmd_state == CMD_WAKE_EDGE) {
            TX_448.data.u8[1] = 0x00;
          } else if (cmd_state == CMD_PRECHARGE_REQ) {
            TX_448.data.u8[1] = 0x60;
          } else {
            TX_448.data.u8[1] = 0x20;
          }
          apply_psa_checksum(TX_448, 0, counter_100ms, false);
          transmit_can_frame(&TX_448);
#ifdef TX_ADD_LEGACY_EXTRA
          transmit_can_frame(&TX_0A6);
#endif
          break;
        case 1:
#ifdef TX_ADD_VCU_EXTRA
          TX_398.data.u8[1] = hv_bus_active ? 0x1E : 0x00;
          apply_psa_checksum(TX_398, 0, counter_100ms, false);
          transmit_can_frame(&TX_398);
#endif
#ifdef TX_ADD_LEGACY_EXTRA
          if (cmd_state == CMD_CLOSED_HOLD) {
            TX_281.data = {0x00, 0x5B, 0x0E, 0x00, 0x00, 0x00, 0x00, 0x00};
          } else if (cmd_state == CMD_PRECHARGE_REQ) {
            TX_281.data = {0x00, 0x4F, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
          } else {
            TX_281.data = {0x00, 0x51, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
          }
          apply_psa_checksum(TX_281, 0, counter_100ms, false);
          transmit_can_frame(&TX_281);
#endif
          break;
        case 2:
#ifdef TX_ADD_VCU_EXTRA
          TX_422.data.u8[5] = (cmd_state == CMD_CLOSED_HOLD) ? 0x10 : 0x00;
          apply_psa_checksum(TX_422, 0, counter_100ms, false);
          transmit_can_frame(&TX_422);
#endif
#ifdef TX_ADD_LEGACY_EXTRA
          apply_psa_checksum(TX_31D, 7, counter_100ms, true);
          transmit_can_frame(&TX_31D);
#endif
          break;
        case 3:
#ifdef TX_ADD_OBC
          apply_psa_checksum(TX_441, 0, counter_100ms, false);
          transmit_can_frame(&TX_441);
#endif
#ifdef TX_ADD_VCU_EXTRA
          apply_psa_checksum(TX_458, 0, counter_100ms, false);
          transmit_can_frame(&TX_458);
#endif
          break;
        case 4:
#ifdef TX_ADD_VCU_EXTRA
          TX_4F1.data.u8[5] = hv_bus_active ? 0x20 : 0x00;
          apply_psa_checksum(TX_4D1, 0, counter_100ms, false);
          apply_psa_checksum(TX_4F1, 0, counter_100ms, false);
          transmit_can_frame(&TX_4D1);
          transmit_can_frame(&TX_4F1);
#endif
          break;
        case 5:
          // CORE #4 (100 ms): 0x382 BSI Info
          transmit_can_frame(&TX_382);
#ifdef TX_ADD_MCU_CMM
          TX_526.data.u8[3] = hv_bus_active ? 0x06 : 0x00;
          transmit_can_frame(&TX_526);
#endif
          break;
        case 6:
#ifdef TX_ADD_OBC
          if (cmd_state == CMD_CLOSED_HOLD) {
            TX_541.data = {0x00, 0x39, 0x9C, 0x07, 0xD8, 0x9C, 0x40, 0x00};
          } else {
            TX_541.data = {0x00, 0x00, 0x54, 0x00, 0x10, 0x9C, 0x40, 0x00};
          }
          apply_psa_checksum(TX_541, 0, counter_100ms, false);
          transmit_can_frame(&TX_541);
#endif
#ifdef TX_ADD_LEGACY_EXTRA
          apply_psa_checksum(TX_31E, 7, counter_100ms, true);
          transmit_can_frame(&TX_31E);
#endif
          break;
        case 7:
#ifdef TX_ADD_VCU_EXTRA
          TX_3E2.data.u8[4] = (cmd_state == CMD_IDLE) ? 0x01 : 0x24;
          transmit_can_frame(&TX_3E2);
          transmit_can_frame(&TX_482);
#endif
          break;
        case 8:
#ifdef TX_ADD_LEGACY_EXTRA
          if (cmd_state == CMD_CLOSED_HOLD) {
            TX_501.data = {0x00, 0x19, 0xE0, 0x4C, 0xFA, 0x00, 0x00, 0x41};
          } else {
            TX_501.data = {0x00, 0x00, 0x10, 0x00, 0xFA, 0x00, 0x00, 0x41};
          }
          TX_586.data.u8[5] = hv_bus_active ? 0x80 : 0x00;
          apply_psa_checksum(TX_501, 0, counter_100ms, false);
          apply_psa_checksum(TX_586, 0, counter_100ms, false);
          transmit_can_frame(&TX_501);
          transmit_can_frame(&TX_586);
#endif
          break;
        case 9:
          if (slice_5ms == 19 || slice_5ms == 119) {
            counter_500ms = (counter_500ms + 1) & 0x0F;
#ifdef TX_ADD_OBC
            apply_psa_checksum(TX_531, 0, counter_500ms, false);
            transmit_can_frame(&TX_531);
#endif
#ifdef TX_ADD_LEGACY_EXTRA
            transmit_can_frame(&TX_0AE);
#endif
          } else if (slice_5ms == 59) {
            counter_1000ms = (counter_1000ms + 1) & 0x0F;
#ifdef TX_ADD_VCU_EXTRA
            TX_402.data.u8[4] = 0xE6;
            TX_402.data.u8[6] = (cmd_state == CMD_CLOSED_HOLD) ? 0x22 : 0x00;
            transmit_can_frame(&TX_402);
#endif
#ifdef TX_ADD_OBC
            transmit_can_frame(&TX_551);
#endif
          } else if (slice_5ms == 99) {
#ifdef TX_ADD_LEGACY_EXTRA
            apply_psa_checksum(TX_5A6, 3, counter_1000ms, false);
            transmit_can_frame(&TX_591);
            transmit_can_frame(&TX_5A6);
#endif
          } else if (slice_5ms == 159) {
            // CORE #5 (1000 ms): 0x552 BSI Time/Tick
            ticks_552 += 10;
            TX_552.data.u8[0] = (ticks_552 >> 24) & 0xFF;
            TX_552.data.u8[1] = (ticks_552 >> 16) & 0xFF;
            TX_552.data.u8[2] = (ticks_552 >> 8) & 0xFF;
            TX_552.data.u8[3] = ticks_552 & 0xFF;
            transmit_can_frame(&TX_552);
#ifdef TX_ADD_LEGACY_EXTRA
            transmit_can_frame(&TX_5C6);
#endif
          } else if (slice_5ms == 199) {
            // CORE #6 (1000 ms): 0x786 Network Management Keep-Alive
            transmit_can_frame(&TX_786);
#ifdef TX_ADD_LEGACY_EXTRA
            if (++sec_counter >= 5) {
              sec_counter = 0;
              transmit_can_frame(&TX_55F);
            }
#endif
          }
          break;
      }
    }
  }
}

void EcmpBattery::setup(void) {
  strncpy(datalayer.system.info.battery_protocol, Name, 63);
  datalayer.system.info.battery_protocol[63] = '\0';
  // Variant unknown until 0x583 arrives: wide voltage range, 0 cells, 0 W limits
  datalayer_battery->info.number_of_cells = 0;
  datalayer_battery->info.total_capacity_Wh = 54000;
  datalayer_battery->info.max_cell_voltage_mV = MAX_CELL_VOLTAGE_MV;
  datalayer_battery->info.min_cell_voltage_mV = MIN_CELL_VOLTAGE_MV;
  datalayer_battery->info.max_cell_voltage_deviation_mV = MAX_CELL_DEVIATION_MV;
  datalayer_battery->info.max_design_voltage_dV = MAX_PACK_VOLTAGE_WIDE_DV;
  datalayer_battery->info.min_design_voltage_dV = MIN_PACK_VOLTAGE_WIDE_DV;
  datalayer.system.status.battery_allows_contactor_closing = true;

  setup_uds(0x6B4, 0x694);
  static const uint16_t pid_scan_list[] = {
      PID_WELD_CHECK,
      PID_CONT_REASON_OPEN,
      PID_CONTACTOR_STATUS,
      PID_INSULATION_NEG,
      PID_INSULATION_POS,
      PID_INSULATION_RES,
      PID_WIRE_CRASH,
      PID_12V,
      PID_HVIL_STATE,
      PID_BMS_STATE,
      PID_DATE_OF_MANUFACTURE,
      PID_SOH_PACK,
      PID_SOH_MIN_CELL,
  };
  set_pid_scan_list(pid_scan_list, sizeof(pid_scan_list) / sizeof(pid_scan_list[0]));
}