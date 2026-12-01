#include "FIAT-500E-BATTERY.h"
#include <Arduino.h>
#include "../communication/can/comm_can.h"
#include "../datalayer/datalayer.h"
#include "../datalayer/datalayer_extended.h"
#include "../devboard/utils/events.h"

static inline uint16_t be16(const uint8_t* d, uint8_t i) {
  return static_cast<uint16_t>((static_cast<uint16_t>(d[i]) << 8) | d[i + 1]);
}

static inline uint8_t min3_u8(uint8_t a, uint8_t b, uint8_t c) {
  uint8_t m = (a < b) ? a : b;
  return (m < c) ? m : c;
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

static void append_uds_step_log(String& log, const char* label, const CAN_frame& rx) {
  char buf[32];
  if (rx.data.u8[1] == 0x7F && rx.DLC >= 4) {
    snprintf(buf, sizeof(buf), "%s:NRC(%02X) ", label, rx.data.u8[3]);
  } else {
    snprintf(buf, sizeof(buf), "%s:OK(%02X) ", label, rx.data.u8[1]);
  }
  log += buf;
}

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

void Fiat500eBattery::send_e2e_frame(CAN_frame& frame, uint8_t counter_byte, uint8_t crc_byte) {
  frame.data.u8[counter_byte] =
      static_cast<uint8_t>((frame.data.u8[counter_byte] & 0x0F) | static_cast<uint8_t>(e2e_counter << 4));
  frame.data.u8[crc_byte] = crc8_sae_j1850(frame.data.u8, crc_byte);
  transmit_can_frame(&frame);
}

void Fiat500eBattery::set_variant(uint8_t cells, uint32_t capacity_Wh) {
  number_of_cells = cells;
  datalayer_battery->info.number_of_cells = cells;
  datalayer_battery->info.total_capacity_Wh = capacity_Wh;
  datalayer_battery->info.max_design_voltage_dV =
      static_cast<uint16_t>((static_cast<uint32_t>(cells) * MAX_CELL_VOLTAGE_MV) / 100UL);
  datalayer_battery->info.min_design_voltage_dV =
      static_cast<uint16_t>((static_cast<uint32_t>(cells) * MIN_CELL_VOLTAGE_MV) / 100UL);
  for (int i = cells; i < MAX_AMOUNT_CELLS; i++) {
    datalayer_battery->status.cell_voltages_mV[i] = 0;
  }
}

void Fiat500eBattery::setup(void) {
  strncpy(datalayer.system.info.battery_protocol, Name, 63);
  datalayer.system.info.battery_protocol[63] = '\0';

  datalayer_battery->info.number_of_cells = 0;
  datalayer_battery->info.total_capacity_Wh = 0;
  datalayer_battery->info.max_design_voltage_dV = MAX_PACK_VOLTAGE_WIDE_DV;
  datalayer_battery->info.min_design_voltage_dV = MIN_PACK_VOLTAGE_WIDE_DV;
  datalayer_battery->info.max_cell_voltage_mV = MAX_CELL_VOLTAGE_MV;
  datalayer_battery->info.min_cell_voltage_mV = MIN_CELL_VOLTAGE_MV;
  datalayer_battery->info.max_cell_voltage_deviation_mV = MAX_CELL_DEVIATION_MV;
  datalayer_battery->info.chemistry = battery_chemistry_enum::NMC;
  datalayer.system.status.battery_allows_contactor_closing = false;

  setup_uds(UDS_REQ_ID, UDS_RSP_ID);
  static const uint16_t pid_scan_list[] = {
      DID_NOMINAL_CAPACITY, DID_CONTACTOR_ENABLE, DID_BALANCING, DID_ISOLATION, DID_SOH,
      0xA100, 0xA101, 0xA102, 0xA103, 0xA104, 0xA105, 0xA106, 0xA107, 0xA108,
  };
  set_pid_scan_list(pid_scan_list, sizeof(pid_scan_list) / sizeof(pid_scan_list[0]));
}

void Fiat500eBattery::snoop_uds_dtc_response(const CAN_frame& rx) {
  if (rx.ID != UDS_RSP_ID || rx.DLC < 2)
    return;
  uint8_t pci = rx.data.u8[0] & 0xF0;
  if (pci == 0x00) {
    uint8_t l = rx.data.u8[0] & 0x0F;
    if (l == 1 && rx.data.u8[1] == 0x54) {
      dtc_clear_log = "CLR:OK(54)";
      has_hvil_dtc = has_crash_or_weld_dtc = has_iso_dtc = false;
      snoop_len = 0;
      return;
    }
    if (l >= 3 && rx.data.u8[1] == 0x7F && rx.data.u8[2] == 0x14) {
      char buf[32];
      snprintf(buf, sizeof(buf), (rx.data.u8[3] == 0x78) ? "CLR:PENDING(78)..." : "CLR:NRC(%02X)", rx.data.u8[3]);
      dtc_clear_log = buf;
      return;
    }
    if (l >= 3 && l <= 7 && rx.data.u8[1] == 0x59 && rx.data.u8[2] == 0x02) {
      memcpy(snoop_buf, &rx.data.u8[1], l);
      snoop_len = snoop_idx = l;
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
      if (rem < n) n = static_cast<uint8_t>(rem);
      if (space < n) n = static_cast<uint8_t>(space);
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
      uint16_t c = static_cast<uint16_t>((static_cast<uint16_t>(snoop_buf[i]) << 8) | snoop_buf[i + 1]);
      if ((snoop_buf[i + 3] & 0x09) != 0) {
        if (c == 0x0A0A || c == 0x0A0C || c == 0x0A0D || (c >= 0x1AE2 && c <= 0x1AE4) || (c >= 0x1E73 && c <= 0x1E76))
          hvil = true;
        if (c == 0x167B || c == 0xA73C || c == 0x9CE9 || c == 0x0AA1 || c == 0x0AA4 || c == 0x0A95)
          crash_weld = true;
        if (c == 0x1E1B || c == 0x0AA6 || c == 0x0AA7)
          iso = true;
      }
    }
    has_hvil_dtc = hvil;
    has_crash_or_weld_dtc = crash_weld;
    has_iso_dtc = iso;
    snoop_len = snoop_idx = 0;
  }
}

void Fiat500eBattery::handle_uds_seq_rx(const CAN_frame& rx) {
  if (rx.DLC < 2 || (rx.data.u8[0] & 0xF0) != 0x00)
    return;
  uint8_t sid = rx.data.u8[1];
  if (sid == 0x7F && rx.DLC >= 4 && rx.data.u8[3] == 0x78) {
    uds_seq_timer_ms = millis();
    return;
  }
  bool is_nrc = (sid == 0x7F);

  switch (uds_seq_state) {
    case SEQ_A004_WAIT_1003:
      if (sid == 0x50 || is_nrc) {
        append_uds_step_log(a004_log, "1003", rx);
        uds_seq_state = is_nrc ? SEQ_IDLE : SEQ_A004_SEND_2E;
      }
      break;
    case SEQ_A004_WAIT_2E:
      if (sid == 0x6E || is_nrc) {
        append_uds_step_log(a004_log, "2EA004", rx);
        if (sid == 0x6E) a004_log += "(power-cycle pack!) ";
        uds_seq_state = SEQ_A004_SEND_1001;
      }
      break;
    case SEQ_A004_WAIT_1001:
      if (sid == 0x50 || is_nrc) {
        append_uds_step_log(a004_log, "1001", rx);
        uds_seq_state = SEQ_IDLE;
      }
      break;
    case SEQ_CLR_WAIT_1003:
      if (sid == 0x50 || is_nrc) {
        append_uds_step_log(reset_log, "1003", rx);
        uds_seq_state = is_nrc ? SEQ_IDLE : SEQ_CLR_SEND_0311;
      }
      break;
    case SEQ_CLR_WAIT_0311:
      if (sid == 0x71 || is_nrc) {
        append_uds_step_log(reset_log, "0311", rx);
        uds_seq_state = SEQ_CLR_SEND_0312;
      }
      break;
    case SEQ_CLR_WAIT_0312:
      if (sid == 0x71 || is_nrc) {
        append_uds_step_log(reset_log, "0312", rx);
        uds_seq_state = SEQ_CLR_SEND_14FF;
      }
      break;
    case SEQ_CLR_WAIT_14FF:
      if (sid == 0x54 || is_nrc) {
        append_uds_step_log(reset_log, "14FF", rx);
        if (sid == 0x54) has_hvil_dtc = has_crash_or_weld_dtc = has_iso_dtc = false;
        uds_seq_state = SEQ_CLR_SEND_1001;
      }
      break;
    case SEQ_CLR_WAIT_1001:
      if (sid == 0x50 || is_nrc) {
        append_uds_step_log(reset_log, "1001", rx);
        uds_seq_state = SEQ_IDLE;
      }
      break;
    default:
      break;
  }
}

void Fiat500eBattery::tick_uds_seq(unsigned long currentMillis) {
  if (uds_seq_state == SEQ_IDLE) {
    if (user_request_clear_dtcs) {
      user_request_clear_dtcs = false;
      reset_log = "CLR: ";
      uds_seq_state = SEQ_CLR_WAIT_OPEN;
      uds_seq_timer_ms = currentMillis;
    } else if (user_request_enable_a004) {
      user_request_enable_a004 = false;
      enable_write_attempted = true;
      a004_log = "A004: ";
      uds_seq_state = SEQ_A004_WAIT_OPEN;
      uds_seq_timer_ms = currentMillis;
    }
    return;
  }

  unsigned long elapsed = currentMillis - uds_seq_timer_ms;
  switch (uds_seq_state) {
    case SEQ_A004_WAIT_OPEN:
      if ((elapsed >= 600 && bc_contactor_state == 0) || elapsed >= 2000) uds_seq_state = SEQ_A004_SEND_1003;
      break;
    case SEQ_A004_SEND_1003:
      transmit_can_frame(&UDS_EXT_SESSION);
      uds_seq_state = SEQ_A004_WAIT_1003;
      uds_seq_timer_ms = currentMillis;
      break;
    case SEQ_A004_SEND_2E:
      transmit_can_frame(&UDS_WRITE_A004_FF);
      uds_seq_state = SEQ_A004_WAIT_2E;
      uds_seq_timer_ms = currentMillis;
      break;
    case SEQ_A004_SEND_1001:
      transmit_can_frame(&UDS_DEF_SESSION);
      uds_seq_state = SEQ_A004_WAIT_1001;
      uds_seq_timer_ms = currentMillis;
      break;
    case SEQ_CLR_WAIT_OPEN:
      if ((elapsed >= 600 && bc_contactor_state == 0) || elapsed >= 2000) uds_seq_state = SEQ_CLR_SEND_1003;
      break;
    case SEQ_CLR_SEND_1003:
      transmit_can_frame(&UDS_EXT_SESSION);
      uds_seq_state = SEQ_CLR_WAIT_1003;
      uds_seq_timer_ms = currentMillis;
      break;
    case SEQ_CLR_SEND_0311:
      transmit_can_frame(&UDS_ROUTINE_0311);
      uds_seq_state = SEQ_CLR_WAIT_0311;
      uds_seq_timer_ms = currentMillis;
      break;
    case SEQ_CLR_SEND_0312:
      transmit_can_frame(&UDS_ROUTINE_0312);
      uds_seq_state = SEQ_CLR_WAIT_0312;
      uds_seq_timer_ms = currentMillis;
      break;
    case SEQ_CLR_SEND_14FF:
      transmit_can_frame(&UDS_CLEAR_ALL_DTCS);
      uds_seq_state = SEQ_CLR_WAIT_14FF;
      uds_seq_timer_ms = currentMillis;
      break;
    case SEQ_CLR_SEND_1001:
      transmit_can_frame(&UDS_DEF_SESSION);
      uds_seq_state = SEQ_CLR_WAIT_1001;
      uds_seq_timer_ms = currentMillis;
      break;
    case SEQ_A004_WAIT_1003:
    case SEQ_A004_WAIT_2E:
    case SEQ_A004_WAIT_1001:
      if (elapsed >= 1200) {
        a004_log += "TIMEOUT";
        uds_seq_state = SEQ_IDLE;
      }
      break;
    case SEQ_CLR_WAIT_14FF:
      if (elapsed >= 2500) {
        reset_log += "14FF:TIMEOUT ";
        uds_seq_state = SEQ_CLR_SEND_1001;
      }
      break;
    case SEQ_CLR_WAIT_1003:
    case SEQ_CLR_WAIT_0311:
    case SEQ_CLR_WAIT_0312:
    case SEQ_CLR_WAIT_1001:
      if (elapsed >= 1200) {
        reset_log += "TIMEOUT";
        uds_seq_state = SEQ_IDLE;
      }
      break;
    default:
      uds_seq_state = SEQ_IDLE;
      break;
  }
}

uint16_t Fiat500eBattery::handle_pid(uint16_t pid, uint32_t value, const uint8_t* data, uint16_t length) {
  (void)value;
  if (data == nullptr)
    return 0;

  switch (pid) {
    case DID_CONTACTOR_ENABLE:
      if (length >= 1) {
        contactor_enable = data[0];
        contactor_enable_read = true;
        if (contactor_enable != 0xFF && !enable_write_attempted) {
          user_request_enable_a004 = true;
        }
      }
      break;
    case DID_NOMINAL_CAPACITY:
      if (length >= 1 && data[0] > 0) {
        soh_a029_pptt = static_cast<uint16_t>((static_cast<uint32_t>(data[0]) * 10000UL) / 255UL);
        soh_a029_read = true;
      }
      if (length >= 5) {
        nominal_capacity_dAh = be16(data, 3);
        if (length >= 7) remaining_capacity_dAh = be16(data, 5);
        if (number_of_cells == 0) {
          if (nominal_capacity_dAh >= 500 && nominal_capacity_dAh <= 750)
            set_variant(108, 23800);
          else if (nominal_capacity_dAh >= 1000 && nominal_capacity_dAh <= 1400)
            set_variant(96, 43800);
        }
      }
      break;
    case DID_ISOLATION:
      if (length >= 12) {
        for (int set = 0; set < 2; set++) {
          const uint8_t* p = data + set * 6;
          uint16_t total = be16(p, 4);
          if (total == ISOLATION_NOT_MEASURED || total == 0xFFFF) continue;
          for (int i = 0; i < 3; i++) iso_kohm[set][i] = be16(p, static_cast<uint8_t>(2 * i));
          iso_valid[set] = true;
          if (total < iso_min_kohm[set]) iso_min_kohm[set] = total;
        }
      }
      break;
    case DID_SOH: {
      uint16_t last = 0;
      for (uint16_t i = 0; i + 1 < length; i += 2) {
        uint16_t v = be16(data, static_cast<uint8_t>(i));
        if (v > 0 && v <= 1050) last = v;
      }
      if (last > 0) {
        soh_permille = last;
        soh_a330_read = true;
      }
      break;
    }
    case DID_BALANCING:
      if (length >= 27) {
        balancing_cells = data[26];
        balancing_cells_read = true;
      }
      break;
    default:
      if (pid >= DID_CELLS_FIRST && pid <= DID_CELLS_LAST && number_of_cells > 0) {
        int base = (pid - DID_CELLS_FIRST) * 12;
        for (int i = 0; i < 12 && (base + i) < number_of_cells; i++) {
          if (static_cast<uint16_t>(2 * i + 1) < length) {
            uint16_t mv = be16(data, static_cast<uint8_t>(2 * i));
            if (mv >= 2000 && mv <= 4600) {
              datalayer_battery->status.cell_voltages_mV[base + i] = mv;
            }
          }
        }
      }
      break;
  }
  return 0;
}

void Fiat500eBattery::handle_incoming_can_frame(CAN_frame rx_frame) {
  if (rx_frame.ID == UDS_RSP_ID && rx_frame.DLC >= 2) {
    snoop_uds_dtc_response(rx_frame);
    if (uds_seq_state != SEQ_IDLE) {
      handle_uds_seq_rx(rx_frame);
      return;
    }
    if (handle_incoming_uds_can_frame(rx_frame))
      return;
  }

  switch (rx_frame.ID) {
    case 0x150: {
      if (rx_frame.DLC == 8) {
        const uint8_t* d = rx_frame.data.u8;
        memcpy(raw_150, d, 8);
        bc_contactor_state = d[5] & 0x03;
        bc_contactor_state_read = true;

        uint16_t raw_i = static_cast<uint16_t>(((d[1] & 0x3F) << 8) | d[2]);
        if (raw_i >= 1 && raw_i <= 10241) {
          if (!current_zero_calibrated && bc_contactor_state == 0) {
            if (raw_i >= (CURRENT_NOMINAL_ZERO - CURRENT_TARE_MAX_DRIFT) &&
                raw_i <= (CURRENT_NOMINAL_ZERO + CURRENT_TARE_MAX_DRIFT)) {
              current_zero_accum += static_cast<int32_t>(raw_i);
              current_zero_samples++;
              if (current_zero_samples >= CURRENT_TARE_SAMPLES) {
                current_zero_offset = (current_zero_accum + (CURRENT_TARE_SAMPLES / 2)) / CURRENT_TARE_SAMPLES;
                current_zero_calibrated = true;
              }
            }
          }
#if FIAT500E_INVERT_CURRENT
          bc_current_dA = static_cast<int16_t>(current_zero_offset - static_cast<int32_t>(raw_i));
#else
          bc_current_dA = static_cast<int16_t>(static_cast<int32_t>(raw_i) - current_zero_offset);
#endif
          bc_current_read = true;
        }
        uint16_t v = static_cast<uint16_t>(((d[3] & 0x0F) << 8) | d[4]);
        if (v > 0 && v <= 3310) {
          bc_pack_voltage_dV = static_cast<uint16_t>(v + 1800);
        }
      }
      break;
    }
    case 0x220: {
      if (rx_frame.DLC == 8) {
        uint16_t avg = static_cast<uint16_t>(((rx_frame.data.u8[0] & 0x1F) << 8) | rx_frame.data.u8[1]);
        uint16_t vmax = static_cast<uint16_t>(((rx_frame.data.u8[2] & 0x1F) << 8) | rx_frame.data.u8[3]);
        uint16_t vmin = static_cast<uint16_t>(((rx_frame.data.u8[4] & 0x1F) << 8) | rx_frame.data.u8[5]);
        if (avg >= 2000 && avg <= 4600) bc_cell_avg_mV = avg;
        if (vmax >= 2000 && vmax <= 4600) bc_cell_max_mV = vmax;
        if (vmin >= 2000 && vmin <= 4600) bc_cell_min_mV = vmin;
      }
      break;
    }
    case 0x305: {
      datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE;
      if (rx_frame.DLC == 8) {
        const uint8_t* d = rx_frame.data.u8;
        bc_charge_limit_raw[0] = d[5];
        bc_charge_limit_raw[1] = d[1];
        bc_charge_limit_raw[2] = d[4];
        bc_discharge_limit_raw[0] = d[3];
        bc_discharge_limit_raw[1] = d[2];
        bc_discharge_limit_raw[2] = d[6];
        bc_limits_read = true;
      }
      break;
    }
    case 0x306: {
      if (rx_frame.DLC == 8) {
        bc_soc_coarse_raw = rx_frame.data.u8[4];
        uint16_t v = be16(rx_frame.data.u8, 6);
        if ((v & 0x8000) == 0 && (v & 0x0FFF) <= 4080) {
          bc_soc_raw = v & 0x0FFF;
          bc_soc_read = true;
        }
      }
      break;
    }
    case 0x307: {
      if (rx_frame.DLC == 8) {
        const uint8_t* d = rx_frame.data.u8;
        if (d[4] != 0xFF && d[5] != 0xFF && d[6] != 0xFF) {
          bc_temp_min_C = static_cast<int16_t>(d[4]) - 40;
          bc_temp_max_C = static_cast<int16_t>(d[5]) - 40;
          bc_temp_avg_C = static_cast<int16_t>(d[6]) - 40;
          bc_temps_valid = true;
        }
      }
      break;
    }
    case 0x2C4:
      if (rx_frame.DLC == 8) {
        bc_balancing_status = rx_frame.data.u8[7];
        bc_balancing_status_read = true;
      }
      break;
    case 0x353:
      if (rx_frame.DLC == 8) {
        uint16_t cap = be16(rx_frame.data.u8, 4) & 0x07FF;
        if (cap > 0 && cap < 2047) bc_cap_est_dAh = cap;
      }
      break;
    default:
      break;
  }
}

void Fiat500eBattery::transmit_can(unsigned long currentMillis) {
  if (next_tx_20ms == 0) {
    next_tx_20ms = currentMillis;
  }

  tick_uds_seq(currentMillis);

  if (timer_due(currentMillis, next_tx_20ms, 20)) {
    e2e_counter = (e2e_counter + 1) & 0x0F;

    bool tare_ready = current_zero_calibrated || (currentMillis > 5000);
    cmd_closing = tare_ready && datalayer.system.status.inverter_allows_contactor_closing &&
                  datalayer.system.status.battery_allows_contactor_closing &&
                  (datalayer.system.status.system_status != FAULT) && (number_of_cells != 0) &&
                  (uds_seq_state == SEQ_IDLE);

    F5_0B4.data.u8[1] = cmd_closing ? 0x04 : 0x00;
    F5_0B4.data.u8[2] = 0x60;
    send_e2e_frame(F5_0B4, 5, 6);

    send_e2e_frame(F5_108, 6, 7);

    F5_1D8.data.u8[4] = cmd_closing ? 0x20 : 0x00;
    send_e2e_frame(F5_1D8, 6, 7);
  }

  if (uds_seq_state == SEQ_IDLE) {
    transmit_uds_can(currentMillis);
  }
}

void Fiat500eBattery::update_values() {
  if (bc_soc_read) {
    uint32_t soc = (static_cast<uint32_t>(bc_soc_raw) * 10000UL) / 4080UL;
    datalayer_battery->status.real_soc = (soc > 10000UL) ? 10000 : static_cast<uint16_t>(soc);
  } else if (bc_soc_coarse_raw > 0) {
    datalayer_battery->status.real_soc =
        static_cast<uint16_t>((static_cast<uint32_t>(bc_soc_coarse_raw) * 10000UL) / 255UL);
  }

  if (bc_cell_min_mV > 0 && bc_cell_min_mV < LOW_CELL_GUARD_MV) {
    if (low_cell_count < LOW_CELL_GUARD_UPDATES) low_cell_count++;
    if (low_cell_count >= LOW_CELL_GUARD_UPDATES) low_cell_guard = true;
  } else {
    low_cell_count = 0;
    if (bc_cell_min_mV >= LOW_CELL_RELEASE_MV) low_cell_guard = false;
  }
  if (low_cell_guard) {
    datalayer_battery->status.real_soc = 0;
  }

  if (soh_a330_read) {
    uint32_t soh = static_cast<uint32_t>(soh_permille) * 10UL;
    datalayer_battery->status.soh_pptt = (soh > 10000UL) ? 10000 : static_cast<uint16_t>(soh);
  } else if (soh_a029_read) {
    datalayer_battery->status.soh_pptt = soh_a029_pptt;
  } else {
    datalayer_battery->status.soh_pptt = 10000;
  }

  if (bc_pack_voltage_dV > 0) {
    datalayer_battery->status.voltage_dV = bc_pack_voltage_dV;
  }

  bool contactors_closed = (bc_contactor_state_read && bc_contactor_state == 2);
  datalayer_battery->status.current_dA = (bc_current_read && contactors_closed) ? bc_current_dA : 0;
  datalayer_battery->status.active_power_W =
      (static_cast<int32_t>(datalayer_battery->status.voltage_dV) *
       static_cast<int32_t>(datalayer_battery->status.current_dA)) /
      100;

  datalayer_battery->status.remaining_capacity_Wh = static_cast<uint32_t>(
      (static_cast<double>(datalayer_battery->status.real_soc) / 10000.0) *
      static_cast<double>(datalayer_battery->info.total_capacity_Wh));

  if (bc_limits_read && contactors_closed && number_of_cells > 0 && bc_pack_voltage_dV > 0) {
    uint8_t chg = min3_u8(bc_charge_limit_raw[0], bc_charge_limit_raw[1], bc_charge_limit_raw[2]);
    uint8_t dis = min3_u8(bc_discharge_limit_raw[0], bc_discharge_limit_raw[1], bc_discharge_limit_raw[2]);
    datalayer_battery->status.max_charge_power_W =
        (chg <= 250) ? (static_cast<uint32_t>(chg) * static_cast<uint32_t>(bc_pack_voltage_dV)) / 6UL : 0;
    datalayer_battery->status.max_discharge_power_W =
        (dis <= 250) ? (static_cast<uint32_t>(dis) * static_cast<uint32_t>(bc_pack_voltage_dV)) / 6UL : 0;
  } else {
    datalayer_battery->status.max_charge_power_W = 0;
    datalayer_battery->status.max_discharge_power_W = 0;
  }
  if (low_cell_guard) {
    datalayer_battery->status.max_discharge_power_W = 0;
  }

  if (bc_temps_valid) {
    datalayer_battery->status.temperature_min_dC = static_cast<int16_t>(bc_temp_min_C * 10);
    datalayer_battery->status.temperature_max_dC = static_cast<int16_t>(bc_temp_max_C * 10);
  }

  uint16_t umin = 0xFFFF, umax = 0;
  uint8_t ucnt = 0;
  for (int i = 0; i < number_of_cells && i < MAX_AMOUNT_CELLS; i++) {
    uint16_t mv = datalayer_battery->status.cell_voltages_mV[i];
    if (mv >= 2000 && mv <= 4600) {
      if (mv < umin) umin = mv;
      if (mv > umax) umax = mv;
      ucnt++;
    }
  }
  uds_cells_valid = ucnt;
  uds_cell_min_mV = (ucnt > 0) ? umin : 0;
  uds_cell_max_mV = (ucnt > 0) ? umax : 0;

  if (bc_cell_max_mV >= 2000 && bc_cell_max_mV <= 4600)
    datalayer_battery->status.cell_max_voltage_mV = bc_cell_max_mV;
  else if (uds_cell_max_mV > 0)
    datalayer_battery->status.cell_max_voltage_mV = uds_cell_max_mV;

  if (bc_cell_min_mV >= 2000 && bc_cell_min_mV <= 4600)
    datalayer_battery->status.cell_min_voltage_mV = bc_cell_min_mV;
  else if (uds_cell_min_mV > 0)
    datalayer_battery->status.cell_min_voltage_mV = uds_cell_min_mV;

  bool service_disabled = (contactor_enable_read && contactor_enable != 0xFF);
  if (service_disabled) set_event(EVENT_BATTERY_CAUTION, 4);
  else clear_event(EVENT_BATTERY_CAUTION);

  if (has_hvil_dtc) set_event(EVENT_HVIL_FAILURE, 1);
  else clear_event(EVENT_HVIL_FAILURE);

  datalayer.system.status.battery_allows_contactor_closing =
      (number_of_cells != 0) && !service_disabled && !has_hvil_dtc && !has_crash_or_weld_dtc && !has_iso_dtc;
}

String Fiat500eBattery::get_uds_info_html() {
  String content;
  content.reserve(3000);

  content += "<h3>Fiat 500e (2020+) BPCM Status [" + String(BUILD_TAG) + "]</h3>";
  content += "<h4>Contactor Cmd: " + String(cmd_closing ? "CLOSE" : "OPEN") + " | State (0x150): ";
  if (!bc_contactor_state_read) content += "Not received";
  else if (bc_contactor_state == 0) content += "OPEN (0)";
  else if (bc_contactor_state == 1) content += "PRECHARGING (1)";
  else if (bc_contactor_state == 2) content += "CLOSED (2)";
  else content += "UNKNOWN (" + String(bc_contactor_state) + ")";
  content += "</h4>";

  if (has_hvil_dtc) content += "<h4><b>FAULT: HVIL Interlock Open!</b></h4>";
  if (has_crash_or_weld_dtc) content += "<h4><b>WARNING: Crash or Contactor Weld DTC active!</b></h4>";
  if (has_iso_dtc) content += "<h4><b>WARNING: HV Isolation Fault DTC active!</b></h4>";

  content += "<h4>Pack Variant (A029): ";
  if (number_of_cells > 0) {
    content += String(number_of_cells) + "s | Nom: " + String(nominal_capacity_dAh / 10.0f, 1) + " Ah";
    if (remaining_capacity_dAh > 0) content += " | Rem: " + String(remaining_capacity_dAh / 10.0f, 1) + " Ah";
    if (bc_cap_est_dAh > 0) content += " | 0x353: " + String(bc_cap_est_dAh / 10.0f, 1) + " Ah";
  } else {
    content += "Not identified yet (power blocked)";
  }
  content += "</h4>";

  content += "<h4>Service Enable (DID A004): ";
  if (!contactor_enable_read) content += "Not read yet";
  else if (contactor_enable == 0xFF) content += "ENABLED (0xFF)";
  else {
    char hex[8];
    snprintf(hex, sizeof(hex), "0x%02X", contactor_enable);
    content += "<b>DISABLED (" + String(hex) + ")</b>";
  }
  content += " | " + a004_log + "</h4>";

  char raw150_str[32];
  snprintf(raw150_str, sizeof(raw150_str), "%02X %02X %02X %02X %02X %02X %02X %02X",
           raw_150[0], raw_150[1], raw_150[2], raw_150[3], raw_150[4], raw_150[5], raw_150[6], raw_150[7]);
  content += "<h4>0x150 HV Stack: " + String(bc_pack_voltage_dV / 10.0f, 1) + " V | " +
             String(datalayer_battery->status.current_dA / 10.0f, 1) + " A | " +
             String(datalayer_battery->status.active_power_W) + " W | Tare: " + String(current_zero_offset) +
             (current_zero_calibrated ? " (locked)" : " (pending)") + " [" + String(raw150_str) + "]</h4>";

  content += "<h4>0x220 Cell Avg / Max / Min: " + String(bc_cell_avg_mV) + " / " + String(bc_cell_max_mV) + " / " +
             String(bc_cell_min_mV) + " mV</h4>";

  content += "<h4>UDS Per-Cell (A100..A108): ";
  if (uds_cells_valid > 0) {
    content += String(uds_cells_valid) + "/" + String(number_of_cells) + " cells | Max / Min: " +
               String(uds_cell_max_mV) + " / " + String(uds_cell_min_mV) + " mV";
  } else {
    content += "Waiting for UDS scan...";
  }
  content += "</h4>";

  content += "<h4>0x306 SOC: ";
  if (bc_soc_read) content += String((bc_soc_raw * 100.0f) / 4080.0f, 2) + "% (" + String(bc_soc_raw) + "/4080)";
  else content += "Not received";
  content += " | Low-cell guard: " + String(low_cell_guard ? "ACTIVE" : "inactive") + "</h4>";

  content += "<h4>SOH: " + String(datalayer_battery->status.soh_pptt / 100.0f, 2) + "% (" +
             String(soh_a330_read ? "A330" : (soh_a029_read ? "A029" : "default")) + ")</h4>";

  content += "<h4>0x305 Charge Limits (short / mid / cont): ";
  for (int i = 0; i < 3; i++) {
    int a = (bc_charge_limit_raw[i] <= 250) ? static_cast<int>(bc_charge_limit_raw[i] / 0.6f) : 0;
    content += String(i ? " / " : "") + String(a) + " A";
  }
  content += "</h4><h4>0x305 Discharge Limits (short / mid / cont): ";
  for (int i = 0; i < 3; i++) {
    int a = (bc_discharge_limit_raw[i] <= 250) ? static_cast<int>(bc_discharge_limit_raw[i] / 0.6f) : 0;
    content += String(i ? " / " : "") + String(a) + " A";
  }
  content += "</h4>";

  content += "<h4>0x307 Module Temps (min / max / avg): ";
  if (bc_temps_valid) {
    content += String(bc_temp_min_C) + " / " + String(bc_temp_max_C) + " / " + String(bc_temp_avg_C) + " &deg;C";
  } else {
    content += "Not valid yet";
  }
  content += "</h4>";

  content += "<h4>Balancing (0x2C4 / A070): ";
  if (!bc_balancing_status_read) content += "Not received";
  else if (bc_balancing_status == 0x04) content += "ACTIVE";
  else if (bc_balancing_status == 0x01) content += "Idle";
  else content += "0x" + String(bc_balancing_status, HEX);
  content += " | Cells: " + (balancing_cells_read ? String(balancing_cells) : String("Not read")) + "</h4>";

  int now = (bc_contactor_state_read && bc_contactor_state == 2) ? 0 : 1;
  content += "<h4>Isolation A016 (" + String(now == 0 ? "closed" : "open") + "): ";
  if (iso_valid[now]) {
    content += String(iso_kohm[now][2]) + " kOhm (HV+ " + String(iso_kohm[now][0]) + " / HV- " +
               String(iso_kohm[now][1]) + " kOhm)";
  } else {
    content += "Not measured yet";
  }
  content += " | Lowest Open/Closed: " + (iso_valid[1] ? String(iso_min_kohm[1]) : String("-")) + " / " +
             (iso_valid[0] ? String(iso_min_kohm[0]) : String("-")) + " kOhm</h4>";

  content += "<h4>Last DTC Clear Reply: " + dtc_clear_log + "</h4>";
  content += "<h4>BMS Reset / Clear Log: " + reset_log + "</h4>";
  content += "<h4>Use BMS Reset to open contactors and run 10 03 -> 0311 -> 0312 -> 14 FF FF FF -> 10 01.</h4>";

  return content;
}
// === END OF FIAT-500E-BATTERY.cpp ===
