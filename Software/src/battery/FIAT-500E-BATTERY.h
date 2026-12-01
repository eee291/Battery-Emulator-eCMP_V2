#ifndef FIAT_500E_BATTERY_H
#define FIAT_500E_BATTERY_H

// Fiat 500e (2020+, Type 332 / 500BEV) HV Battery (BPCM TC275, 96s2p / 108s1p)
#include "UdsCanBattery.h"

// 0 = (raw - zero_offset), 1 = (zero_offset - raw). BE convention: + = charge, - = discharge
#define FIAT500E_INVERT_CURRENT 1

class Fiat500eBattery : public UdsCanBattery {
 public:
  Fiat500eBattery(DATALAYER_BATTERY_TYPE* datalayer_ptr, CAN_Interface targetCan) : UdsCanBattery(targetCan) {
    datalayer_battery = datalayer_ptr;
    dtc = &datalayer_battery->dtc;
  }
  Fiat500eBattery() : UdsCanBattery() {
    datalayer_battery = &datalayer.battery;
    dtc = &datalayer_battery->dtc;
  }

  virtual void setup(void);
  virtual void handle_incoming_can_frame(CAN_frame rx_frame);
  virtual void update_values();
  virtual void transmit_can(unsigned long currentMillis);
  static constexpr const char* Name = "Fiat 500e (2020+) 43.8kWh";

  // Runs manufacturer clear sequence with contactors open:
  //   10 03 -> 31 01 03 11 01 -> 31 01 03 12 01 -> 14 FF FF FF -> 10 01
  bool supports_reset_BMS() { return true; }
  void reset_BMS() { user_request_clear_dtcs = true; }
  void request_enable_contactors() { user_request_enable_a004 = true; }

  String get_uds_info_html() override;
  const char* get_dtc_json_filename() override { return "fiat_500e_dtc.json"; }

 protected:
  uint16_t handle_pid(uint16_t pid, uint32_t value, const uint8_t* data, uint16_t length) override;

 private:
  DATALAYER_BATTERY_TYPE* datalayer_battery;
  static constexpr const char* BUILD_TAG = "2.0";

  static const int MAX_CELL_VOLTAGE_MV = 4250;
  static const int MIN_CELL_VOLTAGE_MV = 2800;
  static const int MAX_PACK_VOLTAGE_WIDE_DV = 4590;  // 108 x 4.25 V
  static const int MIN_PACK_VOLTAGE_WIDE_DV = 2688;  // 96 x 2.80 V
  static const int MAX_CELL_DEVIATION_MV = 150;
  static const uint16_t LOW_CELL_GUARD_MV = 3200;
  static const uint16_t LOW_CELL_RELEASE_MV = 3300;
  static const uint8_t LOW_CELL_GUARD_UPDATES = 10;

  // Startup open-contactor current auto-tare (30 frames @ 10 ms = 0.3 s, locked for full uptime)
  static const int32_t CURRENT_NOMINAL_ZERO = 5120;
  static const int32_t CURRENT_TARE_MAX_DRIFT = 20;  // +/-2.0 A sanity clamp
  static const uint16_t CURRENT_TARE_SAMPLES = 30;

  // UDS IDs & DIDs
  static const uint16_t UDS_REQ_ID = 0x7E7;
  static const uint16_t UDS_RSP_ID = 0x7EF;
  static const uint16_t DID_CONTACTOR_ENABLE = 0xA004;
  static const uint16_t DID_ISOLATION = 0xA016;
  static const uint16_t DID_NOMINAL_CAPACITY = 0xA029;
  static const uint16_t DID_BALANCING = 0xA070;
  static const uint16_t DID_SOH = 0xA330;
  static const uint16_t DID_CELLS_FIRST = 0xA100;
  static const uint16_t DID_CELLS_LAST = 0xA108;
  static const uint16_t ISOLATION_NOT_MEASURED = 4194;

  enum UdsSeqState : uint8_t {
    SEQ_IDLE = 0,
    SEQ_A004_WAIT_OPEN,
    SEQ_A004_SEND_1003,
    SEQ_A004_WAIT_1003,
    SEQ_A004_SEND_2E,
    SEQ_A004_WAIT_2E,
    SEQ_A004_SEND_1001,
    SEQ_A004_WAIT_1001,
    SEQ_CLR_WAIT_OPEN,
    SEQ_CLR_SEND_1003,
    SEQ_CLR_WAIT_1003,
    SEQ_CLR_SEND_0311,
    SEQ_CLR_WAIT_0311,
    SEQ_CLR_SEND_0312,
    SEQ_CLR_WAIT_0312,
    SEQ_CLR_SEND_14FF,
    SEQ_CLR_WAIT_14FF,
    SEQ_CLR_SEND_1001,
    SEQ_CLR_WAIT_1001,
  };

  UdsSeqState uds_seq_state = SEQ_IDLE;
  unsigned long uds_seq_timer_ms = 0;
  bool user_request_clear_dtcs = false;
  bool user_request_enable_a004 = false;
  bool enable_write_attempted = false;
  String reset_log = "Not run yet";
  String a004_log = "Not needed";
  String dtc_clear_log = "No clear attempt yet";

  // UDS 0x59 0x02 DTC snooper
  uint8_t snoop_buf[128] = {0};
  uint16_t snoop_len = 0;
  uint16_t snoop_idx = 0;
  bool has_hvil_dtc = false;
  bool has_crash_or_weld_dtc = false;
  bool has_iso_dtc = false;

  // UDS telemetry
  uint8_t contactor_enable = 0x01;
  bool contactor_enable_read = false;
  uint16_t nominal_capacity_dAh = 0;
  uint16_t remaining_capacity_dAh = 0;
  uint8_t number_of_cells = 0;
  uint16_t soh_permille = 0;
  bool soh_a330_read = false;
  uint16_t soh_a029_pptt = 10000;
  bool soh_a029_read = false;
  uint8_t balancing_cells = 0;
  bool balancing_cells_read = false;
  uint16_t iso_kohm[2][3] = {{0}};
  bool iso_valid[2] = {false, false};
  uint16_t iso_min_kohm[2] = {0xFFFF, 0xFFFF};
  uint16_t uds_cell_min_mV = 0;
  uint16_t uds_cell_max_mV = 0;
  uint8_t uds_cells_valid = 0;

  // Broadcast telemetry
  uint8_t raw_150[8] = {0};
  int32_t current_zero_offset = CURRENT_NOMINAL_ZERO;
  int32_t current_zero_accum = 0;
  uint16_t current_zero_samples = 0;
  bool current_zero_calibrated = false;
  int16_t bc_current_dA = 0;
  bool bc_current_read = false;
  uint16_t bc_pack_voltage_dV = 0;
  uint8_t bc_contactor_state = 0;  // 0 = open, 1 = precharging, 2 = closed
  bool bc_contactor_state_read = false;
  uint16_t bc_cell_avg_mV = 0;
  uint16_t bc_cell_max_mV = 0;
  uint16_t bc_cell_min_mV = 0;
  uint8_t bc_charge_limit_raw[3] = {0};
  uint8_t bc_discharge_limit_raw[3] = {0};
  bool bc_limits_read = false;
  uint16_t bc_soc_raw = 0;
  bool bc_soc_read = false;
  uint8_t bc_soc_coarse_raw = 0;
  int16_t bc_temp_min_C = 20;
  int16_t bc_temp_max_C = 20;
  int16_t bc_temp_avg_C = 20;
  bool bc_temps_valid = false;
  uint8_t bc_balancing_status = 0;
  bool bc_balancing_status_read = false;
  uint16_t bc_cap_est_dAh = 0;

  uint8_t low_cell_count = 0;
  bool low_cell_guard = false;

  unsigned long next_tx_20ms = 0;
  uint8_t e2e_counter = 0;
  bool cmd_closing = false;

  // Required EVCU -> BPCM frames (sent every 20 ms with 4-bit counter + SAE J1850 CRC-8)
  CAN_frame F5_0B4 = {.FD = false, .ext_ID = false, .DLC = 7, .ID = 0x0B4, .data = {0x00, 0x00, 0x60, 0, 0, 0, 0}};
  CAN_frame F5_108 = {.FD = false, .ext_ID = false, .DLC = 8, .ID = 0x108, .data = {0, 0, 0, 0, 0, 0, 0, 0}};
  CAN_frame F5_1D8 = {.FD = false, .ext_ID = false, .DLC = 8, .ID = 0x1D8, .data = {0, 0, 0, 0, 0x00, 0, 0, 0}};

  static constexpr CAN_frame UDS_EXT_SESSION = {
      .FD = false, .ext_ID = false, .DLC = 8, .ID = UDS_REQ_ID, .data = {0x02, 0x10, 0x03, 0, 0, 0, 0, 0}};
  static constexpr CAN_frame UDS_DEF_SESSION = {
      .FD = false, .ext_ID = false, .DLC = 8, .ID = UDS_REQ_ID, .data = {0x02, 0x10, 0x01, 0, 0, 0, 0, 0}};
  static constexpr CAN_frame UDS_WRITE_A004_FF = {
      .FD = false, .ext_ID = false, .DLC = 8, .ID = UDS_REQ_ID, .data = {0x04, 0x2E, 0xA0, 0x04, 0xFF, 0, 0, 0}};
  static constexpr CAN_frame UDS_ROUTINE_0311 = {
      .FD = false, .ext_ID = false, .DLC = 8, .ID = UDS_REQ_ID, .data = {0x05, 0x31, 0x01, 0x03, 0x11, 0x01, 0, 0}};
  static constexpr CAN_frame UDS_ROUTINE_0312 = {
      .FD = false, .ext_ID = false, .DLC = 8, .ID = UDS_REQ_ID, .data = {0x05, 0x31, 0x01, 0x03, 0x12, 0x01, 0, 0}};
  static constexpr CAN_frame UDS_CLEAR_ALL_DTCS = {
      .FD = false, .ext_ID = false, .DLC = 8, .ID = UDS_REQ_ID, .data = {0x04, 0x14, 0xFF, 0xFF, 0xFF, 0, 0, 0}};

  static uint8_t crc8_sae_j1850(const uint8_t* data, uint8_t len);
  void send_e2e_frame(CAN_frame& frame, uint8_t counter_byte, uint8_t crc_byte);
  void set_variant(uint8_t cells, uint32_t capacity_Wh);
  void handle_uds_seq_rx(const CAN_frame& rx);
  void tick_uds_seq(unsigned long currentMillis);
  void snoop_uds_dtc_response(const CAN_frame& rx);
};

#endif  // FIAT_500E_BATTERY_H
