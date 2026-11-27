#ifndef FIAT_500E_BATTERY_H
#define FIAT_500E_BATTERY_H

// ============================================================================
// Fiat 500e (2020+, Type 332) HV Battery (BPCM/BDU P/N 52196850 / 52190302)
// ============================================================================

#include "UdsCanBattery.h"

// 0 = 96S2P (42 kWh, ~408V max), 1 = 108S1P (~459V max), 2 = 96S1P (23.8 kWh)
#define FIAT500E_PACK_VARIANT 0

// Enable bench vehicle keep-alive / contactor-enable TX scheduler
#define FIAT500E_SIMULATE_VEHICLE 1

// 0 = 1-PID safe mode (0xA029 SOH + Ah), 1 = also poll per-cell DIDs (0xA100..0xA108)
#define FIAT500E_POLL_CELL_DIDS 0

// 0 = omit 0x0B4 (no timeout in Com_RxPduInfo), 1 = send 0x0B4 with crash bit = 0
#define FIAT500E_SEND_0B4 0

// 1 = send CanIf RX IDs (0x301 Handle 0x4C [timeout active], 0x5EE Handle 0x4B, 0x655 NM)
#define FIAT500E_SEND_EXTRA_IDS 1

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
  static constexpr const char* Name = "Fiat 500e (2020+) battery";

  bool supports_reset_BMS() { return true; }
  void reset_BMS() { user_request_bms_reset = true; }

  String get_uds_info_html() override;
  const char* get_dtc_json_filename() override { return "fiat_500e_dtc.json"; }

 protected:
  uint16_t handle_pid(uint16_t pid, uint32_t value, const uint8_t* data, uint16_t length) override;

 private:
  DATALAYER_BATTERY_TYPE* datalayer_battery;

  static constexpr const char* BUILD_TAG = "v1.7-uds";

#if FIAT500E_PACK_VARIANT == 1
  static const int NUMBER_OF_CELLS = 108;
  static const int MAX_PACK_VOLTAGE_DV = 4590;
  static const uint32_t NOMINAL_CAPACITY_WH = 42000;
#elif FIAT500E_PACK_VARIANT == 2
  static const int NUMBER_OF_CELLS = 96;
  static const int MAX_PACK_VOLTAGE_DV = 4080;
  static const uint32_t NOMINAL_CAPACITY_WH = 23800;
#else
  static const int NUMBER_OF_CELLS = 96;
  static const int MAX_PACK_VOLTAGE_DV = 4080;
  static const uint32_t NOMINAL_CAPACITY_WH = 42000;
#endif

  static const int MAX_CELLS_SUPPORTED = 108;
  static const int MIN_PACK_VOLTAGE_DV = 3000;
  static const int MAX_CELL_VOLTAGE_MV = 4250;
  static const int MIN_CELL_VOLTAGE_MV = 3000;
  static const int MAX_CELL_DEVIATION_MV = 120;

  // --- Bus 1 BPCM TX IDs ---
  static const uint16_t ID_BPCM_0E0 = 0x0E0;
  static const uint16_t ID_BPCM_107 = 0x107;
  static const uint16_t ID_BPCM_HV_150 = 0x150;
  static const uint16_t ID_BPCM_151 = 0x151;
  static const uint16_t ID_BPCM_SAFETY_1D0 = 0x1D0;
  static const uint16_t ID_BPCM_CELLV_220 = 0x220;
  static const uint16_t ID_BPCM_2C3 = 0x2C3;
  static const uint16_t ID_BPCM_2C4 = 0x2C4;
  static const uint16_t ID_BPCM_CURRLIM_2C6 = 0x2C6;
  static const uint16_t ID_BPCM_LIMITS_305 = 0x305;
  static const uint16_t ID_BPCM_SOC_306 = 0x306;
  static const uint16_t ID_BPCM_TEMPS_307 = 0x307;
  static const uint16_t ID_BPCM_312 = 0x312;
  static const uint16_t ID_BPCM_352 = 0x352;
  static const uint16_t ID_BPCM_353 = 0x353;
  static const uint16_t ID_BPCM_354 = 0x354;
  static const uint16_t ID_BPCM_PACKV_356 = 0x356;
  static const uint16_t ID_BPCM_3E8 = 0x3E8;
  static const uint16_t ID_BPCM_3EA = 0x3EA;
  static const uint16_t ID_BPCM_3EB = 0x3EB;
  static const uint16_t ID_BPCM_3EC = 0x3EC;
  static const uint16_t ID_BPCM_3ED = 0x3ED;
  static const uint16_t ID_BPCM_NM_63F = 0x63F;

  static const uint16_t UDS_REQ_ID = 0x7E7;
  static const uint16_t UDS_RSP_ID = 0x7EF;

  static const uint16_t SOC_FINE_FULL_SCALE = 4095;
  static const int32_t HV_CURR_150_OFFSET_DA = 5120;
  static const uint16_t HV_VOLT_150_OFFSET_DV = 1800;
  static const uint8_t BPCM_CONT_OPEN_IDLE = 0x08;

  enum ContactorCmdState : uint8_t {
    CMD_IDLE = 0,
    CMD_WAKE_EDGE = 1,
    CMD_PRECHARGE_REQ = 2,
    CMD_CLOSED_HOLD = 3,
  };

  ContactorCmdState cmd_state = CMD_IDLE;
  unsigned long state_entered_ms = 0;
  unsigned long closed_confirmed_ms = 0;
  unsigned long first_rx_ms = 0;

  // Drift-free staggered TX timers (E2E frames prioritized)
  unsigned long next_tx_10ms = 0;
  unsigned long next_tx_20ms_e2e_a = 0;
  unsigned long next_tx_20ms_e2e_b = 0;
  unsigned long next_tx_20ms_misc = 0;
  unsigned long next_tx_100ms_a = 0;
  unsigned long next_tx_100ms_b = 0;
  unsigned long next_tx_100ms_c = 0;
  unsigned long next_tx_100ms_d = 0;
  unsigned long next_tx_500ms_nm = 0;
  unsigned long previousMillis100 = 0;
  unsigned long previousMillis250 = 0;

  uint8_t counter_1d8 = 0;
  uint8_t counter_340 = 0;
  uint8_t counter_3d2 = 0;
  uint8_t counter_3fd = 0;
  uint32_t tx_close_req_count = 0;

  // --- Bus 1 Vehicle RX frames (synchronized defaults matching runtime packing) ---
  CAN_frame TX_0B4 = {.FD = false, .ext_ID = false, .DLC = 7, .ID = 0x0B4, .data = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00}};
  CAN_frame TX_108 = {.FD = false, .ext_ID = false, .DLC = 8, .ID = 0x108, .data = {0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00}};
  CAN_frame TX_15A = {.FD = false, .ext_ID = false, .DLC = 4, .ID = 0x15A, .data = {0x02, 0x11, 0x01, 0x00}};
  CAN_frame TX_1D7 = {.FD = false, .ext_ID = false, .DLC = 8, .ID = 0x1D7, .data = {0x40, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00}};
  // TX_1D8 Byte 1 = 0x09 in Idle (cmd=1, check=1^3=2 -> (2<<2)|1 = 0x09 per 0x8008931C), 0x03 on Close
  CAN_frame TX_1D8 = {.FD = false, .ext_ID = false, .DLC = 8, .ID = 0x1D8, .data = {0x00, 0x09, 0x20, 0x00, 0x00, 0x00, 0x00, 0x00}};
  CAN_frame TX_212 = {.FD = false, .ext_ID = false, .DLC = 8, .ID = 0x212, .data = {0}};
  CAN_frame TX_301 = {.FD = false, .ext_ID = false, .DLC = 8, .ID = 0x301, .data = {0x01, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00}};
  // TX_340 (PIM1): Byte 0..2 = 0x01 (valid non-zero mode + Inverter Ready boolean at +2)
  CAN_frame TX_340 = {.FD = false, .ext_ID = false, .DLC = 8, .ID = 0x340, .data = {0x01, 0x01, 0x01, 0x00, 0x00, 0x00, 0x01, 0x00}};
  CAN_frame TX_38C = {.FD = false, .ext_ID = false, .DLC = 8, .ID = 0x38C, .data = {0x00, 0x00, 0x00, 0x00, 0x20, 0x00, 0x00, 0x00}};
  CAN_frame TX_39E = {.FD = false, .ext_ID = false, .DLC = 3, .ID = 0x39E, .data = {0}};
  CAN_frame TX_3D1 = {.FD = false, .ext_ID = false, .DLC = 8, .ID = 0x3D1, .data = {0x00, 0x00, 0x00, 0x00, 0x01, 0x00, 0x01, 0x00}};
  // TX_3D2 (PIM2): signals 0xF7..0xFC unpacked @ 0x80043246; Bytes 2..3 = 9-bit (PackV - 175 = 0x00CE for 381V)
  CAN_frame TX_3D2 = {.FD = false, .ext_ID = false, .DLC = 8, .ID = 0x3D2, .data = {0x01, 0x01, 0x00, 0xCE, 0x20, 0x01, 0x01, 0x00}};
  CAN_frame TX_3E0 = {.FD = false, .ext_ID = false, .DLC = 8, .ID = 0x3E0, .data = {0}};
  CAN_frame TX_3EE = {.FD = false, .ext_ID = false, .DLC = 8, .ID = 0x3EE, .data = {0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00}};
  CAN_frame TX_3FD = {.FD = false, .ext_ID = false, .DLC = 8, .ID = 0x3FD, .data = {0}};
  CAN_frame TX_5A8 = {.FD = false, .ext_ID = false, .DLC = 8, .ID = 0x5A8, .data = {0x01, 0x01, 0x01, 0x00, 0x00, 0x00, 0x00, 0x01}};
  CAN_frame TX_5EE = {.FD = false, .ext_ID = false, .DLC = 8, .ID = 0x5EE, .data = {0}};
  CAN_frame TX_655 = {.FD = false, .ext_ID = false, .DLC = 8, .ID = 0x655, .data = {0x55, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00}};

  static constexpr CAN_frame UDS_DIAG_EXT = {
      .FD = false, .ext_ID = false, .DLC = 8, .ID = UDS_REQ_ID, .data = {0x02, 0x10, 0x03, 0, 0, 0, 0, 0}};
  static constexpr CAN_frame UDS_CLEAR_DTC = {
      .FD = false, .ext_ID = false, .DLC = 8, .ID = UDS_REQ_ID, .data = {0x04, 0x14, 0xFF, 0xFF, 0xFF, 0, 0, 0}};
  static constexpr CAN_frame UDS_ECU_RESET_SOFT = {
      .FD = false, .ext_ID = false, .DLC = 8, .ID = UDS_REQ_ID, .data = {0x02, 0x11, 0x03, 0, 0, 0, 0, 0}};

  bool user_request_bms_reset = false;
  uint8_t bms_reset_sm = 0;
  uint8_t bms_reset_ticks = 0;
  uint8_t bms_reset_step_ticks = 0;
  String reset_log = "Not run yet";
  String dtc_clear_log = "No clear attempt yet";

  uint8_t snoop_buf[128] = {0};
  uint16_t snoop_len = 0;
  uint16_t snoop_idx = 0;
  bool has_hvil_dtc = false;
  bool has_crash_or_weld_dtc = false;
  bool has_iso_dtc = false;

  uint16_t cellvoltages_mV[MAX_CELLS_SUPPORTED] = {0};
  uint16_t soc_fine_raw = 0;
  uint8_t soc_coarse_raw = 0;
  uint8_t soc_display_raw = 0;
  uint8_t soh_306_b2_raw = 0;
  uint16_t soh_pptt = 10000;
  uint16_t uds_cap_nom_dAh = 0;
  uint16_t uds_cap_rem_dAh = 0;
  bool uds_soh_seen = false;

  uint8_t raw_150[8] = {0};
  uint16_t hv_voltage_150_raw = 0;
  uint16_t hv_current_150_raw = 0;
  uint8_t hv_state_150 = 0;
  uint8_t hv_mode_150 = 0;
  bool hv_150_seen = false;
  bool contactors_closed = false;

  uint16_t bcast_cell_v_220_mV[3] = {0};
  uint16_t bcast_cell_v_356_mV[2] = {0};
  uint16_t bcast_pack_v_356_V[2] = {0};
  uint16_t curr_lim_2c6_dA[2] = {0};

  uint8_t limit_305_raw[6] = {0};
  bool limits_305_seen = false;

  int8_t temps_307_c[5] = {20, 20, 20, 20, 20};
  bool temps_307_valid[5] = {false, false, false, false, false};

  static uint8_t crc8_sae_j1850(const uint8_t* data, uint8_t len);
  void pack_and_sign_1d8(uint8_t cmd_2bit, uint8_t state_b2_hi3, uint8_t counter);
  void apply_e2e_340(uint8_t counter);
  void apply_e2e_3d2(uint8_t counter);
  void apply_e2e_3fd(uint8_t counter);
  void snoop_uds_dtc_response(const CAN_frame& rx);
};

#endif  // FIAT_500E_BATTERY_H