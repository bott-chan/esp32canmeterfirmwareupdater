#ifndef R56_CAN_DECODER_H
#define R56_CAN_DECODER_H

#include <stdint.h>
#include <stdbool.h>
#include <math.h>

#ifdef __cplusplus
extern "C" {
#endif

// ============================================================================
// MINI R56 Cooper S (2007 / N14B16A / 6MT Getrag GS6-53BG) PT-CAN Definitions
// ============================================================================
#define R56_CAN_ID_TORQUE_CLUTCH  0x0A8  // 100Hz: Engine Torque, Clutch & Brake Switches
#define R56_CAN_ID_TORQUE_RPM     0x0AA  // 100Hz: RPM (Bytes 4-5), Accel Pedal (Byte 3)
#define R56_CAN_ID_STEERING_ANGLE 0x0C4  // 100Hz: Steering Wheel Angle (Bytes 0-1)
#define R56_CAN_ID_WHEEL_SPEEDS   0x0CE  // 50Hz:  Individual Wheel Speeds FL, FR, RL, RR
#define R56_CAN_ID_CAS_TERMINAL   0x130  // 10Hz:  CAS Terminal / Ignition Status (also on D-CAN)
#define R56_CAN_ID_DSC_BRAKE      0x19E  // 50Hz:  DSC Brake Pressure (Byte 6) & DSC Status
#define R56_CAN_ID_SPEED_ACCEL_G  0x1A0  // 50Hz:  Vehicle Speed, Long/Lat G, Yaw Rate
#define R56_CAN_ID_ENGINE_TEMP    0x1D0  // 10-50Hz: Coolant (B0), Oil (B1), Fuel/AIP
#define R56_CAN_ID_GEARBOX_AT     0x1D2  // 20Hz:  AT Gear / Sport Button State
#define R56_CAN_ID_REVERSE_STATUS 0x3B0  // 5Hz:   Reverse Gear Engagement
#define R56_CAN_ID_BATTERY_STATUS 0x3B4  // 1Hz:   Battery Voltage (Bytes 0-1)

// Supplemental OBD-II Request & Response IDs on PT-CAN (Boost / MAP / IAT / Timing)
#define R56_CAN_ID_OBD_REQ        0x7DF  // Standard OBD-II Functional Broadcast Request
#define R56_CAN_ID_OBD_REQ_DME    0x7E0  // Standard OBD-II Physical DME Request
#define R56_CAN_ID_OBD_RESP_DME   0x7E8  // Standard OBD-II Physical DME Response

// Warning Thresholds tailored for MINI R56 N14 Circuit Driving
#define R56_WARN_COOLANT_WARN_C   110.0f
#define R56_WARN_COOLANT_CRIT_C   115.0f
#define R56_WARN_OIL_WARN_C       120.0f
#define R56_WARN_OIL_CRIT_C       130.0f
#define R56_WARN_IAT_WARN_C       55.0f
#define R56_WARN_BOOST_WARN_BAR   1.15f
#define R56_WARN_BOOST_CRIT_BAR   1.35f
#define R56_SHIFT_RPM_GREEN       4000
#define R56_SHIFT_RPM_YELLOW      5200
#define R56_SHIFT_RPM_RED_FLASH   6000
#define R56_MAX_RPM               7000

// N14B16A Predictive Engine Protection & Pre-CEL Sensor Anomaly Alert Codes
#define R56_N14_ALERT_HOLD_MS       5000UL // Abnormal state must persist continuously for 5s before tripping alert
#define R56_N14_ALERT_NONE          0
#define R56_N14_ALERT_HPFP_DROP     1  // High Pressure Fuel Pump rail pressure drop under load/idle (PID 0x23)
#define R56_N14_ALERT_KNOCK_RETARD  2  // Ignition timing retard / super-knock pre-ignition risk under boost (PID 0x0E)
#define R56_N14_ALERT_THERMOSTAT    3  // Map thermostat stuck-open (<74C) or rapid thermal runaway (0x1D0)
#define R56_N14_ALERT_IAT_HEATSOAK  4  // Intercooler heat-soak (IAT >= 56C under boost, PID 0x0F)
#define R56_N14_ALERT_CRITICAL_TEMP 5  // Critical coolant (>=115C), oil (>=130C), or overboost (>=1.35 bar)
#define R56_N14_ALERT_FUEL_TRIM     6  // Pre-CEL Fuel Trim Drift (|STFT+LTFT| >= 12%: Intake leak / PCV / O2, PID 0x06/07)
#define R56_N14_ALERT_BOOST_LEAK    7  // Diverter Valve (DV) / Wastegate Boost Pressure Leak (Actual < Expected - 0.28 bar)
#define R56_N14_ALERT_ALT_WHEEL     8  // Alternator Regulator (<13.1V running) or 4W ABS Wheel Speed Sensor Drift

// Recent CAN frame entry for the on-screen CAN Bus Monitor
typedef struct {
    uint32_t can_id;
    uint8_t  dlc;
    uint8_t  data[8];
    uint32_t rx_count;
    uint32_t last_seen_ms;
} r56_can_log_entry_t;

#define R56_CAN_LOG_MAX_IDS 14

// Complete R56 6MT Circuit & Street Telemetry State
typedef struct {
    // 1. Powertrain & 6MT Gear
    float    rpm;               // Engine RPM (0 - 7000)
    char     gear_char;         // 'N', '1', '2', '3', '4', '5', '6', 'R'
    uint8_t  gear_num;          // 0=N, 1..6=Gear, 7=Reverse
    bool     clutch_pressed;    // True when clutch pedal depressed (0x0A8)
    bool     reverse_engaged;   // True when reverse gear selected (0x3B0)
    float    engine_torque_nm;  // Actual DME torque in Nm (0x0A8)
    float    boost_bar;         // Relative turbo boost pressure in bar (-0.8 to +1.6)
    float    map_kpa;           // Manifold Absolute Pressure in kPa
    float    baro_kpa;          // Barometric pressure in kPa (default 101.3)
    float    ign_timing_deg;    // Ignition timing advance deg BTDC (PID 0x0E)

    // 2. Driver Inputs (Pedals & Steering)
    float    throttle_pct;      // Accelerator pedal opening (0 - 100%, 0x0AA)
    float    brake_pct;         // Brake hydraulic pressure / opening (0 - 100%, 0x19E)
    float    steering_deg;      // Steering wheel angle (-540 to +540 deg, 0x0C4)

    // 3. Chassis, G-Sensors & 4-Wheel Speeds
    float    speed_kmh;         // Vehicle speed km/h (0x1A0)
    float    wheel_fl_kmh;      // Front-Left wheel speed km/h (0x0CE)
    float    wheel_fr_kmh;      // Front-Right wheel speed km/h (0x0CE)
    float    wheel_rl_kmh;      // Rear-Left wheel speed km/h (0x0CE)
    float    wheel_rr_kmh;      // Rear-Right wheel speed km/h (0x0CE)
    float    lat_g;             // Lateral (cornering) G (-2.0 to +2.0 G, 0x1A0)
    float    lon_g;             // Longitudinal (accel/brake) G (-2.0 to +2.0 G, 0x1A0)
    float    yaw_rate_dps;      // Yaw rate deg/s (0x1A0)
    bool     dsc_active;        // DSC / ABS intervention flag (0x19E)

    // 4. Temperatures & Electrical
    float    coolant_c;         // Water temperature Celsius (0x1D0)
    float    oil_c;             // Oil temperature Celsius (0x1D0 / 0x7E8)
    float    iat_c;             // Intake Air Temperature Celsius (0x7E8 PID 0x0F)
    float    battery_v;         // Battery voltage Volts (0x3B4 / PID 0x42)

    // 5. Peak Hold Values
    float    peak_rpm;
    float    peak_boost_bar;
    float    peak_throttle_pct;
    float    peak_brake_pct;
    float    peak_coolant_c;
    float    peak_oil_c;
    float    peak_speed_kmh;
    float    peak_lat_g;
    float    peak_lon_g;

    // 6. System, Mode & SD Logger Status
    uint32_t total_rx_frames;
    uint32_t last_rx_ms;
    bool     can_connected;
    bool     listen_only_mode;
    bool     sim_mode;
    bool     playback_mode;     // True when replaying a recorded SD CSV log

    bool     sd_ready;
    bool     sd_recording;
    uint32_t sd_logged_rows;
    bool     has_direct_oil_temp; // True when real oil temp is received from 0x1D0, PID 0x5C, or UDS DID
    float    prev_speed_kmh;      // Previous speed sample for longitudinal G derivative
    uint32_t prev_speed_ms;       // Timestamp of previous speed sample

    r56_can_log_entry_t can_log[R56_CAN_LOG_MAX_IDS];
    uint8_t  can_log_count;

    // 7. MINI R56 N14B16A Predictive Engine Protection & Pre-CEL Sensor Diagnostics
    float    rail_press_mpa;     // Direct-Injection Fuel Rail Pressure in MPa (5.0 - 12.5 MPa, PID 0x23)
    float    target_rail_mpa;    // DME Target Fuel Rail Pressure in MPa based on RPM & Boost/Load
    float    peak_rail_mpa;      // Peak Fuel Rail Pressure in MPa
    float    hpfp_health_pct;    // HPFP pressure delivery efficiency (0 - 100%)
    float    stft_pct;           // Short-Term Fuel Trim Bank 1 % (-25 to +25%, PID 0x06)
    float    ltft_pct;           // Long-Term Fuel Trim Bank 1 % (-25 to +25%, PID 0x07)
    float    fuel_trim_sum_pct;  // Combined Fuel Trim (STFT + LTFT %) for pre-CEL air leak / PCV detection
    float    target_boost_bar;   // Expected turbo boost pressure in bar for DV / boost leak plausibility
    float    boost_dev_bar;      // Boost deviation (boost_bar - target_boost_bar) in bar
    float    wheel_spread_kmh;   // 4-Wheel speed spread during straight driving (ABS sensor / tire pressure check)
    float    knock_retard_deg;   // Estimated ignition timing retard under boost (deg)
    float    coolant_rate_cpm;   // Coolant temp rate of change (deg C / min)
    uint8_t  thermostat_state;   // 0=WARMUP, 1=NOMINAL (85-108C), 2=STUCK_OPEN (<74C), 3=RAPID_RISE
    uint8_t  n14_alert_code;     // Active R56_N14_ALERT_* code (confirmed >= 5s)
    uint16_t n14_confirmed_mask; // Bitmask of confirmed R56_N14_ALERT_* conditions (bit = 1 << code)
    uint8_t  n14_health_score;   // Composite N14 sensor & engine health score (0 - 100%)
    uint32_t alert_cond_since_ms[9]; // Per-alert continuous condition start timestamp (0 = inactive)
    bool     has_direct_rail_p;  // True when live PID 0x23 rail pressure is received
    bool     has_direct_trims;   // True when live PID 0x06/0x07 fuel trims are received
    uint32_t last_dme_ms;        // Last timestamp of DME broadcast frames (0x0A8/0x0AA/0x1D0)
    uint32_t last_dsc_ms;        // Last timestamp of DSC/ABS broadcast frames (0x19E/0x1A0/0x0CE)
    uint32_t last_obd_ms;        // Last timestamp of OBD-II PID response frames (0x7E8)

    // Freeze-Frame Snapshot captured automatically at first predictive / pre-CEL sensor anomaly
    bool     ff_captured;
    uint8_t  ff_alert_code;
    float    ff_rpm;
    float    ff_boost_bar;
    float    ff_rail_mpa;
    float    ff_trim_pct;
    float    ff_ign_deg;
    float    ff_coolant_c;
    float    ff_oil_c;
    uint32_t ff_timestamp_ms;

    // 8. N14B16A PCV Valve / Secondary Air (Vacuum Leak) & Idle Stability Monitor
    bool     idle_active;              // True while idling (450..1650 rpm, speed < 3 km/h, thr < 3%)
    float    idle_rpm_jitter;          // Idle RPM peak-to-peak instability over ~2.4s window (rpm)
    float    idle_map_kpa;             // Smoothed MAP pressure at idle (kPa)
    float    idle_trim_avg_pct;        // EMA of (STFT+LTFT) during idle (%)
    float    load_trim_avg_pct;        // EMA of (STFT+LTFT) under load/driving (%)
    float    vac_leak_delta_pct;       // idle_trim_avg_pct - load_trim_avg_pct (+ = vacuum/PCV leak signature)
    uint16_t idle_trim_samples;        // Accumulated idle trim samples
    uint16_t load_trim_samples;        // Accumulated load trim samples
    uint8_t  pcv_diag_state;           // 0=WAIT_OBD, 1=SEALED_OK, 2=WATCH, 3=VAC_LEAK_SUSPECT
    uint8_t  pcv_cand_state;           // Pending PCV state candidate for 5s persistence filter
    uint32_t pcv_cand_since_ms;        // Timestamp when pcv_cand_state started (0 = inactive)
    uint16_t idle_win_min_rpm[16];     // Sliding 2.4s (16 x 150ms) min RPM buckets
    uint16_t idle_win_max_rpm[16];     // Sliding 2.4s (16 x 150ms) max RPM buckets
    uint8_t  idle_win_idx;
    uint32_t idle_win_bucket_ms;
    uint32_t last_pcv_trim_sample_ms;
} r56_meter_state_t;

// Estimate 6MT Gear Position for R56 Cooper S (Getrag GS6-53BG)
// Ratios (RPM / Speed_kmh with standard 205/45R17 tire):
//   1st: ~112, 2nd: ~69, 3rd: ~46, 4th: ~35, 5th: ~29, 6th: ~24
static inline void r56_update_6mt_gear(r56_meter_state_t *st) {
    if (st->reverse_engaged) {
        st->gear_char = 'R';
        st->gear_num  = 7;
        return;
    }
    if (st->clutch_pressed || st->speed_kmh < 3.0f || st->rpm < 500.0f) {
        st->gear_char = 'N';
        st->gear_num  = 0;
        return;
    }
    float ratio = st->rpm / st->speed_kmh;
    if (ratio > 155.0f || ratio < 16.0f) {
        st->gear_char = 'N';
        st->gear_num  = 0;
    } else if (ratio >= 88.0f) {
        st->gear_char = '1';
        st->gear_num  = 1;
    } else if (ratio >= 56.0f) {
        st->gear_char = '2';
        st->gear_num  = 2;
    } else if (ratio >= 40.0f) {
        st->gear_char = '3';
        st->gear_num  = 3;
    } else if (ratio >= 31.8f) {
        st->gear_char = '4';
        st->gear_num  = 4;
    } else if (ratio >= 26.2f) {
        st->gear_char = '5';
        st->gear_num  = 5;
    } else {
        st->gear_char = '6';
        st->gear_num  = 6;
    }
}

static inline void r56_state_init(r56_meter_state_t *state, bool start_in_sim_mode) {
    state->rpm               = 0.0f;
    state->gear_char         = 'N';
    state->gear_num          = 0;
    state->clutch_pressed    = false;
    state->reverse_engaged   = false;
    state->engine_torque_nm  = 0.0f;
    state->boost_bar         = -0.65f;
    state->map_kpa           = 36.0f;
    state->baro_kpa          = 101.3f;
    state->ign_timing_deg    = 12.0f;

    state->throttle_pct      = 0.0f;
    state->brake_pct         = 0.0f;
    state->steering_deg      = 0.0f;

    state->speed_kmh         = 0.0f;
    state->wheel_fl_kmh      = 0.0f;
    state->wheel_fr_kmh      = 0.0f;
    state->wheel_rl_kmh      = 0.0f;
    state->wheel_rr_kmh      = 0.0f;
    state->lat_g             = 0.0f;
    state->lon_g             = 0.0f;
    state->yaw_rate_dps      = 0.0f;
    state->dsc_active        = false;

    state->coolant_c         = 25.0f;
    state->oil_c             = 25.0f;
    state->iat_c             = 28.0f;
    state->battery_v         = 14.1f;

    state->peak_rpm          = 0.0f;
    state->peak_boost_bar    = -0.65f;
    state->peak_throttle_pct = 0.0f;
    state->peak_brake_pct    = 0.0f;
    state->peak_coolant_c    = 25.0f;
    state->peak_oil_c        = 25.0f;
    state->peak_speed_kmh    = 0.0f;
    state->peak_lat_g        = 0.0f;
    state->peak_lon_g        = 0.0f;

    state->total_rx_frames   = 0;
    state->last_rx_ms        = 0;
    state->can_connected     = false;
    state->listen_only_mode  = true;
    state->sim_mode          = start_in_sim_mode;
    state->playback_mode     = false;

    state->sd_ready          = false;
    state->sd_recording      = false;
    state->sd_logged_rows    = 0;
    state->has_direct_oil_temp = false;
    state->prev_speed_kmh    = 0.0f;
    state->prev_speed_ms     = 0;
    state->can_log_count     = 0;

    state->rail_press_mpa    = 5.2f;
    state->target_rail_mpa   = 5.2f;
    state->peak_rail_mpa     = 5.2f;
    state->hpfp_health_pct   = 100.0f;
    state->stft_pct          = 0.8f;
    state->ltft_pct          = 1.2f;
    state->fuel_trim_sum_pct = 2.0f;
    state->target_boost_bar  = -0.65f;
    state->boost_dev_bar     = 0.0f;
    state->wheel_spread_kmh  = 0.2f;
    state->knock_retard_deg  = 0.0f;
    state->coolant_rate_cpm  = 0.0f;
    state->thermostat_state  = 1;
    state->n14_alert_code    = R56_N14_ALERT_NONE;
    state->n14_confirmed_mask = 0;
    state->n14_health_score  = 100;
    for (int i = 0; i < 9; i++) {
        state->alert_cond_since_ms[i] = 0;
    }
    state->has_direct_rail_p = false;
    state->has_direct_trims  = false;
    state->last_dme_ms       = 0;
    state->last_dsc_ms       = 0;
    state->last_obd_ms       = 0;

    state->ff_captured       = false;
    state->ff_alert_code     = R56_N14_ALERT_NONE;
    state->ff_rpm            = 0.0f;
    state->ff_boost_bar      = 0.0f;
    state->ff_rail_mpa       = 0.0f;
    state->ff_trim_pct       = 0.0f;
    state->ff_ign_deg        = 0.0f;
    state->ff_coolant_c      = 0.0f;
    state->ff_oil_c          = 0.0f;
    state->ff_timestamp_ms   = 0;

    state->idle_active             = false;
    state->idle_rpm_jitter         = 0.0f;
    state->idle_map_kpa            = 36.0f;
    state->idle_trim_avg_pct       = 0.0f;
    state->load_trim_avg_pct       = 0.0f;
    state->vac_leak_delta_pct      = 0.0f;
    state->idle_trim_samples       = 0;
    state->load_trim_samples       = 0;
    state->pcv_diag_state          = 0;
    state->pcv_cand_state          = 0;
    state->pcv_cand_since_ms       = 0;
    state->idle_win_idx            = 0;
    state->idle_win_bucket_ms      = 0;
    state->last_pcv_trim_sample_ms = 0;
    for (int i = 0; i < 16; i++) {
        state->idle_win_min_rpm[i] = 0xFFFF;
        state->idle_win_max_rpm[i] = 0;
    }
}

static inline void r56_state_reset_peaks(r56_meter_state_t *state) {
    state->peak_rpm          = state->rpm;
    state->peak_boost_bar    = state->boost_bar;
    state->peak_throttle_pct = state->throttle_pct;
    state->peak_brake_pct    = state->brake_pct;
    state->peak_coolant_c    = state->coolant_c;
    state->peak_oil_c        = state->oil_c;
    state->peak_speed_kmh    = state->speed_kmh;
    state->peak_lat_g        = fabsf(state->lat_g);
    state->peak_lon_g        = fabsf(state->lon_g);
    state->peak_rail_mpa     = state->rail_press_mpa;
    state->ff_captured       = false;
    state->ff_alert_code     = R56_N14_ALERT_NONE;
    state->n14_alert_code    = R56_N14_ALERT_NONE;
    state->n14_confirmed_mask = 0;
    state->n14_health_score  = 100;
    for (int i = 0; i < 9; i++) {
        state->alert_cond_since_ms[i] = 0;
    }

    state->idle_rpm_jitter   = 0.0f;
    state->idle_trim_avg_pct = 0.0f;
    state->load_trim_avg_pct = 0.0f;
    state->vac_leak_delta_pct = 0.0f;
    state->idle_trim_samples = 0;
    state->load_trim_samples = 0;
    state->pcv_cand_state    = state->pcv_diag_state;
    state->pcv_cand_since_ms = 0;
    for (int i = 0; i < 16; i++) {
        state->idle_win_min_rpm[i] = 0xFFFF;
        state->idle_win_max_rpm[i] = 0;
    }
}

static inline void r56_log_can_frame(r56_meter_state_t *state, uint32_t can_id, uint8_t dlc, const uint8_t *data, uint32_t now_ms) {
    int slot = -1;
    bool is_diag_resp = (can_id == R56_CAN_ID_OBD_RESP_DME);
    uint8_t diag_key  = (dlc >= 3) ? data[2] : 0;

    for (uint8_t i = 0; i < state->can_log_count; i++) {
        if (state->can_log[i].can_id == can_id) {
            if (!is_diag_resp || (state->can_log[i].dlc >= 3 && state->can_log[i].data[2] == diag_key)) {
                slot = i;
                break;
            }
        }
    }
    if (slot < 0) {
        if (state->can_log_count < R56_CAN_LOG_MAX_IDS) {
            slot = state->can_log_count++;
            state->can_log[slot].rx_count = 0;
        } else {
            slot = R56_CAN_LOG_MAX_IDS - 1;
            state->can_log[slot].rx_count = 0;
        }
        state->can_log[slot].can_id = can_id;
    }

    state->can_log[slot].dlc = dlc > 8 ? 8 : dlc;
    for (uint8_t b = 0; b < state->can_log[slot].dlc; b++) {
        state->can_log[slot].data[b] = data[b];
    }
    state->can_log[slot].rx_count++;
    state->can_log[slot].last_seen_ms = now_ms;
}

static inline void r56_update_peaks(r56_meter_state_t *state) {
    if (state->rpm > state->peak_rpm)                   state->peak_rpm = state->rpm;
    if (state->boost_bar > state->peak_boost_bar)       state->peak_boost_bar = state->boost_bar;
    if (state->throttle_pct > state->peak_throttle_pct) state->peak_throttle_pct = state->throttle_pct;
    if (state->brake_pct > state->peak_brake_pct)       state->peak_brake_pct = state->brake_pct;
    if (state->coolant_c > state->peak_coolant_c)       state->peak_coolant_c = state->coolant_c;
    if (state->oil_c > state->peak_oil_c)               state->peak_oil_c = state->oil_c;
    if (state->speed_kmh > state->peak_speed_kmh)       state->peak_speed_kmh = state->speed_kmh;
    if (fabsf(state->lat_g) > state->peak_lat_g)        state->peak_lat_g = fabsf(state->lat_g);
    if (fabsf(state->lon_g) > state->peak_lon_g)        state->peak_lon_g = fabsf(state->lon_g);
    if (state->rail_press_mpa > state->peak_rail_mpa)   state->peak_rail_mpa = state->rail_press_mpa;
}

// ============================================================================
// MINI R56 N14B16A Pre-CEL Sensor Plausibility & Engine Protection Supervisor
// Evaluates:
//   1. HPFP (High Pressure Fuel Pump) Rail Pressure Drop vs DME Target Map (PID 0x23)
//   2. Fuel Trim Drift (STFT + LTFT, PID 0x06/07) -> Intake air leak / PCV / O2 sensor
//   3. Turbo Boost Plausibility vs Expected Map -> Diverter Valve (DV) tear / boost leak
//   4. Map Thermostat Stuck-Open (<74C after warmup) & Water/Oil Temp Sensor Plausibility
//   5. Knock Timing Retard (PID 0x0E) & Intercooler IAT Heat-Soak (PID 0x0F)
//   6. Alternator Voltage Regulator (0x3B4/PID 0x42) & 4W ABS Wheel Speed Drift (0x0CE)
//   7. Automatic Freeze-Frame Snapshot on First Pre-CEL Anomaly
// ============================================================================
static inline void r56_evaluate_n14_engine_guard(r56_meter_state_t *st, uint32_t now_ms) {
    // 1. Compute DME Target Rail Pressure (5.0 MPa idle -> 12.2 MPa at full load/boost)
    // Note: Mechanical HPFP is camshaft-driven; during ACC / IG-ON / cranking (rpm < 450)
    // only the low-pressure tank lift pump primes (~0.45 MPa).
    const bool engine_running = (st->rpm >= 450.0f);
    if (engine_running) {
        float rpm_norm = (st->rpm - 750.0f) / 5750.0f;
        if (rpm_norm < 0.0f) rpm_norm = 0.0f;
        if (rpm_norm > 1.0f) rpm_norm = 1.0f;
        float load_norm = (st->boost_bar + 0.65f) / 1.95f;
        if (load_norm < 0.0f) load_norm = 0.0f;
        if (load_norm > 1.0f) load_norm = 1.0f;

        st->target_rail_mpa = 5.0f + rpm_norm * 4.4f + load_norm * 2.8f;
    } else {
        st->target_rail_mpa = 0.45f;
    }
    if (!st->has_direct_rail_p && !st->sim_mode) {
        st->rail_press_mpa = st->target_rail_mpa;
    }

    float hp_ratio = (!engine_running) ? 100.0f
                   : ((st->target_rail_mpa > 1.0f) ? ((st->rail_press_mpa / st->target_rail_mpa) * 100.0f) : 100.0f);
    if (hp_ratio < 0.0f)   hp_ratio = 0.0f;
    if (hp_ratio > 105.0f) hp_ratio = 105.0f;
    st->hpfp_health_pct = hp_ratio;

    // 2. Fuel Trim Plausibility (STFT + LTFT)
    st->fuel_trim_sum_pct = st->stft_pct + st->ltft_pct;

    // 3. Expected Turbo Boost vs Actual Boost (MINI R56 N14 Twin-Scroll K03 Model)
    if (st->throttle_pct > 45.0f && st->rpm > 2100.0f && !st->clutch_pressed) {
        float thr_factor = (st->throttle_pct - 45.0f) / 55.0f;
        float spool_factor = (st->rpm - 2100.0f) / 1100.0f;
        if (spool_factor > 1.0f) spool_factor = 1.0f;
        st->target_boost_bar = -0.20f + thr_factor * spool_factor * 1.38f;
    } else {
        st->target_boost_bar = -0.65f + (st->throttle_pct / 45.0f) * 0.45f;
    }
    st->boost_dev_bar = st->boost_bar - st->target_boost_bar;

    // 4. 4-Wheel Speed Sensor Plausibility during straight-line driving (ABS ring / tire pressure)
    if (fabsf(st->steering_deg) < 12.0f && st->speed_kmh > 15.0f && st->brake_pct < 5.0f && st->throttle_pct < 75.0f) {
        float w_min = st->wheel_fl_kmh;
        float w_max = st->wheel_fl_kmh;
        float ws[3] = { st->wheel_fr_kmh, st->wheel_rl_kmh, st->wheel_rr_kmh };
        for (int i = 0; i < 3; i++) {
            if (ws[i] < w_min) w_min = ws[i];
            if (ws[i] > w_max) w_max = ws[i];
        }
        st->wheel_spread_kmh = st->wheel_spread_kmh * 0.85f + (w_max - w_min) * 0.15f;
    } else if (st->speed_kmh < 5.0f) {
        st->wheel_spread_kmh = 0.0f;
    }

    // 5. Estimate Knock Timing Retard under Positive Boost
    if (st->boost_bar > 0.25f && st->rpm > 2800.0f) {
        float expected_min_ign = 5.0f + (st->rpm - 2800.0f) * 0.0018f - st->boost_bar * 2.2f;
        float retard = expected_min_ign - st->ign_timing_deg;
        st->knock_retard_deg = (retard > 0.0f) ? retard : 0.0f;
    } else {
        st->knock_retard_deg = 0.0f;
    }

    // 6. Thermostat State Assessment
    if (st->coolant_c >= 113.0f) {
        st->thermostat_state = 3; // Rapid thermal rise / overheat
    } else if (st->coolant_c < 74.0f && st->oil_c > 80.0f) {
        st->thermostat_state = 2; // Thermostat stuck open (oil warm, water overcooled)
    } else if (st->coolant_c < 75.0f) {
        st->thermostat_state = 0; // Warmup phase
    } else {
        st->thermostat_state = 1; // Nominal (80 - 108 C)
    }

    // 6b. N14 PCV Valve / Secondary Air (Vacuum Leak) & Idle Stability Assessment
    bool is_idle = (st->rpm >= 300.0f && st->rpm <= 1850.0f && st->speed_kmh < 3.0f && st->throttle_pct < 3.0f);
    if (is_idle) {
        uint16_t rpm_u = (uint16_t)roundf(st->rpm);
        if (!st->idle_active) {
            for (int i = 0; i < 16; i++) {
                st->idle_win_min_rpm[i] = 0xFFFF;
                st->idle_win_max_rpm[i] = 0;
            }
            st->idle_win_idx       = 0;
            st->idle_win_bucket_ms = now_ms;
            st->idle_win_min_rpm[0] = rpm_u;
            st->idle_win_max_rpm[0] = rpm_u;
            st->idle_active        = true;
        } else {
            if (now_ms - st->idle_win_bucket_ms >= 150) {
                st->idle_win_idx = (uint8_t)((st->idle_win_idx + 1) & 0x0F);
                st->idle_win_min_rpm[st->idle_win_idx] = rpm_u;
                st->idle_win_max_rpm[st->idle_win_idx] = rpm_u;
                st->idle_win_bucket_ms = now_ms;
            } else {
                uint8_t idx = st->idle_win_idx;
                if (rpm_u < st->idle_win_min_rpm[idx]) st->idle_win_min_rpm[idx] = rpm_u;
                if (rpm_u > st->idle_win_max_rpm[idx]) st->idle_win_max_rpm[idx] = rpm_u;
            }
        }
        uint16_t g_min = 0xFFFF, g_max = 0;
        for (int i = 0; i < 16; i++) {
            if (st->idle_win_max_rpm[i] > 0) {
                if (st->idle_win_min_rpm[i] < g_min) g_min = st->idle_win_min_rpm[i];
                if (st->idle_win_max_rpm[i] > g_max) g_max = st->idle_win_max_rpm[i];
            }
        }
        st->idle_rpm_jitter = (g_max >= g_min) ? (float)(g_max - g_min) : 0.0f;
    } else {
        st->idle_active = false;
    }

    if ((st->has_direct_trims || st->sim_mode) && (now_ms - st->last_pcv_trim_sample_ms >= 250)) {
        st->last_pcv_trim_sample_ms = now_ms;
        if (is_idle) {
            if (st->idle_trim_samples == 0) {
                st->idle_trim_avg_pct = st->fuel_trim_sum_pct;
                st->idle_map_kpa      = st->map_kpa;
            } else {
                st->idle_trim_avg_pct = st->idle_trim_avg_pct * 0.88f + st->fuel_trim_sum_pct * 0.12f;
                st->idle_map_kpa      = st->idle_map_kpa * 0.85f + st->map_kpa * 0.15f;
            }
            if (st->idle_trim_samples < 60000) st->idle_trim_samples++;
        } else if (st->rpm >= 1500.0f && (st->throttle_pct >= 10.0f || st->speed_kmh >= 15.0f || st->boost_bar >= -0.25f)) {
            if (st->load_trim_samples == 0) {
                st->load_trim_avg_pct = st->fuel_trim_sum_pct;
            } else {
                st->load_trim_avg_pct = st->load_trim_avg_pct * 0.88f + st->fuel_trim_sum_pct * 0.12f;
            }
            if (st->load_trim_samples < 60000) st->load_trim_samples++;
        }
    }

    st->vac_leak_delta_pct = (st->idle_trim_samples > 0 && st->load_trim_samples > 0)
                           ? (st->idle_trim_avg_pct - st->load_trim_avg_pct)
                           : 0.0f;

    if (!st->has_direct_trims && !st->sim_mode) {
        st->pcv_diag_state    = 0; // Waiting for OBD 0x06/0x07 Fuel Trim PIDs
        st->pcv_cand_state    = 0;
        st->pcv_cand_since_ms = 0;
    } else {
        float trim_ref       = st->idle_active ? st->fuel_trim_sum_pct
                             : (st->idle_trim_samples > 0 ? st->idle_trim_avg_pct : st->fuel_trim_sum_pct);
        bool  high_vac_delta = (st->idle_trim_samples > 0 && st->load_trim_samples > 0 && st->vac_leak_delta_pct >= 6.0f);
        bool  hunting        = (st->idle_rpm_jitter >= 75.0f);
        bool  weak_vac       = (st->idle_map_kpa >= 44.0f && st->idle_trim_samples > 0);
        uint8_t raw_pcv = 1; // Sealed / nominal
        if (trim_ref >= 13.0f || (trim_ref >= 8.5f && (high_vac_delta || hunting || weak_vac))) {
            raw_pcv = 3; // Strong PCV / secondary air vacuum leak signature
        } else if (trim_ref >= 6.0f || high_vac_delta || (st->idle_active && hunting) || weak_vac) {
            raw_pcv = 2; // Watch: moderate lean trim, vacuum drift, or idle instability
        }

        if (st->pcv_diag_state == 0) {
            st->pcv_diag_state = 1; // Enter nominal first; abnormal state must persist >= 5s
        }
        if (raw_pcv == st->pcv_diag_state) {
            st->pcv_cand_state    = raw_pcv;
            st->pcv_cand_since_ms = 0;
        } else {
            if (raw_pcv != st->pcv_cand_state || st->pcv_cand_since_ms == 0) {
                st->pcv_cand_state    = raw_pcv;
                st->pcv_cand_since_ms = (now_ms != 0) ? now_ms : 1U;
            }
            const uint32_t hold_ms = (raw_pcv >= 2) ? R56_N14_ALERT_HOLD_MS : 1500UL;
            if ((uint32_t)(now_ms - st->pcv_cand_since_ms) >= hold_ms) {
                st->pcv_diag_state    = raw_pcv;
                st->pcv_cand_since_ms = 0;
            }
        }
    }

    // 7. Priority Alert Classification & Composite Health Score (0 - 100)
    // Require each abnormal condition to persist continuously for R56_N14_ALERT_HOLD_MS (5s)
    // so transient spikes / PID polling phase skew do not fire noisy alarms.
    bool raw_cond[9] = { false };
    raw_cond[R56_N14_ALERT_CRITICAL_TEMP] = (st->coolant_c >= R56_WARN_COOLANT_CRIT_C || st->oil_c >= R56_WARN_OIL_CRIT_C || st->boost_bar >= R56_WARN_BOOST_CRIT_BAR);
    raw_cond[R56_N14_ALERT_HPFP_DROP]     = (engine_running && (st->rail_press_mpa < st->target_rail_mpa * 0.78f || st->rail_press_mpa < 3.8f));
    raw_cond[R56_N14_ALERT_KNOCK_RETARD]  = (st->knock_retard_deg >= 3.0f);
    raw_cond[R56_N14_ALERT_FUEL_TRIM]     = (fabsf(st->fuel_trim_sum_pct) >= 12.0f);
    raw_cond[R56_N14_ALERT_BOOST_LEAK]    = (st->throttle_pct > 65.0f && st->rpm > 2800.0f && !st->clutch_pressed && st->boost_dev_bar <= -0.38f);
    raw_cond[R56_N14_ALERT_THERMOSTAT]    = (st->thermostat_state == 2 || st->thermostat_state == 3);
    raw_cond[R56_N14_ALERT_IAT_HEATSOAK]  = (st->iat_c >= 56.0f);
    raw_cond[R56_N14_ALERT_ALT_WHEEL]     = ((st->rpm > 700.0f && (st->battery_v < 13.1f || st->battery_v > 15.1f)) || st->wheel_spread_kmh >= 2.2f);

    uint16_t confirmed_mask = 0;
    for (int code = 1; code <= 8; code++) {
        if (raw_cond[code]) {
            if (st->alert_cond_since_ms[code] == 0) {
                st->alert_cond_since_ms[code] = (now_ms != 0) ? now_ms : 1U;
            }
            if ((uint32_t)(now_ms - st->alert_cond_since_ms[code]) >= R56_N14_ALERT_HOLD_MS) {
                confirmed_mask |= (uint16_t)(1U << code);
            }
        } else {
            st->alert_cond_since_ms[code] = 0;
        }
    }

    int score = 100;
    uint8_t alert = R56_N14_ALERT_NONE;

    if (confirmed_mask & (1U << R56_N14_ALERT_CRITICAL_TEMP)) {
        alert = R56_N14_ALERT_CRITICAL_TEMP;
        score -= 45;
    }
    if (confirmed_mask & (1U << R56_N14_ALERT_HPFP_DROP)) {
        if (alert == R56_N14_ALERT_NONE) alert = R56_N14_ALERT_HPFP_DROP;
        score -= (int)((100.0f - st->hpfp_health_pct) * 1.4f);
    }
    if (confirmed_mask & (1U << R56_N14_ALERT_KNOCK_RETARD)) {
        if (alert == R56_N14_ALERT_NONE) alert = R56_N14_ALERT_KNOCK_RETARD;
        score -= (int)(st->knock_retard_deg * 5.0f);
    }
    if (confirmed_mask & (1U << R56_N14_ALERT_FUEL_TRIM)) {
        if (alert == R56_N14_ALERT_NONE) alert = R56_N14_ALERT_FUEL_TRIM;
        score -= (int)(fabsf(st->fuel_trim_sum_pct) * 1.2f);
    }
    if (confirmed_mask & (1U << R56_N14_ALERT_BOOST_LEAK)) {
        if (alert == R56_N14_ALERT_NONE) alert = R56_N14_ALERT_BOOST_LEAK;
        score -= 18;
    }
    if (confirmed_mask & (1U << R56_N14_ALERT_THERMOSTAT)) {
        if (alert == R56_N14_ALERT_NONE) alert = R56_N14_ALERT_THERMOSTAT;
        score -= 22;
    }
    if (confirmed_mask & (1U << R56_N14_ALERT_IAT_HEATSOAK)) {
        if (alert == R56_N14_ALERT_NONE) alert = R56_N14_ALERT_IAT_HEATSOAK;
        score -= (int)((st->iat_c - 50.0f) * 2.0f);
    }
    if (confirmed_mask & (1U << R56_N14_ALERT_ALT_WHEEL)) {
        if (alert == R56_N14_ALERT_NONE) alert = R56_N14_ALERT_ALT_WHEEL;
        score -= 15;
    }

    if (score < 10)  score = 10;
    if (score > 100) score = 100;
    st->n14_confirmed_mask = confirmed_mask;
    st->n14_health_score   = (uint8_t)score;
    st->n14_alert_code     = alert;

    // 8. Capture Freeze-Frame on First Pre-CEL / Predictive Anomaly
    if (alert != R56_N14_ALERT_NONE && (!st->ff_captured || alert < st->ff_alert_code)) {
        st->ff_captured     = true;
        st->ff_alert_code   = alert;
        st->ff_rpm          = st->rpm;
        st->ff_boost_bar    = st->boost_bar;
        st->ff_rail_mpa     = st->rail_press_mpa;
        st->ff_trim_pct     = st->fuel_trim_sum_pct;
        st->ff_ign_deg      = st->ign_timing_deg;
        st->ff_coolant_c    = st->coolant_c;
        st->ff_oil_c        = st->oil_c;
        st->ff_timestamp_ms = now_ms;
    }
}

// Decode a single R56 PT-CAN / D-CAN OBD-II CAN frame
static inline void r56_decode_can_frame(
    r56_meter_state_t *state,
    uint32_t can_id,
    uint8_t dlc,
    const uint8_t *data,
    uint32_t now_ms
) {
    state->total_rx_frames++;
    state->last_rx_ms = now_ms;
    state->can_connected = true;

    r56_log_can_frame(state, can_id, dlc, data, now_ms);

    switch (can_id) {
        case R56_CAN_ID_TORQUE_CLUTCH: // 0x0A8 (100Hz: Torque & Clutch Switch)
            state->last_dme_ms = now_ms;
            if (dlc >= 6) {
                int16_t raw_trq = (int16_t)((data[2] << 8) | data[1]);
                state->engine_torque_nm = (float)(raw_trq >> 4) * 0.5f;
                state->clutch_pressed   = ((data[5] & 0x01) != 0); // bit 0: 0x5D=pressed(1), 0x5C=released(0)
                r56_update_6mt_gear(state);
            }
            break;

        case R56_CAN_ID_TORQUE_RPM: // 0x0AA (100Hz: RPM & Accel Pedal)
            state->last_dme_ms = now_ms;
            if (dlc >= 6) {
                uint16_t raw_rpm = (uint16_t)((data[5] << 8) | data[4]);
                state->rpm = (float)raw_rpm * 0.25f;
                state->throttle_pct = ((float)data[3] / 254.0f) * 100.0f;
                if (state->throttle_pct > 100.0f) state->throttle_pct = 100.0f;
                r56_update_6mt_gear(state);
            }
            break;

        case R56_CAN_ID_STEERING_ANGLE: // 0x0C4 (100Hz: Steering Angle)
            if (dlc >= 2) {
                int16_t raw_steer = (int16_t)((data[1] << 8) | data[0]);
                state->steering_deg = (float)raw_steer * 0.04395f;
            }
            break;

        case R56_CAN_ID_WHEEL_SPEEDS: // 0x0CE (50Hz: 4-Wheel Individual Speeds)
            state->last_dsc_ms = now_ms;
            if (dlc >= 8) {
                uint16_t raw_fl = (uint16_t)((data[1] << 8) | data[0]);
                uint16_t raw_fr = (uint16_t)((data[3] << 8) | data[2]);
                uint16_t raw_rl = (uint16_t)((data[5] << 8) | data[4]);
                uint16_t raw_rr = (uint16_t)((data[7] << 8) | data[6]);
                state->wheel_fl_kmh = (float)raw_fl * 0.0625f;
                state->wheel_fr_kmh = (float)raw_fr * 0.0625f;
                state->wheel_rl_kmh = (float)raw_rl * 0.0625f;
                state->wheel_rr_kmh = (float)raw_rr * 0.0625f;

                // In live car mode, compute lateral G & yaw rate from 4-wheel speeds & steering kinematics
                if (!state->sim_mode) {
                    float v_left_mps  = ((state->wheel_fl_kmh + state->wheel_rl_kmh) * 0.5f) / 3.6f;
                    float v_right_mps = ((state->wheel_fr_kmh + state->wheel_rr_kmh) * 0.5f) / 3.6f;
                    float v_avg_mps   = (v_left_mps + v_right_mps) * 0.5f;
                    if (v_avg_mps < 0.4f) {
                        state->lat_g        = 0.0f;
                        state->yaw_rate_dps = 0.0f;
                    } else {
                        // MINI R56 track width = 1.459m, wheelbase = 2.467m, steering ratio = 14.1:1
                        float yaw_wheel_rad_s = (v_right_mps - v_left_mps) / 1.459f;
                        float lat_g_wheel     = (v_avg_mps * yaw_wheel_rad_s) / 9.80665f;
                        float road_wheel_rad  = (state->steering_deg / 14.1f) * 0.01745329f;
                        float lat_g_steer     = (v_avg_mps * v_avg_mps * tanf(road_wheel_rad) / 2.467f) / 9.80665f;
                        float lat_g_est       = (fabsf(state->steering_deg) > 0.5f)
                                              ? (lat_g_steer * 0.65f + lat_g_wheel * 0.35f)
                                              : lat_g_wheel;
                        if (lat_g_est >  1.8f) lat_g_est =  1.8f;
                        if (lat_g_est < -1.8f) lat_g_est = -1.8f;
                        state->lat_g        = state->lat_g * 0.70f + lat_g_est * 0.30f;
                        state->yaw_rate_dps = yaw_wheel_rad_s * 57.29578f;
                    }
                }
            }
            break;

        case R56_CAN_ID_DSC_BRAKE: // 0x19E (50Hz: DSC Brake Pressure & Intervention)
            if (dlc >= 7) {
                state->dsc_active = ((data[0] & 0x04) != 0);
                // R56 MK60E5 DSC: Byte 6 is hydraulic master cylinder pressure in bar (0..90 bar normal max).
                // Scale 0..90 bar -> 0..100% so full firm braking reaches 100% (with 1-2 raw LSB deadzone).
                float raw_brk = (data[6] > 1) ? (float)(data[6] - 1) : 0.0f;
                state->brake_pct = (raw_brk / 90.0f) * 100.0f;
                if (state->brake_pct > 100.0f) state->brake_pct = 100.0f;
            }
            break;

        case R56_CAN_ID_SPEED_ACCEL_G: // 0x1A0 (50Hz: Vehicle Speed, Lon/Lat G, Yaw)
            if (dlc >= 7) {
                uint16_t raw_spd = (uint16_t)(((data[1] & 0x0F) << 8) | data[0]);
                float spd_kmh = (float)raw_spd * 0.1f;
                if (spd_kmh < 0.0f)   spd_kmh = 0.0f;
                if (spd_kmh > 300.0f) spd_kmh = 300.0f;

                bool is_sim_frame = state->sim_mode ||
                    (data[4] == 0 && data[5] == 0 && data[6] == 0 && (dlc < 8 || data[7] == 0) &&
                     data[2] >= 40 && data[2] <= 216 && data[3] >= 40 && data[3] <= 216);

                if (is_sim_frame) {
                    // Demo / Bench Simulator frame (signed 8-bit centered around 128, 0.02G per LSB)
                    state->lon_g = ((float)((int16_t)data[2] - 128)) * 0.02f;
                    state->lat_g = ((float)((int16_t)data[3] - 128)) * 0.02f;
                    int16_t raw_yaw = (int16_t)((data[6] << 8) | data[5]);
                    state->yaw_rate_dps = (float)raw_yaw * 0.05f;
                } else {
                    // Live R56 PT-CAN 0x1A0: compute longitudinal G from smooth speed derivative
                    if (spd_kmh < 1.0f) {
                        state->lon_g = 0.0f;
                        state->lat_g = 0.0f;
                        state->yaw_rate_dps = 0.0f;
                    } else if (state->prev_speed_ms > 0 && now_ms > state->prev_speed_ms) {
                        uint32_t dt_ms = now_ms - state->prev_speed_ms;
                        if (dt_ms >= 8 && dt_ms <= 500) {
                            float dv_mps = (spd_kmh - state->prev_speed_kmh) / 3.6f;
                            float dt_s   = (float)dt_ms * 0.001f;
                            float inst_g = (dv_mps / dt_s) / 9.80665f;
                            if (inst_g >= -1.8f && inst_g <= 1.8f) {
                                state->lon_g = state->lon_g * 0.75f + inst_g * 0.25f;
                            }
                            if (fabsf(state->lon_g) < 0.015f) state->lon_g = 0.0f;
                        }
                        // Fallback kinematic lateral G if 0x0CE wheel speeds are not present
                        if (state->wheel_fl_kmh < 0.5f && state->wheel_fr_kmh < 0.5f) {
                            float v_mps = spd_kmh / 3.6f;
                            float road_wheel_rad = (state->steering_deg / 14.1f) * 0.01745329f;
                            float lat_g_steer = (v_mps * v_mps * tanf(road_wheel_rad) / 2.467f) / 9.80665f;
                            if (lat_g_steer >  1.8f) lat_g_steer =  1.8f;
                            if (lat_g_steer < -1.8f) lat_g_steer = -1.8f;
                            state->lat_g = state->lat_g * 0.75f + lat_g_steer * 0.25f;
                        }
                    }
                    state->prev_speed_kmh = spd_kmh;
                    state->prev_speed_ms  = now_ms;
                }
                state->speed_kmh = spd_kmh;
                r56_update_6mt_gear(state);
            }
            break;

        case R56_CAN_ID_ENGINE_TEMP: // 0x1D0 (10-50Hz: Coolant & Oil Temp)
            if (dlc >= 2) {
                state->coolant_c = (float)data[0] - 48.0f;
                if (data[1] != 0xFF && data[1] > 0) {
                    state->oil_c = (float)data[1] - 48.0f;
                    state->has_direct_oil_temp = true;
                } else if (!state->has_direct_oil_temp) {
                    float load_heat = (state->rpm > 3500.0f) ? ((state->rpm - 3500.0f) * 0.003f) : 0.0f;
                    float boost_heat = (state->boost_bar > 0.0f) ? (state->boost_bar * 4.5f) : 0.0f;
                    float target_oil = state->coolant_c + 5.0f + load_heat + boost_heat;
                    if (state->oil_c <= 25.5f) {
                        state->oil_c = state->coolant_c;
                    } else {
                        state->oil_c = state->oil_c * 0.88f + target_oil * 0.12f;
                    }
                }
            }
            break;

        case R56_CAN_ID_REVERSE_STATUS: // 0x3B0 (5Hz: Reverse Gear)
            if (dlc >= 1) {
                // BMW / MINI 0x3B0 Byte 0:
                //   0xFE = Reverse ENGAGED
                //   0xFD = Reverse DISENGAGED (Forward / Neutral)
                state->reverse_engaged = (data[0] == 0xFE);
                r56_update_6mt_gear(state);
            }
            break;

        case R56_CAN_ID_BATTERY_STATUS: // 0x3B4 (1Hz: Battery Voltage)
            if (dlc >= 2) {
                // BMW / MINI 0x3B4 Bytes 0-1:
                // 0xFFFF indicates unequipped / invalid / unavailable on this bus
                if (data[0] == 0xFF && data[1] == 0xFF) {
                    break;
                }
                uint16_t raw10 = (uint16_t)(((data[1] & 0x03) << 8) | data[0]);
                float v = (float)raw10 / 68.0f;
                if (v >= 8.0f && v <= 18.0f) {
                    state->battery_v = v;
                } else {
                    uint16_t raw12 = (uint16_t)(((data[1] & 0x0F) << 8) | data[0]);
                    float v12 = (float)raw12 / 68.0f;
                    if (v12 >= 8.0f && v12 <= 18.0f) {
                        state->battery_v = v12;
                    }
                }
            }
            break;

        case R56_CAN_ID_OBD_RESP_DME: // 0x7E8 (Standard ISO 15765-4 OBD-II DME Response on PT-CAN)
            state->last_obd_ms = now_ms;
            if (dlc >= 4 && data[1] == 0x41) {
                uint8_t pid = data[2];
                uint8_t A = (3 < dlc) ? data[3] : 0;
                uint8_t B = (4 < dlc) ? data[4] : 0;

                switch (pid) {
                    case 0x06: // Short-Term Fuel Trim Bank 1 (1 byte: (A-128)*100/128 %)
                        state->stft_pct = ((float)A - 128.0f) * (100.0f / 128.0f);
                        state->has_direct_trims = true;
                        break;

                    case 0x07: // Long-Term Fuel Trim Bank 1 (1 byte: (A-128)*100/128 %)
                        state->ltft_pct = ((float)A - 128.0f) * (100.0f / 128.0f);
                        state->has_direct_trims = true;
                        break;

                    case 0x0B: // Intake Manifold Absolute Pressure (1 byte: kPa)
                        state->map_kpa   = (float)A;
                        state->boost_bar = (state->map_kpa - state->baro_kpa) * 0.01f;
                        break;

                    case 0x0F: // Intake Air Temperature (1 byte: A - 40 C)
                        state->iat_c = (float)A - 40.0f;
                        break;

                    case 0x0E: // Ignition Timing Advance (1 byte: A/2 - 64 deg)
                        state->ign_timing_deg = ((float)A * 0.5f) - 64.0f;
                        break;

                    case 0x33: // Barometric Pressure (1 byte: kPa)
                        if (A >= 70 && A <= 115) {
                            state->baro_kpa = (float)A;
                        }
                        break;

                    case 0x5C: // Engine Oil Temperature fallback (1 byte: A - 40 C)
                        if (A != 0xFF && A > 0) {
                            state->oil_c = (float)A - 40.0f;
                            state->has_direct_oil_temp = true;
                        }
                        break;

                    case 0x0C: // Engine RPM fallback
                        if (4 < dlc) {
                            uint16_t raw_rpm = (uint16_t)((A << 8) | B);
                            state->rpm = (float)raw_rpm * 0.25f;
                            r56_update_6mt_gear(state);
                        }
                        break;

                    case 0x42: // Control Module Voltage (2 bytes: ((A*256)+B)/1000 Volts)
                        if (4 < dlc) {
                            float v_ecu = (float)((A << 8) | B) / 1000.0f;
                            if (v_ecu >= 8.0f && v_ecu <= 18.0f) {
                                state->battery_v = v_ecu;
                            }
                        }
                        break;

                    case 0x23: // Fuel Rail Gauge Pressure (Direct Injection HPFP: ((A*256)+B)*10 kPa -> 0.01 MPa)
                        if (4 < dlc) {
                            float rail_mpa = (float)((A << 8) | B) * 0.01f;
                            if (rail_mpa >= 0.1f && rail_mpa <= 25.0f) {
                                state->rail_press_mpa = rail_mpa;
                                state->has_direct_rail_p = true;
                            }
                        }
                        break;

                    default:
                        break;
                }
            }
            break;

        default:
            break;
    }

    r56_evaluate_n14_engine_guard(state, now_ms);
    r56_update_peaks(state);
}

static inline void r56_build_obd_pid_request(uint8_t pid, uint32_t *out_id, uint8_t *out_dlc, uint8_t out_data[8]) {
    *out_id  = R56_CAN_ID_OBD_REQ;
    *out_dlc = 8;
    out_data[0] = 0x02;
    out_data[1] = 0x01;
    out_data[2] = pid;
    out_data[3] = 0x00;
    out_data[4] = 0x00;
    out_data[5] = 0x00;
    out_data[6] = 0x00;
    out_data[7] = 0x00;
}

#ifdef __cplusplus
}
#endif

#endif // R56_CAN_DECODER_H
