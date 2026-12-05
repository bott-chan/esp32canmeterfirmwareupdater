#ifndef RX8_CAN_DECODER_H
#define RX8_CAN_DECODER_H

#include <stdint.h>
#include <stdbool.h>
#include <math.h>

#ifdef __cplusplus
extern "C" {
#endif

// ============================================================================
// Mazda RX-8 SE3P (Chuki / 13B-MSP RENESIS / 6MT) HS-CAN Definitions (500kbps)
// Intercepted passively from OBD-II Connector Pin 6 (CAN-H) & Pin 14 (CAN-L)
// ============================================================================
#define RX8_CAN_ID_DSC_DYNAMICS   0x075  // 50Hz:  DSC Yaw Rate, Lateral G, Longitudinal G
#define RX8_CAN_ID_DSC_BRAKE      0x076  // 50Hz:  DSC Brake Pressure & Steering / Dynamics
#define RX8_CAN_ID_PCM_RPM_SPD    0x201  // 100Hz: RPM (B0-B1), Vehicle Speed (B4-B5), Accel Pedal (B6)
#define RX8_CAN_ID_DSC_STATUS     0x212  // 50Hz:  ABS / DSC / TCS Status & Brake Switch
#define RX8_CAN_ID_PCM_SWITCHES   0x231  // 50Hz:  Clutch, Brake, Neutral & Reverse Switches
#define RX8_CAN_ID_EPS_STATUS     0x240  // 50Hz:  Electric Power Steering Torque / Status
#define RX8_CAN_ID_CLUSTER_TEMP   0x420  // 10Hz:  Coolant Temp (B0), Oil Press Switch (B4), Warnings
#define RX8_CAN_ID_WHEEL_SPEEDS   0x4B0  // 50Hz:  4-Wheel Individual Speeds FL, FR, RL, RR (B0-B7)
#define RX8_CAN_ID_STEERING_081   0x081  // 50Hz:  RX-8 Steering Angle Sensor (B2-B3 signed int16)
#define RX8_CAN_ID_STEERING_ANGLE 0x4B1  // 50Hz:  Steering Wheel Angle (B0-B1 signed 0.1 deg)
#define RX8_CAN_ID_BODY_STATUS    0x620  // 10Hz:  Body / Alternator / Battery Status

// OBD-II / UDS Request & Response IDs (HS-CAN 500kbps)
#define RX8_CAN_ID_OBD_REQ        0x7DF  // Standard OBD-II Functional Broadcast Request
#define RX8_CAN_ID_OBD_REQ_PCM    0x7E0  // Standard OBD-II Physical PCM Request
#define RX8_CAN_ID_OBD_RESP_PCM   0x7E8  // Standard OBD-II Physical PCM Response

// Warning Thresholds tailored for Mazda RX-8 13B-MSP RENESIS Rotary Circuit Driving
#define RX8_WARN_COOLANT_WARN_C   98.0f
#define RX8_WARN_COOLANT_CRIT_C   105.0f
#define RX8_WARN_OIL_WARN_C       115.0f
#define RX8_WARN_OIL_CRIT_C       125.0f
#define RX8_WARN_IAT_WARN_C       55.0f
#define RX8_WARN_IAT_CRIT_C       65.0f
#define RX8_WARN_VAC_WARN_BAR     0.05f
#define RX8_WARN_VAC_CRIT_BAR     0.20f
// AT Chassis + 6MT Swap Shift Indicators (AT PCM fuel cut ~7,500rpm, Power Peak ~7,200rpm)
#define RX8_SHIFT_RPM_START       5800  // First green LED begins illuminating
#define RX8_SHIFT_RPM_GREEN       6200  // Full green LEDs lit
#define RX8_SHIFT_RPM_YELLOW      6800  // Yellow powerband warning
#define RX8_R35_SHIFT_PILL_RPM    6900  // R35 MFD SHIFT indicator threshold
#define RX8_SHIFT_RPM_RED_FLASH   7200  // Red flash shift-up warning (before 7,500rpm fuel cut)
#define RX8_COLD_COOLANT_LIMIT_C  70.0f // Cold rotary engine threshold
#define RX8_COLD_SHIFT_START      4800  // Cold mode shift light starts
#define RX8_COLD_SHIFT_RPM        5500  // Cold mode max safe RPM limit
#define RX8_REV_LIMIT_RPM         7500  // Base AT PCM fuel cut / rev limit (4-port 13B-MSP)
#define RX8_MAX_RPM               9000  // Gauge max display scale (Matches Defi DSDF 0-9 scale)

// Recent CAN frame entry for the on-screen CAN Bus Monitor
typedef struct {
    uint32_t can_id;
    uint8_t  dlc;
    uint8_t  data[8];
    uint32_t rx_count;
    uint32_t last_seen_ms;
} rx8_can_log_entry_t;

#define RX8_CAN_LOG_MAX_IDS 14

// Complete RX-8 SE3P 6MT Circuit & Street Telemetry State
typedef struct {
    // 1. Powertrain & 6MT Gear (13B-MSP RENESIS)
    float    rpm;
    char     gear_char;
    uint8_t  gear_num;
    bool     clutch_pressed;
    bool     reverse_engaged;
    float    engine_torque_nm;
    float    boost_bar;
    float    map_kpa;
    float    baro_kpa;
    float    ign_timing_deg;

    // 2. Driver Inputs (Pedals & Steering)
    float    throttle_pct;
    float    brake_pct;
    bool     brake_pressed;
    float    steering_deg;

    // 3. Chassis Dynamics & 4-Wheel Speeds (DSC / ABS)
    float    speed_kmh;
    float    lat_g;
    float    lon_g;
    float    yaw_rate_dps;
    float    wheel_fl_kmh;
    float    wheel_fr_kmh;
    float    wheel_rl_kmh;
    float    wheel_rr_kmh;
    bool     dsc_active;

    // 4. Temperatures & Electrical
    float    coolant_c;
    float    oil_c;
    float    iat_c;
    float    battery_v;

    // 5. Peak Hold Records
    float    peak_rpm;
    float    peak_boost_bar;
    float    peak_map_kpa;
    float    peak_throttle_pct;
    float    peak_brake_pct;
    float    peak_coolant_c;
    float    peak_oil_c;
    float    peak_iat_c;
    float    peak_speed_kmh;
    float    peak_steer_deg;
    float    peak_lat_g;
    float    peak_lon_g;
    float    peak_torque_nm;
    float    peak_ign_deg;
    float    peak_slip_kmh;

    // 6. Bus Diagnostics, Logger & Mode Flags
    uint32_t total_rx_frames;
    uint32_t last_rx_ms;
    uint32_t prev_speed_ms;
    float    prev_speed_kmh;
    bool     has_native_g_sensor;
    bool     has_obd_coolant;
    bool     has_obd_oil;
    bool     has_obd_map;
    bool     sim_mode;
    bool     playback_mode;
    bool     listen_only_mode;
    bool     sd_ready;
    bool     sd_mounted;
    bool     sd_recording;
    uint32_t sd_logged_rows;
    rx8_can_log_entry_t can_log[RX8_CAN_LOG_MAX_IDS];
} rx8_meter_state_t;


// Initialize RX-8 SE3P state
static inline void rx8_state_init(rx8_meter_state_t *st, bool start_in_sim) {
    for (unsigned int i = 0; i < sizeof(rx8_meter_state_t); ++i) {
        ((uint8_t *)st)[i] = 0;
    }
    st->gear_char        = 'N';
    st->gear_num         = 0;
    st->baro_kpa         = 101.3f;
    st->map_kpa          = 34.0f;
    st->boost_bar        = -0.67f;
    st->coolant_c        = 86.0f;
    st->oil_c            = 92.0f;
    st->iat_c            = 32.0f;
    st->ign_timing_deg   = 15.0f;
    st->battery_v        = 14.1f;
    st->peak_boost_bar   = -0.80f;
    st->peak_map_kpa     = 34.0f;
    st->peak_coolant_c   = 86.0f;
    st->peak_oil_c       = 92.0f;
    st->peak_iat_c       = 32.0f;
    st->peak_ign_deg     = 15.0f;
    st->sim_mode         = start_in_sim;
    st->playback_mode    = false;
    st->listen_only_mode = false; // Gentle OBD-II Mode 01 polling for IAT/Batt/Ign/ECT alongside HS-CAN broadcast
}

static inline void rx8_reset_peaks(rx8_meter_state_t *st) {
    st->peak_rpm          = st->rpm;
    st->peak_boost_bar    = st->boost_bar;
    st->peak_map_kpa      = st->map_kpa;
    st->peak_throttle_pct = st->throttle_pct;
    st->peak_brake_pct    = st->brake_pct;
    st->peak_coolant_c    = st->coolant_c;
    st->peak_oil_c        = st->oil_c;
    st->peak_iat_c        = st->iat_c;
    st->peak_speed_kmh    = st->speed_kmh;
    st->peak_steer_deg    = fabsf(st->steering_deg);
    st->peak_lat_g        = fabsf(st->lat_g);
    st->peak_lon_g        = fabsf(st->lon_g);
    st->peak_torque_nm    = st->engine_torque_nm;
    st->peak_ign_deg      = st->ign_timing_deg;
    st->peak_slip_kmh     = 0.0f;
}

static inline void rx8_update_peaks(rx8_meter_state_t *st) {
    if (st->rpm > st->peak_rpm)                   st->peak_rpm = st->rpm;
    if (st->boost_bar > st->peak_boost_bar)       st->peak_boost_bar = st->boost_bar;
    if (st->map_kpa > st->peak_map_kpa)           st->peak_map_kpa = st->map_kpa;
    if (st->throttle_pct > st->peak_throttle_pct) st->peak_throttle_pct = st->throttle_pct;
    if (st->brake_pct > st->peak_brake_pct)       st->peak_brake_pct = st->brake_pct;
    if (st->coolant_c > st->peak_coolant_c)       st->peak_coolant_c = st->coolant_c;
    if (st->oil_c > st->peak_oil_c)               st->peak_oil_c = st->oil_c;
    if (st->iat_c > st->peak_iat_c)               st->peak_iat_c = st->iat_c;
    if (st->speed_kmh > st->peak_speed_kmh)       st->peak_speed_kmh = st->speed_kmh;
    if (fabsf(st->steering_deg) > st->peak_steer_deg) st->peak_steer_deg = fabsf(st->steering_deg);
    if (fabsf(st->lat_g) > st->peak_lat_g)        st->peak_lat_g = fabsf(st->lat_g);
    if (fabsf(st->lon_g) > st->peak_lon_g)        st->peak_lon_g = fabsf(st->lon_g);
    if (st->engine_torque_nm > st->peak_torque_nm) st->peak_torque_nm = st->engine_torque_nm;
    if (st->ign_timing_deg > st->peak_ign_deg)    st->peak_ign_deg = st->ign_timing_deg;

    float f_max = (st->wheel_fl_kmh > st->wheel_fr_kmh) ? st->wheel_fl_kmh : st->wheel_fr_kmh;
    float r_max = (st->wheel_rl_kmh > st->wheel_rr_kmh) ? st->wheel_rl_kmh : st->wheel_rr_kmh;
    float slip  = fabsf(r_max - f_max);
    if (slip > st->peak_slip_kmh) st->peak_slip_kmh = slip;
}

// ============================================================================
// Mazda RX-8 SE3P Chuki 6MT (Aisin AZ6 / Final 4.444 / 225/45R18) Gear Calculation
// ============================================================================
// Gear Ratios (SE3P 6MT):
//   1st: 3.760 (Overall 16.709) -> ~137.0 rpm per km/h
//   2nd: 2.269 (Overall 10.083) ->  ~82.8 rpm per km/h
//   3rd: 1.645 (Overall  7.310) ->  ~60.0 rpm per km/h
//   4th: 1.187 (Overall  5.275) ->  ~43.3 rpm per km/h
//   5th: 1.000 (Overall  4.444) ->  ~36.5 rpm per km/h
//   6th: 0.843 (Overall  3.746) ->  ~30.8 rpm per km/h
// Supports both AT Final (4.300) and MT Final (4.444) on Base AT Chassis Converted to 6MT
static inline void rx8_update_6mt_gear(rx8_meter_state_t *st) {
    if (st->reverse_engaged) {
        st->gear_char = 'R';
        st->gear_num  = 7;
        return;
    }
    // Fail-safe for AT-to-6MT conversions where clutch switch is not wired to PCM CAN
    if (st->clutch_pressed || st->speed_kmh < 3.0f || st->rpm < 500.0f) {
        st->gear_char = 'N';
        st->gear_num  = 0;
        return;
    }

    float ratio = st->rpm / st->speed_kmh;

    // Tolerance bands safely encompassing both 4.300 (AT diff) and 4.444 (MT diff)
    if (ratio >= 112.0f && ratio <= 175.0f) {
        st->gear_char = '1'; st->gear_num = 1;
    } else if (ratio >= 71.0f && ratio < 112.0f) {
        st->gear_char = '2'; st->gear_num = 2;
    } else if (ratio >= 50.5f && ratio < 71.0f) {
        st->gear_char = '3'; st->gear_num = 3;
    } else if (ratio >= 38.5f && ratio < 50.5f) {
        st->gear_char = '4'; st->gear_num = 4;
    } else if (ratio >= 32.5f && ratio < 38.5f) {
        st->gear_char = '5'; st->gear_num = 5;
    } else if (ratio >= 22.0f && ratio < 32.5f) {
        st->gear_char = '6'; st->gear_num = 6;
    } else {
        st->gear_char = 'N'; st->gear_num = 0;
    }
}

static inline void rx8_record_can_log(
    rx8_meter_state_t *st,
    uint32_t can_id,
    uint8_t dlc,
    const uint8_t *data,
    uint32_t now_ms
) {
    int slot = -1;
    for (int i = 0; i < RX8_CAN_LOG_MAX_IDS; ++i) {
        if (st->can_log[i].rx_count > 0 && st->can_log[i].can_id == can_id) {
            slot = i;
            break;
        }
        if (slot == -1 && st->can_log[i].rx_count == 0) {
            slot = i;
        }
    }
    if (slot == -1) slot = (int)(can_id % RX8_CAN_LOG_MAX_IDS);

    st->can_log[slot].can_id = can_id;
    st->can_log[slot].dlc    = (dlc > 8) ? 8 : dlc;
    for (uint8_t b = 0; b < 8; ++b) {
        st->can_log[slot].data[b] = (b < dlc) ? data[b] : 0;
    }
    st->can_log[slot].rx_count++;
    st->can_log[slot].last_seen_ms = now_ms;
}

// ============================================================================
// Decode Mazda RX-8 SE3P HS-CAN & OBD-II Frames
// ============================================================================
static inline void rx8_decode_can_frame(
    rx8_meter_state_t *state,
    uint32_t can_id,
    uint8_t dlc,
    const uint8_t *data,
    uint32_t now_ms
) {
    if (!state || !data || dlc == 0) return;

    state->total_rx_frames++;
    state->last_rx_ms = now_ms;
    rx8_record_can_log(state, can_id, dlc, data, now_ms);

    switch (can_id) {
        // 0x201: PCM Primary Broadcast (100Hz, 8 bytes, Big-Endian)
        //   Bytes 0-1: Engine RPM = ((B0 << 8) | B1) * 0.25f (0..10000 rpm)
        //   Bytes 4-5: Vehicle Speed = (((B4 << 8) | B5) - 10000) * 0.01f (km/h)
        //   Byte 6:    Accelerator / Throttle Pedal = B6 * 0.5f (0..100%)
        case RX8_CAN_ID_PCM_RPM_SPD: {
            if (dlc >= 7) {
                uint16_t raw_rpm = (uint16_t)((data[0] << 8) | data[1]);
                float rpm = (float)raw_rpm * 0.25f;
                if (rpm >= 0.0f && rpm <= 11500.0f) {
                    state->rpm = rpm;
                }

                uint16_t raw_spd = (uint16_t)((data[4] << 8) | data[5]);
                float spd_kmh = ((float)raw_spd - 10000.0f) * 0.01f;
                if (spd_kmh < 0.0f) spd_kmh = 0.0f;
                if (spd_kmh <= 300.0f) {
                    if (!state->has_native_g_sensor && state->prev_speed_ms > 0 && now_ms > state->prev_speed_ms) {
                        uint32_t dt_ms = now_ms - state->prev_speed_ms;
                        if (dt_ms >= 8 && dt_ms <= 500) {
                            float dv_mps = (spd_kmh - state->prev_speed_kmh) / 3.6f;
                            float dt_s   = (float)dt_ms * 0.001f;
                            float inst_g = (dv_mps / dt_s) / 9.80665f;
                            if (inst_g > -1.8f && inst_g < 1.8f) {
                                state->lon_g = state->lon_g * 0.75f + inst_g * 0.25f;
                            }
                        }
                    }
                    state->prev_speed_kmh = spd_kmh;
                    state->prev_speed_ms  = now_ms;
                    state->speed_kmh      = spd_kmh;
                }

                float thr = (float)data[6] * 0.5f;
                if (thr > 100.0f) thr = 100.0f;
                state->throttle_pct = thr;

                if (!state->has_obd_map) {
                    float load_frac = thr * 0.01f;
                    float rpm_vac   = (state->rpm > 750.0f) ? ((state->rpm - 750.0f) / 8500.0f) * 12.0f : 0.0f;
                    float map_est   = 32.0f + load_frac * (state->baro_kpa - 32.0f) - (1.0f - load_frac) * rpm_vac;
                    if (map_est < 18.0f) map_est = 18.0f;
                    if (map_est > state->baro_kpa) map_est = state->baro_kpa;
                    state->map_kpa   = state->map_kpa * 0.8f + map_est * 0.2f;
                    state->boost_bar = (state->map_kpa - state->baro_kpa) * 0.01f;
                }

                float rpm_norm = (state->rpm - 1000.0f) / 7500.0f;
                if (rpm_norm < 0.0f) rpm_norm = 0.0f;
                if (rpm_norm > 1.1f) rpm_norm = 1.1f;
                float curve = 0.65f + 0.35f * sinf(rpm_norm * 3.14159f * 0.85f);
                state->engine_torque_nm = (thr * 0.01f) * 222.0f * curve;

                if (state->listen_only_mode) {
                    state->ign_timing_deg = 10.0f + (state->rpm / 9000.0f) * 28.0f - (thr * 0.01f) * 8.0f;
                }

                rx8_update_6mt_gear(state);
            }
            break;
        }

        // 0x4B0: ABS/DSC 4-Wheel Individual Speeds (50-100Hz, 8 bytes, Big-Endian)
        case RX8_CAN_ID_WHEEL_SPEEDS: {
            if (dlc >= 8) {
                uint16_t r_fl = (uint16_t)((data[0] << 8) | data[1]);
                uint16_t r_fr = (uint16_t)((data[2] << 8) | data[3]);
                uint16_t r_rl = (uint16_t)((data[4] << 8) | data[5]);
                uint16_t r_rr = (uint16_t)((data[6] << 8) | data[7]);

                float fl = ((float)r_fl - 10000.0f) * 0.01f;
                float fr = ((float)r_fr - 10000.0f) * 0.01f;
                float rl = ((float)r_rl - 10000.0f) * 0.01f;
                float rr = ((float)r_rr - 10000.0f) * 0.01f;

                state->wheel_fl_kmh = (fl > 0.0f) ? fl : 0.0f;
                state->wheel_fr_kmh = (fr > 0.0f) ? fr : 0.0f;
                state->wheel_rl_kmh = (rl > 0.0f) ? rl : 0.0f;
                state->wheel_rr_kmh = (rr > 0.0f) ? rr : 0.0f;

                if (!state->has_native_g_sensor) {
                    float v_left_mps  = ((state->wheel_fl_kmh + state->wheel_rl_kmh) * 0.5f) / 3.6f;
                    float v_right_mps = ((state->wheel_fr_kmh + state->wheel_rr_kmh) * 0.5f) / 3.6f;
                    float v_avg_mps   = (v_left_mps + v_right_mps) * 0.5f;
                    float yaw_rad_s   = (v_right_mps - v_left_mps) / 1.50f;
                    state->yaw_rate_dps = yaw_rad_s * 57.29578f;
                    float lat_g_est   = (v_avg_mps * yaw_rad_s) / 9.80665f;
                    if (lat_g_est > -1.8f && lat_g_est < 1.8f) {
                        state->lat_g = state->lat_g * 0.7f + lat_g_est * 0.3f;
                    }
                }
            }
            break;
        }

        // 0x081: RX-8 Steering Wheel Angle Sensor (50Hz, B2-B3 signed int16)
        case RX8_CAN_ID_STEERING_081: {
            if (dlc >= 4) {
                int16_t raw_steer = (int16_t)((data[2] << 8) | data[3]);
                float deg = (float)raw_steer;
                if (deg >= -720.0f && deg <= 720.0f) {
                    state->steering_deg = deg;
                }
            }
            break;
        }

        // 0x4B1: Steering Wheel Angle (50Hz, Big-Endian signed 0.1 deg)
        case RX8_CAN_ID_STEERING_ANGLE: {
            if (dlc >= 2) {
                int16_t raw_steer = (int16_t)((data[0] << 8) | data[1]);
                float deg = (float)raw_steer * 0.1f;
                if (deg >= -720.0f && deg <= 720.0f) {
                    state->steering_deg = deg;
                }
            }
            break;
        }

        // 0x075: DSC Dynamics (Yaw Rate, Lateral G, Longitudinal G)
        case RX8_CAN_ID_DSC_DYNAMICS: {
            if (dlc >= 4) {
                state->has_native_g_sensor = true;
                state->lon_g = ((float)data[2] - 128.0f) * 0.02f;
                state->lat_g = ((float)data[3] - 128.0f) * 0.02f;
                if (dlc >= 7) {
                    int32_t raw_yaw = (int32_t)((data[5] << 8) | data[6]) - 32768;
                    state->yaw_rate_dps = (float)raw_yaw * 0.05f;
                }
            }
            break;
        }

        // 0x076: DSC Brake Pressure (0 - 100%)
        case RX8_CAN_ID_DSC_BRAKE: {
            if (dlc >= 7) {
                float brk = ((float)data[6] / 254.0f) * 100.0f;
                if (brk > 100.0f) brk = 100.0f;
                state->brake_pct     = brk;
                state->brake_pressed = (brk > 2.0f);
            }
            break;
        }

        // 0x212: DSC / ABS / TCS Status & Brake Switch
        case RX8_CAN_ID_DSC_STATUS: {
            if (dlc >= 6) {
                state->dsc_active    = ((data[0] & 0x04) != 0) || ((data[3] & 0x08) != 0);
                state->brake_pressed = ((data[5] & 0x08) != 0);
                if (state->brake_pressed && state->brake_pct < 5.0f) {
                    float decel_brk = (-state->lon_g) * 85.0f;
                    if (decel_brk < 15.0f) decel_brk = 15.0f;
                    if (decel_brk > 100.0f) decel_brk = 100.0f;
                    state->brake_pct = decel_brk;
                } else if (!state->brake_pressed && state->lon_g >= -0.05f) {
                    state->brake_pct = 0.0f;
                }
            }
            break;
        }

        // 0x231: AT TCM / PCM Switches (exact AT Reverse code 0x72)
        case RX8_CAN_ID_PCM_SWITCHES: {
            if (dlc >= 1) {
                state->reverse_engaged = (data[0] == 0x72);
                rx8_update_6mt_gear(state);
            }
            break;
        }

        // 0x420: PCM -> Instrument Cluster Coolant Temp & Warning Lamps (10Hz)
        case RX8_CAN_ID_CLUSTER_TEMP: {
            if (dlc >= 1) {
                if (!state->has_obd_coolant && data[0] > 0 && data[0] < 0xFE) {
                    float ect = (float)data[0] - 40.0f;
                    if (ect >= -30.0f && ect <= 150.0f) {
                        state->coolant_c = ect;
                    }
                }
                if (!state->has_obd_oil) {
                    float load_heat = (state->rpm > 4500.0f) ? ((state->rpm - 4500.0f) * 0.0032f) : 0.0f;
                    float target_oil = state->coolant_c + 6.0f + load_heat;
                    state->oil_c = state->oil_c * 0.92f + target_oil * 0.08f;
                }
            }
            break;
        }

        // 0x620: Body / Alternator Voltage Status
        case RX8_CAN_ID_BODY_STATUS: {
            if (dlc >= 2) {
                uint16_t raw_v = (uint16_t)(((data[1] & 0x0F) << 8) | data[0]);
                float v = (float)raw_v / 68.0f;
                if (v >= 9.0f && v <= 17.5f) {
                    state->battery_v = v;
                }
            }
            break;
        }

        // 0x7E8: OBD-II / Mazda Enhanced Diagnostic Response from PCM
        case RX8_CAN_ID_OBD_RESP_PCM: {
            if (dlc >= 4 && data[1] == 0x41) {
                uint8_t pid = data[2];
                uint8_t A   = data[3];
                uint8_t B   = (dlc >= 5) ? data[4] : 0;

                switch (pid) {
                    case 0x05: // Engine Coolant Temperature (A - 40 C)
                        state->coolant_c       = (float)A - 40.0f;
                        state->has_obd_coolant = true;
                        break;

                    case 0x0B: // Intake Manifold Absolute Pressure (kPa)
                        state->map_kpa     = (float)A;
                        state->boost_bar   = (state->map_kpa - state->baro_kpa) * 0.01f;
                        state->has_obd_map = true;
                        break;

                    case 0x0C: // Engine RPM (((A*256)+B)/4)
                        if (dlc >= 5) {
                            state->rpm = (float)((A << 8) | B) * 0.25f;
                            rx8_update_6mt_gear(state);
                        }
                        break;

                    case 0x0D: // Vehicle Speed (A km/h)
                        state->speed_kmh = (float)A;
                        rx8_update_6mt_gear(state);
                        break;

                    case 0x0E: // Ignition Timing Advance (A/2 - 64 deg)
                        state->ign_timing_deg = ((float)A * 0.5f) - 64.0f;
                        break;

                    case 0x0F: // Intake Air Temperature (A - 40 C)
                        state->iat_c = (float)A - 40.0f;
                        break;

                    case 0x11: // Absolute Throttle Position (A * 100 / 255 %)
                        state->throttle_pct = ((float)A * 100.0f) / 255.0f;
                        break;

                    case 0x33: // Barometric Pressure (A kPa)
                        if (A >= 70 && A <= 115) {
                            state->baro_kpa = (float)A;
                        }
                        break;

                    case 0x42: // Control Module Voltage (((A*256)+B)/1000 V)
                        if (dlc >= 5) {
                            uint16_t mv = (uint16_t)((A << 8) | B);
                            if (mv > 5000 && mv < 20000) {
                                state->battery_v = (float)mv * 0.001f;
                            }
                        }
                        break;

                    case 0x5C: // Engine Oil Temperature (A - 40 C)
                        state->oil_c       = (float)A - 40.0f;
                        state->has_obd_oil = true;
                        break;

                    default:
                        break;
                }
            } else if (dlc >= 6 && data[1] == 0x62) {
                uint16_t did = (uint16_t)((data[2] << 8) | data[3]);
                uint16_t raw_val = (uint16_t)((data[4] << 8) | data[5]);
                if (did == 0x1310 || did == 0x0458) {
                    float c = ((float)raw_val * 0.1f) - 40.0f;
                    if (c > -40.0f && c < 180.0f) {
                        state->oil_c       = c;
                        state->has_obd_oil = true;
                    }
                }
            }
            break;
        }

        default:
            break;
    }

    rx8_update_peaks(state);
}

static inline void rx8_build_obd_pid_request(uint8_t pid, uint32_t *out_id, uint8_t *out_dlc, uint8_t out_data[8]) {
    *out_id  = RX8_CAN_ID_OBD_REQ;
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

// ============================================================================
// Demo / Simulator Generator (Realistic 13B-MSP 9,000rpm Circuit Lap)
// ============================================================================
static inline void rx8_step_simulation(rx8_meter_state_t *st, uint32_t now_ms) {
    float t     = (float)now_ms * 0.001f;
    float cycle = fmodf(t, 18.0f);

    float rpm = 850.0f, spd = 0.0f, thr = 0.0f, brk = 0.0f;
    float steer = 0.0f, lon_g = 0.0f, lat_g = 0.0f, boost = -0.66f;
    bool  clutch = false, dsc = false;

    if (cycle < 3.6f) {
        float p = cycle / 3.6f;
        rpm   = 4400.0f + p * 4450.0f;
        spd   = rpm / 82.8f;
        thr   = 100.0f;
        boost = -0.08f + p * 0.06f;
        lon_g = 0.52f;
        steer = 14.0f * sinf(p * 3.14159f);
        lat_g = 0.25f * sinf(p * 3.14159f);
    } else if (cycle < 4.0f) {
        clutch = true;
        spd    = 107.0f;
        rpm    = 8850.0f - ((cycle - 3.6f) / 0.4f) * 2400.0f;
        thr    = 0.0f;
        boost  = -0.58f;
        lon_g  = 0.04f;
    } else if (cycle < 8.4f) {
        float p = (cycle - 4.0f) / 4.4f;
        rpm   = 6420.0f + p * 2330.0f;
        spd   = rpm / 60.0f;
        thr   = 100.0f;
        boost = -0.05f + p * 0.04f;
        lon_g = 0.38f;
        steer = -38.0f * sinf(p * 3.14159f);
        lat_g = -0.68f * sinf(p * 3.14159f);
    } else if (cycle < 8.8f) {
        clutch = true;
        spd    = 146.0f;
        rpm    = 8750.0f - ((cycle - 8.4f) / 0.4f) * 2400.0f;
        thr    = 0.0f;
        boost  = -0.58f;
        lon_g  = 0.03f;
    } else if (cycle < 12.5f) {
        float p = (cycle - 8.8f) / 3.7f;
        rpm   = 5800.0f + p * 1550.0f; // Max ~7,350rpm for AT PCM 6MT conversion
        spd   = rpm / 43.3f;
        thr   = 100.0f;
        boost = -0.02f;
        lon_g = 0.26f;
        steer = 5.0f * sinf(p * 6.28f);
        lat_g = 0.10f * sinf(p * 6.28f);
    } else {
        float p = (cycle - 12.5f) / 5.5f;
        spd     = 188.0f - p * 135.0f;
        brk     = (p < 0.78f) ? (92.0f - p * 30.0f) : 15.0f;
        thr     = (p > 0.30f && p < 0.38f) || (p > 0.62f && p < 0.70f) ? 65.0f : 0.0f;
        clutch  = (p > 0.28f && p < 0.38f) || (p > 0.60f && p < 0.70f);
        float active_ratio = (p < 0.33f) ? 43.3f : ((p < 0.65f) ? 60.0f : 82.8f);
        rpm     = spd * active_ratio + (clutch ? 650.0f : 0.0f);
        boost   = clutch ? -0.30f : -0.72f;
        lon_g   = -1.08f * (brk / 100.0f);
        steer   = 115.0f * sinf(p * 3.14159f);
        lat_g   = 1.12f * sinf(p * 3.14159f);
        dsc     = (fabsf(lat_g) > 1.02f);
    }

    uint16_t raw_rpm = (uint16_t)(rpm * 4.0f);
    uint16_t raw_spd = (uint16_t)(spd * 100.0f + 10000.0f);
    uint8_t  raw_thr = (uint8_t)(thr * 2.0f);
    uint8_t f201[8] = {
        (uint8_t)(raw_rpm >> 8), (uint8_t)(raw_rpm & 0xFF),
        0x00, 0x00,
        (uint8_t)(raw_spd >> 8), (uint8_t)(raw_spd & 0xFF),
        raw_thr, 0x00
    };
    rx8_decode_can_frame(st, RX8_CAN_ID_PCM_RPM_SPD, 8, f201, now_ms);

    uint8_t f231[8] = { (uint8_t)(clutch ? 0x08 : 0x00), 0x00, 0, 0, 0, 0, 0, 0 };
    rx8_decode_can_frame(st, RX8_CAN_ID_PCM_SWITCHES, 8, f231, now_ms);

    int16_t b_lon = (int16_t)(128.0f + lon_g / 0.02f);
    int16_t b_lat = (int16_t)(128.0f + lat_g / 0.02f);
    uint8_t f075[8] = { 0, 0, (uint8_t)b_lon, (uint8_t)b_lat, 0, 0x80, 0x00, 0 };
    rx8_decode_can_frame(st, RX8_CAN_ID_DSC_DYNAMICS, 8, f075, now_ms);

    uint8_t raw_brk = (uint8_t)((brk / 100.0f) * 254.0f);
    uint8_t f076[8] = { 0, 0, 0, 0, 0, 0, raw_brk, 0 };
    rx8_decode_can_frame(st, RX8_CAN_ID_DSC_BRAKE, 8, f076, now_ms);

    uint8_t f212[8] = { (uint8_t)(dsc ? 0x04 : 0x00), 0, 0, 0, (uint8_t)(brk > 2.0f ? 0x08 : 0x00), 0, 0, 0 };
    rx8_decode_can_frame(st, RX8_CAN_ID_DSC_STATUS, 8, f212, now_ms);

    int16_t raw_str = (int16_t)(steer * 10.0f);
    uint8_t f4b1[8] = { (uint8_t)((raw_str >> 8) & 0xFF), (uint8_t)(raw_str & 0xFF), 0, 0, 0, 0, 0, 0 };
    rx8_decode_can_frame(st, RX8_CAN_ID_STEERING_ANGLE, 8, f4b1, now_ms);

    float diff = (steer / 180.0f) * 4.5f;
    uint16_t rfl = (uint16_t)((spd - diff) * 100.0f + 10000.0f);
    uint16_t rfr = (uint16_t)((spd + diff) * 100.0f + 10000.0f);
    uint16_t rrl = (uint16_t)((spd - diff * 0.85f) * 100.0f + 10000.0f);
    uint16_t rrr = (uint16_t)((spd + diff * 0.85f) * 100.0f + 10000.0f);
    uint8_t f4b0[8] = {
        (uint8_t)(rfl >> 8), (uint8_t)(rfl & 0xFF),
        (uint8_t)(rfr >> 8), (uint8_t)(rfr & 0xFF),
        (uint8_t)(rrl >> 8), (uint8_t)(rrl & 0xFF),
        (uint8_t)(rrr >> 8), (uint8_t)(rrr & 0xFF)
    };
    rx8_decode_can_frame(st, RX8_CAN_ID_WHEEL_SPEEDS, 8, f4b0, now_ms);

    float cool = 90.0f + 4.0f * sinf(t * 0.08f);
    float oil  = 98.0f + 6.0f * sinf(t * 0.06f);
    uint8_t f420[8] = { (uint8_t)(cool + 40.0f), (uint8_t)(oil + 40.0f), 0, 0, 0x01, 0, 0, 0 };
    rx8_decode_can_frame(st, RX8_CAN_ID_CLUSTER_TEMP, 8, f420, now_ms);

    st->boost_bar = boost;
    st->map_kpa   = st->baro_kpa + boost * 100.0f;
    st->iat_c     = 34.0f + 4.0f * sinf(t * 0.05f);
    rx8_update_peaks(st);
}

#ifdef __cplusplus
}
#endif

#endif // RX8_CAN_DECODER_H

