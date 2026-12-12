#ifndef COPEN_CAN_DECODER_H
#define COPEN_CAN_DECODER_H

#include <stdint.h>
#include <stdbool.h>
#include <math.h>

#ifdef __cplusplus
extern "C" {
#endif

// ============================================================================
// Toyota / Daihatsu Copen GR SPORT (LA400A / LA400K / KF-VET 5MT)
// HS-CAN & OBD-II ISO 15765-4 Definitions (500kbps)
// Intercepted from OBD-II Connector Pin 6 (CAN-H) & Pin 14 (CAN-L)
// ============================================================================
#define COPEN_CAN_ID_VSC_DYNAMICS   0x075  // 50Hz:  VSC Yaw Rate, Lateral G, Longitudinal G
#define COPEN_CAN_ID_VSC_BRAKE      0x076  // 50Hz:  VSC Brake Pressure & Dynamics
#define COPEN_CAN_ID_ECM_RPM_SPD    0x201  // 100Hz: RPM (B0-B1), Vehicle Speed (B4-B5), Accel Pedal (B6)
#define COPEN_CAN_ID_VSC_STATUS     0x212  // 50Hz:  ABS / VSC / TRC Status & Brake Switch
#define COPEN_CAN_ID_ECM_SWITCHES   0x231  // 50Hz:  Clutch, Brake, Neutral & Reverse Switches
#define COPEN_CAN_ID_EPS_STATUS     0x240  // 50Hz:  Electric Power Steering Torque / Status
#define COPEN_CAN_ID_CLUSTER_TEMP   0x420  // 10Hz:  Coolant Temp (B0), Oil Temp (B1), Warnings
#define COPEN_CAN_ID_WHEEL_SPEEDS   0x4B0  // 50Hz:  4-Wheel Individual Speeds FL, FR, RL, RR (B0-B7)
#define COPEN_CAN_ID_STEERING_081   0x081  // 50Hz:  Steering Angle Sensor (B2-B3 signed int16)
#define COPEN_CAN_ID_STEERING_ANGLE 0x4B1  // 50Hz:  Steering Wheel Angle (B0-B1 signed 0.1 deg)
#define COPEN_CAN_ID_BODY_STATUS    0x620  // 10Hz:  Body / Alternator / Battery Status

// Verified Real GR Copen LA400A HS-CAN IDs (Toyota/Daihatsu VSC & EPS, 500kbps)
#define COPEN_CAN_ID_LA400_BRAKE      0x021  // 100Hz: Brake Switch (B0 bit5=0x20) & Pressure/Level (B6 0..255)
#define COPEN_CAN_ID_LA400_KINEMATICS 0x024  // 100Hz: Toyota KINEMATICS Yaw Rate (B0-B1 10-bit) & Lateral G (B4-B5 10-bit)
#define COPEN_CAN_ID_LA400_STEER      0x025  // 100Hz: Toyota STEER_ANGLE_SENSOR (B0-B1 12-bit signed * 1.5 deg)
#define COPEN_CAN_ID_LA400_BRAKE_SW   0x044  //  60Hz: Secondary Brake Switch (B0 bit6=0x40, fallback if 0x021 absent)

// OBD-II / UDS Request & Response IDs (ISO 15765-4 11-bit 500kbps)
#define COPEN_CAN_ID_OBD_REQ        0x7DF  // Standard OBD-II Functional Broadcast Request
#define COPEN_CAN_ID_OBD_REQ_ECU    0x7E0  // Standard OBD-II Physical ECU Request
#define COPEN_CAN_ID_OBD_RESP_ECU   0x7E8  // Standard OBD-II Physical ECU Response
#define COPEN_CAN_ID_OBD_RESP_SUB   0x7E9  // Secondary ECU Response

// Warning Thresholds tailored for GR Copen LA400A KF-VET 658cc Turbo
#define COPEN_WARN_COOLANT_WARN_C   98.0f
#define COPEN_WARN_COOLANT_CRIT_C   108.0f
#define COPEN_WARN_OIL_WARN_C       115.0f
#define COPEN_WARN_OIL_CRIT_C       125.0f
#define COPEN_WARN_IAT_WARN_C       60.0f
#define COPEN_WARN_IAT_CRIT_C       70.0f
#define COPEN_WARN_BOOST_WARN_BAR   1.20f
#define COPEN_WARN_BOOST_CRIT_BAR   1.50f

// 5MT Shift Indicators (KF-VET Redline 7,500rpm, Peak Power 6,400rpm)
#define COPEN_SHIFT_RPM_START       5500  // First shift LED begins illuminating
#define COPEN_SHIFT_RPM_GREEN       6000  // Powerband green zone
#define COPEN_SHIFT_RPM_YELLOW      6500  // Peak power warning
#define COPEN_R35_SHIFT_PILL_RPM    6800  // R35 MFD SHIFT indicator threshold
#define COPEN_SHIFT_RPM_RED_FLASH   7000  // Red flash shift-up warning (before 7,500rpm cut)
#define COPEN_COLD_COOLANT_LIMIT_C  65.0f // Cold turbo engine threshold
#define COPEN_COLD_SHIFT_START      3800  // Cold mode shift light starts
#define COPEN_COLD_SHIFT_RPM        4500  // Cold mode max safe RPM limit
#define COPEN_REV_LIMIT_RPM         7500  // KF-VET redline / fuel cut
#define COPEN_MAX_RPM               8000  // Gauge max display scale (Matches R35 0-8 scale)

// Recent CAN frame entry for the on-screen CAN Bus Monitor
typedef struct {
    uint32_t can_id;
    uint8_t  dlc;
    uint8_t  data[8];
    uint32_t rx_count;
    uint32_t last_seen_ms;
} copen_can_log_entry_t;

#define COPEN_CAN_LOG_MAX_IDS 14

// Complete GR Copen LA400A / LA400K 5MT Circuit & Street Telemetry State
typedef struct {
    // 1. Powertrain & 5MT Gear (KF-VET 658cc DOHC Intercooler Turbo)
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

    // 3. Chassis Dynamics & 4-Wheel Speeds (VSC / ABS)
    float    speed_kmh;
    float    lat_g;
    float    lon_g;
    float    yaw_rate_dps;
    float    wheel_fl_kmh;
    float    wheel_fr_kmh;
    float    wheel_rl_kmh;
    float    wheel_rr_kmh;
    bool     vsc_active;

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
    float    peak_batt_v;
    float    peak_slip_kmh;

    // 6. Bus Diagnostics, Logger & Mode Flags
    uint32_t total_rx_frames;
    uint32_t last_rx_ms;
    uint32_t prev_speed_ms;
    float    prev_speed_kmh;
    float    spd_win_t[8];
    float    spd_win_v[8];
    uint8_t  spd_win_head;
    uint8_t  spd_win_count;
    bool     has_native_rpm;
    bool     has_native_wheels;
    bool     has_native_g_sensor;
    bool     has_native_lat_g;
    bool     has_native_brake;
    bool     has_obd_coolant;
    bool     has_obd_oil;
    bool     has_obd_map;
    bool     has_obd_iat;
    bool     has_obd_ign;
    bool     has_obd_batt;
    bool     has_obd_thr_abs;
    bool     has_obd_rel_thr;
    bool     has_obd_pedal_d;
    bool     has_live_rpm;
    bool     has_live_speed;
    bool     has_live_thr;
    bool     sim_mode;
    bool     playback_mode;
    bool     listen_only_mode;
    bool     sd_ready;
    bool     sd_mounted;
    bool     sd_recording;
    uint32_t sd_logged_rows;
    copen_can_log_entry_t can_log[COPEN_CAN_LOG_MAX_IDS];
} copen_meter_state_t;

// Initialize GR Copen LA400A state
static inline void copen_state_init(copen_meter_state_t *st, bool start_in_sim) {
    for (unsigned int i = 0; i < sizeof(copen_meter_state_t); ++i) {
        ((uint8_t *)st)[i] = 0;
    }
    st->gear_char        = 'N';
    st->gear_num         = 0;
    st->baro_kpa         = 101.3f;
    st->map_kpa          = 45.0f;
    st->boost_bar        = -0.56f;
    st->coolant_c        = 88.0f;
    st->oil_c            = 94.0f;
    st->iat_c            = 32.0f;
    st->ign_timing_deg   = 12.0f;
    st->battery_v        = 14.1f;
    st->peak_boost_bar   = -0.56f;
    st->peak_map_kpa     = 45.0f;
    st->peak_coolant_c   = 88.0f;
    st->peak_oil_c       = 94.0f;
    st->peak_iat_c       = 32.0f;
    st->peak_ign_deg      = 12.0f;
    st->peak_batt_v       = 14.1f;
    st->sim_mode          = start_in_sim;
    st->playback_mode     = false;
    st->listen_only_mode  = false; // Standard ISO 15765-4 OBD-II polling + CAN listening
}

// Clear all Peak Hold records to unlatched sentinel minimums (used when transitioning from demo -> live CAN)
static inline void copen_clear_peaks_to_min(copen_meter_state_t *st) {
    st->peak_rpm          = 0.0f;
    st->peak_boost_bar    = -1.0f;
    st->peak_map_kpa      = 0.0f;
    st->peak_throttle_pct = 0.0f;
    st->peak_brake_pct    = 0.0f;
    st->peak_coolant_c    = -40.0f;
    st->peak_oil_c        = -40.0f;
    st->peak_iat_c        = -40.0f;
    st->peak_speed_kmh    = 0.0f;
    st->peak_steer_deg    = 0.0f;
    st->peak_lat_g        = 0.0f;
    st->peak_lon_g        = 0.0f;
    st->peak_torque_nm    = 0.0f;
    st->peak_ign_deg      = -64.0f;
    st->peak_batt_v       = 0.0f;
    st->peak_slip_kmh     = 0.0f;
}

static inline void copen_reset_peaks(copen_meter_state_t *st) {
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
    st->peak_batt_v       = st->battery_v;
    st->peak_slip_kmh     = 0.0f;
}

static inline void copen_update_peaks(copen_meter_state_t *st) {
    if (st->rpm > st->peak_rpm)                        st->peak_rpm = st->rpm;
    if ((st->sim_mode || st->has_obd_map || st->has_native_rpm) && st->boost_bar > st->peak_boost_bar) {
        st->peak_boost_bar = st->boost_bar;
    }
    if ((st->sim_mode || st->has_obd_map || st->has_native_rpm) && st->map_kpa > st->peak_map_kpa) {
        st->peak_map_kpa = st->map_kpa;
    }
    if (st->throttle_pct > st->peak_throttle_pct)      st->peak_throttle_pct = st->throttle_pct;
    if (st->brake_pct > st->peak_brake_pct)            st->peak_brake_pct = st->brake_pct;
    if ((st->sim_mode || st->has_obd_coolant) && st->coolant_c > st->peak_coolant_c) {
        st->peak_coolant_c = st->coolant_c;
    }
    if ((st->sim_mode || st->has_obd_oil || st->has_obd_coolant) && st->oil_c > st->peak_oil_c) {
        st->peak_oil_c = st->oil_c;
    }
    if ((st->sim_mode || st->has_obd_iat) && st->iat_c > st->peak_iat_c) {
        st->peak_iat_c = st->iat_c;
    }
    if (st->speed_kmh > st->peak_speed_kmh)            st->peak_speed_kmh = st->speed_kmh;
    if (fabsf(st->steering_deg) > st->peak_steer_deg)  st->peak_steer_deg = fabsf(st->steering_deg);
    if (fabsf(st->lat_g) > st->peak_lat_g)             st->peak_lat_g = fabsf(st->lat_g);
    if (fabsf(st->lon_g) > st->peak_lon_g)             st->peak_lon_g = fabsf(st->lon_g);
    if (st->engine_torque_nm > st->peak_torque_nm)     st->peak_torque_nm = st->engine_torque_nm;
    if ((st->sim_mode || st->has_obd_ign) && st->ign_timing_deg > st->peak_ign_deg) {
        st->peak_ign_deg = st->ign_timing_deg;
    }
    if ((st->sim_mode || st->has_obd_batt) && st->battery_v > st->peak_batt_v) {
        st->peak_batt_v = st->battery_v;
    }

    float f_max = (st->wheel_fl_kmh > st->wheel_fr_kmh) ? st->wheel_fl_kmh : st->wheel_fr_kmh;
    float r_max = (st->wheel_rl_kmh > st->wheel_rr_kmh) ? st->wheel_rl_kmh : st->wheel_rr_kmh;
    float slip  = fabsf(f_max - r_max); // FWD FF slip check
    if (slip > st->peak_slip_kmh) st->peak_slip_kmh = slip;
}

// ============================================================================
// GR Copen LA400A / LA400K 5MT (Final 5.545 / 165/50R16) Gear Calculation
// ============================================================================
// Gear Ratios (LA400 5MT, Tire Circumference ~1.794m):
//   1st: 3.181 (Overall 17.639) -> ~163.9 rpm per km/h
//   2nd: 1.842 (Overall 10.214) ->  ~94.9 rpm per km/h
//   3rd: 1.250 (Overall  6.931) ->  ~64.4 rpm per km/h
//   4th: 0.916 (Overall  5.079) ->  ~47.2 rpm per km/h
//   5th: 0.750 (Overall  4.159) ->  ~38.6 rpm per km/h
static inline void copen_update_5mt_gear(copen_meter_state_t *st) {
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

    if (ratio >= 125.0f && ratio <= 210.0f) {
        st->gear_char = '1'; st->gear_num = 1;
    } else if (ratio >= 78.0f && ratio < 125.0f) {
        st->gear_char = '2'; st->gear_num = 2;
    } else if (ratio >= 55.0f && ratio < 78.0f) {
        st->gear_char = '3'; st->gear_num = 3;
    } else if (ratio >= 42.5f && ratio < 55.0f) {
        st->gear_char = '4'; st->gear_num = 4;
    } else if (ratio >= 30.0f && ratio < 42.5f) {
        st->gear_char = '5'; st->gear_num = 5;
    } else {
        st->gear_char = 'N'; st->gear_num = 0;
    }
}

static inline void copen_update_speed_derived(copen_meter_state_t *state, float spd_kmh, uint32_t now_ms) {
    if (spd_kmh < 0.0f) spd_kmh = 0.0f;
    if (spd_kmh > 250.0f) return;

    if (!state->has_native_g_sensor) {
        if (state->prev_speed_ms > 0 && now_ms > state->prev_speed_ms && (now_ms - state->prev_speed_ms) > 1200) {
            state->spd_win_head  = 0;
            state->spd_win_count = 0;
        }
        if (state->prev_speed_ms == 0 || (now_ms > state->prev_speed_ms && (now_ms - state->prev_speed_ms) >= 40)) {
            state->spd_win_t[state->spd_win_head] = (float)now_ms * 0.001f;
            state->spd_win_v[state->spd_win_head] = spd_kmh / 3.6f;
            state->spd_win_head = (uint8_t)((state->spd_win_head + 1) & 0x07);
            if (state->spd_win_count < 8) state->spd_win_count++;

            if (spd_kmh < 1.0f) {
                state->lon_g *= 0.5f;
                if (fabsf(state->lon_g) < 0.02f) state->lon_g = 0.0f;
            } else if (state->spd_win_count >= 4) {
                uint8_t n = state->spd_win_count;
                float sum_t = 0.0f, sum_v = 0.0f;
                for (uint8_t k = 0; k < n; k++) {
                    uint8_t idx = (uint8_t)((state->spd_win_head + 8 - n + k) & 0x07);
                    sum_t += state->spd_win_t[idx];
                    sum_v += state->spd_win_v[idx];
                }
                float mean_t = sum_t / (float)n;
                float mean_v = sum_v / (float)n;
                float num = 0.0f, den = 0.0f;
                for (uint8_t k = 0; k < n; k++) {
                    uint8_t idx = (uint8_t)((state->spd_win_head + 8 - n + k) & 0x07);
                    float dt = state->spd_win_t[idx] - mean_t;
                    float dv = state->spd_win_v[idx] - mean_v;
                    num += dt * dv;
                    den += dt * dt;
                }
                if (den > 1e-3f) {
                    float accel_mps2 = num / den;
                    float inst_g = accel_mps2 / 9.80665f;
                    if (inst_g < -1.8f) inst_g = -1.8f;
                    if (inst_g >  1.8f) inst_g =  1.8f;
                    state->lon_g = state->lon_g * 0.55f + inst_g * 0.45f;
                }
            }
            state->prev_speed_kmh = spd_kmh;
            state->prev_speed_ms  = now_ms;
        }
    } else {
        state->prev_speed_kmh = spd_kmh;
        state->prev_speed_ms  = now_ms;
    }
    state->speed_kmh = spd_kmh;

    if (!state->has_native_wheels) {
        state->wheel_fl_kmh = spd_kmh;
        state->wheel_fr_kmh = spd_kmh;
        state->wheel_rl_kmh = spd_kmh;
        state->wheel_rr_kmh = spd_kmh;
    }
}

static inline void copen_update_estimated_oil_and_torque(copen_meter_state_t *state) {
    // KF-VET estimated torque (stock peak ~92 Nm, tuned ~115 Nm, scaled with boost & throttle)
    float load_frac = state->throttle_pct * 0.01f;
    float boost_mult = 1.0f + ((state->boost_bar > 0.0f) ? state->boost_bar * 0.45f : 0.0f);
    float rpm_norm = (state->rpm - 1000.0f) / 6000.0f;
    if (rpm_norm < 0.0f) rpm_norm = 0.0f;
    if (rpm_norm > 1.1f) rpm_norm = 1.1f;
    float curve = 0.55f + 0.45f * sinf(rpm_norm * 3.14159f * 0.85f);
    state->engine_torque_nm = load_frac * 92.0f * curve * boost_mult;

    if (!state->has_obd_oil) {
        float turbo_heat = (state->boost_bar > 0.1f) ? (state->boost_bar * 8.5f) : 0.0f;
        float rpm_heat   = (state->rpm > 4000.0f) ? ((state->rpm - 4000.0f) * 0.0035f) : 0.0f;
        float target_oil = state->coolant_c + 6.0f + turbo_heat + rpm_heat;
        state->oil_c = state->oil_c * 0.94f + target_oil * 0.06f;
    }
}

static inline void copen_record_can_log(
    copen_meter_state_t *st,
    uint32_t can_id,
    uint8_t dlc,
    const uint8_t *data,
    uint32_t now_ms
) {
    int slot = -1;
    for (int i = 0; i < COPEN_CAN_LOG_MAX_IDS; ++i) {
        if (st->can_log[i].rx_count > 0 && st->can_log[i].can_id == can_id) {
            slot = i;
            break;
        }
        if (slot == -1 && st->can_log[i].rx_count == 0) {
            slot = i;
        }
    }
    if (slot == -1) slot = (int)(can_id % COPEN_CAN_LOG_MAX_IDS);

    st->can_log[slot].can_id = can_id;
    st->can_log[slot].dlc    = (dlc > 8) ? 8 : dlc;
    for (uint8_t b = 0; b < 8; ++b) {
        st->can_log[slot].data[b] = (b < dlc) ? data[b] : 0;
    }
    st->can_log[slot].rx_count++;
    st->can_log[slot].last_seen_ms = now_ms;
}

// ============================================================================
// Decode GR Copen LA400A / LA400K CAN & OBD-II Frames
// ============================================================================
static inline void copen_decode_can_frame(
    copen_meter_state_t *state,
    uint32_t can_id,
    uint8_t dlc,
    const uint8_t *data,
    uint32_t now_ms
) {
    if (!state || !data || dlc == 0) return;

    state->total_rx_frames++;
    state->last_rx_ms = now_ms;
    copen_record_can_log(state, can_id, dlc, data, now_ms);

    switch (can_id) {
        // 0x201: Bench / Broadcast Powertrain Frame (RPM, Speed, Throttle)
        case COPEN_CAN_ID_ECM_RPM_SPD: {
            if (dlc >= 7) {
                state->has_native_rpm = true;
                state->has_live_rpm   = true;
                state->has_live_speed = true;
                state->has_live_thr   = true;
                uint16_t raw_rpm = (uint16_t)((data[0] << 8) | data[1]);
                float rpm = (float)raw_rpm * 0.25f;
                if (rpm >= 0.0f && rpm <= 10000.0f) {
                    state->rpm = rpm;
                }

                uint16_t raw_spd = (uint16_t)((data[4] << 8) | data[5]);
                float spd_kmh = ((float)raw_spd - 10000.0f) * 0.01f;
                copen_update_speed_derived(state, spd_kmh, now_ms);

                float thr = (float)data[6] * 0.5f;
                if (thr > 100.0f) thr = 100.0f;
                state->throttle_pct = thr;

                if (!state->has_obd_map) {
                    float load_frac = thr * 0.01f;
                    float target_map = 32.0f + load_frac * 165.0f;
                    if (target_map < 20.0f) target_map = 20.0f;
                    if (target_map > 255.0f) target_map = 255.0f;
                    state->map_kpa   = state->map_kpa * 0.8f + target_map * 0.2f;
                    state->boost_bar = (state->map_kpa - state->baro_kpa) * 0.01f;
                }

                copen_update_estimated_oil_and_torque(state);
                copen_update_5mt_gear(state);
            }
            break;
        }

        // 0x4B0: ABS/VSC 4-Wheel Individual Speeds (Big-Endian, offset 10000, scale 0.01 km/h)
        case COPEN_CAN_ID_WHEEL_SPEEDS: {
            if (dlc >= 8) {
                state->has_native_wheels = true;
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

                if (!state->has_native_g_sensor && !state->has_native_lat_g) {
                    // Copen LA400 track width ~1.310m
                    float v_left_mps  = ((state->wheel_fl_kmh + state->wheel_rl_kmh) * 0.5f) / 3.6f;
                    float v_right_mps = ((state->wheel_fr_kmh + state->wheel_rr_kmh) * 0.5f) / 3.6f;
                    float v_avg_mps   = (v_left_mps + v_right_mps) * 0.5f;
                    float yaw_rad_s   = (v_right_mps - v_left_mps) / 1.310f;
                    state->yaw_rate_dps = yaw_rad_s * 57.29578f;
                    float lat_g_est   = (v_avg_mps * yaw_rad_s) / 9.80665f;
                    if (lat_g_est > -1.8f && lat_g_est < 1.8f) {
                        state->lat_g = state->lat_g * 0.7f + lat_g_est * 0.3f;
                    }
                }
            }
            break;
        }

        // 0x025: Real GR Copen LA400A Steering Angle Sensor (Toyota STEER_ANGLE_SENSOR, 12-bit signed * 1.5 deg)
        case COPEN_CAN_ID_LA400_STEER: {
            if (dlc >= 2) {
                int16_t raw12 = (int16_t)(((data[0] & 0x0F) << 8) | data[1]);
                if (raw12 & 0x0800) raw12 -= 4096;
                float deg = (float)raw12 * 1.5f;
                if (deg >= -720.0f && deg <= 720.0f) {
                    state->steering_deg = deg;
                }
            }
            break;
        }

        // 0x021: Real GR Copen LA400A Primary Brake Switch (B0 bit5=0x20) & Pressure/Level (B6 0..255)
        case COPEN_CAN_ID_LA400_BRAKE: {
            if (dlc >= 7) {
                bool brk_sw = ((data[0] & 0x20) != 0);
                state->brake_pressed = brk_sw;
                if (brk_sw) {
                    float pct = ((float)data[6] * 100.0f) / 255.0f;
                    if (pct < 20.0f) pct = 20.0f;
                    if (pct > 100.0f) pct = 100.0f;
                    state->brake_pct = pct;
                } else {
                    state->brake_pct = 0.0f;
                }
                state->has_native_brake = true;
            }
            break;
        }

        // 0x044: Real GR Copen LA400A Secondary Brake Switch (B0 bit6=0x40, fallback if 0x021 absent)
        case COPEN_CAN_ID_LA400_BRAKE_SW: {
            if (dlc >= 1 && !state->has_native_brake) {
                bool brk_sw = ((data[0] & 0x40) != 0);
                state->brake_pressed = brk_sw;
                state->brake_pct     = brk_sw ? 100.0f : 0.0f;
            }
            break;
        }

        // 0x024: Real GR Copen LA400A Kinematics (Yaw Rate & Lateral G; keeps OLS lon_g active)
        case COPEN_CAN_ID_LA400_KINEMATICS: {
            if (dlc >= 6) {
                // Toyota BO_ 36 KINEMATICS: YAW_RATE 1|10@0+ (0.244, -125 deg/s)
                uint16_t raw_yaw = (uint16_t)(((data[0] & 0x03) << 8) | data[1]);
                float yaw_dps = ((float)raw_yaw * 0.244f) - 125.0f;
                if (yaw_dps >= -150.0f && yaw_dps <= 150.0f) {
                    if (fabsf(yaw_dps) < 0.5f) yaw_dps = 0.0f;
                    state->yaw_rate_dps = yaw_dps;
                }

                // Toyota BO_ 36 KINEMATICS: ACCEL_Y 33|10@0+ (0.03589, -18.375 m/s^2)
                uint16_t raw_ay = (uint16_t)(((data[4] & 0x03) << 8) | data[5]);
                float raw_lat_g = (((float)raw_ay * 0.03589f) - 18.375f) / 9.80665f;
                if (raw_lat_g >= -2.5f && raw_lat_g <= 2.5f) {
                    if (fabsf(raw_lat_g) < 0.025f) raw_lat_g = 0.0f;
                    state->lat_g = state->lat_g * 0.6f + raw_lat_g * 0.4f;
                    if (fabsf(state->lat_g) < 0.015f) state->lat_g = 0.0f;
                    state->has_native_lat_g = true;
                }
            }
            break;
        }

        // 0x081: Steering Wheel Angle Sensor (50Hz, B2-B3 signed int16)
        case COPEN_CAN_ID_STEERING_081: {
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
        case COPEN_CAN_ID_STEERING_ANGLE: {
            if (dlc >= 2) {
                int16_t raw_steer = (int16_t)((data[0] << 8) | data[1]);
                float deg = (float)raw_steer * 0.1f;
                if (deg >= -720.0f && deg <= 720.0f) {
                    state->steering_deg = deg;
                }
            }
            break;
        }

        // 0x075: VSC Dynamics (Yaw Rate, Lateral G, Longitudinal G)
        case COPEN_CAN_ID_VSC_DYNAMICS: {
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

        // 0x076: VSC Brake Pressure (0 - 100%)
        case COPEN_CAN_ID_VSC_BRAKE: {
            if (dlc >= 7) {
                float brk = ((float)data[6] / 254.0f) * 100.0f;
                if (brk > 100.0f) brk = 100.0f;
                state->brake_pct     = brk;
                state->brake_pressed = (brk > 2.0f);
            }
            break;
        }

        // 0x212: VSC / ABS / TRC Status & Brake Switch
        case COPEN_CAN_ID_VSC_STATUS: {
            if (dlc >= 6) {
                state->vsc_active    = ((data[0] & 0x04) != 0) || ((data[3] & 0x08) != 0);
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

        // 0x231: Clutch / Reverse / Brake Switches
        case COPEN_CAN_ID_ECM_SWITCHES: {
            if (dlc >= 1) {
                state->clutch_pressed  = ((data[0] & 0x08) != 0);
                state->reverse_engaged = ((data[0] & 0x02) != 0) || (data[0] == 0x72);
                copen_update_5mt_gear(state);
            }
            break;
        }

        // 0x420: Coolant Temp & Oil Temp (10Hz)
        case COPEN_CAN_ID_CLUSTER_TEMP: {
            if (dlc >= 1) {
                if (!state->has_obd_coolant && data[0] > 0 && data[0] < 0xFE) {
                    float ect = (float)data[0] - 40.0f;
                    if (ect >= -30.0f && ect <= 150.0f) {
                        state->coolant_c       = ect;
                        state->has_obd_coolant = true;
                    }
                }
                if (dlc >= 2 && !state->has_obd_oil && data[1] >= 40 && data[1] < 0xFE) {
                    float ot = (float)data[1] - 40.0f;
                    if (ot >= 0.0f && ot <= 170.0f) {
                        state->oil_c       = ot;
                        state->has_obd_oil = true;
                    }
                } else {
                    copen_update_estimated_oil_and_torque(state);
                }
            }
            break;
        }

        // 0x620: Body / Alternator Voltage Status
        case COPEN_CAN_ID_BODY_STATUS: {
            if (dlc >= 2) {
                uint16_t raw_v = (uint16_t)(((data[1] & 0x0F) << 8) | data[0]);
                float v = (float)raw_v / 68.0f;
                if (v >= 9.0f && v <= 17.5f) {
                    state->battery_v    = v;
                    state->has_obd_batt = true;
                }
            }
            break;
        }

        // 0x7E8 / 0x7E9: OBD-II ISO 15765-4 Diagnostic Response from LA400 ECM
        case COPEN_CAN_ID_OBD_RESP_ECU:
        case COPEN_CAN_ID_OBD_RESP_SUB: {
            if (dlc >= 4 && data[1] == 0x41) {
                uint8_t pid = data[2];
                uint8_t A   = data[3];
                uint8_t B   = (dlc >= 5) ? data[4] : 0;

                switch (pid) {
                    case 0x05: // Engine Coolant Temperature (A - 40 C)
                        state->coolant_c       = (float)A - 40.0f;
                        state->has_obd_coolant = true;
                        copen_update_estimated_oil_and_torque(state);
                        break;

                    case 0x0B: // Intake Manifold Absolute Pressure (kPa, 0..255 kPa -> -1.0..+1.55 bar)
                        state->map_kpa     = (float)A;
                        state->boost_bar   = (state->map_kpa - state->baro_kpa) * 0.01f;
                        state->has_obd_map = true;
                        copen_update_estimated_oil_and_torque(state);
                        break;

                    case 0x0C: // Engine RPM (((A*256)+B)/4)
                        if (dlc >= 5) {
                            state->rpm          = (float)((A << 8) | B) * 0.25f;
                            state->has_live_rpm = true;
                            copen_update_5mt_gear(state);
                        }
                        break;

                    case 0x0D: // Vehicle Speed (A km/h)
                        state->has_live_speed = true;
                        copen_update_speed_derived(state, (float)A, now_ms);
                        copen_update_5mt_gear(state);
                        break;

                    case 0x0E: // Ignition Timing Advance (A/2 - 64 deg)
                        state->ign_timing_deg = ((float)A * 0.5f) - 64.0f;
                        state->has_obd_ign    = true;
                        break;

                    case 0x0F: // Intake Air Temperature (A - 40 C)
                        state->iat_c       = (float)A - 40.0f;
                        state->has_obd_iat = true;
                        break;

                    case 0x11: // Absolute Throttle Position (A * 100 / 255 %)
                        state->has_obd_thr_abs = true;
                        state->has_live_thr    = true;
                        if (!state->has_obd_rel_thr) {
                            state->throttle_pct = ((float)A * 100.0f) / 255.0f;
                            copen_update_estimated_oil_and_torque(state);
                        }
                        break;

                    case 0x33: // Barometric Pressure (A kPa)
                        if (A >= 70 && A <= 115) {
                            state->baro_kpa = (float)A;
                            if (state->has_obd_map) {
                                state->boost_bar = (state->map_kpa - state->baro_kpa) * 0.01f;
                            }
                        }
                        break;

                    case 0x42: // Control Module Voltage (((A*256)+B)/1000 V)
                        if (dlc >= 5) {
                            uint16_t mv = (uint16_t)((A << 8) | B);
                            if (mv > 5000 && mv < 20000) {
                                state->battery_v    = (float)mv * 0.001f;
                                state->has_obd_batt = true;
                            }
                        }
                        break;

                    case 0x45: // Relative Throttle Position (A * 100 / 255 %, zero-based 0..100%)
                        state->has_obd_rel_thr = true;
                        state->has_live_thr    = true;
                        state->throttle_pct    = ((float)A * 100.0f) / 255.0f;
                        copen_update_estimated_oil_and_torque(state);
                        break;

                    case 0x49: // Accelerator Pedal Position D (A * 100 / 255 %)
                        state->has_obd_pedal_d = true;
                        state->has_live_thr    = true;
                        if (!state->has_obd_rel_thr && !state->has_obd_thr_abs) {
                            state->throttle_pct = ((float)A * 100.0f) / 255.0f;
                            copen_update_estimated_oil_and_torque(state);
                        }
                        break;

                    case 0x5C: // Engine Oil Temperature (A - 40 C)
                        state->oil_c       = (float)A - 40.0f;
                        state->has_obd_oil = true;
                        break;

                    default:
                        break;
                }
            }
            break;
        }

        default:
            break;
    }

    copen_update_peaks(state);
}

static inline void copen_build_obd_pid_request(uint8_t pid, uint32_t *out_id, uint8_t *out_dlc, uint8_t out_data[8]) {
    *out_id  = COPEN_CAN_ID_OBD_REQ;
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
// Demo / Simulator Generator (GR Copen LA400A 5MT KF-VET Turbo Drive Cycle)
// ============================================================================
static inline void copen_step_simulation(copen_meter_state_t *st, uint32_t now_ms) {
    float t     = (float)now_ms * 0.001f;
    float cycle = fmodf(t, 18.0f);

    float rpm = 900.0f, spd = 0.0f, thr = 0.0f, brk = 0.0f;
    float steer = 0.0f, lon_g = 0.0f, lat_g = 0.0f, boost = -0.62f;
    bool  clutch = false, vsc = false;

    if (cycle < 1.2f) {
        // Idle blip before launch
        rpm   = 900.0f + 120.0f * sinf(cycle * 6.0f);
        spd   = 0.0f;
        thr   = 4.0f;
        boost = -0.60f;
    } else if (cycle < 3.6f) {
        // 1st gear turbo pull: 2,000 -> 7,150 rpm (triggers R35 SHIFT & 7,000rpm red flash)
        float p = (cycle - 1.2f) / 2.4f;
        rpm   = 2000.0f + p * 5150.0f;
        spd   = rpm / 163.9f;
        thr   = 100.0f;
        boost = -0.15f + p * 1.15f; // up to +1.00 bar
        lon_g = 0.48f;
        steer = 8.0f * sinf(p * 3.14159f);
        lat_g = 0.16f * sinf(p * 3.14159f);
    } else if (cycle < 4.0f) {
        // Clutch-in shift 1 -> 2
        clutch = true;
        spd    = 43.6f;
        rpm    = 7150.0f - ((cycle - 3.6f) / 0.4f) * 2900.0f;
        thr    = 0.0f;
        boost  = -0.52f;
        lon_g  = 0.02f;
    } else if (cycle < 7.2f) {
        // 2nd gear turbo pull: 4,250 -> 7,250 rpm
        float p = (cycle - 4.0f) / 3.2f;
        rpm   = 4250.0f + p * 3000.0f;
        spd   = rpm / 94.9f;
        thr   = 100.0f;
        boost = 0.45f + p * 0.63f; // up to +1.08 bar
        lon_g = 0.42f;
        steer = -34.0f * sinf(p * 3.14159f);
        lat_g = -0.64f * sinf(p * 3.14159f);
    } else if (cycle < 7.6f) {
        // Clutch-in shift 2 -> 3
        clutch = true;
        spd    = 76.4f;
        rpm    = 7250.0f - ((cycle - 7.2f) / 0.4f) * 2250.0f;
        thr    = 0.0f;
        boost  = -0.55f;
        lon_g  = 0.03f;
    } else if (cycle < 11.4f) {
        // 3rd gear pull: 5,000 -> 7,150 rpm (up to ~111 km/h)
        float p = (cycle - 7.6f) / 3.8f;
        rpm   = 5000.0f + p * 2150.0f;
        spd   = rpm / 64.4f;
        thr   = 100.0f;
        boost = 0.72f + p * 0.34f; // +1.06 bar
        lon_g = 0.32f;
        steer = 14.0f * sinf(p * 6.283f);
        lat_g = 0.25f * sinf(p * 6.283f);
    } else if (cycle < 13.6f) {
        // 4th gear highway pull: 5,300 -> 6,600 rpm (up to ~140 km/h)
        float p = (cycle - 11.4f) / 2.2f;
        rpm   = 5300.0f + p * 1300.0f;
        spd   = rpm / 47.2f;
        thr   = 92.0f;
        boost = 0.85f + 0.18f * sinf(p * 3.14159f);
        lon_g = 0.22f;
    } else {
        // Braking + heel-and-toe downshift + cornering G
        float p = (cycle - 13.6f) / 4.4f;
        spd     = 140.0f - p * 105.0f;
        brk     = (p < 0.80f) ? (88.0f - p * 28.0f) : 12.0f;
        clutch  = (p > 0.35f && p < 0.45f) || (p > 0.68f && p < 0.78f);
        thr     = clutch ? 55.0f : 0.0f;
        float active_ratio = (p < 0.40f) ? 47.2f : ((p < 0.73f) ? 64.4f : 94.9f);
        rpm     = spd * active_ratio + (clutch ? 550.0f : 0.0f);
        if (rpm < 900.0f) rpm = 900.0f;
        boost   = clutch ? -0.32f : -0.66f;
        lon_g   = -0.96f * (brk / 100.0f);
        steer   = 108.0f * sinf(p * 3.14159f);
        lat_g   = 1.04f * sinf(p * 3.14159f);
        vsc     = (fabsf(lat_g) > 0.96f);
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
    copen_decode_can_frame(st, COPEN_CAN_ID_ECM_RPM_SPD, 8, f201, now_ms);

    uint8_t f231[8] = { (uint8_t)(clutch ? 0x08 : 0x00), 0x00, 0, 0, 0, 0, 0, 0 };
    copen_decode_can_frame(st, COPEN_CAN_ID_ECM_SWITCHES, 8, f231, now_ms);

    int16_t b_lon = (int16_t)(128.0f + lon_g / 0.02f);
    int16_t b_lat = (int16_t)(128.0f + lat_g / 0.02f);
    uint8_t f075[8] = { 0, 0, (uint8_t)b_lon, (uint8_t)b_lat, 0, 0x80, 0x00, 0 };
    copen_decode_can_frame(st, COPEN_CAN_ID_VSC_DYNAMICS, 8, f075, now_ms);

    uint8_t raw_brk = (uint8_t)((brk / 100.0f) * 254.0f);
    uint8_t f076[8] = { 0, 0, 0, 0, 0, 0, raw_brk, 0 };
    copen_decode_can_frame(st, COPEN_CAN_ID_VSC_BRAKE, 8, f076, now_ms);

    uint8_t f212[8] = { (uint8_t)(vsc ? 0x04 : 0x00), 0, 0, 0, (uint8_t)(brk > 2.0f ? 0x08 : 0x00), 0, 0, 0 };
    copen_decode_can_frame(st, COPEN_CAN_ID_VSC_STATUS, 8, f212, now_ms);

    int16_t raw_str = (int16_t)(steer * 10.0f);
    uint8_t f4b1[8] = { (uint8_t)((raw_str >> 8) & 0xFF), (uint8_t)(raw_str & 0xFF), 0, 0, 0, 0, 0, 0 };
    copen_decode_can_frame(st, COPEN_CAN_ID_STEERING_ANGLE, 8, f4b1, now_ms);

    float diff = (steer / 180.0f) * 4.2f;
    uint16_t rfl = (uint16_t)(((spd - diff > 0.0f) ? (spd - diff) : 0.0f) * 100.0f + 10000.0f);
    uint16_t rfr = (uint16_t)(((spd + diff > 0.0f) ? (spd + diff) : 0.0f) * 100.0f + 10000.0f);
    uint16_t rrl = (uint16_t)(((spd - diff * 0.85f > 0.0f) ? (spd - diff * 0.85f) : 0.0f) * 100.0f + 10000.0f);
    uint16_t rrr = (uint16_t)(((spd + diff * 0.85f > 0.0f) ? (spd + diff * 0.85f) : 0.0f) * 100.0f + 10000.0f);
    uint8_t f4b0[8] = {
        (uint8_t)(rfl >> 8), (uint8_t)(rfl & 0xFF),
        (uint8_t)(rfr >> 8), (uint8_t)(rfr & 0xFF),
        (uint8_t)(rrl >> 8), (uint8_t)(rrl & 0xFF),
        (uint8_t)(rrr >> 8), (uint8_t)(rrr & 0xFF)
    };
    copen_decode_can_frame(st, COPEN_CAN_ID_WHEEL_SPEEDS, 8, f4b0, now_ms);

    float cool = 89.0f + 3.5f * sinf(t * 0.08f);
    float oil  = 96.0f + 5.0f * sinf(t * 0.06f);
    uint8_t f420[8] = { (uint8_t)(cool + 40.0f), (uint8_t)(oil + 40.0f), 0, 0, 0x01, 0, 0, 0 };
    copen_decode_can_frame(st, COPEN_CAN_ID_CLUSTER_TEMP, 8, f420, now_ms);

    st->boost_bar = boost;
    st->map_kpa   = st->baro_kpa + boost * 100.0f;
    st->iat_c     = 31.0f + ((boost > 0.2f) ? (boost - 0.2f) * 14.0f : 0.0f) + 2.0f * sinf(t * 0.05f);
    st->ign_timing_deg = 12.0f + (rpm / 7500.0f) * 20.0f - ((boost > 0.0f) ? boost * 8.0f : 0.0f);
    copen_update_estimated_oil_and_torque(st);
    copen_update_peaks(st);
}

#ifdef __cplusplus
}
#endif

#endif // COPEN_CAN_DECODER_H
