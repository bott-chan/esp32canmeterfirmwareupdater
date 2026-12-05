#ifndef VEHICLE_CAN_DECODER_H
#define VEHICLE_CAN_DECODER_H

#include <stdint.h>
#include <stdbool.h>
#include <math.h>
#include "vehicle_config.h"

#ifdef __cplusplus
extern "C" {
#endif

// ============================================================================
// Universal OBD-II ISO 15765-4 + Vehicle-Specific CAN Broadcast Decoder
// Extend the `switch (can_id)` block below with your car's native CAN IDs!
// ============================================================================
#define VEHICLE_CAN_ID_OBD_REQ        0x7DF  // OBD-II Functional Broadcast Request
#define VEHICLE_CAN_ID_OBD_REQ_ECU    0x7E0  // OBD-II Physical ECU Request
#define VEHICLE_CAN_ID_OBD_RESP_ECU   0x7E8  // OBD-II Physical ECU Response
#define VEHICLE_CAN_ID_OBD_RESP_SUB   0x7E9  // Secondary ECU Response

// Example native CAN IDs (uncomment / remap per target vehicle):
// #define VEHICLE_CAN_ID_NATIVE_RPM_SPD   0x201
// #define VEHICLE_CAN_ID_NATIVE_WHEEL_SPD 0x4B0
// #define VEHICLE_CAN_ID_NATIVE_STEER     0x4B1
// #define VEHICLE_CAN_ID_NATIVE_G_SENSOR  0x075
// #define VEHICLE_CAN_ID_NATIVE_TEMP      0x420

typedef struct {
    uint32_t can_id;
    uint8_t  dlc;
    uint8_t  data[8];
    uint32_t rx_count;
    uint32_t last_seen_ms;
} vehicle_can_log_entry_t;

#define VEHICLE_CAN_LOG_MAX_IDS 14

typedef struct {
    // 1. Powertrain & Gear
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

    // 2. Driver Inputs
    float    throttle_pct;
    float    brake_pct;
    bool     brake_pressed;
    float    steering_deg;

    // 3. Chassis Dynamics & 4-Wheel Speeds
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
    float    peak_slip_kmh;

    // 6. Bus Diagnostics & Mode Flags
    uint32_t total_rx_frames;
    uint32_t last_rx_ms;
    uint32_t prev_speed_ms;
    float    prev_speed_kmh;
    bool     has_native_rpm;
    bool     has_native_g_sensor;
    bool     has_obd_coolant;
    bool     has_obd_oil;
    bool     has_obd_map;
    bool     sim_mode;
    bool     listen_only_mode;
    vehicle_can_log_entry_t can_log[VEHICLE_CAN_LOG_MAX_IDS];
} vehicle_meter_state_t;

static inline void vehicle_state_init(vehicle_meter_state_t *st, bool start_in_sim) {
    for (unsigned int i = 0; i < sizeof(vehicle_meter_state_t); ++i) {
        ((uint8_t *)st)[i] = 0;
    }
    st->gear_char        = 'N';
    st->baro_kpa         = 101.3f;
    st->map_kpa          = 35.0f;
    st->boost_bar        = -0.66f;
    st->coolant_c        = 86.0f;
    st->oil_c            = 92.0f;
    st->iat_c            = 32.0f;
    st->ign_timing_deg   = 14.0f;
    st->battery_v        = 14.1f;
    st->peak_boost_bar   = -0.80f;
    st->peak_map_kpa     = 35.0f;
    st->peak_coolant_c   = 86.0f;
    st->peak_oil_c       = 92.0f;
    st->peak_iat_c       = 32.0f;
    st->peak_ign_deg     = 14.0f;
    st->sim_mode         = start_in_sim;
    st->listen_only_mode = false;
}

static inline void vehicle_reset_peaks(vehicle_meter_state_t *st) {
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

static inline void vehicle_update_peaks(vehicle_meter_state_t *st) {
    if (st->rpm > st->peak_rpm)                   st->peak_rpm = st->rpm;
    if (st->boost_bar > st->peak_boost_bar)       st->peak_boost_bar = st->boost_bar;
    if (st->map_kpa > st->peak_map_kpa)           st->peak_map_kpa = st->map_kpa;
    if (st->throttle_pct > st->peak_throttle_pct) st->peak_throttle_pct = st->throttle_pct;
    if (st->brake_pct > st->peak_brake_pct)       st->peak_brake_pct = st->brake_pct;
    if (st->coolant_c > st->peak_coolant_c)       st->peak_coolant_c = st->coolant_c;
    if (st->oil_c > st->peak_oil_c)               st->peak_oil_c = st->oil_c;
    if (st->iat_c > st->peak_iat_c)               st->peak_iat_c = st->iat_c;
    if (st->speed_kmh > st->peak_speed_kmh)       st->peak_speed_kmh = st->speed_kmh;
    float abs_str = fabsf(st->steering_deg);
    if (abs_str > st->peak_steer_deg)             st->peak_steer_deg = abs_str;
    float abs_lat = fabsf(st->lat_g);
    if (abs_lat > st->peak_lat_g)                 st->peak_lat_g = abs_lat;
    float abs_lon = fabsf(st->lon_g);
    if (abs_lon > st->peak_lon_g)                 st->peak_lon_g = abs_lon;
    if (st->engine_torque_nm > st->peak_torque_nm) st->peak_torque_nm = st->engine_torque_nm;
    if (st->ign_timing_deg > st->peak_ign_deg)    st->peak_ign_deg = st->ign_timing_deg;
    float slip = fabsf(fmaxf(st->wheel_fl_kmh, st->wheel_fr_kmh) - fminf(st->wheel_rl_kmh, st->wheel_rr_kmh));
    if (slip > st->peak_slip_kmh)                 st->peak_slip_kmh = slip;
}

static inline void vehicle_record_can_log(vehicle_meter_state_t *st, uint32_t can_id, uint8_t dlc, const uint8_t *data, uint32_t now_ms) {
    uint8_t d = (dlc > 8) ? 8 : dlc;
    for (uint8_t i = 0; i < VEHICLE_CAN_LOG_MAX_IDS; ++i) {
        if (st->can_log[i].rx_count > 0 && st->can_log[i].can_id == can_id) {
            st->can_log[i].dlc = d;
            for (uint8_t b = 0; b < d; ++b) st->can_log[i].data[b] = data[b];
            st->can_log[i].rx_count++;
            st->can_log[i].last_seen_ms = now_ms;
            return;
        }
    }
    uint8_t slot = st->total_rx_frames % VEHICLE_CAN_LOG_MAX_IDS;
    for (uint8_t i = 0; i < VEHICLE_CAN_LOG_MAX_IDS; ++i) {
        if (st->can_log[i].rx_count == 0) { slot = i; break; }
    }
    st->can_log[slot].can_id = can_id;
    st->can_log[slot].dlc    = d;
    for (uint8_t b = 0; b < d; ++b) st->can_log[slot].data[b] = data[b];
    st->can_log[slot].rx_count = 1;
    st->can_log[slot].last_seen_ms = now_ms;
}

// Generic 5MT/6MT gear estimator by RPM/Speed ratio (customize ratios for your transmission!)
static inline void vehicle_update_gear_estimate(vehicle_meter_state_t *st) {
    if (st->reverse_engaged) {
        st->gear_char = 'R';
        st->gear_num  = 0;
        return;
    }
    if (st->clutch_pressed || st->speed_kmh < 4.0f || st->rpm < 700.0f) {
        st->gear_char = 'N';
        st->gear_num  = 0;
        return;
    }
    float ratio = st->rpm / st->speed_kmh;
    if      (ratio > 125.0f) { st->gear_num = 1; st->gear_char = '1'; }
    else if (ratio >  76.0f) { st->gear_num = 2; st->gear_char = '2'; }
    else if (ratio >  53.0f) { st->gear_num = 3; st->gear_char = '3'; }
    else if (ratio >  39.0f) { st->gear_num = 4; st->gear_char = '4'; }
    else if (ratio >  29.0f) { st->gear_num = 5; st->gear_char = '5'; }
    else                     { st->gear_num = 6; st->gear_char = '6'; }
}

static inline void vehicle_build_obd_pid_request(uint8_t pid, uint32_t *out_id, uint8_t *out_dlc, uint8_t out_data[8]) {
    *out_id = VEHICLE_CAN_ID_OBD_REQ;
    *out_dlc = 8;
    out_data[0] = 0x02;
    out_data[1] = 0x01;
    out_data[2] = pid;
    out_data[3] = 0xCC;
    out_data[4] = 0xCC;
    out_data[5] = 0xCC;
    out_data[6] = 0xCC;
    out_data[7] = 0xCC;
}

static inline void vehicle_decode_can_frame(vehicle_meter_state_t *st, uint32_t can_id, uint8_t dlc, const uint8_t *data, uint32_t now_ms) {
    st->total_rx_frames++;
    st->last_rx_ms = now_ms;
    vehicle_record_can_log(st, can_id, dlc, data, now_ms);

    // 1. Standard OBD-II Mode 01 Response (0x7E8 / 0x7E9)
    if ((can_id == VEHICLE_CAN_ID_OBD_RESP_ECU || can_id == VEHICLE_CAN_ID_OBD_RESP_SUB) && dlc >= 4 && data[1] == 0x41) {
        uint8_t pid = data[2];
        uint8_t A   = data[3];
        uint8_t B   = (dlc >= 5) ? data[4] : 0;
        switch (pid) {
            case 0x05: st->has_obd_coolant = true; st->coolant_c = (float)A - 40.0f; break;
            case 0x0B:
                st->has_obd_map = true;
                st->map_kpa = (float)A;
                st->boost_bar = (st->map_kpa - st->baro_kpa) / 100.0f;
                break;
            case 0x0C:
                if (!st->has_native_rpm) {
                    st->rpm = (float)(((uint16_t)A << 8) | B) * 0.25f;
                    vehicle_update_gear_estimate(st);
                }
                break;
            case 0x0D:
                st->speed_kmh = (float)A;
                st->wheel_fl_kmh = st->wheel_fr_kmh = st->wheel_rl_kmh = st->wheel_rr_kmh = st->speed_kmh;
                if (st->prev_speed_ms > 0 && now_ms > st->prev_speed_ms) {
                    float dt = (float)(now_ms - st->prev_speed_ms) / 1000.0f;
                    if (dt > 0.02f && dt < 1.0f && !st->has_native_g_sensor) {
                        st->lon_g = ((st->speed_kmh - st->prev_speed_kmh) / 3.6f) / (dt * 9.80665f);
                    }
                }
                st->prev_speed_ms = now_ms;
                st->prev_speed_kmh = st->speed_kmh;
                vehicle_update_gear_estimate(st);
                break;
            case 0x0E: st->ign_timing_deg = ((float)A / 2.0f) - 64.0f; break;
            case 0x0F: st->iat_c = (float)A - 40.0f; break;
            case 0x11: st->throttle_pct = ((float)A * 100.0f) / 255.0f; break;
            case 0x33: st->baro_kpa = (float)A; break;
            case 0x42: st->battery_v = (float)(((uint16_t)A << 8) | B) / 1000.0f; break;
            case 0x5C: st->has_obd_oil = true; st->oil_c = (float)A - 40.0f; break;
            default: break;
        }
        vehicle_update_peaks(st);
        return;
    }

    // 2. Add target vehicle native broadcast CAN IDs below (inspect live IDs in Tab 8 [CAN]):
    switch (can_id) {
        // case VEHICLE_CAN_ID_NATIVE_RPM_SPD:
        //     st->has_native_rpm = true;
        //     // Parse data[0..7] -> st->rpm, st->speed_kmh, st->throttle_pct ...
        //     break;
        default:
            break;
    }
    vehicle_update_peaks(st);
}

// Smooth bench demo simulation when not connected to live CAN bus
static inline void vehicle_step_simulation(vehicle_meter_state_t *st, uint32_t now_ms) {
    float t = (float)now_ms / 1000.0f;
    float p = 0.5f - 0.5f * cosf(t * 0.65f);
    st->sim_mode     = true;
    st->rpm          = 950.0f + p * ((float)VEHICLE_REV_LIMIT_RPM - 1100.0f);
    st->speed_kmh    = p * ((float)VEHICLE_SPEED_MAX_KMH * 0.78f);
    st->throttle_pct = (p > 0.15f) ? (30.0f + p * 70.0f) : 0.0f;
    st->brake_pct    = (p < 0.12f) ? 65.0f : 0.0f;
#if VEHICLE_IS_TURBO
    st->boost_bar    = -0.65f + p * 1.75f;
#else
    st->boost_bar    = -0.82f + p * 0.80f;
#endif
    st->map_kpa      = st->baro_kpa + st->boost_bar * 100.0f;
    st->coolant_c    = 88.0f + 4.0f * sinf(t * 0.12f);
    st->oil_c        = 95.0f + 5.0f * sinf(t * 0.09f);
    st->iat_c        = 30.0f + p * 18.0f;
    st->battery_v    = 14.1f + 0.15f * sinf(t * 0.4f);
    st->ign_timing_deg = 12.0f + p * 18.0f;
    st->engine_torque_nm = 25.0f + p * ((float)VEHICLE_TORQUE_MAX_NM * 0.85f);
    st->steering_deg = 45.0f * sinf(t * 0.5f);
    st->lat_g        = 0.72f * sinf(t * 0.5f);
    st->lon_g        = 0.45f * cosf(t * 0.65f);
    st->wheel_fl_kmh = st->speed_kmh - st->lat_g * 1.5f;
    st->wheel_fr_kmh = st->speed_kmh + st->lat_g * 1.5f;
    st->wheel_rl_kmh = st->speed_kmh;
    st->wheel_rr_kmh = st->speed_kmh;
    vehicle_update_gear_estimate(st);
    vehicle_update_peaks(st);
}

#ifdef __cplusplus
}
#endif

#endif // VEHICLE_CAN_DECODER_H
