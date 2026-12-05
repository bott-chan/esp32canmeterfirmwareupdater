#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include "../include/rx8_can_decoder.h"

#define ASSERT_NEAR(actual, expected, tol, msg) do { \
    if (fabsf((actual) - (expected)) > (tol)) { \
        printf("[FAIL] %s: expected %.2f, got %.2f\n", msg, (float)(expected), (float)(actual)); \
        return 1; \
    } else { \
        printf("[PASS] %s: %.2f\n", msg, (float)(actual)); \
    } \
} while (0)

int main(void) {
    printf("=== Mazda RX-8 SE3P (Chuki 6MT / 13B-MSP) CAN Decoder Unit Test ===\n");

    rx8_meter_state_t st;
    rx8_state_init(&st, false);

    // 1. Test 0x201 (RPM = 8400 rpm, Speed = 140.0 km/h, Accel = 100%)
    // raw_rpm = 8400 * 4 = 33600 (0x8340 -> B0=0x83, B1=0x40)
    // raw_spd = 140.0 * 100 + 10000 = 24000 (0x5DC0 -> B4=0x5D, B5=0xC0)
    // raw_thr = 200 (100.0%) -> B6=200
    // At 8400 rpm & 140 km/h, ratio = 60.0 -> RX-8 SE3P 6MT 3rd Gear!
    uint8_t frame_201[8] = { 0x83, 0x40, 0x00, 0x00, 0x5D, 0xC0, 200, 0x00 };
    rx8_decode_can_frame(&st, RX8_CAN_ID_PCM_RPM_SPD, 8, frame_201, 100);
    ASSERT_NEAR(st.rpm, 8400.0f, 0.1f, "0x201 RPM Decode (8400 rpm)");
    ASSERT_NEAR(st.speed_kmh, 140.0f, 0.1f, "0x201 Vehicle Speed Decode (140.0 km/h)");
    ASSERT_NEAR(st.throttle_pct, 100.0f, 0.1f, "0x201 Accel Pedal Decode (100%)");
    if (st.gear_char != '3') {
        printf("[FAIL] RX-8 6MT Gear Estimation: expected '3', got '%c'\n", st.gear_char);
        return 1;
    }
    printf("[PASS] RX-8 6MT Gear Estimation (8400 rpm @ 140 km/h): Gear '%c'\n", st.gear_char);

    // 2. Test 0x231 Clutch Pedal Depressed -> Gear should become 'N'
    uint8_t frame_231[8] = { 0x08, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 };
    rx8_decode_can_frame(&st, RX8_CAN_ID_PCM_SWITCHES, 8, frame_231, 108);
    if (st.gear_char != 'N') {
        printf("[FAIL] RX-8 6MT Clutch Disengaged Gear: expected 'N', got '%c'\n", st.gear_char);
        return 1;
    }
    printf("[PASS] RX-8 6MT Clutch Depressed -> Gear '%c'\n", st.gear_char);

    // 3. Test 0x4B0 (4-Wheel Individual Speeds: FL=98, FR=102, RL=97, RR=101 km/h)
    uint16_t r_fl = 98 * 100 + 10000;
    uint16_t r_fr = 102 * 100 + 10000;
    uint16_t r_rl = 97 * 100 + 10000;
    uint16_t r_rr = 101 * 100 + 10000;
    uint8_t frame_4b0[8] = {
        (uint8_t)(r_fl >> 8), (uint8_t)(r_fl & 0xFF),
        (uint8_t)(r_fr >> 8), (uint8_t)(r_fr & 0xFF),
        (uint8_t)(r_rl >> 8), (uint8_t)(r_rl & 0xFF),
        (uint8_t)(r_rr >> 8), (uint8_t)(r_rr & 0xFF)
    };
    rx8_decode_can_frame(&st, RX8_CAN_ID_WHEEL_SPEEDS, 8, frame_4b0, 112);
    ASSERT_NEAR(st.wheel_fl_kmh, 98.0f, 0.1f, "0x4B0 Wheel FL Speed (98 km/h)");
    ASSERT_NEAR(st.wheel_fr_kmh, 102.0f, 0.1f, "0x4B0 Wheel FR Speed (102 km/h)");
    ASSERT_NEAR(st.wheel_rl_kmh, 97.0f, 0.1f, "0x4B0 Wheel RL Speed (97 km/h)");
    ASSERT_NEAR(st.wheel_rr_kmh, 101.0f, 0.1f, "0x4B0 Wheel RR Speed (101 km/h)");

    // 4. Test 0x420 (Cluster Coolant = 92C, Oil = 102C) & 0x4B1 (Steering Angle = -45.0 deg)
    uint8_t frame_420[8] = { (uint8_t)(92 + 40), (uint8_t)(102 + 40), 0x00, 0x00, 0x01, 0x00, 0x00, 0x00 };
    rx8_decode_can_frame(&st, RX8_CAN_ID_CLUSTER_TEMP, 8, frame_420, 115);
    ASSERT_NEAR(st.coolant_c, 92.0f, 0.1f, "0x420 Coolant Temp Decode (92 C)");
    ASSERT_NEAR(st.oil_c, 102.0f, 0.1f, "0x420 Oil Temp Decode (102 C)");

    int16_t raw_str = -450; // -45.0 deg
    uint8_t frame_4b1[8] = { (uint8_t)((raw_str >> 8) & 0xFF), (uint8_t)(raw_str & 0xFF), 0, 0, 0, 0, 0, 0 };
    rx8_decode_can_frame(&st, RX8_CAN_ID_STEERING_ANGLE, 8, frame_4b1, 118);
    ASSERT_NEAR(st.steering_deg, -45.0f, 0.1f, "0x4B1 Steering Angle Decode (-45.0 deg)");

    // 5. Test 0x076 (DSC Brake Opening 50%) & 0x7E8 (OBD Mode 01 MAP = 36 kPa -> Vacuum -0.65 bar)
    uint8_t frame_076[8] = { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 127, 0x00 };
    rx8_decode_can_frame(&st, RX8_CAN_ID_DSC_BRAKE, 8, frame_076, 120);
    ASSERT_NEAR(st.brake_pct, 50.0f, 0.2f, "0x076 DSC Brake Opening Decode (50%)");

    uint8_t frame_7e8_map[8] = { 0x03, 0x41, 0x0B, 36, 0x00, 0x00, 0x00, 0x00 };
    rx8_decode_can_frame(&st, RX8_CAN_ID_OBD_RESP_PCM, 8, frame_7e8_map, 200);
    ASSERT_NEAR(st.boost_bar, -0.65f, 0.02f, "0x7E8 OBD MAP Vacuum (-0.65 bar)");

    printf("=== ALL RX-8 SE3P 6MT CIRCUIT TELEMETRY TESTS PASSED (%lu frames) ===\n",
           (unsigned long)st.total_rx_frames);
    return 0;
}

