#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include "../include/r56_can_decoder.h"

#define ASSERT_NEAR(actual, expected, tol, msg) do { \
    if (fabsf((actual) - (expected)) > (tol)) { \
        printf("[FAIL] %s: expected %.2f, got %.2f\n", msg, (float)(expected), (float)(actual)); \
        return 1; \
    } else { \
        printf("[PASS] %s: %.2f\n", msg, (float)(actual)); \
    } \
} while (0)

int main(void) {
    printf("=== MINI R56 Cooper S (6MT) Circuit Telemetry Unit Test ===\n");

    r56_meter_state_t st;
    r56_state_init(&st, false);

    // 1. Test 0x0AA (RPM = 4600, Accel = 100%)
    // raw_rpm = 4600 * 4 = 18400 (0x47E0 -> B4=0xE0, B5=0x47)
    uint8_t frame_0aa[8] = { 0x00, 0x00, 0x00, 0xFE, 0xE0, 0x47, 0x00, 0x00 };
    r56_decode_can_frame(&st, R56_CAN_ID_TORQUE_RPM, 8, frame_0aa, 100);
    ASSERT_NEAR(st.rpm, 4600.0f, 0.1f, "0x0AA RPM Decode (4600 rpm)");
    ASSERT_NEAR(st.throttle_pct, 100.0f, 0.1f, "0x0AA Accel Pedal Decode (100%)");

    // 2. Test 0x1A0 (Speed = 100.0 km/h, Lon G = +0.50G, Lat G = -0.80G) + 6MT Gear 3rd!
    // At 4600 rpm & 100 km/h, ratio = 46.0 -> R56 6MT 3rd Gear!
    // raw_spd = 1000 (0x03E8 -> B0=0xE8, B1=0x03)
    // lon_g = +0.50G -> 128 + 25 = 153, lat_g = -0.80G -> 128 - 40 = 88
    uint8_t frame_1a0[8] = { 0xE8, 0x03, 153, 88, 0x00, 0x00, 0x00, 0x00 };
    r56_decode_can_frame(&st, R56_CAN_ID_SPEED_ACCEL_G, 8, frame_1a0, 105);
    ASSERT_NEAR(st.speed_kmh, 100.0f, 0.1f, "0x1A0 Vehicle Speed Decode (100.0 km/h)");
    ASSERT_NEAR(st.lon_g, 0.50f, 0.02f, "0x1A0 Longitudinal G Decode (+0.50 G)");
    ASSERT_NEAR(st.lat_g, -0.80f, 0.02f, "0x1A0 Lateral G Decode (-0.80 G)");
    if (st.gear_char != '3') {
        printf("[FAIL] 6MT Gear Estimation: expected '3', got '%c'\n", st.gear_char);
        return 1;
    }
    printf("[PASS] 6MT Gear Estimation (4600 rpm @ 100 km/h): Gear '%c'\n", st.gear_char);

    // 3. Test 0x0A8 Clutch Pedal Depressed -> Gear should become 'N'
    uint8_t frame_0a8[8] = { 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00 };
    r56_decode_can_frame(&st, R56_CAN_ID_TORQUE_CLUTCH, 8, frame_0a8, 108);
    if (st.gear_char != 'N') {
        printf("[FAIL] 6MT Clutch Disengaged Gear: expected 'N', got '%c'\n", st.gear_char);
        return 1;
    }
    printf("[PASS] 6MT Clutch Depressed -> Gear '%c'\n", st.gear_char);

    // 3b. Test 0x3B0 Reverse Gear Status (0xFE = Engaged, 0xFD = Disengaged)
    uint8_t frame_3b0_rev[2] = { 0xFE, 0xFF };
    r56_decode_can_frame(&st, R56_CAN_ID_REVERSE_STATUS, 2, frame_3b0_rev, 110);
    if (st.gear_char != 'R' || !st.reverse_engaged) {
        printf("[FAIL] Reverse Engaged Test: expected 'R', got '%c'\n", st.gear_char);
        return 1;
    }
    printf("[PASS] Reverse Engaged (0x3B0 byte0=0xFE) -> Gear '%c'\n", st.gear_char);

    uint8_t frame_3b0_fwd[2] = { 0xFD, 0xFF };
    r56_decode_can_frame(&st, R56_CAN_ID_REVERSE_STATUS, 2, frame_3b0_fwd, 111);
    if (st.reverse_engaged) {
        printf("[FAIL] Reverse Disengaged Test: reverse_engaged still true\n");
        return 1;
    }
    printf("[PASS] Reverse Disengaged (0x3B0 byte0=0xFD) -> Not Reverse\n");

    // 4. Test 0x0CE (4-Wheel Individual Speeds: FL=98, FR=102, RL=97, RR=101 km/h)
    uint16_t r_fl = 98 * 16, r_fr = 102 * 16, r_rl = 97 * 16, r_rr = 101 * 16;
    uint8_t frame_0ce[8] = {
        (uint8_t)(r_fl & 0xFF), (uint8_t)(r_fl >> 8),
        (uint8_t)(r_fr & 0xFF), (uint8_t)(r_fr >> 8),
        (uint8_t)(r_rl & 0xFF), (uint8_t)(r_rl >> 8),
        (uint8_t)(r_rr & 0xFF), (uint8_t)(r_rr >> 8)
    };
    r56_decode_can_frame(&st, R56_CAN_ID_WHEEL_SPEEDS, 8, frame_0ce, 112);
    ASSERT_NEAR(st.wheel_fl_kmh, 98.0f, 0.1f, "0x0CE Wheel FL Speed (98 km/h)");
    ASSERT_NEAR(st.wheel_fr_kmh, 102.0f, 0.1f, "0x0CE Wheel FR Speed (102 km/h)");
    ASSERT_NEAR(st.wheel_rl_kmh, 97.0f, 0.1f, "0x0CE Wheel RL Speed (97 km/h)");
    ASSERT_NEAR(st.wheel_rr_kmh, 101.0f, 0.1f, "0x0CE Wheel RR Speed (101 km/h)");

    // 5. Test 0x19E (DSC Brake Opening 50%) & 0x7E8 (+1.30 bar Boost)
    uint8_t frame_19e[8] = { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 127, 0x00 };
    r56_decode_can_frame(&st, R56_CAN_ID_DSC_BRAKE, 8, frame_19e, 115);
    ASSERT_NEAR(st.brake_pct, 50.0f, 0.2f, "0x19E DSC Brake Opening Decode (50%)");

    uint8_t frame_7e8_uds[8] = { 0x05, 0x62, 0x58, 0x0B, 0x09, 0x09, 0x00, 0x00 };
    r56_decode_can_frame(&st, R56_CAN_ID_OBD_RESP_DME, 8, frame_7e8_uds, 200);
    ASSERT_NEAR(st.boost_bar, 1.30f, 0.02f, "0x7E8 UDS 0x580B High-Res Boost (+1.30 bar)");

    printf("=== ALL R56 6MT CIRCUIT TELEMETRY TESTS PASSED (%lu frames) ===\n",
           (unsigned long)st.total_rx_frames);
    return 0;
}
