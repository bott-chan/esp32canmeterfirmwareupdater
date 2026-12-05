#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include "../include/copen_can_decoder.h"

#define ASSERT_NEAR(actual, expected, tol, msg) do { \
    if (fabsf((actual) - (expected)) > (tol)) { \
        printf("[FAIL] %s: expected %.2f, got %.2f\n", msg, (float)(expected), (float)(actual)); \
        return 1; \
    } else { \
        printf("[PASS] %s: %.2f\n", msg, (float)(actual)); \
    } \
} while (0)

int main(void) {
    printf("=== GR Copen LA400A (5MT / KF-VET) CAN & OBD-II Decoder Unit Test ===\n");

    copen_meter_state_t st;
    copen_state_init(&st, false);

    // 1. Test 0x7E8 OBD-II RPM = 6440 rpm & Speed = 100 km/h (ratio 64.4 -> 5MT 3rd Gear!)
    uint16_t raw_rpm = 6440 * 4;
    uint8_t frame_rpm[8] = { 0x04, 0x41, 0x0C, (uint8_t)(raw_rpm >> 8), (uint8_t)(raw_rpm & 0xFF), 0, 0, 0 };
    copen_decode_can_frame(&st, COPEN_CAN_ID_OBD_RESP_ECU, 8, frame_rpm, 100);

    uint8_t frame_spd[8] = { 0x03, 0x41, 0x0D, 100, 0, 0, 0, 0 };
    copen_decode_can_frame(&st, COPEN_CAN_ID_OBD_RESP_ECU, 8, frame_spd, 110);

    ASSERT_NEAR(st.rpm, 6440.0f, 0.1f, "0x7E8 OBD RPM Decode (6440 rpm)");
    ASSERT_NEAR(st.speed_kmh, 100.0f, 0.1f, "0x7E8 OBD Speed Decode (100 km/h)");
    ASSERT_NEAR(st.wheel_fl_kmh, 100.0f, 0.1f, "Wheel Speed Fallback Mirror (100 km/h)");
    if (st.gear_char != '3') {
        printf("[FAIL] LA400 5MT 3rd Gear Estimation: expected '3', got '%c'\n", st.gear_char);
        return 1;
    }
    printf("[PASS] LA400 5MT 3rd Gear Estimation (6440 rpm @ 100 km/h): Gear '%c'\n", st.gear_char);

    // 2. Test 0x7E8 MAP = 196 kPa -> Turbo Boost ~ +0.95 bar (baro 101.3 kPa)
    uint8_t frame_map[8] = { 0x03, 0x41, 0x0B, 196, 0, 0, 0, 0 };
    copen_decode_can_frame(&st, COPEN_CAN_ID_OBD_RESP_ECU, 8, frame_map, 120);
    ASSERT_NEAR(st.boost_bar, 0.947f, 0.02f, "0x7E8 OBD Turbo Boost (+0.95 bar)");

    // 3. Test 0x7E8 Coolant (92 C) & IAT (41 C)
    uint8_t frame_ect[8] = { 0x03, 0x41, 0x05, 92 + 40, 0, 0, 0, 0 };
    uint8_t frame_iat[8] = { 0x03, 0x41, 0x0F, 41 + 40, 0, 0, 0, 0 };
    copen_decode_can_frame(&st, COPEN_CAN_ID_OBD_RESP_ECU, 8, frame_ect, 130);
    copen_decode_can_frame(&st, COPEN_CAN_ID_OBD_RESP_ECU, 8, frame_iat, 140);
    ASSERT_NEAR(st.coolant_c, 92.0f, 0.1f, "0x7E8 OBD Coolant Temp (92 C)");
    ASSERT_NEAR(st.iat_c, 41.0f, 0.1f, "0x7E8 OBD Intake Air Temp (41 C)");

    // 4. Test 0x075 G-Sensor & 0x4B1 Steering Angle
    uint8_t frame_075[8] = { 0, 0, (uint8_t)(128 + 25), (uint8_t)(128 - 40), 0, 0x80, 0x00, 0 };
    copen_decode_can_frame(&st, COPEN_CAN_ID_VSC_DYNAMICS, 8, frame_075, 150);
    ASSERT_NEAR(st.lon_g, 0.50f, 0.02f, "0x075 Lon G (+0.50G)");
    ASSERT_NEAR(st.lat_g, -0.80f, 0.02f, "0x075 Lat G (-0.80G)");

    int16_t raw_str = 350;
    uint8_t frame_4b1[8] = { (uint8_t)(raw_str >> 8), (uint8_t)(raw_str & 0xFF), 0, 0, 0, 0, 0, 0 };
    copen_decode_can_frame(&st, COPEN_CAN_ID_STEERING_ANGLE, 8, frame_4b1, 160);
    ASSERT_NEAR(st.steering_deg, 35.0f, 0.1f, "0x4B1 Steering Angle (+35.0 deg)");

    // 5. Test 5MT 5th Gear (3860 rpm @ 100 km/h -> ratio 38.6 -> 5th)
    uint16_t r5 = 3860 * 4;
    uint8_t frame_r5[8] = { 0x04, 0x41, 0x0C, (uint8_t)(r5 >> 8), (uint8_t)(r5 & 0xFF), 0, 0, 0 };
    copen_decode_can_frame(&st, COPEN_CAN_ID_OBD_RESP_ECU, 8, frame_r5, 170);
    if (st.gear_char != '5') {
        printf("[FAIL] LA400 5MT 5th Gear Estimation: expected '5', got '%c'\n", st.gear_char);
        return 1;
    }
    printf("[PASS] LA400 5MT 5th Gear Estimation (3860 rpm @ 100 km/h): Gear '%c'\n", st.gear_char);

    printf("=== ALL GR COPEN LA400A TELEMETRY TESTS PASSED (%lu frames) ===\n",
           (unsigned long)st.total_rx_frames);
    return 0;
}
