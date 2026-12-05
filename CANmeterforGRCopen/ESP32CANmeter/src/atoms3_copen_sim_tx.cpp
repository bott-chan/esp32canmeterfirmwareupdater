// ============================================================================
// M5Stack ATOMS3 Lite + CAN Node — GR Copen LA400A (5MT / KF-VET) Bench TX
// ============================================================================
// Generates GR Copen 5MT CAN & OBD-II ISO 15765-4 (500kbps) frames on the
// physical CAN bus for bench verification with Waveshare ESP32-S3 4.3B.
// Also responds to OBD-II 0x7DF Mode 01 PID requests with 0x7E8 responses.
//
// Press the ATOMS3 Lite button (GPIO 41) to cycle test modes:
//   Mode 0 (Green blink) : Turbo Sweep (1st->4th, +1.08 bar, 7,200rpm shift flash)
//   Mode 1 (Blue solid)  : Fixed Step Check (3,864rpm, 60km/h -> Gear 3, +0.45 bar)
//   Mode 2 (Amber blink) : Warning & Reverse Test (109C water, +1.55 bar, Gear R)
// ============================================================================

#include <Arduino.h>
#include <math.h>
#include <driver/twai.h>
#include <Adafruit_NeoPixel.h>
#include "copen_can_decoder.h"

#ifndef COPEN_SIM_USE_ATOMIC_CAN_BASE
#define COPEN_SIM_USE_ATOMIC_CAN_BASE 0
#endif

#if COPEN_SIM_USE_ATOMIC_CAN_BASE
#define ATOMS3_CAN_TX_PIN 6
#define ATOMS3_CAN_RX_PIN 5
#else
#define ATOMS3_CAN_TX_PIN 2 // Grove G2 (Yellow) -> CAN Unit TX
#define ATOMS3_CAN_RX_PIN 1 // Grove G1 (White)  -> CAN Unit RX
#endif

#define ATOMS3_RGB_LED_PIN 35
#define ATOMS3_BTN_PIN     41

enum SimPatternMode {
    SIM_PATTERN_SWEEP = 0,
    SIM_PATTERN_FIXED = 1,
    SIM_PATTERN_WARN  = 2,
    SIM_PATTERN_COUNT = 3
};

static Adafruit_NeoPixel rgb_led(1, ATOMS3_RGB_LED_PIN, NEO_GRB + NEO_KHZ800);
static SimPatternMode    g_mode          = SIM_PATTERN_SWEEP;
static uint32_t          g_tx_frames     = 0;
static uint32_t          g_tx_errors     = 0;
static uint32_t          g_self_rx_count = 0;

static void set_led(uint8_t r, uint8_t g, uint8_t b) {
    rgb_led.setPixelColor(0, rgb_led.Color(r, g, b));
    rgb_led.show();
}

static uint8_t clamp_u8(float val, float min_v, float max_v) {
    if (val < min_v) val = min_v;
    if (val > max_v) val = max_v;
    return (uint8_t)lroundf(val);
}

static bool init_twai_no_ack() {
    twai_stop();
    twai_driver_uninstall();

    twai_general_config_t g_config = TWAI_GENERAL_CONFIG_DEFAULT(
        (gpio_num_t)ATOMS3_CAN_TX_PIN,
        (gpio_num_t)ATOMS3_CAN_RX_PIN,
        TWAI_MODE_NO_ACK
    );
    g_config.tx_queue_len = 16;
    g_config.rx_queue_len = 16;

    twai_timing_config_t t_config = TWAI_TIMING_CONFIG_500KBITS();
    twai_filter_config_t f_config = TWAI_FILTER_CONFIG_ACCEPT_ALL();

    if (twai_driver_install(&g_config, &t_config, &f_config) != ESP_OK) return false;
    if (twai_start() != ESP_OK) return false;
    return true;
}

static void send_can_frame(uint32_t id, uint8_t dlc, const uint8_t data[8]) {
    twai_message_t msg = {};
    msg.identifier       = id;
    msg.data_length_code = dlc;
    msg.self             = 1;
    msg.ss               = 1;
    for (uint8_t i = 0; i < dlc && i < 8; i++) {
        msg.data[i] = data[i];
    }
    if (twai_transmit(&msg, pdMS_TO_TICKS(5)) == ESP_OK) {
        g_tx_frames++;
    } else {
        g_tx_errors++;
    }
}

typedef struct {
    float rpm;
    float speed_kmh;
    float throttle_pct;
    float brake_pct;
    float boost_bar;
    float steer_deg;
    float lat_g;
    float lon_g;
    float yaw_dps;
    float coolant_c;
    float oil_c;
    float iat_c;
    float ign_deg;
    float battery_v;
    bool  clutch;
    bool  reverse;
    bool  vsc_active;
} copen_sim_sample_t;

static copen_sim_sample_t compute_sample(SimPatternMode mode, uint32_t now_ms) {
    copen_sim_sample_t s = {};
    float t = (float)now_ms * 0.001f;

    if (mode == SIM_PATTERN_FIXED) {
        // 3864 rpm / 60 km/h = 64.4 -> LA400 5MT 3rd Gear
        s.rpm          = 3864.0f;
        s.speed_kmh    = 60.0f;
        s.throttle_pct = 45.0f;
        s.brake_pct    = 0.0f;
        s.boost_bar    = 0.45f;
        s.steer_deg    = -18.0f;
        s.lat_g        = -0.30f;
        s.lon_g        = 0.08f;
        s.yaw_dps      = -5.2f;
        s.coolant_c    = 88.0f;
        s.oil_c        = 96.0f;
        s.iat_c        = 34.0f;
        s.ign_deg      = 16.5f;
        s.battery_v    = 14.2f;
        return s;
    }

    if (mode == SIM_PATTERN_WARN) {
        s.rpm          = 2200.0f + 500.0f * sinf(t * 2.0f);
        s.speed_kmh    = 8.0f;
        s.throttle_pct = 15.0f;
        s.brake_pct    = 25.0f;
        s.boost_bar    = 1.55f; // Overboost warning test
        s.steer_deg    = 90.0f;
        s.lat_g        = 0.0f;
        s.lon_g        = -0.15f;
        s.coolant_c    = 109.0f; // >= 108C critical warning
        s.oil_c        = 126.0f; // >= 125C critical warning
        s.iat_c        = 64.0f;  // >= 60C warning
        s.ign_deg      = 6.0f;
        s.battery_v    = 11.8f;
        s.reverse      = true;
        return s;
    }

    // SIM_PATTERN_SWEEP: GR Copen 5MT KF-VET turbo pull & cornering sweep (16s loop)
    float cycle = fmodf(t, 16.0f);
    s.coolant_c = 89.0f + 3.5f * sinf(t * 0.15f);
    s.oil_c     = 97.0f + 5.0f * sinf(t * 0.12f);
    s.battery_v = 14.1f;

    if (cycle < 4.0f) {
        float p = cycle / 4.0f;
        s.rpm          = 3400.0f + p * 3800.0f;
        s.speed_kmh    = s.rpm / 94.9f; // 2nd gear
        s.throttle_pct = 100.0f;
        s.boost_bar    = 0.10f + p * 0.98f;
        s.lon_g        = 0.44f;
        s.steer_deg    = 14.0f * sinf(p * 3.14159f);
        s.lat_g        = 0.24f * sinf(p * 3.14159f);
    } else if (cycle < 4.5f) {
        s.clutch       = true;
        s.speed_kmh    = 75.8f;
        s.rpm          = 7200.0f - ((cycle - 4.0f) / 0.5f) * 2300.0f;
        s.throttle_pct = 0.0f;
        s.boost_bar    = -0.52f;
        s.lon_g        = 0.04f;
    } else if (cycle < 9.5f) {
        float p = (cycle - 4.5f) / 5.0f;
        s.rpm          = 4900.0f + p * 2250.0f;
        s.speed_kmh    = s.rpm / 64.4f; // 3rd gear
        s.throttle_pct = 100.0f;
        s.boost_bar    = 0.65f + p * 0.42f;
        s.lon_g        = 0.34f;
        s.steer_deg    = -36.0f * sinf(p * 3.14159f);
        s.lat_g        = -0.66f * sinf(p * 3.14159f);
        s.yaw_dps      = -15.0f * sinf(p * 3.14159f);
    } else {
        float p = (cycle - 9.5f) / 6.5f;
        s.speed_kmh    = 111.0f - p * 75.0f;
        s.brake_pct    = (p < 0.80f) ? (88.0f - p * 25.0f) : 10.0f;
        s.clutch       = (p > 0.42f && p < 0.55f);
        s.throttle_pct = s.clutch ? 55.0f : 0.0f;
        float ratio    = (p < 0.48f) ? 64.4f : 94.9f;
        s.rpm          = s.speed_kmh * ratio + (s.clutch ? 600.0f : 0.0f);
        s.boost_bar    = s.clutch ? -0.30f : -0.65f;
        s.lon_g        = -0.95f * (s.brake_pct / 100.0f);
        s.steer_deg    = 108.0f * sinf(p * 3.14159f);
        s.lat_g        = 1.05f * sinf(p * 3.14159f);
        s.yaw_dps      = 24.0f * sinf(p * 3.14159f);
        s.vsc_active   = (fabsf(s.lat_g) > 0.96f);
    }
    s.iat_c   = 31.0f + ((s.boost_bar > 0.2f) ? s.boost_bar * 12.0f : 0.0f);
    s.ign_deg = 12.0f + (s.rpm / 7500.0f) * 20.0f;
    return s;
}

static void transmit_obd_pid_response(uint8_t pid, const copen_sim_sample_t &s) {
    uint8_t resp[8] = { 0x03, 0x41, pid, 0, 0, 0, 0, 0 };
    switch (pid) {
        case 0x05:
            resp[3] = clamp_u8(s.coolant_c + 40.0f, 0.0f, 255.0f);
            break;
        case 0x0B:
            resp[3] = clamp_u8(101.3f + s.boost_bar * 100.0f, 10.0f, 255.0f);
            break;
        case 0x0C: {
            uint16_t raw = (uint16_t)lroundf(s.rpm * 4.0f);
            resp[0] = 0x04;
            resp[3] = (uint8_t)(raw >> 8);
            resp[4] = (uint8_t)(raw & 0xFF);
            break;
        }
        case 0x0D:
            resp[3] = clamp_u8(s.speed_kmh, 0.0f, 255.0f);
            break;
        case 0x0E:
            resp[3] = clamp_u8((s.ign_deg + 64.0f) * 2.0f, 0.0f, 255.0f);
            break;
        case 0x0F:
            resp[3] = clamp_u8(s.iat_c + 40.0f, 0.0f, 255.0f);
            break;
        case 0x11:
            resp[3] = clamp_u8((s.throttle_pct / 100.0f) * 255.0f, 0.0f, 255.0f);
            break;
        case 0x33:
            resp[3] = 101;
            break;
        case 0x42: {
            uint16_t mv = (uint16_t)lroundf(s.battery_v * 1000.0f);
            resp[0] = 0x04;
            resp[3] = (uint8_t)(mv >> 8);
            resp[4] = (uint8_t)(mv & 0xFF);
            break;
        }
        case 0x5C:
            resp[3] = clamp_u8(s.oil_c + 40.0f, 0.0f, 255.0f);
            break;
        default:
            return;
    }
    send_can_frame(COPEN_CAN_ID_OBD_RESP_ECU, 8, resp);
}

static void transmit_fast_50hz(const copen_sim_sample_t &s) {
    uint16_t raw_rpm = (uint16_t)lroundf(s.rpm * 4.0f);
    uint16_t raw_spd = (uint16_t)lroundf(s.speed_kmh * 100.0f + 10000.0f);
    uint8_t  raw_thr = clamp_u8(s.throttle_pct * 2.0f, 0.0f, 200.0f);
    uint8_t f201[8] = {
        (uint8_t)(raw_rpm >> 8), (uint8_t)(raw_rpm & 0xFF),
        0x00, 0x00,
        (uint8_t)(raw_spd >> 8), (uint8_t)(raw_spd & 0xFF),
        raw_thr, 0x00
    };
    send_can_frame(COPEN_CAN_ID_ECM_RPM_SPD, 8, f201);

    uint8_t sw0 = 0x00;
    if (s.clutch)             sw0 |= 0x08;
    if (s.reverse)            sw0 |= 0x02;
    if (s.brake_pct > 2.0f)   sw0 |= 0x10;
    uint8_t f231[8] = { sw0, 0x00, 0, 0, 0, 0, 0, 0 };
    send_can_frame(COPEN_CAN_ID_ECM_SWITCHES, 8, f231);

    uint8_t b_lon = clamp_u8(128.0f + s.lon_g / 0.02f, 0.0f, 255.0f);
    uint8_t b_lat = clamp_u8(128.0f + s.lat_g / 0.02f, 0.0f, 255.0f);
    uint16_t raw_yaw = (uint16_t)(32768 + lroundf(s.yaw_dps / 0.05f));
    uint8_t f075[8] = {
        0, 0, b_lon, b_lat, 0,
        (uint8_t)(raw_yaw >> 8), (uint8_t)(raw_yaw & 0xFF), 0
    };
    send_can_frame(COPEN_CAN_ID_VSC_DYNAMICS, 8, f075);

    uint8_t raw_brk = clamp_u8((s.brake_pct / 100.0f) * 254.0f, 0.0f, 254.0f);
    uint8_t f076[8] = { 0, 0, 0, 0, 0, 0, raw_brk, 0 };
    send_can_frame(COPEN_CAN_ID_VSC_BRAKE, 8, f076);

    uint8_t f212[8] = {
        (uint8_t)(s.vsc_active ? 0x04 : 0x00), 0, 0, 0,
        (uint8_t)(s.brake_pct > 2.0f ? 0x08 : 0x00), 0, 0, 0
    };
    send_can_frame(COPEN_CAN_ID_VSC_STATUS, 8, f212);

    int16_t raw_str = (int16_t)lroundf(s.steer_deg * 10.0f);
    uint8_t f4b1[8] = {
        (uint8_t)((raw_str >> 8) & 0xFF), (uint8_t)(raw_str & 0xFF),
        0, 0, 0, 0, 0, 0
    };
    send_can_frame(COPEN_CAN_ID_STEERING_ANGLE, 8, f4b1);

    float diff = (s.steer_deg / 180.0f) * 4.2f;
    float fl = (s.speed_kmh - diff > 0.0f) ? (s.speed_kmh - diff) : 0.0f;
    float fr = (s.speed_kmh + diff > 0.0f) ? (s.speed_kmh + diff) : 0.0f;
    float rl = (s.speed_kmh - diff * 0.85f > 0.0f) ? (s.speed_kmh - diff * 0.85f) : 0.0f;
    float rr = (s.speed_kmh + diff * 0.85f > 0.0f) ? (s.speed_kmh + diff * 0.85f) : 0.0f;
    uint16_t rfl = (uint16_t)lroundf(fl * 100.0f + 10000.0f);
    uint16_t rfr = (uint16_t)lroundf(fr * 100.0f + 10000.0f);
    uint16_t rrl = (uint16_t)lroundf(rl * 100.0f + 10000.0f);
    uint16_t rrr = (uint16_t)lroundf(rr * 100.0f + 10000.0f);
    uint8_t f4b0[8] = {
        (uint8_t)(rfl >> 8), (uint8_t)(rfl & 0xFF),
        (uint8_t)(rfr >> 8), (uint8_t)(rfr & 0xFF),
        (uint8_t)(rrl >> 8), (uint8_t)(rrl & 0xFF),
        (uint8_t)(rrr >> 8), (uint8_t)(rrr & 0xFF)
    };
    send_can_frame(COPEN_CAN_ID_WHEEL_SPEEDS, 8, f4b0);
}

static void transmit_slow_10hz(const copen_sim_sample_t &s) {
    uint8_t f420[8] = {
        clamp_u8(s.coolant_c + 40.0f, 1.0f, 253.0f),
        clamp_u8(s.oil_c + 40.0f, 60.0f, 210.0f),
        0, 0, 0x01, 0, 0, 0
    };
    send_can_frame(COPEN_CAN_ID_CLUSTER_TEMP, 8, f420);

    uint16_t raw_v = (uint16_t)lroundf(s.battery_v * 68.0f);
    uint8_t f620[8] = {
        (uint8_t)(raw_v & 0xFF),
        (uint8_t)((raw_v >> 8) & 0x0F),
        0, 0, 0, 0, 0, 0
    };
    send_can_frame(COPEN_CAN_ID_BODY_STATUS, 8, f620);

    // Also broadcast OBD-II MAP & IAT periodically for boost/intake bench validation
    transmit_obd_pid_response(0x0B, s);
    transmit_obd_pid_response(0x0F, s);
}

void setup() {
    Serial.begin(115200);
    delay(300);
    pinMode(ATOMS3_BTN_PIN, INPUT_PULLUP);
    pinMode(ATOMS3_CAN_RX_PIN, INPUT);
    pinMode(ATOMS3_CAN_TX_PIN, INPUT);
    delay(10);

    rgb_led.begin();
    rgb_led.setBrightness(40);
    set_led(0, 0, 255);

    if (!init_twai_no_ack()) {
        set_led(255, 0, 0);
        Serial.println("[ERR] TWAI driver init failed!");
    } else {
        Serial.println("ATOMS3 Lite GR Copen CAN Sim Ready (500kbps NO_ACK)");
    }
}

void loop() {
    static uint32_t last_btn_ms   = 0;
    static uint32_t last_50hz_ms  = 0;
    static uint32_t last_10hz_ms  = 0;
    static uint32_t last_stat_ms  = 0;
    static bool     prev_btn      = HIGH;
    uint32_t now_ms = millis();

    bool btn = digitalRead(ATOMS3_BTN_PIN);
    if (prev_btn == HIGH && btn == LOW && (now_ms - last_btn_ms > 250)) {
        last_btn_ms = now_ms;
        g_mode = (SimPatternMode)(((int)g_mode + 1) % SIM_PATTERN_COUNT);
        Serial.printf("Switched Sim Mode -> %d\n", (int)g_mode);
    }
    prev_btn = btn;

    copen_sim_sample_t sample = compute_sample(g_mode, now_ms);

    if (now_ms - last_50hz_ms >= 20) {
        last_50hz_ms = now_ms;
        transmit_fast_50hz(sample);
    }

    if (now_ms - last_10hz_ms >= 100) {
        last_10hz_ms = now_ms;
        transmit_slow_10hz(sample);
    }

    twai_message_t rx_msg;
    while (twai_receive(&rx_msg, 0) == ESP_OK) {
        g_self_rx_count++;
        if ((rx_msg.identifier == COPEN_CAN_ID_OBD_REQ || rx_msg.identifier == COPEN_CAN_ID_OBD_REQ_ECU) &&
            rx_msg.data_length_code >= 3 && rx_msg.data[1] == 0x01) {
            transmit_obd_pid_response(rx_msg.data[2], sample);
        }
    }

    if (now_ms - last_stat_ms >= 1000) {
        last_stat_ms = now_ms;
        twai_status_info_t st;
        if (twai_get_status_info(&st) == ESP_OK) {
            if (st.state == TWAI_STATE_BUS_OFF) twai_initiate_recovery();
            else if (st.state == TWAI_STATE_STOPPED) twai_start();
            Serial.printf("Mode=%d TX=%lu SELF_RX=%lu ERR=%lu\n",
                          (int)g_mode, (unsigned long)g_tx_frames, (unsigned long)g_self_rx_count,
                          (unsigned long)g_tx_errors);
        }
    }

    bool blink = ((now_ms / 250) % 2 == 0);
    if (g_mode == SIM_PATTERN_SWEEP) {
        set_led(0, blink ? 220 : 20, 0);
    } else if (g_mode == SIM_PATTERN_FIXED) {
        set_led(0, 60, 240);
    } else {
        set_led(blink ? 240 : 30, blink ? 120 : 15, 0);
    }
    delay(2);
}
