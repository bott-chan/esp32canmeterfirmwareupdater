// ============================================================================
// M5Stack ATOMS3 Lite + CAN Node — Mazda RX-8 SE3P Bench Test CAN Transmitter
// ============================================================================
// Generates genuine-format RX-8 SE3P HS-CAN (500kbps) frames on the physical
// CAN bus so you can verify the Waveshare 4.3B meter and soldered OBD-II cable
// on your desk without the actual car.
//
// Uses TWAI_MODE_NO_ACK because the Waveshare 4.3B RX-8 meter operates in
// TWAI_MODE_LISTEN_ONLY (passive mode) and does not send CAN ACK bits.
//
// Press the ATOMS3 Lite button (GPIO 41) to cycle test modes:
//   Mode 0 (Green blink) : Circuit Sweep (1st->4th, 7,400rpm shift flash, G & steer)
//   Mode 1 (Blue solid)  : Fixed Step Check (3,600rpm, 60km/h -> Gear 3, 90C/100C/14.2V)
//   Mode 2 (Amber blink) : Warning & Reverse Test (106C water, 126C oil, 11.8V, Gear R)
// ============================================================================

#include <Arduino.h>
#include <math.h>
#include <driver/twai.h>
#include <Adafruit_NeoPixel.h>
#include "rx8_can_decoder.h"

// Set to 0 for Grove Port.A (Mini CAN Unit / Unit CAN: G2=TX, G1=RX)
// Set to 1 for Atomic CAN Base (Bottom header: G6=TX, G5=RX)
#ifndef RX8_SIM_USE_ATOMIC_CAN_BASE
#define RX8_SIM_USE_ATOMIC_CAN_BASE 0
#endif

#if RX8_SIM_USE_ATOMIC_CAN_BASE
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

    // NO_ACK allows transmitting clean 500kbps CAN frames even when the only
    // receiver on the desk (Waveshare 4.3B) is in LISTEN_ONLY mode.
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
    float steer_deg;
    float lat_g;
    float lon_g;
    float yaw_dps;
    float coolant_c;
    float oil_c;
    float battery_v;
    bool  clutch;
    bool  reverse;
    bool  dsc_active;
} rx8_sim_sample_t;

static rx8_sim_sample_t compute_sample(SimPatternMode mode, uint32_t now_ms) {
    rx8_sim_sample_t s = {};
    float t = (float)now_ms * 0.001f;

    if (mode == SIM_PATTERN_FIXED) {
        // Exact round numbers to verify decoder accuracy (3600 / 60 = 60.0 -> Gear 3)
        s.rpm          = 3600.0f;
        s.speed_kmh    = 60.0f;
        s.throttle_pct = 35.0f;
        s.brake_pct    = 0.0f;
        s.steer_deg    = -15.0f;
        s.lat_g        = -0.25f;
        s.lon_g        = 0.05f;
        s.yaw_dps      = -4.5f;
        s.coolant_c    = 90.0f;
        s.oil_c        = 100.0f;
        s.battery_v    = 14.2f;
        return s;
    }

    if (mode == SIM_PATTERN_WARN) {
        // High temp + low voltage + Reverse gear test (oscillate RPM slightly to show live link)
        s.rpm          = 1800.0f + 400.0f * sinf(t * 2.0f);
        s.speed_kmh    = 8.0f;
        s.throttle_pct = 12.0f;
        s.brake_pct    = 25.0f;
        s.steer_deg    = 90.0f;
        s.lat_g        = 0.0f;
        s.lon_g        = -0.15f;
        s.yaw_dps      = 0.0f;
        s.coolant_c    = 106.0f; // >= 105C critical warning
        s.oil_c        = 126.0f; // >= 125C critical warning
        s.battery_v    = 11.8f;
        s.reverse      = true;
        return s;
    }

    // SIM_PATTERN_SWEEP: AT-to-6MT 7,400rpm shift-flash + cornering sweep (16s loop)
    float cycle = fmodf(t, 16.0f);
    s.coolant_c = 89.0f + 4.0f * sinf(t * 0.15f);
    s.oil_c     = 99.0f + 5.0f * sinf(t * 0.12f);
    s.battery_v = 14.1f;

    if (cycle < 4.0f) {
        // 2nd gear pull: 3,800 -> 7,400 rpm (triggers green -> yellow -> 7,200rpm red flash)
        float p = cycle / 4.0f;
        s.rpm          = 3800.0f + p * 3600.0f;
        s.speed_kmh    = s.rpm / 82.8f;
        s.throttle_pct = 100.0f;
        s.lon_g        = 0.45f;
        s.steer_deg    = 12.0f * sinf(p * 3.14159f);
        s.lat_g        = 0.22f * sinf(p * 3.14159f);
    } else if (cycle < 4.5f) {
        // Clutch-in upshift 2 -> 3
        s.clutch       = true;
        s.speed_kmh    = 89.0f;
        s.rpm          = 7400.0f - ((cycle - 4.0f) / 0.5f) * 2000.0f;
        s.throttle_pct = 0.0f;
        s.lon_g        = 0.04f;
    } else if (cycle < 9.5f) {
        // 3rd gear pull: 5,400 -> 7,350 rpm
        float p = (cycle - 4.5f) / 5.0f;
        s.rpm          = 5400.0f + p * 1950.0f;
        s.speed_kmh    = s.rpm / 60.0f;
        s.throttle_pct = 100.0f;
        s.lon_g        = 0.34f;
        s.steer_deg    = -32.0f * sinf(p * 3.14159f);
        s.lat_g        = -0.62f * sinf(p * 3.14159f);
        s.yaw_dps      = -14.0f * sinf(p * 3.14159f);
    } else {
        // Heavy braking + heel-and-toe downshift + cornering
        float p = (cycle - 9.5f) / 6.5f;
        s.speed_kmh    = 122.5f - p * 82.5f;
        s.brake_pct    = (p < 0.80f) ? (88.0f - p * 25.0f) : 10.0f;
        s.clutch       = (p > 0.42f && p < 0.55f);
        s.throttle_pct = s.clutch ? 60.0f : 0.0f;
        float ratio    = (p < 0.48f) ? 60.0f : 82.8f;
        s.rpm          = s.speed_kmh * ratio + (s.clutch ? 700.0f : 0.0f);
        s.lon_g        = -0.95f * (s.brake_pct / 100.0f);
        s.steer_deg    = 110.0f * sinf(p * 3.14159f);
        s.lat_g        = 1.05f * sinf(p * 3.14159f);
        s.yaw_dps      = 24.0f * sinf(p * 3.14159f);
        s.dsc_active   = (fabsf(s.lat_g) > 0.95f);
    }
    return s;
}

static void transmit_fast_50hz(const rx8_sim_sample_t &s) {
    // 0x201: PCM RPM, Speed, Throttle
    uint16_t raw_rpm = (uint16_t)lroundf(s.rpm * 4.0f);
    uint16_t raw_spd = (uint16_t)lroundf(s.speed_kmh * 100.0f + 10000.0f);
    uint8_t  raw_thr = clamp_u8(s.throttle_pct * 2.0f, 0.0f, 200.0f);
    uint8_t f201[8] = {
        (uint8_t)(raw_rpm >> 8), (uint8_t)(raw_rpm & 0xFF),
        0x00, 0x00,
        (uint8_t)(raw_spd >> 8), (uint8_t)(raw_spd & 0xFF),
        raw_thr, 0x00
    };
    send_can_frame(RX8_CAN_ID_PCM_RPM_SPD, 8, f201);

    // 0x231: Clutch / Reverse / Brake Switches
    uint8_t sw0 = 0x00;
    if (s.clutch)             sw0 |= 0x08;
    if (s.reverse)            sw0 |= 0x02;
    if (s.brake_pct > 2.0f)   sw0 |= 0x10;
    uint8_t f231[8] = { sw0, 0x00, 0, 0, 0, 0, 0, 0 };
    send_can_frame(RX8_CAN_ID_PCM_SWITCHES, 8, f231);

    // 0x075: DSC Lon/Lat G & Yaw Rate
    uint8_t b_lon = clamp_u8(128.0f + s.lon_g / 0.02f, 0.0f, 255.0f);
    uint8_t b_lat = clamp_u8(128.0f + s.lat_g / 0.02f, 0.0f, 255.0f);
    uint16_t raw_yaw = (uint16_t)(32768 + lroundf(s.yaw_dps / 0.05f));
    uint8_t f075[8] = {
        0, 0, b_lon, b_lat, 0,
        (uint8_t)(raw_yaw >> 8), (uint8_t)(raw_yaw & 0xFF), 0
    };
    send_can_frame(RX8_CAN_ID_DSC_DYNAMICS, 8, f075);

    // 0x076: DSC Brake Pressure
    uint8_t raw_brk = clamp_u8((s.brake_pct / 100.0f) * 254.0f, 0.0f, 254.0f);
    uint8_t f076[8] = { 0, 0, 0, 0, 0, 0, raw_brk, 0 };
    send_can_frame(RX8_CAN_ID_DSC_BRAKE, 8, f076);

    // 0x212: DSC Status & Brake Switch
    uint8_t f212[8] = {
        (uint8_t)(s.dsc_active ? 0x04 : 0x00), 0, 0, 0,
        (uint8_t)(s.brake_pct > 2.0f ? 0x08 : 0x00), 0, 0, 0
    };
    send_can_frame(RX8_CAN_ID_DSC_STATUS, 8, f212);

    // 0x4B1: Steering Wheel Angle (0.1 deg)
    int16_t raw_str = (int16_t)lroundf(s.steer_deg * 10.0f);
    uint8_t f4b1[8] = {
        (uint8_t)((raw_str >> 8) & 0xFF), (uint8_t)(raw_str & 0xFF),
        0, 0, 0, 0, 0, 0
    };
    send_can_frame(RX8_CAN_ID_STEERING_ANGLE, 8, f4b1);

    // 0x4B0: 4-Wheel Individual Speeds
    float diff = (s.steer_deg / 180.0f) * 4.5f;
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
    send_can_frame(RX8_CAN_ID_WHEEL_SPEEDS, 8, f4b0);
}

static void transmit_slow_10hz(const rx8_sim_sample_t &s) {
    // 0x420: Coolant Temp & Oil Temp
    uint8_t f420[8] = {
        clamp_u8(s.coolant_c + 40.0f, 1.0f, 253.0f),
        clamp_u8(s.oil_c + 40.0f, 60.0f, 210.0f),
        0, 0, 0x01, 0, 0, 0
    };
    send_can_frame(RX8_CAN_ID_CLUSTER_TEMP, 8, f420);

    // 0x620: Alternator / Battery Voltage
    uint16_t raw_v = (uint16_t)lroundf(s.battery_v * 68.0f);
    uint8_t f620[8] = {
        (uint8_t)(raw_v & 0xFF),
        (uint8_t)((raw_v >> 8) & 0x0F),
        0, 0, 0, 0, 0, 0
    };
    send_can_frame(RX8_CAN_ID_BODY_STATUS, 8, f620);
}

void setup() {
    Serial.begin(115200);
    delay(300);
    pinMode(ATOMS3_BTN_PIN, INPUT_PULLUP);
    pinMode(ATOMS3_CAN_RX_PIN, INPUT);
    pinMode(ATOMS3_CAN_TX_PIN, INPUT);
    delay(10);
    int pre_rx = digitalRead(ATOMS3_CAN_RX_PIN);
    int pre_tx = digitalRead(ATOMS3_CAN_TX_PIN);

    rgb_led.begin();
    rgb_led.setBrightness(40);
    set_led(0, 0, 255);

    if (!init_twai_no_ack()) {
        set_led(255, 0, 0);
        Serial.println("[ERR] TWAI driver init failed!");
    } else {
        Serial.printf("ATOMS3 Lite RX-8 CAN Sim Ready (TX=GPIO%d[%d], RX=GPIO%d[%d], 500kbps NO_ACK)\n",
                      ATOMS3_CAN_TX_PIN, pre_tx, ATOMS3_CAN_RX_PIN, pre_rx);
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

    rx8_sim_sample_t sample = compute_sample(g_mode, now_ms);

    if (now_ms - last_50hz_ms >= 20) {
        last_50hz_ms = now_ms;
        transmit_fast_50hz(sample);
    }

    if (now_ms - last_10hz_ms >= 100) {
        last_10hz_ms = now_ms;
        transmit_slow_10hz(sample);
    }

    // Drain RX queue and count self-received frames (proves physical CAN bus loopback through transceiver!)
    twai_message_t rx_msg;
    while (twai_receive(&rx_msg, 0) == ESP_OK) {
        g_self_rx_count++;
    }

    if (now_ms - last_stat_ms >= 1000) {
        last_stat_ms = now_ms;
        twai_status_info_t st;
        if (twai_get_status_info(&st) == ESP_OK) {
            if (st.state == TWAI_STATE_BUS_OFF) {
                twai_initiate_recovery();
            } else if (st.state == TWAI_STATE_STOPPED) {
                twai_start();
            }
            Serial.printf("Mode=%d TX=%lu SELF_RX=%lu ERR=%lu TX_FAIL=%lu BUS_ERR=%lu ST=%d TEC=%lu\n",
                          (int)g_mode, (unsigned long)g_tx_frames, (unsigned long)g_self_rx_count,
                          (unsigned long)g_tx_errors, (unsigned long)st.tx_failed_count,
                          (unsigned long)st.bus_error_count, (int)st.state,
                          (unsigned long)st.tx_error_counter);
        }
    }

    // Status LED feedback
    bool blink = ((now_ms / 250) % 2 == 0);
    if (g_mode == SIM_PATTERN_SWEEP) {
        set_led(0, blink ? 220 : 20, 0);          // Green blink
    } else if (g_mode == SIM_PATTERN_FIXED) {
        set_led(0, 60, 240);                      // Blue solid
    } else {
        set_led(blink ? 240 : 30, blink ? 120 : 15, 0); // Amber blink
    }
    delay(2);
}
