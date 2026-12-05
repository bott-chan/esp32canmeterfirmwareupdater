// ============================================================================
// M5Stack ATOMS3 Lite + Mini CAN Unit — R56 PT-CAN to ESP-NOW Wireless Bridge
// ============================================================================
// Architecture against Packet Overflow & Latency:
//   1. Priority + Dynamic Mailbox: Reserves dedicated slots for the 12 R56
//      telemetry CAN IDs, plus 8 dynamic passthrough slots so ANY CAN frame
//      received on the bus is forwarded to Waveshare 4.3B.
//   2. Latest-Value Mailbox: Stores the newest payload for each CAN ID in RAM
//      at full 500kbps wire speed with zero blocking.
//   3. 50Hz Batch Packing (every 20ms): Packs updated CAN IDs into a single
//      ESP-NOW frame (<=148 bytes), keeping wireless packet rate at 50 pkt/s.
// ============================================================================

#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <driver/twai.h>
#include <Adafruit_NeoPixel.h>
#include "r56_can_decoder.h"
#include "r56_espnow_protocol.h"

#define ATOMS3_CAN_TX_PIN     2   // Grove G2 (Yellow) -> Mini CAN TX
#define ATOMS3_CAN_RX_PIN     1   // Grove G1 (White)  -> Mini CAN RX
#define ATOMS3_RGB_LED_PIN    35  // Onboard WS2812B RGB LED
#define ATOMS3_BTN_PIN        41  // Onboard Button (Active Low)
#define BATCH_TX_INTERVAL_MS  20  // 50Hz batch transmission (every 20ms)

static Adafruit_NeoPixel rgb_led(1, ATOMS3_RGB_LED_PIN, NEO_GRB + NEO_KHZ800);
static const uint8_t k_broadcast_mac[6] = { 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };

static const uint16_t k_watched_can_ids[] = {
    R56_CAN_ID_TORQUE_CLUTCH,  // 0x0A8 (100Hz)
    R56_CAN_ID_TORQUE_RPM,     // 0x0AA (100Hz)
    R56_CAN_ID_STEERING_ANGLE, // 0x0C4 (100Hz)
    R56_CAN_ID_WHEEL_SPEEDS,   // 0x0CE (50Hz)
    R56_CAN_ID_CAS_TERMINAL,   // 0x130 (10Hz CAS Ignition Status on D-CAN & PT-CAN)
    R56_CAN_ID_DSC_BRAKE,      // 0x19E (50Hz)
    R56_CAN_ID_SPEED_ACCEL_G,  // 0x1A0 (50Hz)
    R56_CAN_ID_ENGINE_TEMP,    // 0x1D0 (10-50Hz)
    R56_CAN_ID_GEARBOX_AT,     // 0x1D2 (20Hz)
    R56_CAN_ID_REVERSE_STATUS, // 0x3B0 (5Hz)
    R56_CAN_ID_BATTERY_STATUS  // 0x3B4 (1Hz)
};
#define NUM_WATCHED_IDS     (sizeof(k_watched_can_ids) / sizeof(k_watched_can_ids[0]))
#define NUM_DYNAMIC_IDS     14
#define TOTAL_MAILBOX_SLOTS (NUM_WATCHED_IDS + NUM_DYNAMIC_IDS)

typedef struct {
    uint16_t can_id;
    uint8_t  sub_key; // PID discriminator for 0x7E8 so different PIDs never overwrite each other
    uint8_t  dlc;
    uint8_t  data[8];
    bool     dirty;
    bool     valid;
} can_mailbox_slot_t;

static can_mailbox_slot_t g_mailbox[TOTAL_MAILBOX_SLOTS];
static uint8_t  g_dyn_next_idx        = 0;
static bool     g_bench_test_mode     = false;
static bool     g_listen_only         = false; // Normal mode so supplemental 0x7DF requests are sent to DME on PT-CAN
static uint32_t g_last_can_rx_ms      = 0;
static uint32_t g_last_espnow_tx_ms   = 0;
static uint32_t g_tx_batch_count      = 0;

static void set_led_color(uint8_t r, uint8_t g, uint8_t b) {
    rgb_led.setPixelColor(0, rgb_led.Color(r, g, b));
    rgb_led.show();
}

static inline void store_frame_in_mailbox(uint32_t can_id, uint8_t dlc, const uint8_t *data) {
    uint16_t id16 = (uint16_t)(can_id & 0x7FF);
    uint8_t safe_dlc = (dlc > 8) ? 8 : dlc;

    // 1. Check priority R56 broadcast slots (0 .. NUM_WATCHED_IDS-1)
    for (int i = 0; i < (int)NUM_WATCHED_IDS; i++) {
        if (k_watched_can_ids[i] == id16) {
            g_mailbox[i].can_id  = id16;
            g_mailbox[i].sub_key = 0;
            g_mailbox[i].dlc     = safe_dlc;
            memcpy(g_mailbox[i].data, data, safe_dlc);
            g_mailbox[i].dirty   = true;
            g_mailbox[i].valid   = true;
            return;
        }
    }

    // 2. Supplemental response slots (keyed by can_id + PID byte for 0x7E8)
    uint8_t sub_key = 0;
    if (id16 == R56_CAN_ID_OBD_RESP_DME && safe_dlc >= 4) {
        sub_key = data[2];
    }

    for (int j = 0; j < NUM_DYNAMIC_IDS; j++) {
        int slot = (int)NUM_WATCHED_IDS + j;
        if (g_mailbox[slot].valid && g_mailbox[slot].can_id == id16 && g_mailbox[slot].sub_key == sub_key) {
            g_mailbox[slot].dlc   = safe_dlc;
            memcpy(g_mailbox[slot].data, data, safe_dlc);
            g_mailbox[slot].dirty = true;
            return;
        }
    }

    int slot = (int)NUM_WATCHED_IDS + (g_dyn_next_idx % NUM_DYNAMIC_IDS);
    g_dyn_next_idx = (g_dyn_next_idx + 1) % NUM_DYNAMIC_IDS;
    g_mailbox[slot].can_id  = id16;
    g_mailbox[slot].sub_key = sub_key;
    g_mailbox[slot].dlc     = safe_dlc;
    memcpy(g_mailbox[slot].data, data, safe_dlc);
    g_mailbox[slot].dirty   = true;
    g_mailbox[slot].valid   = true;
}

static void flush_mailbox_over_espnow(uint32_t now_ms, bool can_rx_active) {
    r56_espnow_batch_pkt_t pkt = {};
    pkt.magic   = R56_ESPNOW_MAGIC;
    pkt.version = R56_ESPNOW_VERSION;
    pkt.count   = 0;

    // Pack dirty priority slots first, then dirty dynamic slots
    for (int i = 0; i < (int)TOTAL_MAILBOX_SLOTS && pkt.count < R56_ESPNOW_MAX_BATCH_ITEMS; i++) {
        if (g_mailbox[i].dirty && g_mailbox[i].valid) {
            r56_espnow_can_item_t &item = pkt.frames[pkt.count++];
            item.can_id   = g_mailbox[i].can_id;
            item.dlc      = g_mailbox[i].dlc;
            item.reserved = 0;
            memcpy(item.data, g_mailbox[i].data, item.dlc);
            g_mailbox[i].dirty = false;
        }
    }

    // Keepalive re-broadcast: if CAN is active but no new frame dirtied in 100ms, re-send valid slots
    if (pkt.count == 0 && can_rx_active && (now_ms - g_last_espnow_tx_ms >= 100)) {
        for (int i = 0; i < (int)TOTAL_MAILBOX_SLOTS && pkt.count < R56_ESPNOW_MAX_BATCH_ITEMS; i++) {
            if (g_mailbox[i].valid) {
                r56_espnow_can_item_t &item = pkt.frames[pkt.count++];
                item.can_id   = g_mailbox[i].can_id;
                item.dlc      = g_mailbox[i].dlc;
                item.reserved = 0x80;
                memcpy(item.data, g_mailbox[i].data, item.dlc);
            }
        }
    }

    if (pkt.count > 0) {
        size_t send_bytes = 4 + (pkt.count * sizeof(r56_espnow_can_item_t));
        if (esp_now_send(k_broadcast_mac, (const uint8_t *)&pkt, send_bytes) == ESP_OK) {
            g_last_espnow_tx_ms = now_ms;
            g_tx_batch_count++;
        }
    }
}

static bool init_can_driver(bool listen_only) {
    twai_stop();
    twai_driver_uninstall();

    twai_mode_t mode = listen_only ? TWAI_MODE_LISTEN_ONLY : TWAI_MODE_NORMAL;
    twai_general_config_t g_config = TWAI_GENERAL_CONFIG_DEFAULT(
        (gpio_num_t)ATOMS3_CAN_TX_PIN,
        (gpio_num_t)ATOMS3_CAN_RX_PIN,
        mode
    );
    g_config.rx_queue_len = 64;

    twai_timing_config_t t_config = TWAI_TIMING_CONFIG_500KBITS();
    twai_filter_config_t f_config = TWAI_FILTER_CONFIG_ACCEPT_ALL();

    if (twai_driver_install(&g_config, &t_config, &f_config) != ESP_OK) return false;
    if (twai_start() != ESP_OK) return false;
    return true;
}

static void lock_wifi_channel() {
    esp_wifi_set_ps(WIFI_PS_NONE);
    esp_wifi_set_promiscuous(true);
    esp_wifi_set_channel(R56_ESPNOW_WIFI_CHANNEL, WIFI_SECOND_CHAN_NONE);
    esp_wifi_set_promiscuous(false);
    WiFi.setChannel(R56_ESPNOW_WIFI_CHANNEL);
}

static bool init_espnow_broadcast() {
    // Arduino-ESP32 v3.x safe STA initialization without triggering auto-reconnect scan
    WiFi.persistent(false);
    WiFi.setAutoReconnect(false);
    WiFi.setSleep(false);
    WiFi.mode(WIFI_STA);

    uint32_t t0 = millis();
    while (!WiFi.STA.started() && (millis() - t0 < 1000)) {
        delay(10);
    }

    lock_wifi_channel();
    WiFi.setTxPower(WIFI_POWER_19_5dBm);

    if (esp_now_init() != ESP_OK) return false;

    esp_now_peer_info_t peer_info = {};
    memcpy(peer_info.peer_addr, k_broadcast_mac, 6);
    peer_info.channel = 0; // 0 = always transmit on current STA channel (avoids ESP_ERR_ESPNOW_CHAN)
    peer_info.ifidx   = WIFI_IF_STA;
    peer_info.encrypt = false;

    if (esp_now_is_peer_exist(k_broadcast_mac)) {
        esp_now_mod_peer(&peer_info);
    } else {
        if (esp_now_add_peer(&peer_info) != ESP_OK) return false;
    }
    return true;
}

static void stage_simulated_r56_frames(uint32_t now_ms) {
    float t = (float)now_ms * 0.001f;
    float phase = (sinf(t * 1.5f) + 1.0f) * 0.5f;
    float rpm = 1800.0f + phase * 4800.0f;
    float throttle = phase * 100.0f;
    float speed_kmh = rpm / 46.0f;

    uint16_t raw_rpm = (uint16_t)(rpm * 4.0f);
    uint8_t f_0aa[8] = { 0x50, 0, 0, (uint8_t)(throttle * 2.54f), (uint8_t)(raw_rpm & 0xFF), (uint8_t)(raw_rpm >> 8), 0, 0 };
    store_frame_in_mailbox(R56_CAN_ID_TORQUE_RPM, 8, f_0aa);

    uint16_t raw_spd = (uint16_t)(speed_kmh * 10.0f);
    uint8_t f_1a0[8] = { (uint8_t)(raw_spd & 0xFF), (uint8_t)((raw_spd >> 8) & 0x0F), 140, 128, 0, 0, 0, 0 };
    store_frame_in_mailbox(R56_CAN_ID_SPEED_ACCEL_G, 8, f_1a0);

    uint8_t f_1d0[8] = { (uint8_t)(96 + 48), (uint8_t)(105 + 48), 0x80, 0, 0, 0, 0, 0 };
    store_frame_in_mailbox(R56_CAN_ID_ENGINE_TEMP, 8, f_1d0);
}

// 20Hz Supplemental Poller for PT-CAN parameters not on passive broadcast (MAP/Boost, IAT, Timing Advance)
static void step_ptcan_supplemental_poller(uint32_t now_ms, bool can_rx_active) {
    if (g_listen_only || g_bench_test_mode || !can_rx_active) return;

    static uint32_t last_req_ms = 0;
    static uint8_t  ptcan_step  = 0;

    // Send 1 supplemental OBD request every 50ms (20Hz) directly to DME on PT-CAN
    if (now_ms - last_req_ms < 50) return;
    last_req_ms = now_ms;

    // Poll MAP(0x0B), HPFP Rail Press(0x23), Timing(0x0E), IAT(0x0F), STFT(0x06), LTFT(0x07), Battery(0x42)
    static const uint8_t k_ptcan_pids[8] = { 0x0B, 0x23, 0x0E, 0x0F, 0x06, 0x07, 0x23, 0x42 };
    uint8_t pid = k_ptcan_pids[ptcan_step++ & 0x07];

    twai_message_t tx_msg = {};
    r56_build_obd_pid_request(pid, &tx_msg.identifier, &tx_msg.data_length_code, tx_msg.data);
    twai_transmit(&tx_msg, 0);
}

void setup() {
    Serial.begin(115200);
    pinMode(ATOMS3_BTN_PIN, INPUT_PULLUP);
    memset(g_mailbox, 0, sizeof(g_mailbox));
    for (int i = 0; i < (int)NUM_WATCHED_IDS; i++) {
        g_mailbox[i].can_id = k_watched_can_ids[i];
    }

    rgb_led.begin();
    rgb_led.setBrightness(40);
    set_led_color(0, 0, 255);

    bool espnow_ok = init_espnow_broadcast();
    bool can_ok    = init_can_driver(g_listen_only);
    if (!espnow_ok || !can_ok) {
        set_led_color(255, 0, 0);
    }
    Serial.println("ATOMS3 Lite R56 Wireless CAN Bridge (Dedicated PT-CAN Mode) Ready.");
}

void loop() {
    static uint32_t last_btn_ms      = 0;
    static uint32_t last_batch_tx_ms = 0;
    static uint32_t last_ch_check_ms = 0;
    static bool     prev_btn_state   = HIGH;
    uint32_t now_ms = millis();

    bool btn_state = digitalRead(ATOMS3_BTN_PIN);
    if (prev_btn_state == HIGH && btn_state == LOW && (now_ms - last_btn_ms > 250)) {
        last_btn_ms = now_ms;
        g_bench_test_mode = !g_bench_test_mode;
        Serial.printf("Bench Test Mode: %s\n", g_bench_test_mode ? "ON" : "OFF");
    }
    prev_btn_state = btn_state;

    // 1. Drain CAN RX queue at full 500kbps wire speed into Latest-Value Mailbox
    twai_message_t rx_msg;
    while (twai_receive(&rx_msg, 0) == ESP_OK) {
        if (!rx_msg.rtr) {
            uint16_t id16 = (uint16_t)(rx_msg.identifier & 0x7FF);
            // Ignore our own request echo
            if (id16 == R56_CAN_ID_OBD_REQ || id16 == R56_CAN_ID_OBD_REQ_DME) {
                continue;
            }
            g_last_can_rx_ms  = now_ms;
            g_bench_test_mode = false;

            store_frame_in_mailbox(rx_msg.identifier, rx_msg.data_length_code, rx_msg.data);
        }
    }

    bool can_rx_active = (now_ms - g_last_can_rx_ms < 1000 && g_last_can_rx_ms > 0);

    // 2. Supplemental 20Hz poller for PT-CAN MAP/Boost, IAT, Timing
    step_ptcan_supplemental_poller(now_ms, can_rx_active);

    // 3. Every 20ms (50Hz), flush all updated CAN IDs in a single ESP-NOW batch packet
    if (now_ms - last_batch_tx_ms >= BATCH_TX_INTERVAL_MS) {
        last_batch_tx_ms = now_ms;
        if (g_bench_test_mode) {
            stage_simulated_r56_frames(now_ms);
        }
        flush_mailbox_over_espnow(now_ms, can_rx_active);
    }

    // 4. Periodically ensure Wi-Fi channel stays locked & TWAI recovers from any Bus-Off
    if (now_ms - last_ch_check_ms >= 1000) {
        last_ch_check_ms = now_ms;
        uint8_t primary_ch = 0;
        wifi_second_chan_t second_ch = WIFI_SECOND_CHAN_NONE;
        esp_wifi_get_channel(&primary_ch, &second_ch);
        if (primary_ch != R56_ESPNOW_WIFI_CHANNEL) {
            lock_wifi_channel();
        }

        twai_status_info_t twai_st;
        if (twai_get_status_info(&twai_st) == ESP_OK) {
            if (twai_st.state == TWAI_STATE_BUS_OFF) {
                twai_initiate_recovery();
            } else if (twai_st.state == TWAI_STATE_STOPPED) {
                twai_start();
            }
        }
    }

    // 5. Status RGB LED Update
    if (can_rx_active) {
        bool blink = ((now_ms / 60) % 2 == 0);
        set_led_color(0, blink ? 255 : 20, 0);
    } else if (g_bench_test_mode) {
        bool blink = ((now_ms / 120) % 2 == 0);
        set_led_color(blink ? 200 : 20, 0, blink ? 255 : 30);
    } else {
        set_led_color(0, 40, 180);
    }
}
