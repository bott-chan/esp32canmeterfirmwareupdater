#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <driver/twai.h>
#include "board_waveshare_43b.h"
#include "r56_can_decoder.h"
#include "r56_espnow_protocol.h"
#include "sd_logger.h"
#include "r56_uvc_camera.h"

static r56_uvc_cam_state_t g_cam_state;

static LGFX_Waveshare_43B lcd;
static LGFX_Sprite canvas(&lcd);
static R56SdLogger sd_logger;

static r56_meter_state_t g_meter_state;
static SemaphoreHandle_t g_state_mutex = NULL;

// 8 Selectable Screen Modes (Added Defi DSDF style SCREEN_STREET_TACHO, SCREEN_STREET_MULTI & SCREEN_N14_DIAG)
enum ScreenMode {
    SCREEN_STREET_TACHO   = 0,
    SCREEN_STREET_MULTI   = 1,
    SCREEN_SPORT_MATRIX   = 2,
    SCREEN_ANALOG_GAUGES  = 3,
    SCREEN_CHASSIS_WHEELS = 4,
    SCREEN_STREET_DAILY   = 5,
    SCREEN_CAN_MONITOR    = 6,
    SCREEN_N14_DIAG       = 7,
    SCREEN_MODE_COUNT     = 8
};
static volatile ScreenMode g_screen_mode = SCREEN_STREET_TACHO;

// ============================================================================
// Human-Centric Automotive OEM Palette (16-bit RGB565)
// Designed for High Legibility & Zero Glare at Night and Track
// ============================================================================
#define UI_COLOR_BG_DARK        0x0882  // RGB(14, 17, 22) - Deep velvet obsidian
#define UI_COLOR_CARD_BG        0x10C4  // RGB(22, 26, 35) - Muted dark slate surface
#define UI_COLOR_CARD_BORDER    0x2987  // RGB(40, 48, 62) - Subtle clean card border
#define UI_COLOR_BAR_TRACK      0x1905  // RGB(28, 34, 46) - Inactive gauge bar track

#define UI_COLOR_TEXT_PRIMARY   0xF7BF  // RGB(241, 245, 249) - Crisp off-white (primary numbers)
#define UI_COLOR_TEXT_MUTED     0x7C53  // RGB(125, 138, 158) - Muted slate gray (labels & units)
#define UI_COLOR_TEXT_DIM       0x320A  // RGB(55, 65, 81) - Subtle secondary / inactive

#define UI_COLOR_ACCENT_NORMAL  0xCEBC  // RGB(203, 213, 225) - Cool slate white for active bars
#define UI_COLOR_ACCENT_WARN    0xF4E1  // RGB(245, 158, 11) - Warm Amber (Warning threshold)
#define UI_COLOR_ACCENT_CRIT    0xD924  // RGB(220, 38, 38) - Racing Crimson (Critical / Redline)
#define UI_COLOR_ACCENT_BLUE    0x3C1E  // RGB(59, 130, 246) - Subtle OEM cool blue (cold / vacuum)

// Semantic Sensor Identity Colors (Muted Automotive LED Tones)
#define UI_COLOR_WATER_BLUE     0x3DFF  // #38bdf8 - Sky/Ice Blue for Water Temp
#define UI_COLOR_OIL_AMBER      0xFC87  // #fb923c - Warm Amber-Orange for Oil Temp
#define UI_COLOR_BOOST_CYAN     0x7E9F  // #7dd3fc - Cool Ice Cyan-White for Boost
#define UI_COLOR_ACCEL_GREEN    0x3693  // #34d399 - Soft Emerald for Accel
#define UI_COLOR_BRAKE_RED      0xFB8E  // #f87171 - Coral Red for Brake
#define UI_COLOR_SEG_GHOST      0x10E4  // #161c26 - Unlit 7-segment ghost background
#define UI_COLOR_DIAL_FACE      0x0841  // #080a0e - Deep matte analog dial face

// 16 Selectable Telemetry Channels for Custom Slots
enum SensorId {
    SENS_RPM = 0,
    SENS_BOOST,
    SENS_ACCEL,
    SENS_BRAKE,
    SENS_WATER,
    SENS_OIL,
    SENS_IAT,
    SENS_SPEED,
    SENS_STEER,
    SENS_LAT_G,
    SENS_LON_G,
    SENS_TORQUE,
    SENS_IGN,
    SENS_MAP,
    SENS_BATT,
    SENS_SLIP,
    SENS_COUNT = 16
};

static uint8_t g_sport_slots[6]        = { SENS_RPM, SENS_BOOST, SENS_ACCEL, SENS_BRAKE, SENS_WATER, SENS_OIL };
static uint8_t g_analog_slots[3]       = { SENS_BOOST, SENS_RPM, SENS_SPEED };
static uint8_t g_street_slots[6]       = { SENS_WATER, SENS_OIL, SENS_IAT, SENS_BOOST, SENS_BATT, SENS_IGN };
static uint8_t g_street_tacho_slots[1] = { SENS_OIL };
static uint8_t g_street_multi_slots[5] = { SENS_RPM, SENS_IAT, SENS_BATT, SENS_ACCEL, SENS_IGN };

// Rolling History Ring-Buffer for Matrix Transition Graphs (Sparklines)
#define SENSOR_HIST_LEN 44
static float    g_sensor_hist[SENS_COUNT][SENSOR_HIST_LEN];
static uint8_t  g_sensor_hist_count = 0;
static uint8_t  g_sensor_hist_head  = 0;
static uint32_t g_last_hist_ms      = 0;

static bool    g_picker_active   = false;
static uint8_t g_picker_slot_idx = 0;

static const char * const k_sensor_short_names[SENS_COUNT] = {
    "ENGINE RPM", "TURBO BOOST", "ACCEL POS",  "BRAKE POS",
    "WATER TEMP", "OIL TEMP",    "INTAKE IAT", "SPEED km/h",
    "STEER ANGL", "LATERAL G",   "LONGITUD G", "ENG TORQUE",
    "IGN TIMING", "MAP PRESS",   "BATTERY V",  "WHEEL SLIP"
};

static bool init_twai_driver(bool listen_only) {
    twai_stop();
    twai_driver_uninstall();

    twai_mode_t mode = listen_only ? TWAI_MODE_LISTEN_ONLY : TWAI_MODE_NORMAL;
    twai_general_config_t g_config = TWAI_GENERAL_CONFIG_DEFAULT(
        (gpio_num_t)WS43B_CAN_TX_PIN,
        (gpio_num_t)WS43B_CAN_RX_PIN,
        mode
    );
    g_config.rx_queue_len = 64;

    twai_timing_config_t t_config = TWAI_TIMING_CONFIG_500KBITS();
    twai_filter_config_t f_config = TWAI_FILTER_CONFIG_ACCEPT_ALL();

    if (twai_driver_install(&g_config, &t_config, &f_config) != ESP_OK) return false;
    if (twai_start() != ESP_OK) return false;
    return true;
}

// ESP-NOW Wireless CAN Batch Receive Queue & Diagnostics
static QueueHandle_t     g_espnow_rx_queue     = NULL;
static volatile uint32_t g_espnow_rx_pkt_count = 0;
static volatile uint32_t g_last_espnow_rx_ms   = 0;
static const uint8_t     k_espnow_broadcast_mac[6] = { 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };

#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0)
static void on_espnow_recv(const esp_now_recv_info_t *recv_info, const uint8_t *incoming_data, int len)
#else
static void on_espnow_recv(const uint8_t *mac_addr, const uint8_t *incoming_data, int len)
#endif
{
    if (len < 4 || incoming_data == NULL) return;

    const r56_espnow_batch_pkt_t *pkt = (const r56_espnow_batch_pkt_t *)incoming_data;
    if (pkt->magic != R56_ESPNOW_MAGIC) return;

    // Support both v2 (50Hz multi-frame batch) and v1 (legacy single-frame) packets
    if (pkt->version == R56_ESPNOW_VERSION) {
        if (pkt->count == 0 || pkt->count > R56_ESPNOW_MAX_BATCH_ITEMS) return;
        int expected_len = 4 + (int)(pkt->count * sizeof(r56_espnow_can_item_t));
        if (len < expected_len) return;

        g_espnow_rx_pkt_count = g_espnow_rx_pkt_count + 1;
        g_last_espnow_rx_ms = millis();

        if (g_espnow_rx_queue != NULL) {
            for (uint8_t i = 0; i < pkt->count; i++) {
                const r56_espnow_can_item_t &f = pkt->frames[i];
                if (f.dlc <= 8) {
                    xQueueSend(g_espnow_rx_queue, &f, 0);
                }
            }
        }
    } else if (pkt->version == R56_ESPNOW_VERSION_V1 && len >= (int)sizeof(r56_espnow_v1_pkt_t)) {
        const r56_espnow_v1_pkt_t *v1 = (const r56_espnow_v1_pkt_t *)incoming_data;
        if (v1->dlc <= 8 && g_espnow_rx_queue != NULL) {
            g_espnow_rx_pkt_count = g_espnow_rx_pkt_count + 1;
            g_last_espnow_rx_ms = millis();
            r56_espnow_can_item_t item = {};
            item.can_id   = (uint16_t)(v1->can_id & 0x7FF);
            item.dlc      = v1->dlc;
            item.reserved = 0;
            memcpy(item.data, v1->data, v1->dlc);
            xQueueSend(g_espnow_rx_queue, &item, 0);
        }
    }
}

static void lock_espnow_wifi_channel() {
    esp_wifi_set_ps(WIFI_PS_NONE);
    esp_wifi_set_promiscuous(true);
    esp_wifi_set_channel(R56_ESPNOW_WIFI_CHANNEL, WIFI_SECOND_CHAN_NONE);
    esp_wifi_set_promiscuous(false);
    WiFi.setChannel(R56_ESPNOW_WIFI_CHANNEL);
}

static void init_espnow_receiver() {
    if (g_espnow_rx_queue == NULL) {
        g_espnow_rx_queue = xQueueCreate(128, sizeof(r56_espnow_can_item_t));
    }

    // Arduino-ESP32 v3.x safe STA initialization:
    // Wait for STA start and disable Modem Sleep & AutoReconnect (do NOT call WiFi.disconnect() which triggers background scan)
    WiFi.persistent(false);
    WiFi.setAutoReconnect(false);
    WiFi.setSleep(false);
    WiFi.mode(WIFI_STA);

    uint32_t t0 = millis();
    while (!WiFi.STA.started() && (millis() - t0 < 1000)) {
        delay(10);
    }

    lock_espnow_wifi_channel();
    WiFi.setTxPower(WIFI_POWER_19_5dBm);

    if (esp_now_init() == ESP_OK) {
        esp_now_peer_info_t peer_info = {};
        memcpy(peer_info.peer_addr, k_espnow_broadcast_mac, 6);
        peer_info.channel = 0;
        peer_info.ifidx   = WIFI_IF_STA;
        peer_info.encrypt = false;
        if (!esp_now_is_peer_exist(k_espnow_broadcast_mac)) {
            esp_now_add_peer(&peer_info);
        }
        esp_now_register_recv_cb(on_espnow_recv);
    }
}

static void step_r56_simulation(r56_meter_state_t *st, uint32_t now_ms) {
    // 1.8s Defi-Style Opening Ceremony Full-Scale Sweep on startup
    if (now_ms < 1800) {
        float sweep = (now_ms < 900) ? ((float)now_ms / 900.0f) : (1.0f - ((float)(now_ms - 900) / 900.0f));
        st->rpm          = sweep * 7000.0f;
        st->boost_bar    = -0.8f + sweep * 2.4f;
        st->throttle_pct = sweep * 100.0f;
        st->brake_pct    = sweep * 100.0f;
        st->coolant_c    = 40.0f + sweep * 90.0f;
        st->oil_c        = 40.0f + sweep * 100.0f;
        st->speed_kmh    = sweep * 220.0f;
        st->gear_char    = '8';
        return;
    }

    float t = (float)now_ms * 0.001f;
    float cycle = fmodf(t, 16.0f);
    const float gear_ratios[7] = { 0.0f, 112.0f, 69.0f, 46.0f, 35.0f, 29.0f, 24.0f };

    int sim_gear = 2;
    float target_rpm = 3000.0f, throttle = 0.0f, brake = 0.0f, boost_bar = -0.65f;
    float steer_deg = 0.0f, lon_g = 0.0f, lat_g = 0.0f;
    bool clutch = false;

    if (cycle < 10.5f) {
        int g_idx = (int)(cycle / 3.5f);
        sim_gear = 2 + g_idx;
        float g_phase = fmodf(cycle, 3.5f) / 3.5f;
        clutch = (fmodf(cycle, 3.5f) > 3.22f);
        target_rpm = clutch ? 4600.0f : (3200.0f + g_phase * 3200.0f);
        throttle   = clutch ? 2.0f : 98.0f;
        brake      = 0.0f;
        float spool = (target_rpm - 2100.0f) / 1100.0f;
        if (spool < 0.0f) spool = 0.0f;
        if (spool > 1.0f) spool = 1.0f;
        boost_bar  = clutch ? -0.68f : (-0.15f + spool * 1.35f);
        lon_g      = clutch ? -0.05f : (0.48f - g_idx * 0.10f);
        steer_deg  = 18.0f * sinf(t * 1.2f);
        lat_g      = (steer_deg / 180.0f) * 0.85f;
    } else {
        float b_phase = (cycle - 10.5f) / 5.5f;
        sim_gear = (b_phase < 0.45f) ? 3 : 2;
        bool blip = (fmodf(cycle - 10.5f, 1.8f) < 0.28f);
        clutch     = blip;
        target_rpm = (5400.0f - b_phase * 2200.0f) + (blip ? 800.0f : 0.0f);
        throttle   = blip ? 55.0f : 0.0f;
        brake      = (b_phase < 0.75f) ? (92.0f - b_phase * 50.0f) : 0.0f;
        boost_bar  = -0.70f;
        lon_g      = -(brake / 100.0f) * 1.15f;
        steer_deg  = (b_phase > 0.30f) ? (135.0f * sinf((b_phase - 0.30f) * 3.8f)) : 0.0f;
        lat_g      = (steer_deg / 140.0f) * 1.18f;
    }

    float speed_kmh = target_rpm / gear_ratios[sim_gear];

    uint16_t raw_rpm = (uint16_t)(target_rpm * 4.0f);
    uint8_t f_0aa[8] = { 0x50, 0, 0, (uint8_t)(throttle * 2.54f), (uint8_t)(raw_rpm & 0xFF), (uint8_t)(raw_rpm >> 8), 0, 0 };
    r56_decode_can_frame(st, R56_CAN_ID_TORQUE_RPM, 8, f_0aa, now_ms);

    uint8_t f_0a8[8] = { 0, 0x40, 0x06, 0, 0, (uint8_t)(clutch ? 0x08 : 0x00), 0, 0 };
    r56_decode_can_frame(st, R56_CAN_ID_TORQUE_CLUTCH, 8, f_0a8, now_ms);

    uint8_t f_19e[8] = { (uint8_t)(fabsf(lat_g) > 1.05f ? 0x04 : 0x00), 0, 0, 0, 0, 0, (uint8_t)(brake * 0.90f), 0 };
    r56_decode_can_frame(st, R56_CAN_ID_DSC_BRAKE, 8, f_19e, now_ms);

    int16_t raw_str = (int16_t)(steer_deg / 0.04395f);
    uint8_t f_0c4[8] = { (uint8_t)(raw_str & 0xFF), (uint8_t)((raw_str >> 8) & 0xFF), 0, 0, 0, 0, 0, 0 };
    r56_decode_can_frame(st, R56_CAN_ID_STEERING_ANGLE, 8, f_0c4, now_ms);

    uint16_t raw_spd = (uint16_t)(speed_kmh * 10.0f);
    uint8_t b_lon = (uint8_t)(128 + (int)(lon_g / 0.02f));
    uint8_t b_lat = (uint8_t)(128 + (int)(lat_g / 0.02f));
    uint8_t f_1a0[8] = { (uint8_t)(raw_spd & 0xFF), (uint8_t)((raw_spd >> 8) & 0x0F), b_lon, b_lat, 0, 0, 0, 0 };
    r56_decode_can_frame(st, R56_CAN_ID_SPEED_ACCEL_G, 8, f_1a0, now_ms);

    float diff = (steer_deg / 180.0f) * 4.5f;
    float fl = speed_kmh - diff + (throttle > 90.0f && fabsf(lat_g) > 0.7f && steer_deg > 0 ? 4.2f : 0.0f);
    float fr = speed_kmh + diff + (throttle > 90.0f && fabsf(lat_g) > 0.7f && steer_deg < 0 ? 4.2f : 0.0f);
    float rl = speed_kmh - diff * 0.85f - (brake > 80.0f ? 3.5f : 0.0f);
    float rr = speed_kmh + diff * 0.85f - (brake > 80.0f ? 3.5f : 0.0f);
    uint16_t r_fl = (uint16_t)(fl * 16.0f), r_fr = (uint16_t)(fr * 16.0f);
    uint16_t r_rl = (uint16_t)(rl * 16.0f), r_rr = (uint16_t)(rr * 16.0f);
    uint8_t f_0ce[8] = {
        (uint8_t)(r_fl & 0xFF), (uint8_t)(r_fl >> 8),
        (uint8_t)(r_fr & 0xFF), (uint8_t)(r_fr >> 8),
        (uint8_t)(r_rl & 0xFF), (uint8_t)(r_rl >> 8),
        (uint8_t)(r_rr & 0xFF), (uint8_t)(r_rr >> 8)
    };
    r56_decode_can_frame(st, R56_CAN_ID_WHEEL_SPEEDS, 8, f_0ce, now_ms);

    float cool_sim = 96.0f + 5.0f * sinf(t * 0.08f);
    float oil_sim  = 104.0f + 7.0f * sinf(t * 0.06f);
    uint8_t f_1d0[8] = { (uint8_t)(cool_sim + 48.0f), (uint8_t)(oil_sim + 48.0f), 0x80, 0, 0, 0, 0, 0 };
    r56_decode_can_frame(st, R56_CAN_ID_ENGINE_TEMP, 8, f_1d0, now_ms);

    uint8_t map_kpa = (uint8_t)(st->baro_kpa + boost_bar * 100.0f);
    uint8_t f_7e8[8] = { 0x03, 0x41, 0x0B, map_kpa, 0, 0, 0, 0 };
    r56_decode_can_frame(st, R56_CAN_ID_OBD_RESP_DME, 8, f_7e8, now_ms);

    // Simulate N14B16A Direct-Injection Fuel Rail Pressure (PID 0x23) & Ignition Timing (PID 0x0E)
    float sim_tgt_mpa = 5.0f + (target_rpm / 6500.0f) * 5.5f + ((boost_bar > 0.0f) ? (boost_bar * 2.2f) : 0.0f);
    if (sim_tgt_mpa > 13.0f) sim_tgt_mpa = 13.0f;
    uint16_t raw_rail = (uint16_t)((sim_tgt_mpa * 1000.0f) / 10.0f);
    uint8_t f_7e8_rail[8] = { 0x04, 0x41, 0x23, (uint8_t)(raw_rail >> 8), (uint8_t)(raw_rail & 0xFF), 0, 0, 0 };
    r56_decode_can_frame(st, R56_CAN_ID_OBD_RESP_DME, 8, f_7e8_rail, now_ms);

    float sim_ign = 14.0f + (target_rpm / 6500.0f) * 18.0f - ((boost_bar > 0.0f) ? (boost_bar * 11.5f) : 0.0f);
    uint8_t raw_ign = (uint8_t)((sim_ign + 64.0f) * 2.0f);
    uint8_t f_7e8_ign[8] = { 0x03, 0x41, 0x0E, raw_ign, 0, 0, 0, 0 };
    r56_decode_can_frame(st, R56_CAN_ID_OBD_RESP_DME, 8, f_7e8_ign, now_ms);
}

static inline void transition_from_sim_to_live(r56_meter_state_t *st) {
    if (st->sim_mode || st->playback_mode) {
        bool sd_rdy  = st->sd_ready || sd_logger.is_mounted;
        bool sd_rec  = st->sd_recording || sd_logger.is_recording;
        uint32_t rows = st->sd_logged_rows;
        r56_state_init(st, false);
        st->sd_ready       = sd_rdy;
        st->sd_recording   = sd_rec;
        st->sd_logged_rows = rows;
    }
}

static void can_task(void *pvParameters) {
    init_twai_driver(true);

    uint32_t last_poll_ms     = 0;
    uint32_t last_sim_ms      = 0;
    uint32_t last_ch_check_ms = 0;
    uint8_t  poll_step        = 0;
    // Supplemental PT-CAN requests: MAP (0x0B), HPFP Rail (0x23), Timing (0x0E), IAT (0x0F), STFT (0x06), LTFT (0x07), Batt (0x42)
    const uint8_t pid_cycle[8] = {
        0x0B, 0x23, 0x0E, 0x0F, 0x06, 0x07, 0x23, 0x42
    };

    for (;;) {
        uint32_t now_ms = millis();

        // 1. Drain lock-free ESP-NOW wireless CAN queue (from ATOMS3 Lite)
        if (g_espnow_rx_queue != NULL && uxQueueMessagesWaiting(g_espnow_rx_queue) > 0) {
            if (xSemaphoreTake(g_state_mutex, pdMS_TO_TICKS(10)) == pdTRUE) {
                transition_from_sim_to_live(&g_meter_state);
                r56_espnow_can_item_t item;
                while (xQueueReceive(g_espnow_rx_queue, &item, 0) == pdTRUE) {
                    if (item.dlc <= 8) {
                        r56_decode_can_frame(&g_meter_state, item.can_id, item.dlc, item.data, now_ms);
                        if (sd_logger.is_recording) {
                            sd_logger.logRawCanFrame(item.can_id, item.dlc, item.data, now_ms);
                        }
                    }
                }
                xSemaphoreGive(g_state_mutex);
            }
        }

        // 2. Drain onboard wired TWAI CAN controller
        twai_message_t rx_msg;
        while (twai_receive(&rx_msg, pdMS_TO_TICKS(2)) == ESP_OK) {
            if (!rx_msg.rtr && xSemaphoreTake(g_state_mutex, pdMS_TO_TICKS(5)) == pdTRUE) {
                transition_from_sim_to_live(&g_meter_state);
                r56_decode_can_frame(&g_meter_state, rx_msg.identifier, rx_msg.data_length_code, rx_msg.data, now_ms);
                if (sd_logger.is_recording) {
                    sd_logger.logRawCanFrame(rx_msg.identifier, rx_msg.data_length_code, rx_msg.data, now_ms);
                }
                xSemaphoreGive(g_state_mutex);
            }
        }

        // 3. Periodically verify Wi-Fi stays on R56_ESPNOW_WIFI_CHANNEL with Modem Sleep OFF
        if (now_ms - last_ch_check_ms >= 1000) {
            last_ch_check_ms = now_ms;
            uint8_t primary_ch = 0;
            wifi_second_chan_t second_ch = WIFI_SECOND_CHAN_NONE;
            esp_wifi_get_channel(&primary_ch, &second_ch);
            if (primary_ch != R56_ESPNOW_WIFI_CHANNEL) {
                lock_espnow_wifi_channel();
            }
        }

        if (xSemaphoreTake(g_state_mutex, pdMS_TO_TICKS(5)) == pdTRUE) {
            if (g_meter_state.playback_mode && (now_ms - last_sim_ms >= 50)) {
                last_sim_ms = now_ms;
                sd_logger.stepPlayback(&g_meter_state);
            } else if (g_meter_state.sim_mode && (now_ms - last_sim_ms >= 20)) {
                last_sim_ms = now_ms;
                step_r56_simulation(&g_meter_state, now_ms);
            }

            if (!g_meter_state.listen_only_mode && !g_meter_state.sim_mode && !g_meter_state.playback_mode && (now_ms - last_poll_ms >= 50)) {
                last_poll_ms = now_ms;
                twai_message_t tx_msg = {};
                uint8_t pid = pid_cycle[poll_step++ & 0x07];
                r56_build_obd_pid_request(pid, &tx_msg.identifier, &tx_msg.data_length_code, tx_msg.data);
                twai_transmit(&tx_msg, 0);
            }
            xSemaphoreGive(g_state_mutex);
        }
        vTaskDelay(pdMS_TO_TICKS(2));
    }
}

// ============================================================================
// Pro Motorsport Header: Refined Shift Cluster + Master Warning + Muted Dock
// Smooth Typography using LovyanGFX fonts::Font2, Font4, Font6
// ============================================================================
static void draw_top_header_and_bottom_bar(const r56_meter_state_t &st, uint32_t now_ms) {
    // 1. Vehicle / CAN Status (Left: x=24..240) in Font2 (16px)
    canvas.setFont(&fonts::Font2);
    canvas.setTextSize(1);
    canvas.setTextDatum(textdatum_t::top_left);
    canvas.setTextColor(UI_COLOR_TEXT_MUTED);
    canvas.drawString("MINI COOPER S  R56", 24, 12);

    // Live CAN sync status indicator
    uint16_t dot_col = st.sim_mode ? UI_COLOR_TEXT_DIM : (st.playback_mode ? UI_COLOR_ACCENT_WARN : UI_COLOR_ACCENT_NORMAL);
    canvas.fillCircle(176, 19, 4, dot_col);

    // 2. Refined Center-Converging Shift Lights (16 LEDs: 8 pairs converging to center x=400)
    const int pair_count = 8;
    const int total_segs = pair_count * 2;
    const int seg_w = 12, seg_gap = 4;
    const int cluster_w = total_segs * seg_w + (total_segs - 1) * seg_gap;
    const int start_x = (800 - cluster_w) / 2; // = 274

    float shift_norm = (st.rpm - 3800.0f) / (6200.0f - 3800.0f);
    if (shift_norm < 0.0f) shift_norm = 0.0f;
    if (shift_norm > 1.0f) shift_norm = 1.0f;
    int active_pairs = (now_ms < 1800) ? (int)((st.rpm / 7000.0f) * pair_count) : (int)roundf(shift_norm * pair_count);
    bool flash_all   = (st.rpm >= R56_SHIFT_RPM_RED_FLASH) && ((now_ms / 70) % 2 == 0);

    for (int i = 0; i < total_segs; i++) {
        int dist = (i < pair_count) ? i : (total_segs - 1 - i);
        bool is_lit = (dist < active_pairs) || flash_all;
        uint16_t acol = (dist >= 5 || flash_all) ? UI_COLOR_ACCENT_CRIT : UI_COLOR_ACCENT_WARN;
        canvas.fillRoundRect(start_x + i * (seg_w + seg_gap), 9, seg_w, 18, 3, is_lit ? acol : UI_COLOR_BAR_TRACK);
    }

    // Master Warning Supervisor Banner in Font2 (16px)
    if (((now_ms / 180) % 2 == 0) && (st.coolant_c >= 115.0f || st.oil_c >= 130.0f || st.boost_bar >= 1.35f)) {
        canvas.fillRoundRect(220, 5, 360, 26, 6, UI_COLOR_ACCENT_CRIT);
        canvas.setFont(&fonts::Font2);
        canvas.setTextSize(1);
        canvas.setTextDatum(textdatum_t::middle_center);
        canvas.setTextColor(UI_COLOR_TEXT_PRIMARY);
        char warn_buf[48];
        if (st.coolant_c >= 115.0f) snprintf(warn_buf, sizeof(warn_buf), "! WARNING: COOLANT %.0f C !", st.coolant_c);
        else if (st.oil_c >= 130.0f) snprintf(warn_buf, sizeof(warn_buf), "! WARNING: OIL TEMP %.0f C !", st.oil_c);
        else snprintf(warn_buf, sizeof(warn_buf), "! WARNING: OVERBOOST +%.2f x100kPa !", st.boost_bar);
        canvas.drawString(warn_buf, 400, 18);
    }

    // 3. Gear & Speed Capsule (Right: x=644..778, w=134, h=28)
    bool is_shift_red = (st.rpm >= R56_SHIFT_RPM_RED_FLASH);
    uint16_t gear_border = is_shift_red ? UI_COLOR_ACCENT_CRIT : (st.clutch_pressed ? UI_COLOR_TEXT_DIM : UI_COLOR_CARD_BORDER);
    canvas.fillRoundRect(644, 6, 134, 28, 6, UI_COLOR_CARD_BG);
    canvas.drawRoundRect(644, 6, 134, 28, 6, gear_border);

    char gear_spd_str[16];
    snprintf(gear_spd_str, sizeof(gear_spd_str), "[%c] %3.0f", st.gear_char, st.speed_kmh);
    canvas.setFont(&fonts::Font2);
    canvas.setTextSize(1);
    canvas.setTextDatum(textdatum_t::middle_left);
    canvas.setTextColor(is_shift_red ? UI_COLOR_ACCENT_CRIT : UI_COLOR_TEXT_PRIMARY);
    canvas.drawString(gear_spd_str, 652, 20);

    canvas.setTextColor(UI_COLOR_TEXT_MUTED);
    canvas.drawString("km/h", 736, 20);

    // 4. Bottom Dock Navigation Bar (y=418..468, h=50)
    const char *mode_labels[SCREEN_MODE_COUNT] = {
        "[1: STREET 1]", "[2: STREET 2]", "[3: SPORT]", "[4: ANALOG]",
        "[5: CHASSIS]",  "[6: STREET 3]", "[7: CAN]",   "[8: N14 DIAG]"
    };
    const int dock_xs[3] = { 22, 280, 538 };
    const int dock_w = 240, dock_h = 50, dock_y = 418;

    // Dock Item 1: Mode Switch
    canvas.fillRoundRect(dock_xs[0], dock_y, dock_w, dock_h, 8, UI_COLOR_CARD_BG);
    canvas.drawRoundRect(dock_xs[0], dock_y, dock_w, dock_h, 8, UI_COLOR_ACCENT_NORMAL);
    canvas.setFont(&fonts::Font2);
    canvas.setTextSize(1);
    canvas.setTextDatum(textdatum_t::middle_center);
    canvas.setTextColor(UI_COLOR_TEXT_PRIMARY);
    canvas.drawString(mode_labels[(int)g_screen_mode], dock_xs[0] + dock_w / 2, dock_y + dock_h / 2);

    // Dock Item 2: Peak Reset + N14 Health Score
    uint16_t n14_col = (st.n14_health_score >= 85) ? UI_COLOR_ACCENT_NORMAL : ((st.n14_health_score >= 60) ? UI_COLOR_ACCENT_WARN : UI_COLOR_ACCENT_CRIT);
    canvas.fillRoundRect(dock_xs[1], dock_y, dock_w, dock_h, 8, UI_COLOR_CARD_BG);
    canvas.drawRoundRect(dock_xs[1], dock_y, dock_w, dock_h, 8, n14_col);
    canvas.setTextColor(n14_col);
    char rst_buf[28];
    snprintf(rst_buf, sizeof(rst_buf), "PEAK RST | N14:%u%%", (unsigned)st.n14_health_score);
    canvas.drawString(rst_buf, dock_xs[1] + dock_w / 2, dock_y + dock_h / 2);

    // Dock Item 3: SD Log
    canvas.fillRoundRect(dock_xs[2], dock_y, dock_w, dock_h, 8, UI_COLOR_CARD_BG);
    canvas.drawRoundRect(dock_xs[2], dock_y, dock_w, dock_h, 8, st.sd_recording ? UI_COLOR_ACCENT_CRIT : UI_COLOR_CARD_BORDER);
    if (st.sd_recording) {
        canvas.setTextColor(UI_COLOR_ACCENT_CRIT);
        char rec_buf[24];
        snprintf(rec_buf, sizeof(rec_buf), "● REC:%lu", (unsigned long)st.sd_logged_rows);
        canvas.drawString(rec_buf, dock_xs[2] + dock_w / 2, dock_y + dock_h / 2);
    } else {
        canvas.setTextColor(st.sd_ready ? UI_COLOR_TEXT_PRIMARY : UI_COLOR_TEXT_DIM);
        canvas.drawString("SD LOG: REC", dock_xs[2] + dock_w / 2, dock_y + dock_h / 2);
    }
}

static void get_sensor_display_params(
    const r56_meter_state_t &st, uint8_t sensor_id,
    char *val_buf, size_t val_len,
    char *peak_buf, size_t peak_len,
    float *cur_val, float *peak_val, float *min_val, float *max_val,
    float *warn_t, float *crit_t, uint16_t *base_col, uint16_t *mid_col
) {
    *base_col = UI_COLOR_ACCENT_NORMAL; *mid_col = UI_COLOR_ACCENT_WARN;
    switch (sensor_id) {
        case SENS_RPM:
            *cur_val = st.rpm; *peak_val = st.peak_rpm; *min_val = 0; *max_val = 7000; *warn_t = 5200; *crit_t = 6000;
            *base_col = UI_COLOR_TEXT_PRIMARY;
            snprintf(val_buf, val_len, "%4.0f rpm", st.rpm);
            snprintf(peak_buf, peak_len, "PK:%4.0f", st.peak_rpm);
            break;
        case SENS_BOOST:
            *cur_val = st.boost_bar; *peak_val = st.peak_boost_bar; *min_val = -0.8f; *max_val = 1.6f; *warn_t = 1.15f; *crit_t = 1.35f;
            *base_col = UI_COLOR_BOOST_CYAN; *mid_col = UI_COLOR_ACCENT_WARN;
            snprintf(val_buf, val_len, "%+5.2f x100kPa", st.boost_bar);
            snprintf(peak_buf, peak_len, "PK:%+4.2f", st.peak_boost_bar);
            break;
        case SENS_ACCEL:
            *cur_val = st.throttle_pct; *peak_val = st.peak_throttle_pct; *min_val = 0; *max_val = 100; *warn_t = 101; *crit_t = 102;
            *base_col = UI_COLOR_ACCEL_GREEN; *mid_col = UI_COLOR_ACCENT_WARN;
            snprintf(val_buf, val_len, "%3.0f %%", st.throttle_pct);
            snprintf(peak_buf, peak_len, "PK:%3.0f%%", st.peak_throttle_pct);
            break;
        case SENS_BRAKE:
            *cur_val = st.brake_pct; *peak_val = st.peak_brake_pct; *min_val = 0; *max_val = 100; *warn_t = 101; *crit_t = 102;
            *base_col = UI_COLOR_BRAKE_RED; *mid_col = UI_COLOR_ACCENT_CRIT;
            snprintf(val_buf, val_len, "%3.0f %%", st.brake_pct);
            snprintf(peak_buf, peak_len, "PK:%3.0f%%", st.peak_brake_pct);
            break;
        case SENS_WATER:
            *cur_val = st.coolant_c; *peak_val = st.peak_coolant_c; *min_val = 40; *max_val = 130; *warn_t = 110; *crit_t = 115;
            *base_col = UI_COLOR_WATER_BLUE; *mid_col = UI_COLOR_ACCENT_WARN;
            snprintf(val_buf, val_len, "%3.0f C", st.coolant_c);
            snprintf(peak_buf, peak_len, "PK:%3.0fC", st.peak_coolant_c);
            break;
        case SENS_OIL:
            *cur_val = st.oil_c; *peak_val = st.peak_oil_c; *min_val = 40; *max_val = 140; *warn_t = 120; *crit_t = 130;
            *base_col = UI_COLOR_OIL_AMBER; *mid_col = UI_COLOR_ACCENT_WARN;
            snprintf(val_buf, val_len, "%3.0f C", st.oil_c);
            snprintf(peak_buf, peak_len, "PK:%3.0fC", st.peak_oil_c);
            break;
        case SENS_IAT:
            *cur_val = st.iat_c; *peak_val = st.iat_c; *min_val = 0; *max_val = 90; *warn_t = 52; *crit_t = 65;
            *base_col = UI_COLOR_WATER_BLUE; *mid_col = UI_COLOR_ACCENT_WARN;
            snprintf(val_buf, val_len, "%3.0f C", st.iat_c);
            snprintf(peak_buf, peak_len, "IAT TEMP");
            break;
        case SENS_SPEED:
            *cur_val = st.speed_kmh; *peak_val = st.peak_speed_kmh; *min_val = 0; *max_val = 240; *warn_t = 241; *crit_t = 242;
            snprintf(val_buf, val_len, "%3.0f km/h", st.speed_kmh);
            snprintf(peak_buf, peak_len, "PK:%3.0f", st.peak_speed_kmh);
            break;
        case SENS_STEER:
            *cur_val = st.steering_deg; *peak_val = st.steering_deg; *min_val = -360; *max_val = 360; *warn_t = 361; *crit_t = 362;
            snprintf(val_buf, val_len, "%+4.0f deg", st.steering_deg);
            snprintf(peak_buf, peak_len, "STEER");
            break;
        case SENS_LAT_G:
            *cur_val = fabsf(st.lat_g); *peak_val = st.peak_lat_g; *min_val = 0; *max_val = 1.5f; *warn_t = 1.51f; *crit_t = 1.52f;
            snprintf(val_buf, val_len, "%+4.2f G", st.lat_g);
            snprintf(peak_buf, peak_len, "MAX:%.2fG", st.peak_lat_g);
            break;
        case SENS_LON_G:
            *cur_val = fabsf(st.lon_g); *peak_val = st.peak_lon_g; *min_val = 0; *max_val = 1.5f; *warn_t = 1.51f; *crit_t = 1.52f;
            snprintf(val_buf, val_len, "%+4.2f G", st.lon_g);
            snprintf(peak_buf, peak_len, "MAX:%.2fG", st.peak_lon_g);
            break;
        case SENS_TORQUE:
            *cur_val = st.engine_torque_nm; *peak_val = st.engine_torque_nm; *min_val = 0; *max_val = 300; *warn_t = 301; *crit_t = 302;
            snprintf(val_buf, val_len, "%3.0f Nm", st.engine_torque_nm);
            snprintf(peak_buf, peak_len, "DME TRQ");
            break;
        case SENS_IGN:
            *cur_val = st.ign_timing_deg; *peak_val = st.ign_timing_deg; *min_val = -10; *max_val = 45; *warn_t = 46; *crit_t = 47;
            snprintf(val_buf, val_len, "%+4.1f deg", st.ign_timing_deg);
            snprintf(peak_buf, peak_len, "IGN ADV");
            break;
        case SENS_MAP:
            *cur_val = st.map_kpa; *peak_val = st.map_kpa; *min_val = 20; *max_val = 260; *warn_t = 215; *crit_t = 235;
            snprintf(val_buf, val_len, "%3.0f kPa", st.map_kpa);
            snprintf(peak_buf, peak_len, "ABS MAP");
            break;
        case SENS_BATT:
            *cur_val = st.battery_v; *peak_val = st.battery_v; *min_val = 11.0f; *max_val = 15.5f; *warn_t = 14.8f; *crit_t = 15.2f;
            *base_col = UI_COLOR_ACCEL_GREEN;
            snprintf(val_buf, val_len, "%4.2f V", st.battery_v);
            snprintf(peak_buf, peak_len, "BATT OK");
            break;
        default: {
            float slip = fabsf(fmaxf(st.wheel_fl_kmh, st.wheel_fr_kmh) - fminf(st.wheel_rl_kmh, st.wheel_rr_kmh));
            *cur_val = slip; *peak_val = slip; *min_val = 0; *max_val = 15.0f; *warn_t = 3.5f; *crit_t = 7.0f;
            snprintf(val_buf, val_len, "%4.1f km/h", slip);
            snprintf(peak_buf, peak_len, "SLIP DIFF");
            break;
        }
    }
}

// ============================================================================
// 7-Segment LED Digital Readout Renderer for 3-Pod Gauges (LovyanGFX)
// ============================================================================
static uint8_t get_seg7_mask(char c) {
    switch (c) {
        case '0': return 0b0111111;
        case '1': return 0b0000110;
        case '2': return 0b1011011;
        case '3': return 0b1001111;
        case '4': return 0b1100110;
        case '5': return 0b1101101;
        case '6': return 0b1111101;
        case '7': return 0b0000111;
        case '8': return 0b1111111;
        case '9': return 0b1101111;
        case '-': return 0b1000000;
        default:  return 0b0000000;
    }
}

static void draw_7seg_digit(int x, int y, int w, int h, char ch, uint16_t active_col, uint16_t ghost_col) {
    int t = (w >= 20) ? 5 : ((w >= 16) ? 4 : 3);
    int half_h = h / 2;
    uint8_t mask = get_seg7_mask(ch);

    // 7 segments: A(top), B(top-right), C(bot-right), D(bot), E(bot-left), F(top-left), G(mid)
    canvas.fillRoundRect(x + 2,     y,                  w - 4, t,          1, (mask & (1 << 0)) ? active_col : ghost_col); // A
    canvas.fillRoundRect(x + w - t, y + 2,              t,     half_h - 3, 1, (mask & (1 << 1)) ? active_col : ghost_col); // B
    canvas.fillRoundRect(x + w - t, y + half_h + 1,     t,     half_h - 3, 1, (mask & (1 << 2)) ? active_col : ghost_col); // C
    canvas.fillRoundRect(x + 2,     y + h - t,          w - 4, t,          1, (mask & (1 << 3)) ? active_col : ghost_col); // D
    canvas.fillRoundRect(x,         y + half_h + 1,     t,     half_h - 3, 1, (mask & (1 << 4)) ? active_col : ghost_col); // E
    canvas.fillRoundRect(x,         y + 2,              t,     half_h - 3, 1, (mask & (1 << 5)) ? active_col : ghost_col); // F
    canvas.fillRoundRect(x + 2,     y + half_h - t / 2, w - 4, t,          1, (mask & (1 << 6)) ? active_col : ghost_col); // G
}

static void draw_7seg_readout(int cx, int cy, const char *num_str, const char *unit_str, int dw, int dh, uint16_t active_col, uint16_t unit_col) {
    char digits[12];
    bool has_dot[12] = {false};
    int d_cnt = 0;

    for (int i = 0; num_str[i] != '\0' && d_cnt < 10; i++) {
        char c = num_str[i];
        if (c == '+' || c == ' ') continue;
        if (c == '.') {
            if (d_cnt > 0) has_dot[d_cnt - 1] = true;
        } else {
            digits[d_cnt] = c;
            has_dot[d_cnt] = false;
            d_cnt++;
        }
    }

    int gap = (dw >= 20) ? 6 : 5;
    int dot_w = (dw >= 20) ? 6 : 5;
    int total_w = 0;
    for (int i = 0; i < d_cnt; i++) {
        total_w += dw + (has_dot[i] ? dot_w : 0) + (i < d_cnt - 1 ? gap : 0);
    }

    if (unit_str && unit_str[0] != '\0') {
        if (strcmp(unit_str, "x100kPa") == 0) {
            int cur_x = cx - total_w / 2;
            int top_y = cy - dh / 2;
            for (int i = 0; i < d_cnt; i++) {
                draw_7seg_digit(cur_x, top_y, dw, dh, digits[i], active_col, UI_COLOR_SEG_GHOST);
                cur_x += dw;
                if (has_dot[i]) {
                    canvas.fillCircle(cur_x + 3, top_y + dh - 3, 2, active_col);
                    cur_x += dot_w;
                }
                cur_x += gap;
            }
            canvas.setFont(&fonts::Font0);
            canvas.setTextSize(1);
            canvas.setTextDatum(textdatum_t::top_left);
            canvas.setTextColor(unit_col);
            canvas.drawString("x100", cur_x - gap + 4, top_y + dh - 17);
            canvas.drawString("kPa",  cur_x - gap + 4, top_y + dh - 8);
            return;
        }
    }

    canvas.setFont(&fonts::Font2);
    canvas.setTextSize(1);
    int unit_w = (unit_str && unit_str[0] != '\0') ? (canvas.textWidth(unit_str) + 6) : 0;
    int cur_x = cx - (total_w + unit_w) / 2;
    int top_y = cy - dh / 2;

    for (int i = 0; i < d_cnt; i++) {
        draw_7seg_digit(cur_x, top_y, dw, dh, digits[i], active_col, UI_COLOR_SEG_GHOST);
        cur_x += dw;
        if (has_dot[i]) {
            canvas.fillCircle(cur_x + 3, top_y + dh - 3, 2, active_col);
            cur_x += dot_w;
        }
        cur_x += gap;
    }

    if (unit_str && unit_str[0] != '\0') {
        canvas.setFont(&fonts::Font2);
        canvas.setTextSize(1);
        canvas.setTextDatum(textdatum_t::bottom_left);
        canvas.setTextColor(unit_col);
        canvas.drawString(unit_str, cur_x - gap + 5, top_y + dh);
    }
}

static void format_sensor_num_and_unit(const r56_meter_state_t &st, uint8_t sensor_id, char *num_buf, size_t nlen, const char **unit_out) {
    switch (sensor_id) {
        case SENS_RPM:    snprintf(num_buf, nlen, "%.0f", st.rpm);              *unit_out = "rpm"; break;
        case SENS_BOOST:  snprintf(num_buf, nlen, "%.2f", st.boost_bar);        *unit_out = "x100kPa"; break;
        case SENS_ACCEL:  snprintf(num_buf, nlen, "%.0f", st.throttle_pct);     *unit_out = "%";   break;
        case SENS_BRAKE:  snprintf(num_buf, nlen, "%.0f", st.brake_pct);        *unit_out = "%";   break;
        case SENS_WATER:  snprintf(num_buf, nlen, "%.0f", st.coolant_c);        *unit_out = "C";   break;
        case SENS_OIL:    snprintf(num_buf, nlen, "%.0f", st.oil_c);            *unit_out = "C";   break;
        case SENS_IAT:    snprintf(num_buf, nlen, "%.0f", st.iat_c);            *unit_out = "C";   break;
        case SENS_SPEED:  snprintf(num_buf, nlen, "%.0f", st.speed_kmh);        *unit_out = "km/h"; break;
        case SENS_STEER:  snprintf(num_buf, nlen, "%.0f", st.steering_deg);     *unit_out = "deg"; break;
        case SENS_LAT_G:  snprintf(num_buf, nlen, "%.2f", st.lat_g);            *unit_out = "G";   break;
        case SENS_LON_G:  snprintf(num_buf, nlen, "%.2f", st.lon_g);            *unit_out = "G";   break;
        case SENS_TORQUE: snprintf(num_buf, nlen, "%.0f", st.engine_torque_nm); *unit_out = "Nm";  break;
        case SENS_IGN:    snprintf(num_buf, nlen, "%.1f", st.ign_timing_deg);   *unit_out = "deg"; break;
        case SENS_MAP:    snprintf(num_buf, nlen, "%.0f", st.map_kpa);          *unit_out = "kPa"; break;
        case SENS_BATT:   snprintf(num_buf, nlen, "%.1f", st.battery_v);        *unit_out = "V";   break;
        default: {
            float slip = fabsf(fmaxf(st.wheel_fl_kmh, st.wheel_fr_kmh) - fminf(st.wheel_rl_kmh, st.wheel_rr_kmh));
            snprintf(num_buf, nlen, "%.1f", slip);
            *unit_out = "km/h";
            break;
        }
    }
}

static void draw_custom_sensor_cell(int x, int y, int w, int h, const r56_meter_state_t &st, uint8_t sensor_id) {
    char val_str[24], peak_str[24], num_str[16];
    const char *unit_str = "";
    float cur_val, peak_val, min_val, max_val, warn_t, crit_t;
    uint16_t base_col, mid_col;
    get_sensor_display_params(st, sensor_id, val_str, sizeof(val_str), peak_str, sizeof(peak_str),
                              &cur_val, &peak_val, &min_val, &max_val, &warn_t, &crit_t, &base_col, &mid_col);
    format_sensor_num_and_unit(st, sensor_id, num_str, sizeof(num_str), &unit_str);

    bool is_crit = (cur_val >= crit_t);
    bool is_warn = (!is_crit && cur_val >= warn_t);
    uint16_t active_col = is_crit ? UI_COLOR_ACCENT_CRIT : (is_warn ? UI_COLOR_ACCENT_WARN : base_col);
    uint16_t border_col = is_crit ? UI_COLOR_ACCENT_CRIT : (is_warn ? UI_COLOR_ACCENT_WARN : UI_COLOR_CARD_BORDER);

    // 1. Sleek Card Container + Left Semantic Color Identity Bar
    canvas.fillRoundRect(x, y, w, h, 8, UI_COLOR_CARD_BG);
    canvas.drawRoundRect(x, y, w, h, 8, border_col);
    canvas.fillRoundRect(x + 5, y + 10, 4, h - 20, 2, active_col);

    // 2. Left Column: Sensor Short Name in Font2 (16px) with semantic color identity
    const bool tall_cell = (h >= 120);
    const bool huge_cell = (h >= 160);
    canvas.setFont(&fonts::Font2);
    canvas.setTextSize(1);
    canvas.setTextDatum(textdatum_t::top_left);
    canvas.setTextColor(active_col);
    canvas.drawString(k_sensor_short_names[sensor_id % SENS_COUNT], x + 15, y + (huge_cell ? 14 : (tall_cell ? 11 : 10)));

    // Peak Readout in Font2 (16px clean proportional font)
    canvas.setTextColor(is_crit ? UI_COLOR_ACCENT_CRIT : (is_warn ? UI_COLOR_ACCENT_WARN : UI_COLOR_TEXT_MUTED));
    canvas.drawString(peak_str, x + 15, y + (huge_cell ? 36 : (tall_cell ? 31 : 28)));

    // Hero Numeric Value in Font4 (26px smooth proportional digits!)
    uint16_t num_col = is_crit ? UI_COLOR_ACCENT_CRIT : (is_warn ? UI_COLOR_ACCENT_WARN :
                       ((sensor_id == SENS_WATER || sensor_id == SENS_OIL) ? active_col : UI_COLOR_TEXT_PRIMARY));
    canvas.setFont(&fonts::Font4);
    canvas.setTextSize(1);
    canvas.setTextColor(num_col);
    canvas.drawString(num_str, x + 15, y + (huge_cell ? 68 : (tall_cell ? 56 : 48)));

    int num_px_w = canvas.textWidth(num_str);
    canvas.setFont(&fonts::Font2);
    canvas.setTextSize(1);
    canvas.setTextColor(active_col);
    canvas.drawString(unit_str, x + 20 + num_px_w, y + (huge_cell ? 76 : (tall_cell ? 64 : 56)));

    // 3. Right Column: Historical Transition Graph (過去データの遷移グラフ / Sparkline Viewport)
    const int gx = x + 168, gy = y + 10, gw = w - 178, gh = h - 42;
    canvas.fillRoundRect(gx, gy, gw, gh, 5, UI_COLOR_DIAL_FACE);
    canvas.drawRoundRect(gx, gy, gw, gh, 5, UI_COLOR_BAR_TRACK);

    // Subtle horizontal grid lines
    canvas.drawFastHLine(gx + 2, gy + gh / 4,     gw - 4, UI_COLOR_BAR_TRACK);
    canvas.drawFastHLine(gx + 2, gy + gh / 2,     gw - 4, UI_COLOR_BAR_TRACK);
    canvas.drawFastHLine(gx + 2, gy + gh * 3 / 4, gw - 4, UI_COLOR_BAR_TRACK);

    // Render rolling history polyline
    if (g_sensor_hist_count > 1) {
        int prev_px = -1, prev_py = -1;
        int start_offset = SENSOR_HIST_LEN - g_sensor_hist_count;
        for (int i = 0; i < (int)g_sensor_hist_count; i++) {
            int ring_idx = (g_sensor_hist_head + SENSOR_HIST_LEN - g_sensor_hist_count + i) % SENSOR_HIST_LEN;
            float hv = g_sensor_hist[sensor_id % SENS_COUNT][ring_idx];
            float h_norm = (hv - min_val) / (max_val - min_val);
            if (h_norm < 0.0f) h_norm = 0.0f;
            if (h_norm > 1.0f) h_norm = 1.0f;

            int px = gx + 4 + ((start_offset + i) * (gw - 8)) / (SENSOR_HIST_LEN - 1);
            int py = gy + gh - 4 - (int)roundf(h_norm * (gh - 8));

            // Subtle vertical shaded line under the trace (every 2nd point to optimize PSRAM bandwidth)
            if ((i & 1) == 0 && py < gy + gh - 3) {
                canvas.drawFastVLine(px, py + 1, (gy + gh - 3) - py, UI_COLOR_BAR_TRACK);
            }
            if (prev_px >= 0) {
                canvas.drawLine(prev_px, prev_py, px, py, active_col);
                canvas.drawLine(prev_px, prev_py + 1, px, py + 1, active_col);
            }
            prev_px = px;
            prev_py = py;
        }
        if (prev_px >= 0) {
            canvas.fillCircle(prev_px, prev_py, 2, active_col);
        }
    }

    // 4. Bottom Full-Width Continuous Precision Gauge Bar + Peak Marker
    const int bar_h = tall_cell ? 12 : 10;
    const int bar_x = x + 15, bar_y = y + h - 22, bar_w = w - 25;
    canvas.fillRoundRect(bar_x, bar_y, bar_w, bar_h, 4, UI_COLOR_BAR_TRACK);

    float norm = (cur_val - min_val) / (max_val - min_val);
    if (norm < 0.0f) norm = 0.0f;
    if (norm > 1.0f) norm = 1.0f;
    int fill_w = (int)roundf(norm * bar_w);
    if (fill_w > 0) {
        uint16_t fill_col = active_col;
        if (sensor_id == SENS_BOOST && cur_val < 0.0f) fill_col = UI_COLOR_ACCENT_BLUE;
        canvas.fillRoundRect(bar_x, bar_y, fill_w, bar_h, 4, fill_col);
    }

    // Peak Tick Marker
    float peak_norm = (peak_val - min_val) / (max_val - min_val);
    if (peak_norm < 0.0f) peak_norm = 0.0f;
    if (peak_norm > 1.0f) peak_norm = 1.0f;
    int peak_x = bar_x + (int)roundf(peak_norm * bar_w);
    if (peak_x >= bar_x && peak_x < bar_x + bar_w) {
        canvas.drawFastVLine(peak_x, bar_y - 2, bar_h + 4, UI_COLOR_ACCENT_WARN);
    }
}

typedef struct {
    float   t;
    int16_t xi, yi, xo, yo;
} tacho_ribbon_pt_t;

static const tacho_ribbon_pt_t k_tacho_pts[50] = {
    { -0.2f, 194, 352, 114, 352 },
    { 0.0f, 185, 342, 104, 342 },
    { 0.2f, 180, 336, 98, 336 },
    { 0.4f, 173, 329, 89, 329 },
    { 0.6f, 165, 321, 80, 321 },
    { 0.8f, 158, 312, 71, 313 },
    { 1.0f, 152, 304, 64, 304 },
    { 1.2f, 147, 296, 58, 295 },
    { 1.4f, 142, 287, 54, 286 },
    { 1.6f, 138, 278, 50, 277 },
    { 1.8f, 135, 269, 47, 267 },
    { 2.0f, 132, 260, 44, 256 },
    { 2.2f, 130, 251, 42, 245 },
    { 2.4f, 128, 241, 40, 233 },
    { 2.6f, 127, 231, 39, 221 },
    { 2.8f, 127, 222, 40, 209 },
    { 3.0f, 128, 212, 42, 196 },
    { 3.2f, 130, 202, 46, 183 },
    { 3.4f, 132, 193, 50, 169 },
    { 3.6f, 136, 183, 57, 155 },
    { 3.8f, 141, 174, 66, 140 },
    { 4.0f, 148, 166, 78, 126 },
    { 4.2f, 156, 158, 94, 111 },
    { 4.4f, 166, 150, 112, 94 },
    { 4.6f, 178, 143, 134, 78 },
    { 4.8f, 191, 137, 157, 64 },
    { 5.0f, 206, 132, 182, 54 },
    { 5.2f, 223, 129, 210, 48 },
    { 5.4f, 243, 127, 242, 45 },
    { 5.6f, 265, 127, 275, 45 },
    { 5.8f, 286, 126, 307, 45 },
    { 6.0f, 308, 126, 336, 44 },
    { 6.2f, 330, 126, 360, 43 },
    { 6.4f, 352, 126, 383, 42 },
    { 6.6f, 374, 126, 407, 42 },
    { 6.8f, 396, 126, 430, 41 },
    { 7.0f, 418, 126, 454, 40 },
    { 7.2f, 440, 126, 478, 39 },
    { 7.4f, 462, 126, 501, 38 },
    { 7.6f, 484, 126, 525, 38 },
    { 7.8f, 506, 126, 548, 37 },
    { 8.0f, 528, 126, 572, 36 },
    { 8.2f, 550, 126, 596, 35 },
    { 8.4f, 572, 126, 619, 34 },
    { 8.6f, 594, 126, 643, 34 },
    { 8.8f, 616, 126, 666, 33 },
    { 9.0f, 638, 126, 690, 32 },
    { 9.2f, 660, 126, 714, 31 },
    { 9.4f, 682, 126, 737, 30 },
    { 9.6f, 704, 126, 761, 30 }
};

static void draw_bottom_dock_only(const r56_meter_state_t &st) {
    const char *mode_labels[SCREEN_MODE_COUNT] = {
        "[1: STREET 1]", "[2: STREET 2]", "[3: SPORT]", "[4: ANALOG]",
        "[5: CHASSIS]",  "[6: STREET 3]", "[7: CAN]",   "[8: N14 DIAG]"
    };
    const int dock_xs[3] = { 22, 280, 538 };
    const int dock_w = 240, dock_h = 44, dock_y = 426;

    // Button 1: Mode Switch
    canvas.fillRoundRect(dock_xs[0], dock_y, dock_w, dock_h, 6, UI_COLOR_CARD_BG);
    canvas.drawRoundRect(dock_xs[0], dock_y, dock_w, dock_h, 6, UI_COLOR_ACCENT_NORMAL);
    canvas.setFont(&fonts::Font2);
    canvas.setTextSize(1);
    canvas.setTextDatum(textdatum_t::middle_center);
    canvas.setTextColor(UI_COLOR_TEXT_PRIMARY);
    canvas.drawString(mode_labels[(int)g_screen_mode], dock_xs[0] + dock_w / 2, dock_y + dock_h / 2);

    // Button 2: Peak Reset + N14 Health Score
    uint16_t n14_col = (st.n14_health_score >= 85) ? UI_COLOR_ACCENT_NORMAL : ((st.n14_health_score >= 60) ? UI_COLOR_ACCENT_WARN : UI_COLOR_ACCENT_CRIT);
    canvas.fillRoundRect(dock_xs[1], dock_y, dock_w, dock_h, 6, UI_COLOR_CARD_BG);
    canvas.drawRoundRect(dock_xs[1], dock_y, dock_w, dock_h, 6, n14_col);
    canvas.setTextColor(n14_col);
    char rst_buf[28];
    snprintf(rst_buf, sizeof(rst_buf), "PEAK RST | N14:%u%%", (unsigned)st.n14_health_score);
    canvas.drawString(rst_buf, dock_xs[1] + dock_w / 2, dock_y + dock_h / 2);

    // Button 3: SD Log
    canvas.fillRoundRect(dock_xs[2], dock_y, dock_w, dock_h, 6, UI_COLOR_CARD_BG);
    canvas.drawRoundRect(dock_xs[2], dock_y, dock_w, dock_h, 6, st.sd_recording ? UI_COLOR_ACCENT_CRIT : UI_COLOR_CARD_BORDER);
    if (st.sd_recording) {
        canvas.setTextColor(UI_COLOR_ACCENT_CRIT);
        char rec_buf[24];
        snprintf(rec_buf, sizeof(rec_buf), "REC:%lu", (unsigned long)st.sd_logged_rows);
        canvas.drawString(rec_buf, dock_xs[2] + dock_w / 2, dock_y + dock_h / 2);
    } else {
        canvas.setTextColor(st.sd_ready ? UI_COLOR_TEXT_PRIMARY : UI_COLOR_TEXT_DIM);
        canvas.drawString("SD LOG: REC", dock_xs[2] + dock_w / 2, dock_y + dock_h / 2);
    }
}

// ============================================================================
// STREET 1 (Defi DSDF Layout): Bottom-to-Top & Left-to-Right Ribbon Tachometer
// + SPEED / WATER T. / IN-MF.P. / GEAR / Custom Bottom Telemetry Bar
// Tailored for MINI R56 Cooper S (0..7,000rpm full ribbon scale, Shift Flash 6,000rpm, Redline 6,500rpm)
// ============================================================================
static void draw_street_tacho_view(const r56_meter_state_t &st, uint32_t now_ms) {
    canvas.fillScreen(0x0000);

    // 1. Subtle Carbon Checkered Texture in Right Readout Area
    for (int y = 136; y < 394; y += 6) {
        for (int x = 284; x < 760; x += 6) {
            canvas.fillRect(x, y, 2, 2, 0x1082);
            canvas.fillRect(x + 3, y + 3, 2, 2, 0x1082);
        }
    }

    // 2. Ribbon Tachometer Segments (Bottom-Left 0 -> Up Curve -> Top Horizontal 0..7,000rpm full scale)
    // Map R56 0..7,000rpm (7.0k) across the ribbon geometry (0.0..9.0 ribbon units => 9.0 / 7.0x stretch)
    const float k_rpm_to_ribbon = 9.0f / 7.0f;
    float cur_rpm_k = st.rpm / 1000.0f;
    if (cur_rpm_k < 0.0f) cur_rpm_k = 0.0f;
    if (cur_rpm_k > 7.46f) cur_rpm_k = 7.46f;
    float cur_ribbon_t = cur_rpm_k * k_rpm_to_ribbon;

    const float yellow_ribbon_t  = 5.2f * k_rpm_to_ribbon; // ~6.69 (5,200 rpm yellow zone)
    const float redline_ribbon_t = 6.5f * k_rpm_to_ribbon; // ~8.36 (6,500 rpm R56 Cooper S rev limit)

    bool is_shift_flash = (st.rpm >= R56_SHIFT_RPM_RED_FLASH) && ((now_ms / 65) % 2 == 0);

    for (int i = 0; i < 49; i++) {
        const tacho_ribbon_pt_t &p0 = k_tacho_pts[i];
        const tacho_ribbon_pt_t &p1 = k_tacho_pts[i + 1];
        float seg_t = p0.t;

        bool is_lit = (seg_t < 0.0f) || (cur_ribbon_t > seg_t);
        // Red diagonal marker bar precisely at 6,500rpm (seg_t == 8.4, index 43)
        bool is_red_marker = (i == 43);

        uint16_t fill_col = 0x0000;
        if (is_red_marker) {
            fill_col = 0xE800; // Red marker bar at 6,500rpm
        } else if (is_lit) {
            if (is_shift_flash && seg_t >= yellow_ribbon_t) {
                fill_col = UI_COLOR_ACCENT_CRIT;
            } else if (seg_t >= redline_ribbon_t) {
                fill_col = 0xF800; // Redline zone from 6,500rpm
            } else if (seg_t >= yellow_ribbon_t) {
                fill_col = 0xFFE0; // Vivid Yellow 5,200..6,500rpm powerband zone
            } else {
                fill_col = 0xDF1C; // Crisp White/Silver 0..5,200rpm zone
            }
        }

        if (fill_col != 0x0000) {
            canvas.fillTriangle(p0.xi, p0.yi, p0.xo, p0.yo, p1.xo, p1.yo, fill_col);
            canvas.fillTriangle(p0.xi, p0.yi, p1.xo, p1.yo, p1.xi, p1.yi, fill_col);
        }

        // Segment divider lines
        if (seg_t >= 0.0f) {
            bool is_major = false;
            for (int n = 0; n <= 7; n++) {
                float n_rib = n * k_rpm_to_ribbon;
                if (fabsf(seg_t - n_rib) < 0.11f) { is_major = true; break; }
            }
            if (is_lit || seg_t <= redline_ribbon_t) {
                canvas.drawLine(p0.xi, p0.yi, p0.xo, p0.yo, 0x0000);
                if (is_major) {
                    canvas.drawLine(p0.xi + 1, p0.yi, p0.xo + 1, p0.yo, 0x0000);
                }
            } else {
                bool is_half_or_major = (i % 2 == 1) || is_major;
                if (is_half_or_major) {
                    uint16_t tcol = is_major ? 0xCE79 : 0x632C;
                    canvas.drawLine(p0.xi, p0.yi, p0.xo, p0.yo, tcol);
                    if (is_major) canvas.drawLine(p0.xi + 1, p0.yi, p0.xo + 1, p0.yo, tcol);
                }
            }
        }
    }

    // Red horizontal underline from 6,500rpm (idx 43) to end of ribbon (idx 48)
    int p65_xi = k_tacho_pts[43].xi;
    const tacho_ribbon_pt_t &p_end = k_tacho_pts[48];
    canvas.fillRect(p65_xi - 4, 122, (p_end.xi - p65_xi) + 12, 5, 0xE800);

    // Inner Bezel Curve from 0 up to 6,500rpm (idx 43)
    for (int i = 0; i < 43; i++) {
        canvas.drawLine(k_tacho_pts[i].xi, k_tacho_pts[i].yi, k_tacho_pts[i+1].xi, k_tacho_pts[i+1].yi, 0x6B6D);
        canvas.drawLine(k_tacho_pts[i].xi, k_tacho_pts[i].yi + 1, k_tacho_pts[i+1].xi, k_tacho_pts[i+1].yi + 1, 0x2124);
    }

    // 3. Tachometer Numerals 0..7 (interpolated along the ribbon so 7 sits at the old 9 position)
    canvas.setFont(&fonts::Font4);
    canvas.setTextSize(1);
    canvas.setTextDatum(textdatum_t::middle_center);
    for (int n = 0; n <= 7; n++) {
        float target_t = n * k_rpm_to_ribbon; // 0.0 -> 0.0, ..., 7.0 -> 9.0
        float f_idx = 1.0f + target_t * 5.0f; // 1.0 .. 46.0
        int idx0 = (int)floorf(f_idx);
        int idx1 = idx0 + 1;
        if (idx0 < 0) idx0 = 0;
        if (idx1 > 49) idx1 = 49;
        float frac = f_idx - (float)idx0;

        const tacho_ribbon_pt_t &pa = k_tacho_pts[idx0];
        const tacho_ribbon_pt_t &pb = k_tacho_pts[idx1];
        float xi = pa.xi + (pb.xi - pa.xi) * frac;
        float yi = pa.yi + (pb.yi - pa.yi) * frac;
        float xo = pa.xo + (pb.xo - pa.xo) * frac;
        float yo = pa.yo + (pb.yo - pa.yo) * frac;

        int nx = (int)(xi * 0.78f + xo * 0.22f);
        int ny = (int)(yi * 0.78f + yo * 0.22f) - (n >= 4 ? 2 : 0);
        char n_str[4];
        snprintf(n_str, sizeof(n_str), "%d", n);

        canvas.setTextColor(0x0000);
        for (int dy = -2; dy <= 2; dy++) {
            for (int dx = -2; dx <= 2; dx++) {
                if (dx != 0 || dy != 0) canvas.drawString(n_str, nx + dx, ny + dy);
            }
        }
        canvas.setTextColor(0xFFFF);
        canvas.drawString(n_str, nx, ny);
    }

    // Bottom-Left x1000 RPM Label
    canvas.setFont(&fonts::Font2);
    canvas.setTextSize(1);
    canvas.setTextDatum(textdatum_t::top_left);
    canvas.setTextColor(0xFFFF);
    canvas.drawString("x1000", 46, 356);
    canvas.drawString("RPM",   46, 374);

    // 4. Right Digital Section (SPEED / WATER T. / IN-MF.P. / GEAR / Selected Bottom Telemetry)
    canvas.fillRect(278, 232, 490, 2, 0xAD55);
    canvas.fillRect(278, 334, 490, 2, 0xAD55);

    // === ROW 1: SPEED km/h & WATER T. C ===
    canvas.setFont(&fonts::Font4);
    canvas.setTextDatum(textdatum_t::top_left);
    canvas.setTextColor(0xFFFF);
    canvas.drawString("SPEED", 292, 138);
    canvas.setFont(&fonts::Font2);
    canvas.setTextColor(0xCE79);
    canvas.drawString("km/h", 436, 144);

    char spd_buf[16];
    snprintf(spd_buf, sizeof(spd_buf), "%3.0f", st.speed_kmh);
    canvas.setFont(&fonts::Font6);
    canvas.setTextDatum(textdatum_t::bottom_right);
    canvas.setTextColor(0xFFFF);
    canvas.drawString(spd_buf, 502, 224);

    canvas.setFont(&fonts::Font4);
    canvas.setTextDatum(textdatum_t::top_left);
    canvas.setTextColor(0xFFFF);
    canvas.drawString("WATER T.", 538, 138);
    canvas.setFont(&fonts::Font2);
    canvas.setTextColor(0xCE79);
    canvas.drawString("C", 730, 144);

    uint16_t w_col = (st.coolant_c >= R56_WARN_COOLANT_CRIT_C) ? UI_COLOR_ACCENT_CRIT :
                     ((st.coolant_c >= R56_WARN_COOLANT_WARN_C) ? 0xFFE0 : 0xFFFF);
    char w_buf[16];
    snprintf(w_buf, sizeof(w_buf), "%3.0f", st.coolant_c);
    canvas.setFont(&fonts::Font6);
    canvas.setTextDatum(textdatum_t::bottom_right);
    canvas.setTextColor(w_col);
    canvas.drawString(w_buf, 756, 224);

    // === ROW 2: IN-MF.P. x100kPa & GEAR ===
    canvas.setFont(&fonts::Font4);
    canvas.setTextDatum(textdatum_t::top_left);
    canvas.setTextColor(0xFFFF);
    canvas.drawString("IN-MF.P.", 292, 240);
    canvas.setFont(&fonts::Font2);
    canvas.setTextColor(0xCE79);
    canvas.drawString("x100kPa", 436, 246);

    uint16_t b_col_inmf = (st.boost_bar >= R56_WARN_BOOST_CRIT_BAR) ? UI_COLOR_ACCENT_CRIT :
                          ((st.boost_bar >= R56_WARN_BOOST_WARN_BAR) ? 0xFFE0 : 0xFFFF);
    char boost_buf[16];
    snprintf(boost_buf, sizeof(boost_buf), "%5.2f", st.boost_bar);
    canvas.setFont(&fonts::Font6);
    canvas.setTextDatum(textdatum_t::bottom_right);
    canvas.setTextColor(b_col_inmf);
    canvas.drawString(boost_buf, 502, 326);

    canvas.setFont(&fonts::Font4);
    canvas.setTextDatum(textdatum_t::top_left);
    canvas.setTextColor(0xFFFF);
    canvas.drawString("GEAR", 542, 240);

    char g_str[4] = { st.gear_char ? st.gear_char : 'N', '\0' };
    canvas.setFont(&fonts::Font7);
    canvas.setTextDatum(textdatum_t::bottom_right);
    canvas.setTextColor(is_shift_flash ? UI_COLOR_ACCENT_CRIT : 0xFFFF);
    canvas.drawString(g_str, 754, 326);

    // === ROW 3: Tap-Selectable Custom Telemetry Bar (replaces blank TIME) ===
    uint8_t b_sid = g_street_tacho_slots[0] % SENS_COUNT;
    char b_val_str[24], b_peak_str[24], b_num_str[16];
    const char *b_unit_str = "";
    float b_cv, b_pv, b_mnv, b_mxv, b_wt, b_ct;
    uint16_t b_bc, b_mc;
    get_sensor_display_params(st, b_sid, b_val_str, sizeof(b_val_str), b_peak_str, sizeof(b_peak_str),
                              &b_cv, &b_pv, &b_mnv, &b_mxv, &b_wt, &b_ct, &b_bc, &b_mc);
    format_sensor_num_and_unit(st, b_sid, b_num_str, sizeof(b_num_str), &b_unit_str);
    bool b_crit = (b_cv >= b_ct);
    bool b_warn = (!b_crit && b_cv >= b_wt);
    uint16_t b_col = b_crit ? UI_COLOR_ACCENT_CRIT : (b_warn ? 0xFFE0 : 0xFFFF);

    canvas.fillTriangle(296, 346, 486, 346, 504, 394, 0x4228);
    canvas.fillTriangle(296, 346, 504, 394, 278, 394, 0x4228);
    canvas.setFont(&fonts::Font4);
    canvas.setTextDatum(textdatum_t::middle_center);
    canvas.setTextColor(0xFFFF);
    canvas.drawString(k_sensor_short_names[b_sid], 392, 372);

    canvas.fillRect(514, 344, 254, 2, 0x4228);
    canvas.fillRect(278, 394, 490, 3, 0x6B6D);

    canvas.setFont(&fonts::Font6);
    canvas.setTextDatum(textdatum_t::bottom_right);
    canvas.setTextColor(b_col);
    canvas.drawString(b_num_str, 700, 390);

    canvas.setFont(&fonts::Font2);
    canvas.setTextDatum(textdatum_t::bottom_left);
    canvas.setTextColor(0xCE79);
    canvas.drawString(b_unit_str, 706, 386);

    draw_bottom_dock_only(st);
}

static void draw_street_multi_custom_cell(const r56_meter_state_t &st, int xL, int xR, int yTitle, int yVal, uint8_t sensor_id) {
    uint8_t sid = sensor_id % SENS_COUNT;
    char val_str[24], peak_str[24], num_str[16];
    const char *unit_str = "";
    float cv, pv, mnv, mxv, wt, ct;
    uint16_t bc, mc;
    get_sensor_display_params(st, sid, val_str, sizeof(val_str), peak_str, sizeof(peak_str),
                              &cv, &pv, &mnv, &mxv, &wt, &ct, &bc, &mc);
    format_sensor_num_and_unit(st, sid, num_str, sizeof(num_str), &unit_str);
    bool is_crit = (cv >= ct);
    bool is_warn = (!is_crit && cv >= wt);
    uint16_t v_col = is_crit ? UI_COLOR_ACCENT_CRIT : (is_warn ? 0xFFE0 : 0xFFFF);

    canvas.setFont(&fonts::Font2);
    canvas.setTextDatum(textdatum_t::top_left);
    canvas.setTextColor(0xFFFF);
    canvas.drawString(k_sensor_short_names[sid], xL, yTitle);

    canvas.setTextDatum(textdatum_t::top_right);
    canvas.setTextColor(0xCE79);
    canvas.drawString(unit_str, xR, yTitle);

    canvas.setFont(&fonts::Font6);
    canvas.setTextDatum(textdatum_t::bottom_right);
    canvas.setTextColor(v_col);
    canvas.drawString(num_str, xR, yVal);
}

// ============================================================================
// STREET 2 (Defi DSDF Layout): 3-Column Street Grid Display
// Fixed: WATER T. / IN-MF.P. / OIL T. / GEAR / G-SPEED
// Tap-Selectable Custom Slots: Mid Row 1, Right Row 1, Right Row 2, Mid Row 3, Bottom Bar
// ============================================================================
static void draw_street_multi_view(const r56_meter_state_t &st, uint32_t now_ms) {
    canvas.fillScreen(0x0000);

    bool is_shift_flash = (st.rpm >= R56_SHIFT_RPM_RED_FLASH) && ((now_ms / 65) % 2 == 0);

    // Horizontal separator lines across the 3 columns
    canvas.fillRect(44, 132, 712, 2, 0x9CD3);
    canvas.fillRect(44, 236, 712, 2, 0x9CD3);
    canvas.fillRect(44, 340, 712, 2, 0x9CD3);

    const int c1L = 48,  c1R = 256;
    const int c2L = 292, c2R = 504;
    const int c3L = 540, c3R = 752;

    // --- ROW 1: WATER T. (Fixed) | Slot 0 (Tap-Selectable) | Slot 1 (Tap-Selectable) ---
    canvas.setFont(&fonts::Font2);
    canvas.setTextDatum(textdatum_t::top_left);
    canvas.setTextColor(0xFFFF);
    canvas.drawString("WATER T.", c1L, 42);
    canvas.setTextDatum(textdatum_t::top_right);
    canvas.setTextColor(0xCE79);
    canvas.drawString("C", c1R, 42);

    uint16_t w_col = (st.coolant_c >= R56_WARN_COOLANT_CRIT_C) ? UI_COLOR_ACCENT_CRIT :
                     ((st.coolant_c >= R56_WARN_COOLANT_WARN_C) ? 0xFFE0 : 0xFFFF);
    char w_buf[16];
    snprintf(w_buf, sizeof(w_buf), "%3.0f", st.coolant_c);
    canvas.setFont(&fonts::Font6);
    canvas.setTextDatum(textdatum_t::bottom_right);
    canvas.setTextColor(w_col);
    canvas.drawString(w_buf, c1R, 124);

    draw_street_multi_custom_cell(st, c2L, c2R, 42, 124, g_street_multi_slots[0]);
    draw_street_multi_custom_cell(st, c3L, c3R, 42, 124, g_street_multi_slots[1]);

    // --- ROW 2: IN-MF.P. (Fixed) | GEAR (Fixed) | Slot 2 (Tap-Selectable) ---
    canvas.setFont(&fonts::Font2);
    canvas.setTextDatum(textdatum_t::top_left);
    canvas.setTextColor(0xFFFF);
    canvas.drawString("IN-MF.P.", c1L, 146);
    canvas.setTextDatum(textdatum_t::top_right);
    canvas.setTextColor(0xCE79);
    canvas.drawString("x100kPa", c1R, 146);

    uint16_t b_col_inmf = (st.boost_bar >= R56_WARN_BOOST_CRIT_BAR) ? UI_COLOR_ACCENT_CRIT :
                          ((st.boost_bar >= R56_WARN_BOOST_WARN_BAR) ? 0xFFE0 : 0xFFFF);
    char boost_buf[16];
    snprintf(boost_buf, sizeof(boost_buf), "%5.2f", st.boost_bar);
    canvas.setFont(&fonts::Font6);
    canvas.setTextDatum(textdatum_t::bottom_right);
    canvas.setTextColor(b_col_inmf);
    canvas.drawString(boost_buf, c1R, 228);

    canvas.setFont(&fonts::Font2);
    canvas.setTextDatum(textdatum_t::top_left);
    canvas.setTextColor(0xFFFF);
    canvas.drawString("GEAR", c2L, 146);

    char g_str[4] = { st.gear_char ? st.gear_char : 'N', '\0' };
    canvas.setFont(&fonts::Font7);
    canvas.setTextDatum(textdatum_t::bottom_right);
    canvas.setTextColor(is_shift_flash ? UI_COLOR_ACCENT_CRIT : 0xFFFF);
    canvas.drawString(g_str, c2R, 228);

    draw_street_multi_custom_cell(st, c3L, c3R, 146, 228, g_street_multi_slots[2]);

    // --- ROW 3: OIL T. (Fixed) | Slot 3 (Tap-Selectable) | G-SPEED km/h (Fixed) ---
    canvas.setFont(&fonts::Font2);
    canvas.setTextDatum(textdatum_t::top_left);
    canvas.setTextColor(0xFFFF);
    canvas.drawString("OIL T.", c1L, 250);
    canvas.setTextDatum(textdatum_t::top_right);
    canvas.setTextColor(0xCE79);
    canvas.drawString("C", c1R, 250);

    uint16_t o_col = (st.oil_c >= R56_WARN_OIL_CRIT_C) ? UI_COLOR_ACCENT_CRIT :
                     ((st.oil_c >= R56_WARN_OIL_WARN_C) ? 0xFFE0 : 0xFFFF);
    char o_buf[16];
    snprintf(o_buf, sizeof(o_buf), "%3.0f", st.oil_c);
    canvas.setFont(&fonts::Font6);
    canvas.setTextDatum(textdatum_t::bottom_right);
    canvas.setTextColor(o_col);
    canvas.drawString(o_buf, c1R, 332);

    draw_street_multi_custom_cell(st, c2L, c2R, 250, 332, g_street_multi_slots[3]);

    canvas.setFont(&fonts::Font2);
    canvas.setTextDatum(textdatum_t::top_left);
    canvas.setTextColor(0xFFFF);
    canvas.drawString("G-SPEED", c3L, 250);
    canvas.setTextDatum(textdatum_t::top_right);
    canvas.setTextColor(0xCE79);
    canvas.drawString("km/h", c3R, 250);

    char spd_buf[16];
    snprintf(spd_buf, sizeof(spd_buf), "%3.0f", st.speed_kmh);
    canvas.setFont(&fonts::Font6);
    canvas.setTextDatum(textdatum_t::bottom_right);
    canvas.setTextColor(0xFFFF);
    canvas.drawString(spd_buf, c3R, 332);

    // --- ROW 4: Bottom Custom Slot 4 (replaces blank TIME) ---
    uint8_t b_sid = g_street_multi_slots[4] % SENS_COUNT;
    char b_val_str[24], b_peak_str[24], b_num_str[16];
    const char *b_unit_str = "";
    float b_cv, b_pv, b_mnv, b_mxv, b_wt, b_ct;
    uint16_t b_bc, b_mc;
    get_sensor_display_params(st, b_sid, b_val_str, sizeof(b_val_str), b_peak_str, sizeof(b_peak_str),
                              &b_cv, &b_pv, &b_mnv, &b_mxv, &b_wt, &b_ct, &b_bc, &b_mc);
    format_sensor_num_and_unit(st, b_sid, b_num_str, sizeof(b_num_str), &b_unit_str);
    bool b_crit = (b_cv >= b_ct);
    bool b_warn = (!b_crit && b_cv >= b_wt);
    uint16_t b_col = b_crit ? UI_COLOR_ACCENT_CRIT : (b_warn ? 0xFFE0 : 0xFFFF);

    canvas.fillTriangle(308, 354, 484, 354, 500, 396, 0x39E7);
    canvas.fillTriangle(308, 354, 500, 396, 292, 396, 0x39E7);
    canvas.setFont(&fonts::Font4);
    canvas.setTextDatum(textdatum_t::middle_center);
    canvas.setTextColor(0xFFFF);
    canvas.drawString(k_sensor_short_names[b_sid], 396, 376);

    canvas.fillRect(510, 352, 244, 2, 0x4228);
    canvas.fillRect(292, 396, 462, 2, 0x6B6D);

    canvas.setFont(&fonts::Font6);
    canvas.setTextDatum(textdatum_t::bottom_right);
    canvas.setTextColor(b_col);
    canvas.drawString(b_num_str, 698, 393);

    canvas.setFont(&fonts::Font2);
    canvas.setTextDatum(textdatum_t::bottom_left);
    canvas.setTextColor(0xCE79);
    canvas.drawString(b_unit_str, 704, 389);

    draw_bottom_dock_only(st);
}

// MODE 3: SPORT 2x3 MATRIX VIEW (Full-Height without Top Header Bar)
static void draw_sport_matrix_view(const r56_meter_state_t &st, uint32_t now_ms) {
    (void)now_ms;
    canvas.fillScreen(UI_COLOR_BG_DARK);
    draw_bottom_dock_only(st);

    const int col1_x = 22, col2_x = 410;
    const int row1_y = 10, row2_y = 144, row3_y = 278;
    const int cell_w = 368, cell_h = 124;

    draw_custom_sensor_cell(col1_x, row1_y, cell_w, cell_h, st, g_sport_slots[0]);
    draw_custom_sensor_cell(col2_x, row1_y, cell_w, cell_h, st, g_sport_slots[1]);
    draw_custom_sensor_cell(col1_x, row2_y, cell_w, cell_h, st, g_sport_slots[2]);
    draw_custom_sensor_cell(col2_x, row2_y, cell_w, cell_h, st, g_sport_slots[3]);
    draw_custom_sensor_cell(col1_x, row3_y, cell_w, cell_h, st, g_sport_slots[4]);
    draw_custom_sensor_cell(col2_x, row3_y, cell_w, cell_h, st, g_sport_slots[5]);
}

// ============================================================================
// MODE 2: ENLARGED 3-POD GAUGE VIEW WITH 7-SEGMENT LED READOUT & OUTER ARC
// Radius enlarged to r=120 for arm's length visibility from driver's seat
// ============================================================================
struct ScaleTickInfo {
    float val;
    char label[8];
};

static uint8_t get_sensor_scale_ticks(uint8_t sensor_id, ScaleTickInfo ticks[5]) {
    switch (sensor_id) {
        case SENS_BOOST:
            ticks[0] = { -0.8f, "-0.8" };
            ticks[1] = {  0.0f,  "0"   };
            ticks[2] = {  0.8f,  "0.8" };
            ticks[3] = {  1.6f,  "1.6" };
            return 4;
        case SENS_WATER:
            ticks[0] = {  40.0f, "40"  };
            ticks[1] = {  70.0f, "70"  };
            ticks[2] = { 100.0f, "100" };
            ticks[3] = { 130.0f, "130" };
            return 4;
        case SENS_OIL:
            ticks[0] = {  40.0f, "40"  };
            ticks[1] = {  75.0f, "75"  };
            ticks[2] = { 110.0f, "110" };
            ticks[3] = { 140.0f, "140" };
            return 4;
        case SENS_RPM:
            ticks[0] = {    0.0f, "0" };
            ticks[1] = { 2000.0f, "2" };
            ticks[2] = { 4000.0f, "4" };
            ticks[3] = { 6000.0f, "6" };
            ticks[4] = { 7000.0f, "7" };
            return 5;
        case SENS_SPEED:
            ticks[0] = {   0.0f, "0"   };
            ticks[1] = {  60.0f, "60"  };
            ticks[2] = { 120.0f, "120" };
            ticks[3] = { 180.0f, "180" };
            ticks[4] = { 240.0f, "240" };
            return 5;
        case SENS_ACCEL:
        case SENS_BRAKE:
            ticks[0] = {   0.0f, "0"   };
            ticks[1] = {  25.0f, "25"  };
            ticks[2] = {  50.0f, "50"  };
            ticks[3] = {  75.0f, "75"  };
            ticks[4] = { 100.0f, "100" };
            return 5;
        case SENS_BATT:
            ticks[0] = { 11.0f, "11"   };
            ticks[1] = { 12.5f, "12.5" };
            ticks[2] = { 14.0f, "14"   };
            ticks[3] = { 15.5f, "15.5" };
            return 4;
        default:
            return 0;
    }
}

static void draw_circular_analog_gauge(int cx, int cy, int r, const r56_meter_state_t &st, uint8_t sensor_id) {
    char val_str[24], peak_str[24], num_str[16];
    const char *unit_str = "";
    float cur_val, peak_val, min_val, max_val, warn_t, crit_t;
    uint16_t base_col, mid_col;
    get_sensor_display_params(st, sensor_id, val_str, sizeof(val_str), peak_str, sizeof(peak_str),
                              &cur_val, &peak_val, &min_val, &max_val, &warn_t, &crit_t, &base_col, &mid_col);
    format_sensor_num_and_unit(st, sensor_id, num_str, sizeof(num_str), &unit_str);

    bool is_crit = (cur_val >= crit_t);
    bool is_warn = (!is_crit && cur_val >= warn_t);
    uint16_t active_col = is_crit ? UI_COLOR_ACCENT_CRIT : (is_warn ? UI_COLOR_ACCENT_WARN : base_col);

    // 1. Deep Pod Bezel & Obsidian Matte Dial Face
    canvas.fillCircle(cx, cy, r + 5, UI_COLOR_CARD_BG);
    canvas.drawCircle(cx, cy, r + 5, is_crit ? UI_COLOR_ACCENT_CRIT : (is_warn ? UI_COLOR_ACCENT_WARN : UI_COLOR_CARD_BORDER));
    canvas.drawCircle(cx, cy, r + 1, UI_COLOR_BAR_TRACK);
    canvas.fillCircle(cx, cy, r, UI_COLOR_DIAL_FACE);

    const float start_rad = 135.0f * (PI / 180.0f);
    const float span_rad  = 270.0f * (PI / 180.0f);

    // 2. Continuous Micro-Step Needle Damping (Defi-style analog fluid sweep)
    static float s_gauge_smooth[SENS_COUNT] = { 0 };
    static bool  s_gauge_init[SENS_COUNT] = { false };
    uint8_t sid = sensor_id % SENS_COUNT;
    if (!s_gauge_init[sid]) {
        s_gauge_smooth[sid] = cur_val;
        s_gauge_init[sid] = true;
    }

    // High-response EMA filter: Fast tracking for RPM/Boost/Pedals, gentle damping for Temp
    float smooth_k = (sensor_id == SENS_RPM || sensor_id == SENS_BOOST || sensor_id == SENS_ACCEL || sensor_id == SENS_BRAKE) ? 0.38f : 0.20f;
    s_gauge_smooth[sid] += (cur_val - s_gauge_smooth[sid]) * smooth_k;
    float needle_val = s_gauge_smooth[sid];

    // Outer Segmented LED Bar Ring (36 segments)
    const int num_arc_segs = 36;
    float needle_norm = (needle_val - min_val) / (max_val - min_val);
    if (needle_norm < 0.0f) needle_norm = 0.0f;
    if (needle_norm > 1.0f) needle_norm = 1.0f;
    int active_segs = (int)roundf(needle_norm * num_arc_segs);

    for (int s = 0; s < num_arc_segs; s++) {
        float s_frac = (s + 0.5f) / num_arc_segs;
        float s_val  = min_val + s_frac * (max_val - min_val);
        float a_mid  = start_rad + s_frac * span_rad;
        bool z_crit  = (s_val >= crit_t);
        bool z_warn  = (!z_crit && s_val >= warn_t);
        bool is_lit  = (s < active_segs);

        uint16_t scol = is_lit ? (z_crit ? UI_COLOR_ACCENT_CRIT : (z_warn ? UI_COLOR_ACCENT_WARN : base_col))
                               : (z_crit ? 0x4000 : UI_COLOR_BAR_TRACK);
        int ax0 = cx + (int)(cosf(a_mid) * (r - 11));
        int ay0 = cy + (int)(sinf(a_mid) * (r - 11));
        int ax1 = cx + (int)(cosf(a_mid) * (r - 3));
        int ay1 = cy + (int)(sinf(a_mid) * (r - 3));
        canvas.drawLine(ax0, ay0, ax1, ay1, scol);
        canvas.drawLine(ax0 + 1, ay0, ax1 + 1, ay1, scol);
    }

    // 3. 270-degree Scale Ticks (30 ticks)
    const int total_ticks = 30;
    for (int i = 0; i <= total_ticks; i++) {
        float frac = (float)i / total_ticks;
        float ang  = start_rad + frac * span_rad;
        bool major = (i % 5 == 0);
        float tval = min_val + frac * (max_val - min_val);
        uint16_t tcol = (tval >= crit_t) ? UI_COLOR_ACCENT_CRIT : ((tval >= warn_t) ? UI_COLOR_ACCENT_WARN : (major ? UI_COLOR_TEXT_PRIMARY : UI_COLOR_TEXT_DIM));

        int r_out = r - 14;
        int r_in  = major ? (r - 26) : (r - 20);
        int x0 = cx + (int)(cosf(ang) * r_in),  y0 = cy + (int)(sinf(ang) * r_in);
        int x1 = cx + (int)(cosf(ang) * r_out), y1 = cy + (int)(sinf(ang) * r_out);
        canvas.drawLine(x0, y0, x1, y1, tcol);
        if (major) {
            canvas.drawLine(x0 + 1, y0, x1 + 1, y1, tcol);
        }
    }

    // 4. Scale Tick Numbers in Font2 (16px clean proportional font)
    ScaleTickInfo s_ticks[5];
    uint8_t tick_count = get_sensor_scale_ticks(sensor_id, s_ticks);
    canvas.setFont(&fonts::Font2);
    canvas.setTextSize(1);
    canvas.setTextDatum(textdatum_t::middle_center);
    for (uint8_t t = 0; t < tick_count; t++) {
        float tnorm = (s_ticks[t].val - min_val) / (max_val - min_val);
        if (tnorm < 0.0f) tnorm = 0.0f;
        if (tnorm > 1.0f) tnorm = 1.0f;
        float tang = start_rad + tnorm * span_rad;
        int tx = cx + (int)(cosf(tang) * (r - 35));
        int ty = cy + (int)(sinf(tang) * (r - 35));
        canvas.setTextColor(s_ticks[t].val >= crit_t ? UI_COLOR_ACCENT_CRIT : (s_ticks[t].val >= warn_t ? UI_COLOR_ACCENT_WARN : UI_COLOR_TEXT_MUTED));
        canvas.drawString(s_ticks[t].label, tx, ty);
    }

    // 5. Peak Hold Outer Rim Marker Dot
    float p_norm = (peak_val - min_val) / (max_val - min_val);
    if (p_norm < 0.0f) p_norm = 0.0f;
    if (p_norm > 1.0f) p_norm = 1.0f;
    float p_ang = start_rad + p_norm * span_rad;
    canvas.fillCircle(cx + (int)(cosf(p_ang) * (r - 16)), cy + (int)(sinf(p_ang) * (r - 16)), 3, UI_COLOR_ACCENT_WARN);

    // 6. Perimeter Sweeping Pointer Needle (bold motorsport indicator)
    float n_ang = start_rad + needle_norm * span_rad;
    float perp  = n_ang + (PI * 0.5f);
    int tip_x  = cx + (int)(cosf(n_ang) * (r - 13));
    int tip_y  = cy + (int)(sinf(n_ang) * (r - 13));
    int base_x = cx + (int)(cosf(n_ang) * (r - 34));
    int base_y = cy + (int)(sinf(n_ang) * (r - 34));
    int w_dx   = (int)(cosf(perp) * 4.0f);
    int w_dy   = (int)(sinf(perp) * 4.0f);
    canvas.fillTriangle(tip_x, tip_y, base_x + w_dx, base_y + w_dy, base_x - w_dx, base_y - w_dy, UI_COLOR_ACCENT_CRIT);

    // 7. Center Display Disc + Colored Sensor Title + 7-Segment LED Readout
    const int inner_r = r - 46; // = 74
    canvas.fillCircle(cx, cy, inner_r, UI_COLOR_DIAL_FACE);
    canvas.drawCircle(cx, cy, inner_r, UI_COLOR_BAR_TRACK);

    // Sensor Title in Font2 (16px) with dedicated Semantic Color identity
    canvas.setFont(&fonts::Font2);
    canvas.setTextSize(1);
    canvas.setTextDatum(textdatum_t::middle_center);
    canvas.setTextColor(active_col);
    canvas.drawString(k_sensor_short_names[sensor_id % SENS_COUNT], cx, cy - 35);
    canvas.fillRoundRect(cx - 24, cy - 23, 48, 2, 1, active_col);

    // Large 7-Segment Digital Readout
    int d_len = strlen(num_str);
    int dw = (d_len >= 4) ? 18 : 22;
    int dh = (d_len >= 4) ? 38 : 42;
    draw_7seg_readout(cx, cy + 3, num_str, unit_str, dw, dh, active_col, base_col);

    // Bottom Peak Hold Mini Readout in Font2 (16px)
    canvas.setFont(&fonts::Font2);
    canvas.setTextSize(1);
    canvas.setTextDatum(textdatum_t::middle_center);
    canvas.setTextColor(UI_COLOR_TEXT_MUTED);
    canvas.drawString(peak_str, cx, cy + 42);
}

static void draw_analog_gauges_view(const r56_meter_state_t &st, uint32_t now_ms) {
    (void)now_ms;
    canvas.fillScreen(UI_COLOR_BG_DARK);
    draw_bottom_dock_only(st);

    // Enlarged 3-Pod Analog Cluster (r=126, cy=140, utilizing full top space)
    const int r = 126, cy = 140;
    draw_circular_analog_gauge(138, cy, r, st, g_analog_slots[0]);
    draw_circular_analog_gauge(400, cy, r, st, g_analog_slots[1]);
    draw_circular_analog_gauge(662, cy, r, st, g_analog_slots[2]);

    // Bottom Telemetry Strip (y=282, h=124) with 4 distinct metric cards
    // Card 0: ACCEL POS (Emerald Green)
    // Card 1: BRAKE POS (Coral Red)
    // Card 2: WATER TEMP (Sky Blue)
    // Card 3: OIL TEMP (Warm Amber)
    const int card_w = 180, card_h = 124;
    const int xs[4] = { 22, 214, 406, 598 };

    struct BottomCardInfo {
        const char *name;
        char val[16];
        const char *unit;
        char sub[16];
        float norm;
        uint16_t col;
    } cards[4];

    snprintf(cards[0].val, sizeof(cards[0].val), "%.0f", st.throttle_pct);
    cards[0].name = "ACCEL POS"; cards[0].unit = "%";
    snprintf(cards[0].sub, sizeof(cards[0].sub), "PK:%.0f%%", st.peak_throttle_pct);
    cards[0].norm = st.throttle_pct / 100.0f;
    cards[0].col  = UI_COLOR_ACCEL_GREEN;

    snprintf(cards[1].val, sizeof(cards[1].val), "%.0f", st.brake_pct);
    cards[1].name = "BRAKE POS"; cards[1].unit = "%";
    snprintf(cards[1].sub, sizeof(cards[1].sub), "PK:%.0f%%", st.peak_brake_pct);
    cards[1].norm = st.brake_pct / 100.0f;
    cards[1].col  = UI_COLOR_BRAKE_RED;

    snprintf(cards[2].val, sizeof(cards[2].val), "%.0f", st.coolant_c);
    cards[2].name = "WATER TEMP"; cards[2].unit = "C";
    snprintf(cards[2].sub, sizeof(cards[2].sub), "PK:%.0fC", st.peak_coolant_c);
    cards[2].norm = (st.coolant_c - 40.0f) / 90.0f;
    cards[2].col  = (st.coolant_c >= 115.0f) ? UI_COLOR_ACCENT_CRIT : ((st.coolant_c >= 110.0f) ? UI_COLOR_ACCENT_WARN : UI_COLOR_WATER_BLUE);

    snprintf(cards[3].val, sizeof(cards[3].val), "%.0f", st.oil_c);
    cards[3].name = "OIL TEMP"; cards[3].unit = "C";
    snprintf(cards[3].sub, sizeof(cards[3].sub), "PK:%.0fC", st.peak_oil_c);
    cards[3].norm = (st.oil_c - 40.0f) / 100.0f;
    cards[3].col  = (st.oil_c >= 130.0f) ? UI_COLOR_ACCENT_CRIT : ((st.oil_c >= 120.0f) ? UI_COLOR_ACCENT_WARN : UI_COLOR_OIL_AMBER);

    for (int i = 0; i < 4; i++) {
        int bx = xs[i], by = 282;
        canvas.fillRoundRect(bx, by, card_w, card_h, 8, UI_COLOR_CARD_BG);
        canvas.drawRoundRect(bx, by, card_w, card_h, 8, UI_COLOR_CARD_BORDER);
        canvas.fillRoundRect(bx + 5, by + 10, 4, card_h - 20, 2, cards[i].col);

        // Header Title in Font2 (16px)
        canvas.setFont(&fonts::Font2);
        canvas.setTextSize(1);
        canvas.setTextDatum(textdatum_t::top_left);
        canvas.setTextColor(cards[i].col);
        canvas.drawString(cards[i].name, bx + 16, by + 12);

        // Sub/Peak in Font2 (16px)
        canvas.setTextColor(UI_COLOR_TEXT_MUTED);
        canvas.drawString(cards[i].sub, bx + 16, by + 32);

        // Hero Number in Font4 (26px smooth digits!)
        canvas.setFont(&fonts::Font4);
        canvas.setTextSize(1);
        canvas.setTextColor(cards[i].col);
        canvas.drawString(cards[i].val, bx + 16, by + 58);

        // Unit in Font2 (16px) next to number
        int nw = canvas.textWidth(cards[i].val);
        canvas.setFont(&fonts::Font2);
        canvas.drawString(cards[i].unit, bx + 22 + nw, by + 66);

        // Mini bar indicator
        float n = cards[i].norm;
        if (n < 0.0f) n = 0.0f;
        if (n > 1.0f) n = 1.0f;
        int bar_w = card_w - 32;
        canvas.fillRoundRect(bx + 16, by + 102, bar_w, 8, 3, UI_COLOR_BAR_TRACK);
        int fill_w = (int)roundf(n * bar_w);
        if (fill_w > 0) {
            canvas.fillRoundRect(bx + 16, by + 102, fill_w, 8, 3, cards[i].col);
        }
    }
}

static void draw_wheel_widget(int wx, int wy, const char *label, float w_kmh, float ref_kmh) {
    float slip = w_kmh - ref_kmh;
    uint16_t tire_fill = UI_COLOR_CARD_BG;
    uint16_t tire_border = UI_COLOR_CARD_BORDER;
    if (slip > 3.0f) {
        tire_fill = UI_COLOR_ACCENT_WARN;
        tire_border = UI_COLOR_ACCENT_WARN;
    } else if (slip < -2.5f) {
        tire_fill = UI_COLOR_ACCENT_CRIT;
        tire_border = UI_COLOR_ACCENT_CRIT;
    }

    canvas.fillRoundRect(wx, wy, 48, 86, 6, tire_fill);
    canvas.drawRoundRect(wx, wy, 48, 86, 6, tire_border);

    char w_buf[16];
    snprintf(w_buf, sizeof(w_buf), "%s:%.0f", label, w_kmh);
    canvas.setFont(&fonts::Font2);
    canvas.setTextSize(1);
    canvas.setTextDatum(textdatum_t::bottom_center);
    canvas.setTextColor(UI_COLOR_TEXT_MUTED);
    canvas.drawString(w_buf, wx + 24, wy - 4);
}

static void draw_chassis_wheels_view(const r56_meter_state_t &st, uint32_t now_ms) {
    (void)now_ms;
    canvas.fillScreen(UI_COLOR_BG_DARK);
    draw_bottom_dock_only(st);

    // Left Panel: Chassis Outline & Wheels (Full-Height y=10..406, h=396)
    canvas.fillRoundRect(22, 10, 368, 396, 8, UI_COLOR_CARD_BG);
    canvas.drawRoundRect(22, 10, 368, 396, 8, UI_COLOR_CARD_BORDER);

    canvas.setFont(&fonts::Font2);
    canvas.setTextSize(1);
    canvas.setTextDatum(textdatum_t::top_left);
    canvas.setTextColor(UI_COLOR_TEXT_MUTED);
    canvas.drawString("CHASSIS & 4-WHEEL SPEED", 40, 22);

    int cx = 206, cy = 196;
    canvas.drawRoundRect(cx - 54, cy - 114, 108, 228, 22, UI_COLOR_CARD_BORDER);
    canvas.drawFastHLine(cx - 86, cy - 68, 172, UI_COLOR_CARD_BORDER);
    canvas.drawFastHLine(cx - 86, cy + 68, 172, UI_COLOR_CARD_BORDER);

    draw_wheel_widget(cx - 118, cy - 108, "FL", st.wheel_fl_kmh, st.speed_kmh);
    draw_wheel_widget(cx + 70,  cy - 108, "FR", st.wheel_fr_kmh, st.speed_kmh);
    draw_wheel_widget(cx - 118, cy + 28,  "RL", st.wheel_rl_kmh, st.speed_kmh);
    draw_wheel_widget(cx + 70,  cy + 28,  "RR", st.wheel_rr_kmh, st.speed_kmh);

    char str_buf[48];
    snprintf(str_buf, sizeof(str_buf), "STEER: %+4.0f deg    SPD: %3.0f km/h", st.steering_deg, st.speed_kmh);
    canvas.setFont(&fonts::Font2);
    canvas.setTextSize(1);
    canvas.setTextDatum(textdatum_t::top_left);
    canvas.setTextColor(UI_COLOR_TEXT_PRIMARY);
    canvas.drawString(str_buf, 40, 368);

    // Right Panel: G-Force Circle (Full-Height y=10..406, h=396, enlarged gr=115)
    canvas.fillRoundRect(410, 10, 368, 396, 8, UI_COLOR_CARD_BG);
    canvas.drawRoundRect(410, 10, 368, 396, 8, UI_COLOR_CARD_BORDER);

    canvas.setFont(&fonts::Font2);
    canvas.setTextSize(1);
    canvas.setTextDatum(textdatum_t::top_left);
    canvas.setTextColor(UI_COLOR_TEXT_MUTED);
    canvas.drawString("G-FORCE MONITOR", 430, 22);

    int gx = 594, gy = 178, gr = 115;
    canvas.drawCircle(gx, gy, gr, UI_COLOR_BAR_TRACK);
    canvas.drawCircle(gx, gy, gr / 2, UI_COLOR_BAR_TRACK);
    canvas.drawFastHLine(gx - gr, gy, gr * 2, UI_COLOR_BAR_TRACK);
    canvas.drawFastVLine(gx, gy - gr, gr * 2, UI_COLOR_BAR_TRACK);

    canvas.setFont(&fonts::Font0);
    canvas.setTextColor(UI_COLOR_TEXT_DIM);
    canvas.drawString("1.5G",  gx + 4, gy - gr + 4);
    canvas.drawString("0.75G", gx + 4, gy - (gr / 2) + 4);

    // Clamp G-vector inside the circle radius so the dot never escapes the G-Force ring
    float norm_gx = st.lat_g / 1.5f;
    float norm_gy = st.lon_g / 1.5f;
    float mag = sqrtf(norm_gx * norm_gx + norm_gy * norm_gy);
    if (mag > 1.0f) {
        norm_gx /= mag;
        norm_gy /= mag;
    }

    int dot_x = gx + (int)roundf(norm_gx * (float)(gr - 6));
    int dot_y = gy - (int)roundf(norm_gy * (float)(gr - 6));
    if (dot_x != gx || dot_y != gy) {
        canvas.drawLine(gx, gy, dot_x, dot_y, UI_COLOR_ACCENT_WARN);
    }
    canvas.fillCircle(dot_x, dot_y, 9, UI_COLOR_ACCENT_CRIT);
    canvas.drawCircle(dot_x, dot_y, 11, UI_COLOR_TEXT_PRIMARY);

    char g_buf[48];
    snprintf(g_buf, sizeof(g_buf), "LAT: %+4.2fG    LON: %+4.2fG", st.lat_g, st.lon_g);
    canvas.setFont(&fonts::Font2);
    canvas.setTextSize(1);
    canvas.setTextDatum(textdatum_t::top_left);
    canvas.setTextColor(UI_COLOR_TEXT_PRIMARY);
    canvas.drawString(g_buf, 430, 336);

    char pk_buf[32];
    snprintf(pk_buf, sizeof(pk_buf), "PEAK G: %.2fG / %.2fG", st.peak_lat_g, st.peak_lon_g);
    canvas.setTextColor(UI_COLOR_TEXT_MUTED);
    canvas.drawString(pk_buf, 430, 368);
}

// Internal SRAM (DRAM) Pod Caches for STREET View:
// Decodes DejaVu56 (SPI Flash PROGMEM) strictly inside 0-wait-state Internal SRAM only when values change,
// completely eliminating SPI-Flash-to-PSRAM MSPI bus turnarounds and GDMA FIFO starvation during active scan!
static LGFX_Sprite s_gear_pod_spr(&canvas);
static LGFX_Sprite s_speed_pod_spr(&canvas);
static bool        s_street_pods_inited = false;
static int         s_cached_gbox_w      = 0;
static int         s_cached_gbox_h      = 0;
static char        s_cached_gear_char   = 0;
static bool        s_cached_shift_flash = false;
static int         s_cached_speed_int   = -999;

static void draw_street_daily_view(const r56_meter_state_t &st, uint32_t now_ms) {
    (void)now_ms;
    canvas.fillScreen(UI_COLOR_BG_DARK);
    draw_bottom_dock_only(st);

    // Left Hero Card (x=22, y=10, w=368, h=396)
    canvas.fillRoundRect(22, 10, 368, 396, 8, UI_COLOR_CARD_BG);
    canvas.drawRoundRect(22, 10, 368, 396, 8, UI_COLOR_CARD_BORDER);

    canvas.setFont(&fonts::Font2);
    canvas.setTextSize(1);
    canvas.setTextDatum(textdatum_t::top_left);
    canvas.setTextColor(UI_COLOR_TEXT_MUTED);
    canvas.drawString("GEAR & SPEED", 40, 22);

    const int gbox_x = 38,  gbox_y = 44, gbox_w = 104, gbox_h = 196;
    const int sbox_x = 150, sbox_y = 44, sbox_w = 224, sbox_h = 196;

    if (!s_street_pods_inited || s_cached_gbox_w != gbox_w || s_cached_gbox_h != gbox_h) {
        if (s_street_pods_inited) {
            s_gear_pod_spr.deleteSprite();
            s_speed_pod_spr.deleteSprite();
        }
        s_gear_pod_spr.setPsram(false);
        s_gear_pod_spr.setColorDepth(16);
        s_gear_pod_spr.createSprite(gbox_w, gbox_h);

        s_speed_pod_spr.setPsram(false);
        s_speed_pod_spr.setColorDepth(16);
        s_speed_pod_spr.createSprite(sbox_w, sbox_h);
        s_cached_gbox_w      = gbox_w;
        s_cached_gbox_h      = gbox_h;
        s_street_pods_inited = true;
        s_cached_gear_char   = 0;
        s_cached_shift_flash = false;
        s_cached_speed_int   = -999;
    }

    // 1. Enclosed Gear Pod Box (Rendered in Internal SRAM only when gear or shift-flash state changes)
    char cur_gear = st.gear_char ? st.gear_char : 'N';
    bool is_shift_flash = (st.rpm >= R56_SHIFT_RPM_RED_FLASH);

    if (cur_gear != s_cached_gear_char || is_shift_flash != s_cached_shift_flash) {
        s_cached_gear_char   = cur_gear;
        s_cached_shift_flash = is_shift_flash;

        uint16_t g_border_col = is_shift_flash ? UI_COLOR_ACCENT_CRIT :
                               ((cur_gear == 'R') ? UI_COLOR_ACCENT_WARN : UI_COLOR_CARD_BORDER);
        uint16_t g_bg_col     = is_shift_flash ? 0x3000 : UI_COLOR_BAR_TRACK;

        s_gear_pod_spr.fillScreen(UI_COLOR_CARD_BG);
        s_gear_pod_spr.fillRoundRect(0, 0, gbox_w, gbox_h, 8, g_bg_col);
        s_gear_pod_spr.drawRoundRect(0, 0, gbox_w, gbox_h, 8, g_border_col);
        if (is_shift_flash) {
            s_gear_pod_spr.drawRoundRect(1, 1, gbox_w - 2, gbox_h - 2, 7, UI_COLOR_ACCENT_CRIT);
        }

        s_gear_pod_spr.setFont(&fonts::Font2);
        s_gear_pod_spr.setTextSize(1);
        s_gear_pod_spr.setTextDatum(textdatum_t::top_center);
        s_gear_pod_spr.setTextColor(is_shift_flash ? UI_COLOR_ACCENT_CRIT : UI_COLOR_TEXT_MUTED);
        s_gear_pod_spr.drawString("GEAR", gbox_w / 2, 10);
        s_gear_pod_spr.drawFastHLine(10, 30, gbox_w - 20, is_shift_flash ? UI_COLOR_ACCENT_CRIT : UI_COLOR_CARD_BORDER);

        char gear_str[4] = { cur_gear, '\0' };
        uint16_t g_text_col = is_shift_flash ? UI_COLOR_ACCENT_CRIT :
                              ((cur_gear == 'R') ? UI_COLOR_ACCENT_WARN :
                               ((cur_gear == 'N') ? UI_COLOR_TEXT_MUTED : UI_COLOR_TEXT_PRIMARY));
        s_gear_pod_spr.setFont(&fonts::DejaVu56);
        s_gear_pod_spr.setTextSize(1);
        s_gear_pod_spr.setTextDatum(textdatum_t::middle_center);
        s_gear_pod_spr.setTextColor(g_text_col);
        s_gear_pod_spr.drawString(gear_str, gbox_w / 2, 34 + (gbox_h - 34) / 2);
    }
    s_gear_pod_spr.pushSprite(gbox_x, gbox_y);

    // 2. Enclosed Speed Pod Box (Rendered in Internal SRAM only when integer km/h changes)
    int cur_speed_int = (int)roundf(st.speed_kmh);
    if (cur_speed_int != s_cached_speed_int) {
        s_cached_speed_int = cur_speed_int;

        s_speed_pod_spr.fillScreen(UI_COLOR_CARD_BG);
        s_speed_pod_spr.fillRoundRect(0, 0, sbox_w, sbox_h, 8, UI_COLOR_BAR_TRACK);
        s_speed_pod_spr.drawRoundRect(0, 0, sbox_w, sbox_h, 8, UI_COLOR_CARD_BORDER);

        s_speed_pod_spr.setFont(&fonts::Font2);
        s_speed_pod_spr.setTextSize(1);
        s_speed_pod_spr.setTextDatum(textdatum_t::top_left);
        s_speed_pod_spr.setTextColor(UI_COLOR_TEXT_MUTED);
        s_speed_pod_spr.drawString("SPEED", 16, 10);

        s_speed_pod_spr.setTextDatum(textdatum_t::top_right);
        s_speed_pod_spr.drawString("km/h", sbox_w - 16, 10);
        s_speed_pod_spr.drawFastHLine(10, 30, sbox_w - 20, UI_COLOR_CARD_BORDER);

        char spd_str[16];
        snprintf(spd_str, sizeof(spd_str), "%d", cur_speed_int);
        s_speed_pod_spr.setFont(&fonts::DejaVu56);
        s_speed_pod_spr.setTextSize(1);
        s_speed_pod_spr.setTextDatum(textdatum_t::middle_center);
        s_speed_pod_spr.setTextColor(UI_COLOR_TEXT_PRIMARY);
        s_speed_pod_spr.drawString(spd_str, sbox_w / 2, 34 + (sbox_h - 34) / 2);
    }
    s_speed_pod_spr.pushSprite(sbox_x, sbox_y);

    // 1 Secondary Vital Below (Digital Number + Horizontal Gauge Bar, No Graph Loop)
    uint8_t sid = g_street_slots[3] % SENS_COUNT;
    char val_str[24], peak_str[24], num_str[16];
    const char *unit_str = "";
    float cur_val, peak_val, min_val, max_val, warn_t, crit_t;
    uint16_t base_col, mid_col;
    get_sensor_display_params(st, sid, val_str, sizeof(val_str), peak_str, sizeof(peak_str),
                              &cur_val, &peak_val, &min_val, &max_val, &warn_t, &crit_t, &base_col, &mid_col);
    format_sensor_num_and_unit(st, sid, num_str, sizeof(num_str), &unit_str);

    bool is_crit = (cur_val >= crit_t);
    bool is_warn = (!is_crit && cur_val >= warn_t);
    uint16_t active_col = is_crit ? UI_COLOR_ACCENT_CRIT : (is_warn ? UI_COLOR_ACCENT_WARN : base_col);
    uint16_t border_col = is_crit ? UI_COLOR_ACCENT_CRIT : (is_warn ? UI_COLOR_ACCENT_WARN : UI_COLOR_CARD_BORDER);

    const int bbar_x = 38, bbar_y = 250, bbar_w = 336, bbar_h = 144;
    canvas.fillRoundRect(bbar_x, bbar_y, bbar_w, bbar_h, 8, UI_COLOR_CARD_BG);
    canvas.drawRoundRect(bbar_x, bbar_y, bbar_w, bbar_h, 8, border_col);
    canvas.fillRoundRect(bbar_x + 6, bbar_y + 10, 4, bbar_h - 20, 2, active_col);

    // Header: Sensor Name & Peak Readout
    canvas.setFont(&fonts::Font2);
    canvas.setTextSize(1);
    canvas.setTextDatum(textdatum_t::top_left);
    canvas.setTextColor(active_col);
    canvas.drawString(k_sensor_short_names[sid], bbar_x + 18, bbar_y + 12);

    canvas.setTextDatum(textdatum_t::top_right);
    canvas.setTextColor(is_crit ? UI_COLOR_ACCENT_CRIT : (is_warn ? UI_COLOR_ACCENT_WARN : UI_COLOR_TEXT_MUTED));
    canvas.drawString(peak_str, bbar_x + bbar_w - 16, bbar_y + 12);

    // Hero Digital Number Readout (Font6) + Unit (Font2)
    uint16_t num_col = is_crit ? UI_COLOR_ACCENT_CRIT : (is_warn ? UI_COLOR_ACCENT_WARN : UI_COLOR_TEXT_PRIMARY);
    canvas.setFont(&fonts::Font6);
    canvas.setTextSize(1);
    canvas.setTextDatum(textdatum_t::top_left);
    canvas.setTextColor(num_col);
    canvas.drawString(num_str, bbar_x + 18, bbar_y + 42);

    int nw = canvas.textWidth(num_str);
    canvas.setFont(&fonts::Font2);
    canvas.setTextColor(active_col);
    canvas.drawString(unit_str, bbar_x + 24 + nw, bbar_y + 58);

    // Bottom Continuous Precision Gauge Bar + Peak Marker (Direct single-pass bar, zero graph lines)
    const int g_bar_x = bbar_x + 18, g_bar_y = bbar_y + bbar_h - 26, g_bar_w = bbar_w - 36, g_bar_h = 12;
    canvas.fillRoundRect(g_bar_x, g_bar_y, g_bar_w, g_bar_h, 4, UI_COLOR_BAR_TRACK);

    float norm = (cur_val - min_val) / (max_val - min_val);
    if (norm < 0.0f) norm = 0.0f;
    if (norm > 1.0f) norm = 1.0f;
    int fill_w = (int)roundf(norm * g_bar_w);
    if (fill_w > 0) {
        uint16_t fill_col = active_col;
        if (sid == SENS_BOOST && cur_val < 0.0f) fill_col = UI_COLOR_ACCENT_BLUE;
        canvas.fillRoundRect(g_bar_x, g_bar_y, fill_w, g_bar_h, 4, fill_col);
    }

    // Peak Tick Marker
    float peak_norm = (peak_val - min_val) / (max_val - min_val);
    if (peak_norm < 0.0f) peak_norm = 0.0f;
    if (peak_norm > 1.0f) peak_norm = 1.0f;
    int peak_x = g_bar_x + (int)roundf(peak_norm * g_bar_w);
    if (peak_x >= g_bar_x && peak_x < g_bar_x + g_bar_w) {
        canvas.drawFastVLine(peak_x, g_bar_y - 2, g_bar_h + 4, UI_COLOR_ACCENT_WARN);
    }

    // Right 3 Priority Cards (enlarged to h=124)
    draw_custom_sensor_cell(410, 10,  368, 124, st, g_street_slots[0]);
    draw_custom_sensor_cell(410, 144, 368, 124, st, g_street_slots[1]);
    draw_custom_sensor_cell(410, 278, 368, 124, st, g_street_slots[2]);
}

static void draw_can_monitor(const r56_meter_state_t &st, uint32_t now_ms) {
    canvas.fillScreen(UI_COLOR_BG_DARK);
    draw_top_header_and_bottom_bar(st, now_ms);

    canvas.fillRoundRect(22, 48, 756, 348, 8, UI_COLOR_CARD_BG);
    canvas.drawRoundRect(22, 48, 756, 348, 8, UI_COLOR_CARD_BORDER);

    canvas.setFont(&fonts::Font2);
    canvas.setTextSize(1);
    canvas.setTextDatum(textdatum_t::top_left);
    canvas.setTextColor(UI_COLOR_TEXT_MUTED);
    canvas.drawString("CAN ID   DLC  DATA (HEX)                 COUNT     AGE(ms)", 40, 62);

    char link_str[64];
    const char *mode_tag = st.sim_mode ? "DEMO" : (st.playback_mode ? "PLAY" : ((g_espnow_rx_pkt_count > 0) ? "ESPNOW" : "PT-CAN"));
    snprintf(link_str, sizeof(link_str), "[%s] ESPNOW:%lu", mode_tag, (unsigned long)g_espnow_rx_pkt_count);
    canvas.setTextDatum(textdatum_t::top_right);
    canvas.setTextColor(st.sim_mode ? UI_COLOR_ACCENT_WARN : UI_COLOR_ACCEL_GREEN);
    canvas.drawString(link_str, 760, 62);
    canvas.setTextDatum(textdatum_t::top_left);

    for (uint8_t i = 0; i < st.can_log_count && i < 11; i++) {
        const r56_can_log_entry_t &e = st.can_log[i];
        int y = 92 + i * 26;
        char log_str[80];
        char d_str[32] = "";
        for (uint8_t b = 0; b < e.dlc; b++) {
            char b_buf[6];
            snprintf(b_buf, sizeof(b_buf), "%02X ", e.data[b]);
            strncat(d_str, b_buf, sizeof(d_str) - strlen(d_str) - 1);
        }
        snprintf(log_str, sizeof(log_str), "0x%03lX     %u   %-24s %7lu   %5lums",
                 (unsigned long)e.can_id, e.dlc, d_str,
                 (unsigned long)e.rx_count, (unsigned long)(now_ms - e.last_seen_ms));
        canvas.setTextColor(UI_COLOR_TEXT_PRIMARY);
        canvas.drawString(log_str, 40, y);
    }
}

// ============================================================================
// MODE 8: MINI R56 N14B16A PRE-CEL SENSOR HEALTH & PLAUSIBILITY MONITOR
// Dedicated 6-Sensor Early-Warning Diagnostic Grid (800x480 Waveshare 4.3B)
// ============================================================================
static void draw_n14_diag_view(const r56_meter_state_t &st, uint32_t now_ms) {
    canvas.fillScreen(UI_COLOR_BG_DARK);
    draw_bottom_dock_only(st);

    // 1. Top Sensor Plausibility & Bus Heartbeat Header Strip (x=22, y=8, w=756, h=28)
    uint16_t hs_col = (st.n14_health_score >= 85) ? UI_COLOR_ACCEL_GREEN : ((st.n14_health_score >= 60) ? UI_COLOR_ACCENT_WARN : UI_COLOR_ACCENT_CRIT);
    canvas.fillRoundRect(22, 8, 756, 28, 6, UI_COLOR_CARD_BG);
    canvas.drawRoundRect(22, 8, 756, 28, 6, hs_col);

    canvas.setFont(&fonts::Font2);
    canvas.setTextSize(1);
    canvas.setTextDatum(textdatum_t::middle_left);
    canvas.setTextColor(UI_COLOR_BOOST_CYAN);
    canvas.drawString("R56 N14 PRE-CEL SENSOR HEALTH & PLAUSIBILITY", 34, 22);

    bool dme_ok = st.sim_mode || (now_ms - st.last_dme_ms < 500);
    bool dsc_ok = st.sim_mode || (now_ms - st.last_dsc_ms < 500);
    bool obd_ok = st.sim_mode || (now_ms - st.last_obd_ms < 1500);

    char hb_buf[64];
    snprintf(hb_buf, sizeof(hb_buf), "DME:%s DSC:%s OBD:%s | HEALTH:%u%%",
             dme_ok ? "OK" : "NG", dsc_ok ? "OK" : "NG", obd_ok ? "OK" : "WAIT",
             (unsigned)st.n14_health_score);
    canvas.setTextDatum(textdatum_t::middle_right);
    canvas.setTextColor(hs_col);
    canvas.drawString(hb_buf, 766, 22);

    // 2x3 Grid of 6 Sensor Health Cards
    const int cxs[2] = { 22, 406 };
    const int cw = 372;
    const int cys[3] = { 40, 140, 240 };
    const int ch = 94;

    // --- CARD 1 (Col 0, Row 0): HPFP High-Pressure Fuel Pump & Rail Pressure Sensor (PID 0x23) ---
    {
        int cx = cxs[0], cy = cys[0];
        uint16_t col = (st.hpfp_health_pct < 68.0f) ? UI_COLOR_ACCENT_CRIT : ((st.hpfp_health_pct < 82.0f) ? UI_COLOR_ACCENT_WARN : UI_COLOR_ACCEL_GREEN);
        const char *st_lbl = (st.hpfp_health_pct < 68.0f) ? "[DROP CRIT]" : ((st.hpfp_health_pct < 82.0f) ? "[WEAKENING]" : "[SENSOR OK]");
        canvas.fillRoundRect(cx, cy, cw, ch, 6, UI_COLOR_CARD_BG);
        canvas.drawRoundRect(cx, cy, cw, ch, 6, col);

        canvas.setFont(&fonts::Font2);
        canvas.setTextDatum(textdatum_t::top_left);
        canvas.setTextColor(col);
        canvas.drawString("1. HPFP RAIL PRESS (0x23)", cx + 10, cy + 6);
        canvas.setTextDatum(textdatum_t::top_right);
        canvas.drawString(st_lbl, cx + cw - 10, cy + 6);

        char val_b[48];
        snprintf(val_b, sizeof(val_b), "ACT:%4.1f / TGT:%4.1f MPa (%3.0f%%)", st.rail_press_mpa, st.target_rail_mpa, st.hpfp_health_pct);
        canvas.setTextDatum(textdatum_t::top_left);
        canvas.setTextColor(UI_COLOR_TEXT_PRIMARY);
        canvas.drawString(val_b, cx + 10, cy + 28);

        int bx = cx + 10, by = cy + 50, bw = cw - 20;
        canvas.fillRoundRect(bx, by, bw, 8, 3, UI_COLOR_BAR_TRACK);
        int fill_w = (int)roundf(fminf(1.0f, fmaxf(0.0f, st.rail_press_mpa / 14.0f)) * bw);
        if (fill_w > 0) canvas.fillRoundRect(bx, by, fill_w, 8, 3, col);
        int tgt_x = bx + (int)roundf(fminf(1.0f, fmaxf(0.0f, st.target_rail_mpa / 14.0f)) * bw);
        canvas.drawFastVLine(tgt_x, by - 2, 12, 0xFFFF);

        canvas.setTextColor(UI_COLOR_TEXT_MUTED);
        canvas.drawString("Pre-CEL: Cold <4.2MPa or Load <68%", cx + 10, cy + 66);
    }

    // --- CARD 2 (Col 1, Row 0): Fuel Trim (STFT+LTFT) & O2 / Intake Air-Leak Plausibility ---
    {
        int cx = cxs[1], cy = cys[0];
        float abs_trim = fabsf(st.fuel_trim_sum_pct);
        uint16_t col = (abs_trim >= 14.0f) ? UI_COLOR_ACCENT_CRIT : ((abs_trim >= 8.5f) ? UI_COLOR_ACCENT_WARN : UI_COLOR_ACCEL_GREEN);
        const char *st_lbl = (abs_trim >= 14.0f) ? "[AIR LEAK!]" : ((abs_trim >= 8.5f) ? "[DRIFTING]" : "[STOICH OK]");
        canvas.fillRoundRect(cx, cy, cw, ch, 6, UI_COLOR_CARD_BG);
        canvas.drawRoundRect(cx, cy, cw, ch, 6, col);

        canvas.setFont(&fonts::Font2);
        canvas.setTextDatum(textdatum_t::top_left);
        canvas.setTextColor(col);
        canvas.drawString("2. FUEL TRIM / O2 SEAL (06/07)", cx + 10, cy + 6);
        canvas.setTextDatum(textdatum_t::top_right);
        canvas.drawString(st_lbl, cx + cw - 10, cy + 6);

        char val_b[48];
        snprintf(val_b, sizeof(val_b), "SUM:%+5.1f%% (ST:%+4.1f LT:%+4.1f)", st.fuel_trim_sum_pct, st.stft_pct, st.ltft_pct);
        canvas.setTextDatum(textdatum_t::top_left);
        canvas.setTextColor(UI_COLOR_TEXT_PRIMARY);
        canvas.drawString(val_b, cx + 10, cy + 28);

        int bx = cx + 10, by = cy + 50, bw = cw - 20;
        int mid_x = bx + bw / 2;
        canvas.fillRoundRect(bx, by, bw, 8, 3, UI_COLOR_BAR_TRACK);
        float norm = st.fuel_trim_sum_pct / 25.0f;
        if (norm < -1.0f) norm = -1.0f;
        if (norm > 1.0f)  norm = 1.0f;
        int fill_w = (int)roundf(fabsf(norm) * (bw / 2));
        if (fill_w > 0) {
            canvas.fillRoundRect((norm >= 0.0f) ? mid_x : (mid_x - fill_w), by, fill_w, 8, 3, col);
        }
        canvas.drawFastVLine(mid_x, by - 2, 12, 0xFFFF);

        canvas.setTextColor(UI_COLOR_TEXT_MUTED);
        canvas.drawString("Pre-CEL: >+10% Boot/PCV Leak (CEL +25%)", cx + 10, cy + 66);
    }

    // --- CARD 3 (Col 0, Row 1): Turbo Boost / Diverter Valve (DV) & MAP/BARO Plausibility ---
    {
        int cx = cxs[0], cy = cys[1];
        uint16_t col = (st.boost_dev_bar >= 0.42f) ? UI_COLOR_ACCENT_CRIT : ((st.boost_dev_bar >= 0.25f) ? UI_COLOR_ACCENT_WARN : UI_COLOR_ACCEL_GREEN);
        const char *st_lbl = (st.boost_dev_bar >= 0.42f) ? "[DV LEAK!]" : ((st.boost_dev_bar >= 0.25f) ? "[LOW BST]" : "[SEAL OK]");
        canvas.fillRoundRect(cx, cy, cw, ch, 6, UI_COLOR_CARD_BG);
        canvas.drawRoundRect(cx, cy, cw, ch, 6, col);

        canvas.setFont(&fonts::Font2);
        canvas.setTextDatum(textdatum_t::top_left);
        canvas.setTextColor(col);
        canvas.drawString("3. TURBO DV / MAP SEAL (0x0B)", cx + 10, cy + 6);
        canvas.setTextDatum(textdatum_t::top_right);
        canvas.drawString(st_lbl, cx + cw - 10, cy + 6);

        char val_b[48];
        snprintf(val_b, sizeof(val_b), "ACT:%+5.2fb EXP:%+5.2fb MAP:%.0fkPa", st.boost_bar, st.target_boost_bar, st.map_kpa);
        canvas.setTextDatum(textdatum_t::top_left);
        canvas.setTextColor(UI_COLOR_TEXT_PRIMARY);
        canvas.drawString(val_b, cx + 10, cy + 28);

        int bx = cx + 10, by = cy + 50, bw = cw - 20;
        canvas.fillRoundRect(bx, by, bw, 8, 3, UI_COLOR_BAR_TRACK);
        int act_w = (int)roundf(fminf(1.0f, fmaxf(0.0f, (st.boost_bar + 0.8f) / 2.2f)) * bw);
        if (act_w > 0) canvas.fillRoundRect(bx, by, act_w, 8, 3, col);
        int exp_x = bx + (int)roundf(fminf(1.0f, fmaxf(0.0f, (st.target_boost_bar + 0.8f) / 2.2f)) * bw);
        canvas.drawFastVLine(exp_x, by - 2, 12, 0xFFFF);

        canvas.setTextColor(UI_COLOR_TEXT_MUTED);
        canvas.drawString("Pre-CEL: Torn DV Diaphragm / Hose Leak", cx + 10, cy + 66);
    }

    // --- CARD 4 (Col 1, Row 1): Electronic Map Thermostat (90°C/105°C) & Water/Oil Temp Correlation ---
    {
        int cx = cxs[1], cy = cys[1];
        const char *th_names[5] = { "[WARMUP]", "[SPORT 90C]", "[ECO 105C]", "[STUCK OPEN]", "[OVERHEAT!]" };
        uint8_t th_idx = (st.thermostat_state <= 4) ? st.thermostat_state : 0;
        float wo_diff = fabsf(st.coolant_c - st.oil_c);
        uint16_t col = (th_idx >= 3) ? UI_COLOR_ACCENT_CRIT : ((wo_diff > 28.0f && st.oil_c > 75.0f) ? UI_COLOR_ACCENT_WARN : UI_COLOR_ACCEL_GREEN);
        canvas.fillRoundRect(cx, cy, cw, ch, 6, UI_COLOR_CARD_BG);
        canvas.drawRoundRect(cx, cy, cw, ch, 6, col);

        canvas.setFont(&fonts::Font2);
        canvas.setTextDatum(textdatum_t::top_left);
        canvas.setTextColor(col);
        canvas.drawString("4. MAP THERMO & W/O TEMP (1D0)", cx + 10, cy + 6);
        canvas.setTextDatum(textdatum_t::top_right);
        canvas.drawString(th_names[th_idx], cx + cw - 10, cy + 6);

        char val_b[48];
        snprintf(val_b, sizeof(val_b), "WATER:%3.0fC  OIL:%3.0fC  dT:%2.0fC", st.coolant_c, st.oil_c, wo_diff);
        canvas.setTextDatum(textdatum_t::top_left);
        canvas.setTextColor(UI_COLOR_TEXT_PRIMARY);
        canvas.drawString(val_b, cx + 10, cy + 28);

        int bx = cx + 10, by = cy + 50, bw = cw - 20;
        canvas.fillRoundRect(bx, by, bw, 8, 3, UI_COLOR_BAR_TRACK);
        int w_fill = (int)roundf(fminf(1.0f, fmaxf(0.0f, (st.coolant_c - 40.0f) / 90.0f)) * bw);
        if (w_fill > 0) canvas.fillRoundRect(bx, by, w_fill, 8, 3, col);

        canvas.setTextColor(UI_COLOR_TEXT_MUTED);
        canvas.drawString("Pre-CEL: Stuck-Open <74C or Drift dT>28C", cx + 10, cy + 66);
    }

    // --- CARD 5 (Col 0, Row 2): Ignition Knock Retard (Coil/Plug/Carbon) & Intercooler IAT ---
    {
        int cx = cxs[0], cy = cys[2];
        uint16_t col = (st.knock_retard_deg >= 3.0f || st.iat_c >= 64.0f) ? UI_COLOR_ACCENT_CRIT
                     : ((st.knock_retard_deg >= 1.5f || st.iat_c >= 52.0f) ? UI_COLOR_ACCENT_WARN : UI_COLOR_ACCEL_GREEN);
        const char *st_lbl = (st.knock_retard_deg >= 3.0f) ? "[KNOCK PULL!]" : ((st.knock_retard_deg >= 1.5f) ? "[MILD RETARD]" : "[TIMING OK]");
        canvas.fillRoundRect(cx, cy, cw, ch, 6, UI_COLOR_CARD_BG);
        canvas.drawRoundRect(cx, cy, cw, ch, 6, col);

        canvas.setFont(&fonts::Font2);
        canvas.setTextDatum(textdatum_t::top_left);
        canvas.setTextColor(col);
        canvas.drawString("5. KNOCK / COIL & IAT (0E/0F)", cx + 10, cy + 6);
        canvas.setTextDatum(textdatum_t::top_right);
        canvas.drawString(st_lbl, cx + cw - 10, cy + 6);

        char val_b[48];
        snprintf(val_b, sizeof(val_b), "IGN:%+5.1f  PULL:-%3.1fd  IAT:%2.0fC", st.ign_timing_deg, st.knock_retard_deg, st.iat_c);
        canvas.setTextDatum(textdatum_t::top_left);
        canvas.setTextColor(UI_COLOR_TEXT_PRIMARY);
        canvas.drawString(val_b, cx + 10, cy + 28);

        int bx = cx + 10, by = cy + 50, bw = cw - 20;
        canvas.fillRoundRect(bx, by, bw, 8, 3, UI_COLOR_BAR_TRACK);
        int k_fill = (int)roundf(fminf(1.0f, fmaxf(0.0f, st.knock_retard_deg / 6.0f)) * bw);
        if (k_fill > 0) canvas.fillRoundRect(bx, by, k_fill, 8, 3, col);

        canvas.setTextColor(UI_COLOR_TEXT_MUTED);
        canvas.drawString("Pre-CEL: Plug/Coil wear or Carbon Knock", cx + 10, cy + 66);
    }

    // --- CARD 6 (Col 1, Row 2): Alternator IBS Voltage & 4-Wheel ABS Speed Sensor Spread ---
    {
        int cx = cxs[1], cy = cys[2];
        bool v_bad = (st.rpm > 650.0f && (st.battery_v < 13.1f || st.battery_v > 15.1f));
        bool w_bad = (st.wheel_spread_kmh >= 2.2f && fabsf(st.steering_deg) < 12.0f);
        uint16_t col = (v_bad || w_bad) ? UI_COLOR_ACCENT_WARN : UI_COLOR_ACCEL_GREEN;
        const char *st_lbl = v_bad ? "[ALT/IBS WARN]" : (w_bad ? "[ABS/TIRE DIFF]" : "[SENSORS OK]");
        canvas.fillRoundRect(cx, cy, cw, ch, 6, UI_COLOR_CARD_BG);
        canvas.drawRoundRect(cx, cy, cw, ch, 6, col);

        canvas.setFont(&fonts::Font2);
        canvas.setTextDatum(textdatum_t::top_left);
        canvas.setTextColor(col);
        canvas.drawString("6. ALT IBS & 4W ABS (3B4/0CE)", cx + 10, cy + 6);
        canvas.setTextDatum(textdatum_t::top_right);
        canvas.drawString(st_lbl, cx + cw - 10, cy + 6);

        char val_b[48];
        snprintf(val_b, sizeof(val_b), "BATT:%5.2fV  4W-d:%3.1fkm/h  S:%+.0f", st.battery_v, st.wheel_spread_kmh, st.steering_deg);
        canvas.setTextDatum(textdatum_t::top_left);
        canvas.setTextColor(UI_COLOR_TEXT_PRIMARY);
        canvas.drawString(val_b, cx + 10, cy + 28);

        int bx = cx + 10, by = cy + 50, bw = cw - 20;
        canvas.fillRoundRect(bx, by, bw, 8, 3, UI_COLOR_BAR_TRACK);
        int v_fill = (int)roundf(fminf(1.0f, fmaxf(0.0f, (st.battery_v - 11.0f) / 4.5f)) * bw);
        if (v_fill > 0) canvas.fillRoundRect(bx, by, v_fill, 8, 3, col);

        canvas.setTextColor(UI_COLOR_TEXT_MUTED);
        canvas.drawString("Pre-CEL: Brush <13.1V / Puncture d>1.8", cx + 10, cy + 66);
    }

    // --- Bottom Strip: Pre-CEL Freeze-Frame Snapshot Memory (x=22, y=340, w=756, h=70) ---
    int fx = 22, fy = 340, fw = 756, fh = 70;
    uint16_t ff_col = st.ff_captured ? UI_COLOR_ACCENT_WARN : UI_COLOR_CARD_BORDER;
    canvas.fillRoundRect(fx, fy, fw, fh, 6, UI_COLOR_CARD_BG);
    canvas.drawRoundRect(fx, fy, fw, fh, 6, ff_col);

    canvas.setFont(&fonts::Font2);
    canvas.setTextDatum(textdatum_t::top_left);
    if (!st.ff_captured) {
        canvas.setTextColor(UI_COLOR_ACCEL_GREEN);
        canvas.drawString("PRE-CEL FREEZE-FRAME MEMORY: ARMED (ALL N14 SENSORS PLAUSIBLE)", fx + 12, fy + 10);
        canvas.setTextColor(UI_COLOR_TEXT_MUTED);
        canvas.drawString("Auto-locks RPM, Boost, HPFP MPa, Trim%, Ign & Temps when any sensor drifts.", fx + 12, fy + 36);
    } else {
        const char *alert_names[9] = {
            "NONE", "HPFP DROP", "KNOCK RETARD", "THERMO STUCK",
            "OVERHEAT", "IC HEAT-SOAK", "FUEL TRIM LEAK", "BOOST/DV LEAK", "ALT/ABS DRIFT"
        };
        uint8_t a_idx = (st.ff_alert_code <= 8) ? st.ff_alert_code : 0;
        char trig_buf[80];
        snprintf(trig_buf, sizeof(trig_buf), "CAPTURED [%s] @ %.1fs (Tap [PEAK RST | N14] to clear)",
                 alert_names[a_idx], st.ff_timestamp_ms * 0.001f);
        canvas.setTextColor(UI_COLOR_ACCENT_CRIT);
        canvas.drawString(trig_buf, fx + 12, fy + 10);

        char ff_line[96];
        snprintf(ff_line, sizeof(ff_line), "RPM:%.0f BST:%+.2fb HPFP:%.1fMPa TRIM:%+.1f%% IGN:%+.1f W/O:%.0f/%.0fC",
                 st.ff_rpm, st.ff_boost_bar, st.ff_rail_mpa, st.ff_trim_pct, st.ff_ign_deg, st.ff_coolant_c, st.ff_oil_c);
        canvas.setTextColor(UI_COLOR_TEXT_PRIMARY);
        canvas.drawString(ff_line, fx + 12, fy + 36);
    }
}

static void draw_sensor_picker_modal(const r56_meter_state_t &st) {
    canvas.fillRoundRect(22, 26, 756, 428, 10, UI_COLOR_BG_DARK);
    canvas.drawRoundRect(22, 26, 756, 428, 10, UI_COLOR_CARD_BORDER);

    char title[48];
    snprintf(title, sizeof(title), "SELECT SENSOR FOR SLOT #%u", (unsigned)(g_picker_slot_idx + 1));
    canvas.setFont(&fonts::Font2);
    canvas.setTextSize(1);
    canvas.setTextDatum(textdatum_t::middle_left);
    canvas.setTextColor(UI_COLOR_TEXT_PRIMARY);
    canvas.drawString(title, 48, 52);

    canvas.fillRoundRect(652, 36, 96, 32, 6, UI_COLOR_CARD_BG);
    canvas.drawRoundRect(652, 36, 96, 32, 6, UI_COLOR_CARD_BORDER);
    canvas.setTextDatum(textdatum_t::middle_center);
    canvas.setTextColor(UI_COLOR_TEXT_MUTED);
    canvas.drawString("CLOSE", 700, 52);

    const int gx = 48, gy = 82, bw = 166, bh = 76, gap_x = 12, gap_y = 12;
    uint8_t *active_arr = g_sport_slots;
    if (g_screen_mode == SCREEN_ANALOG_GAUGES) active_arr = g_analog_slots;
    else if (g_screen_mode == SCREEN_STREET_DAILY) active_arr = g_street_slots;
    else if (g_screen_mode == SCREEN_STREET_TACHO) active_arr = g_street_tacho_slots;
    else if (g_screen_mode == SCREEN_STREET_MULTI) active_arr = g_street_multi_slots;

    for (int i = 0; i < SENS_COUNT; i++) {
        int col = i % 4, row = i / 4;
        int bx = gx + col * (bw + gap_x);
        int by = gy + row * (bh + gap_y);
        bool sel = (active_arr[g_picker_slot_idx] == i);

        canvas.fillRoundRect(bx, by, bw, bh, 6, UI_COLOR_CARD_BG);
        canvas.drawRoundRect(bx, by, bw, bh, 6, sel ? UI_COLOR_ACCENT_NORMAL : UI_COLOR_CARD_BORDER);

        canvas.setTextDatum(textdatum_t::middle_center);
        canvas.setTextColor(sel ? UI_COLOR_TEXT_PRIMARY : UI_COLOR_TEXT_MUTED);
        canvas.drawString(k_sensor_short_names[i], bx + bw / 2, by + bh / 2);
    }
}

// ============================================================================
// UVC REVERSE CAMERA HUD (800x480 for Waveshare ESP32-S3-Touch-LCD-4.3B)
// Compatible with GS-U100-CA01 120 deg Wide Low-Lux CMOS MJPEG Camera
// ============================================================================
static void draw_reverse_camera_hud(const r56_meter_state_t &st, uint32_t now_ms) {
    (void)now_ms;
    const r56_uvc_res_spec_t *spec = r56_uvc_cam_get_spec(&g_cam_state);

    // Simulated Low-Lux 120-deg Rear Camera View Background + Asphalt Ground
    canvas.fillScreen(0x0861);
    canvas.fillRect(0, 0, 800, 130, 0x10C3); // Horizon / Night sky band
    canvas.drawFastHLine(0, 130, 800, UI_COLOR_CARD_BORDER);

    // Top Telemetry & Camera Control Bar (Tap to toggle Resolution / Mirror / Guide)
    canvas.fillRoundRect(10, 8, 780, 36, 6, UI_COLOR_CARD_BG);
    canvas.drawRoundRect(10, 8, 780, 36, 6, UI_COLOR_ACCENT_WARN);

    canvas.setFont(&fonts::Font2);
    canvas.setTextDatum(textdatum_t::middle_left);
    canvas.setTextColor(UI_COLOR_ACCENT_WARN);
    canvas.drawString("◀ [R] UVC CAM (GS-U100)", 20, 26);

    // Pill 1: Resolution Selector (Tap area x=240..420)
    canvas.fillRoundRect(240, 12, 175, 28, 5, UI_COLOR_CARD_BG);
    canvas.drawRoundRect(240, 12, 175, 28, 5, UI_COLOR_BOOST_CYAN);
    canvas.setTextDatum(textdatum_t::middle_center);
    canvas.setTextColor(UI_COLOR_BOOST_CYAN);
    char res_buf[32];
    snprintf(res_buf, sizeof(res_buf), "RES: %s", spec->label);
    canvas.drawString(res_buf, 327, 26);

    // Pill 2: Mirror Flip Toggle (Tap area x=425..535)
    canvas.fillRoundRect(425, 12, 105, 28, 5, UI_COLOR_CARD_BG);
    canvas.drawRoundRect(425, 12, 105, 28, 5, g_cam_state.mirror_flip ? UI_COLOR_ACCEL_GREEN : UI_COLOR_CARD_BORDER);
    canvas.setTextColor(g_cam_state.mirror_flip ? UI_COLOR_ACCEL_GREEN : UI_COLOR_TEXT_MUTED);
    canvas.drawString(g_cam_state.mirror_flip ? "MIRROR: ON" : "MIRROR: OFF", 477, 26);

    // Pill 3: Active Guidelines Toggle (Tap area x=540..645)
    canvas.fillRoundRect(540, 12, 100, 28, 5, UI_COLOR_CARD_BG);
    canvas.drawRoundRect(540, 12, 100, 28, 5, g_cam_state.show_guidelines ? UI_COLOR_ACCEL_GREEN : UI_COLOR_CARD_BORDER);
    canvas.setTextColor(g_cam_state.show_guidelines ? UI_COLOR_ACCEL_GREEN : UI_COLOR_TEXT_MUTED);
    canvas.drawString(g_cam_state.show_guidelines ? "GUIDE: ON" : "GUIDE: OFF", 590, 26);

    // Right: Steer Angle & Speed
    char r_info[48];
    snprintf(r_info, sizeof(r_info), "S:%+4.0f deg %3.0fkm/h", st.steering_deg, st.speed_kmh);
    canvas.setTextDatum(textdatum_t::middle_right);
    canvas.setTextColor(UI_COLOR_TEXT_PRIMARY);
    canvas.drawString(r_info, 780, 26);

    // Camera Hardware Status Bottom Banner (S3 SW TJpgDec / USB-FS)
    char hw_buf[96];
    snprintf(hw_buf, sizeof(hw_buf), "S3 TJpgDec: %lums | %ux%u @ %ufps MJPEG | USB-FS %s",
             (unsigned long)g_cam_state.decode_time_ms,
             (unsigned)spec->width, (unsigned)spec->height, (unsigned)spec->fps,
             g_cam_state.mirror_flip ? "MIRROR" : "NORMAL");
    canvas.setFont(&fonts::Font2);
    canvas.setTextDatum(textdatum_t::bottom_left);
    canvas.setTextColor(UI_COLOR_TEXT_MUTED);
    canvas.drawString(hw_buf, 20, 412);

    // Active Steering-Linked Trajectory Guidelines (800x480 screen)
    if (g_cam_state.show_guidelines) {
        float steer_norm = st.steering_deg / 450.0f;
        if (steer_norm < -1.0f) steer_norm = -1.0f;
        if (steer_norm >  1.0f) steer_norm =  1.0f;
        if (!g_cam_state.mirror_flip) steer_norm = -steer_norm;

        const int base_y = 405;
        const int top_y  = 168;
        const int steps  = 20;

        for (int i = 0; i < steps; i++) {
            float t0 = (float)i / steps;
            float t1 = (float)(i + 1) / steps;
            int y0 = base_y - (int)roundf(t0 * (base_y - top_y));
            int y1 = base_y - (int)roundf(t1 * (base_y - top_y));

            float half_w0 = 260.0f * (1.0f - t0 * 0.58f);
            float half_w1 = 260.0f * (1.0f - t1 * 0.58f);

            // Static straight reference lines
            canvas.drawLine(400 - (int)half_w0, y0, 400 - (int)half_w1, y1, UI_COLOR_TEXT_DIM);
            canvas.drawLine(400 + (int)half_w0, y0, 400 + (int)half_w1, y1, UI_COLOR_TEXT_DIM);

            // Dynamic steering-bent trajectory lines
            float curve0 = steer_norm * 190.0f * (t0 * t0);
            float curve1 = steer_norm * 190.0f * (t1 * t1);
            uint16_t gcol = (t0 < 0.28f) ? UI_COLOR_ACCENT_CRIT : ((t0 < 0.62f) ? UI_COLOR_ACCENT_WARN : UI_COLOR_ACCEL_GREEN);

            int lx0 = 400 - (int)half_w0 + (int)curve0;
            int lx1 = 400 - (int)half_w1 + (int)curve1;
            int rx0 = 400 + (int)half_w0 + (int)curve0;
            int rx1 = 400 + (int)half_w1 + (int)curve1;

            for (int w = -1; w <= 1; w++) {
                canvas.drawLine(lx0 + w, y0, lx1 + w, y1, gcol);
                canvas.drawLine(rx0 + w, y0, rx1 + w, y1, gcol);
            }

            // Distance Cross-Rungs at 0.5m (t=0.25), 1.0m (t=0.55), 2.0m (t=0.88)
            if (i == 5 || i == 11 || i == 17) {
                canvas.drawLine(lx0, y0, rx0, y0, gcol);
                canvas.drawLine(lx0, y0 + 1, rx0, y0 + 1, gcol);
                canvas.setTextDatum(textdatum_t::bottom_center);
                canvas.setTextColor(gcol);
                canvas.drawString((i == 5) ? "0.5m STOP" : ((i == 11) ? "1.0m" : "2.0m"), (lx0 + rx0) / 2, y0 - 3);
            }
        }
    }

    draw_bottom_dock_only(st);
}

void setup() {
    Serial.begin(115200);
    ws43b_init_ch422g();

    lcd.init();
    lcd.setRotation(0);
    canvas.setPsram(true);
    canvas.setColorDepth(16);
    canvas.createSprite(800, 480);

    g_state_mutex = xSemaphoreCreateMutex();
    r56_state_init(&g_meter_state, true);
    r56_uvc_cam_init_state(&g_cam_state, false);

    xTaskCreatePinnedToCore(can_task, "can_task", 4096, NULL, 5, NULL, 0);

    if (sd_logger.begin()) {
        if (xSemaphoreTake(g_state_mutex, pdMS_TO_TICKS(50)) == pdTRUE) {
            g_meter_state.sd_ready = true;
            xSemaphoreGive(g_state_mutex);
        }
    }

    init_espnow_receiver();
}

void loop() {
    static uint32_t last_touch_ms = 0;
    static uint32_t last_sd_log_ms = 0;
    static uint32_t last_uno_tx_ms = 0;
    uint32_t now_ms = millis();

    uint16_t tx, ty;
    if (lcd.getTouch(&tx, &ty) && (now_ms - last_touch_ms > 250)) {
        last_touch_ms = now_ms;

        if (g_meter_state.reverse_engaged) {
            // GS-U100 UVC Camera Controls when Reverse Gear is Active (800x480)
            if (ty >= 8 && ty <= 44) {
                if (tx >= 240 && tx <= 420) {
                    // Tap Resolution Pill: Cycle VGA -> 360P -> 320x240 -> 720P -> 1080P -> 800x600
                    r56_uvc_cam_cycle_res(&g_cam_state);
                } else if (tx >= 425 && tx <= 535) {
                    // Tap Mirror Flip Pill: Toggle Horizontal Inversion
                    g_cam_state.mirror_flip = !g_cam_state.mirror_flip;
                } else if (tx >= 540 && tx <= 645) {
                    // Tap Guidelines Pill: Toggle Trajectory Overlay
                    g_cam_state.show_guidelines = !g_cam_state.show_guidelines;
                }
            } else if (ty >= 415 && tx < 270) {
                // Quick reverse dismiss / gear change tap in bench / simulation mode
                if (xSemaphoreTake(g_state_mutex, pdMS_TO_TICKS(10)) == pdTRUE) {
                    g_meter_state.reverse_engaged = false;
                    xSemaphoreGive(g_state_mutex);
                }
            }
        } else if (g_picker_active) {
            if (tx >= 652 && tx <= 748 && ty >= 36 && ty <= 68) {
                g_picker_active = false;
            } else {
                const int gx = 48, gy = 82, bw = 166, bh = 76, gap_x = 12, gap_y = 12;
                for (int i = 0; i < SENS_COUNT; i++) {
                    int col = i % 4, row = i / 4;
                    int bx = gx + col * (bw + gap_x);
                    int by = gy + row * (bh + gap_y);
                    if (tx >= bx && tx <= bx + bw && ty >= by && ty <= by + bh) {
                        if (g_screen_mode == SCREEN_SPORT_MATRIX) g_sport_slots[g_picker_slot_idx] = i;
                        else if (g_screen_mode == SCREEN_ANALOG_GAUGES) g_analog_slots[g_picker_slot_idx] = i;
                        else if (g_screen_mode == SCREEN_STREET_TACHO) g_street_tacho_slots[g_picker_slot_idx] = i;
                        else if (g_screen_mode == SCREEN_STREET_MULTI) g_street_multi_slots[g_picker_slot_idx] = i;
                        else g_street_slots[g_picker_slot_idx] = i;
                        g_picker_active = false;
                        break;
                    }
                }
            }
        } else if (ty >= 415) {
            if (tx < 270) {
                g_screen_mode = (ScreenMode)(((int)g_screen_mode + 1) % SCREEN_MODE_COUNT);
            } else if (tx >= 270 && tx < 530) {
                if (xSemaphoreTake(g_state_mutex, pdMS_TO_TICKS(10)) == pdTRUE) {
                    r56_state_reset_peaks(&g_meter_state);
                    xSemaphoreGive(g_state_mutex);
                }
            } else if (tx >= 530) {
                if (xSemaphoreTake(g_state_mutex, pdMS_TO_TICKS(100)) == pdTRUE) {
                    if (sd_logger.is_recording) {
                        sd_logger.stopSession();
                        g_meter_state.sd_recording = false;
                    } else {
                        if (sd_logger.startNewSession()) {
                            g_meter_state.sd_ready = true;
                            g_meter_state.sd_recording = true;
                        }
                    }
                    xSemaphoreGive(g_state_mutex);
                }
            }
        } else if (g_screen_mode == SCREEN_SPORT_MATRIX && ty >= 10 && ty <= 406) {
            int col = (tx < 400) ? 0 : 1;
            int row = (ty >= 274) ? 2 : ((ty >= 140) ? 1 : 0);
            g_picker_slot_idx = row * 2 + col;
            g_picker_active = true;
        } else if (g_screen_mode == SCREEN_ANALOG_GAUGES && ty >= 8 && ty <= 274) {
            g_picker_slot_idx = (tx >= 530) ? 2 : ((tx >= 270) ? 1 : 0);
            g_picker_active = true;
        } else if (g_screen_mode == SCREEN_STREET_DAILY && ty >= 10 && ty <= 406) {
            if (tx >= 406) {
                int row = (ty >= 274) ? 2 : ((ty >= 140) ? 1 : 0);
                g_picker_slot_idx = row;
                g_picker_active = true;
            } else if (ty >= 246 && ty <= 400 && tx >= 38 && tx <= 380) {
                g_picker_slot_idx = 3;
                g_picker_active = true;
            }
        } else if (g_screen_mode == SCREEN_STREET_TACHO) {
            if (tx >= 275 && tx <= 772 && ty >= 340 && ty <= 405) {
                g_picker_slot_idx = 0;
                g_picker_active = true;
            }
        } else if (g_screen_mode == SCREEN_STREET_MULTI) {
            if (tx >= 285 && tx <= 515 && ty >= 34 && ty <= 132) {
                g_picker_slot_idx = 0; g_picker_active = true;
            } else if (tx >= 530 && tx <= 760 && ty >= 34 && ty <= 132) {
                g_picker_slot_idx = 1; g_picker_active = true;
            } else if (tx >= 530 && tx <= 760 && ty >= 136 && ty <= 236) {
                g_picker_slot_idx = 2; g_picker_active = true;
            } else if (tx >= 285 && tx <= 515 && ty >= 240 && ty <= 340) {
                g_picker_slot_idx = 3; g_picker_active = true;
            } else if (tx >= 285 && tx <= 760 && ty >= 344 && ty <= 406) {
                g_picker_slot_idx = 4; g_picker_active = true;
            }
        }
    }

    r56_meter_state_t snapshot;
    if (xSemaphoreTake(g_state_mutex, pdMS_TO_TICKS(10)) == pdTRUE) {
        r56_evaluate_n14_engine_guard(&g_meter_state, now_ms);
        if (sd_logger.is_recording && (now_ms - last_sd_log_ms >= 50)) {
            last_sd_log_ms = now_ms;
            sd_logger.logTelemetrySnapshot(g_meter_state, now_ms);
            g_meter_state.sd_logged_rows = sd_logger.logged_rows;
        }
        snapshot = g_meter_state;
        xSemaphoreGive(g_state_mutex);
    }

    // Record 10Hz rolling history for Matrix Transition Graphs (Sparklines)
    if (now_ms - g_last_hist_ms >= 100) {
        g_last_hist_ms = now_ms;
        for (uint8_t s = 0; s < SENS_COUNT; s++) {
            char vb[16], pb[16];
            float cv, pv, mnv, mxv, wt, ct;
            uint16_t bc, mc;
            get_sensor_display_params(snapshot, s, vb, sizeof(vb), pb, sizeof(pb), &cv, &pv, &mnv, &mxv, &wt, &ct, &bc, &mc);
            g_sensor_hist[s][g_sensor_hist_head] = cv;
        }
        g_sensor_hist_head = (g_sensor_hist_head + 1) % SENSOR_HIST_LEN;
        if (g_sensor_hist_count < SENSOR_HIST_LEN) g_sensor_hist_count++;
    }

    if (snapshot.reverse_engaged) {
        draw_reverse_camera_hud(snapshot, now_ms);
    } else {
        switch (g_screen_mode) {
            case SCREEN_STREET_TACHO:   draw_street_tacho_view(snapshot, now_ms); break;
            case SCREEN_STREET_MULTI:   draw_street_multi_view(snapshot, now_ms); break;
            case SCREEN_SPORT_MATRIX:   draw_sport_matrix_view(snapshot, now_ms); break;
            case SCREEN_ANALOG_GAUGES:  draw_analog_gauges_view(snapshot, now_ms); break;
            case SCREEN_CHASSIS_WHEELS: draw_chassis_wheels_view(snapshot, now_ms); break;
            case SCREEN_STREET_DAILY:   draw_street_daily_view(snapshot, now_ms); break;
            case SCREEN_CAN_MONITOR:    draw_can_monitor(snapshot, now_ms); break;
            case SCREEN_N14_DIAG:       draw_n14_diag_view(snapshot, now_ms); break;
            default: break;
        }
    }

    if (g_picker_active) {
        draw_sensor_picker_modal(snapshot);
    }

    // Stream RPM, Gear (0..6), and Coolant Temp to external Arduino UNO Rev Lamp at 50Hz
    if (now_ms - last_uno_tx_ms >= 20) {
        last_uno_tx_ms = now_ms;
        uint8_t gear_idx = (snapshot.gear_num <= 6) ? snapshot.gear_num : 0;
        Serial.printf("!%d,%u,%d\n", (int)roundf(snapshot.rpm), (unsigned)gear_idx, (int)roundf(snapshot.coolant_c));
    }

    // VSYNC垂直帰線期間を待機して画面転送を行う（ST7262ハードウェア垂直同期に100%直結・完全ロックステップ駆動）
    ws43b_wait_vsync();
    canvas.pushSprite(0, 0);
}
