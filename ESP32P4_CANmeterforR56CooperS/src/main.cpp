#include <Arduino.h>
#include <WiFi.h>
#if CONFIG_ESP_HOSTED_ENABLED
#include <WiFiUdp.h>
#else
#include <esp_now.h>
#include <esp_wifi.h>
#endif
#include <driver/twai.h>
#if defined(CONFIG_IDF_TARGET_ESP32P4) && __has_include(<driver/ppa.h>)
#include <driver/ppa.h>
#include <esp_heap_caps.h>
#if __has_include(<esp_cache.h>)
#include <esp_cache.h>
#endif
#define R56_HAS_P4_PPA 1
#else
#define R56_HAS_P4_PPA 0
#endif
#include "board_guition_p4_70.h"
#include "r56_can_decoder.h"
#include "r56_espnow_protocol.h"
#include "r56_uvc_camera.h"
#include "r56_uvc_driver.hpp"
#include "sd_logger.h"

// Crisp vector-derived typography scale for 1024x600 IPS panel (replaces bitmap Font0/Font2/Font4/Font6/Font7)
#define UI_FONT_MICRO      (&fonts::DejaVu12)
#define UI_FONT_COMPACT    (&fonts::FreeSans9pt7b)
#define UI_FONT_UI         (&fonts::DejaVu18)
#define UI_FONT_TITLE      (&fonts::DejaVu24)
#define UI_FONT_NUM_MED    (&fonts::DejaVu40)
#define UI_FONT_NUM_LARGE  (&fonts::DejaVu56)
#define UI_FONT_NUM_HERO   (&fonts::DejaVu72)

// ============================================================================
// MINI R56 Cooper S (2007 6MT / N14B16A) 60fps High-Resolution CAN Meter
// Target Hardware: Guition JC1060P470 (ESP32-P4 + ESP32-C6, 7.0" 1024x600 MIPI-DSI)
// Wireless CAN Bridge: ESP-NOW 50Hz Batch Receiver from M5Stack ATOMS3 Lite
// USB UVC Camera: GS-U100-CA01 (120° FOV, IP67, Hardware MJPEG 30fps)
// ============================================================================

static LGFX_Guition_P4_70 lcd;
static LGFX_Sprite canvas(&lcd);
static R56SdLogger sd_logger;
static r56_uvc_cam_state_t g_cam_state;

static bool  g_p4_zero_copy_db = false;
static float g_disp_fps        = 0.0f;
static float g_disp_render_ms  = 0.0f;
static uint32_t g_prof_fill_us = 0, g_prof_chk_us = 0, g_prof_rib_us = 0, g_prof_num_us = 0, g_prof_dig_us = 0;

#if R56_HAS_P4_PPA
static ppa_client_handle_t g_ppa_fill_client = nullptr;
static ppa_client_handle_t g_ppa_srm_client  = nullptr;

static void init_p4_ppa() {
    ppa_client_config_t fill_cfg = {};
    fill_cfg.oper_type             = PPA_OPERATION_FILL;
    fill_cfg.max_pending_trans_num = 1;
    fill_cfg.data_burst_length     = PPA_DATA_BURST_LENGTH_128;
    if (ppa_register_client(&fill_cfg, &g_ppa_fill_client) != ESP_OK) {
        g_ppa_fill_client = nullptr;
    }

    ppa_client_config_t srm_cfg = {};
    srm_cfg.oper_type             = PPA_OPERATION_SRM;
    srm_cfg.max_pending_trans_num = 1;
    srm_cfg.data_burst_length     = PPA_DATA_BURST_LENGTH_128;
    if (ppa_register_client(&srm_cfg, &g_ppa_srm_client) != ESP_OK) {
        g_ppa_srm_client = nullptr;
    }
    Serial.printf("[P4] PPA hardware accel: fill=%d srm=%d\n",
                  g_ppa_fill_client ? 1 : 0, g_ppa_srm_client ? 1 : 0);
}

static bool fast_blit_fullscreen(const void *src_fb) {
    if (!g_p4_zero_copy_db || !g_ppa_srm_client || !src_fb) return false;
    void *dst_fb = canvas.getBuffer();
    if (!dst_fb) return false;

    ppa_srm_oper_config_t cfg = {};
    cfg.in.buffer         = src_fb;
    cfg.in.pic_w          = P4_LCD_WIDTH;
    cfg.in.pic_h          = P4_LCD_HEIGHT;
    cfg.in.block_w        = P4_LCD_WIDTH;
    cfg.in.block_h        = P4_LCD_HEIGHT;
    cfg.in.block_offset_x = 0;
    cfg.in.block_offset_y = 0;
    cfg.in.srm_cm         = PPA_SRM_COLOR_MODE_RGB565;

    cfg.out.buffer         = dst_fb;
    cfg.out.buffer_size    = (uint32_t)P4_LCD_WIDTH * P4_LCD_HEIGHT * 2u;
    cfg.out.pic_w          = P4_LCD_WIDTH;
    cfg.out.pic_h          = P4_LCD_HEIGHT;
    cfg.out.block_offset_x = 0;
    cfg.out.block_offset_y = 0;
    cfg.out.srm_cm         = PPA_SRM_COLOR_MODE_RGB565;

    cfg.rotation_angle    = PPA_SRM_ROTATION_ANGLE_0;
    cfg.scale_x           = 1.0f;
    cfg.scale_y           = 1.0f;
    cfg.alpha_update_mode = PPA_ALPHA_NO_CHANGE;
    cfg.mode              = PPA_TRANS_MODE_BLOCKING;

    return (ppa_do_scale_rotate_mirror(g_ppa_srm_client, &cfg) == ESP_OK);
}
#endif

static uint8_t g_tacho_buf_valid = 0;

static void copy_rect_from_static(const uint8_t *src_fb, uint8_t *dst_fb, int x, int y, int w, int h) {
    if (!src_fb || !dst_fb || w <= 0 || h <= 0) return;
    if (x < 0) { w += x; x = 0; }
    if (y < 0) { h += y; y = 0; }
    if (x + w > P4_LCD_WIDTH)  w = P4_LCD_WIDTH - x;
    if (y + h > P4_LCD_HEIGHT) h = P4_LCD_HEIGHT - y;
    if (w <= 0 || h <= 0) return;
    const size_t stride = (size_t)P4_LCD_WIDTH * 2u;
    const size_t row_bytes = (size_t)w * 2u;
    const size_t x_off = (size_t)x * 2u;
    for (int r = 0; r < h; r++) {
        size_t off = (size_t)(y + r) * stride + x_off;
        memcpy(dst_fb + off, src_fb + off, row_bytes);
    }
}

static void fast_fill_screen(uint16_t rgb565) {
#if R56_HAS_P4_PPA
    if (g_p4_zero_copy_db && g_ppa_fill_client) {
        void *dst_fb = canvas.getBuffer();
        if (dst_fb) {
            uint8_t r5 = (rgb565 >> 11) & 0x1F;
            uint8_t g6 = (rgb565 >> 5)  & 0x3F;
            uint8_t b5 = rgb565 & 0x1F;

            ppa_fill_oper_config_t cfg = {};
            cfg.out.buffer            = dst_fb;
            cfg.out.buffer_size       = (uint32_t)P4_LCD_WIDTH * P4_LCD_HEIGHT * 2u;
            cfg.out.pic_w             = P4_LCD_WIDTH;
            cfg.out.pic_h             = P4_LCD_HEIGHT;
            cfg.out.block_offset_x    = 0;
            cfg.out.block_offset_y    = 0;
            cfg.out.fill_cm           = PPA_FILL_COLOR_MODE_RGB565;
            cfg.fill_block_w          = P4_LCD_WIDTH;
            cfg.fill_block_h          = P4_LCD_HEIGHT;
            cfg.fill_argb_color.a     = 0xFF;
            cfg.fill_argb_color.r     = (uint8_t)((r5 << 3) | (r5 >> 2));
            cfg.fill_argb_color.g     = (uint8_t)((g6 << 2) | (g6 >> 4));
            cfg.fill_argb_color.b     = (uint8_t)((b5 << 3) | (b5 >> 2));
            cfg.mode                  = PPA_TRANS_MODE_BLOCKING;

            if (ppa_do_fill(g_ppa_fill_client, &cfg) == ESP_OK) {
                return;
            }
        }
    }
#endif
    canvas.fillScreen(rgb565);
}

static r56_meter_state_t g_meter_state;
static SemaphoreHandle_t g_state_mutex = NULL;

// Coordinate scaling helpers from 800x480 reference geometry to 1024x600 (1.28x W, 1.25x H)
static inline int SX(int x800) { return (x800 * P4_LCD_WIDTH + 400) / 800; }
static inline int SY(int y480) { return (y480 * P4_LCD_HEIGHT + 240) / 480; }

// 8 Selectable Screen Modes (Prototype: +F1 Multi-Layer Telemetry & N14 Engine Guard)
enum ScreenMode {
    SCREEN_STREET_TACHO   = 0,
    SCREEN_STREET_MULTI   = 1,
    SCREEN_SPORT_MATRIX   = 2,
    SCREEN_ANALOG_GAUGES  = 3,
    SCREEN_CHASSIS_WHEELS = 4,
    SCREEN_STREET_DAILY   = 5,
    SCREEN_CAN_MONITOR    = 6,
    SCREEN_F1_N14_GUARD   = 7,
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
// Expanded to 60 samples on ESP32-P4 thanks to high-speed MIPI-DSI & PSRAM bandwidth
#define SENSOR_HIST_LEN 60
static float    g_sensor_hist[SENS_COUNT][SENSOR_HIST_LEN];
static uint8_t  g_sensor_hist_count = 0;
static uint8_t  g_sensor_hist_head  = 0;
static uint32_t g_last_hist_ms      = 0;

// 24-second 5Hz rolling buffer for N14 PCV / Vacuum Leak Live Lab waveforms
#define PCV_HIST_LEN 120
static float    g_pcv_trim_hist[PCV_HIST_LEN];
static float    g_pcv_map_hist[PCV_HIST_LEN];
static float    g_pcv_rpm_hist[PCV_HIST_LEN];
static uint8_t  g_pcv_hist_count   = 0;
static uint8_t  g_pcv_hist_head    = 0;
static uint32_t g_last_pcv_hist_ms = 0;

static bool     g_n14_pcv_lab_mode = false;
static bool     g_pcv_base_set     = false;
static float    g_pcv_base_trim    = 0.0f;
static float    g_pcv_base_map     = 36.0f;
static float    g_pcv_base_jitter  = 0.0f;

static bool    g_picker_active   = false;
static uint8_t g_picker_slot_idx = 0;

static const char * const k_sensor_short_names[SENS_COUNT] = {
    "ENGINE RPM", "TURBO BOOST", "ACCEL POS",  "BRAKE POS",
    "WATER TEMP", "OIL TEMP",    "INTAKE IAT", "SPEED km/h",
    "STEER ANGL", "LATERAL G",   "LONGITUD G", "ENG TORQUE",
    "IGN TIMING", "MAP PRESS",   "BATTERY V",  "WHEEL SLIP"
};

static bool init_twai_driver(bool listen_only) {
#if defined(P4_LCD_RST_PIN)
    if (P4_CAN_TX_PIN < 0 || P4_CAN_RX_PIN < 0 ||
        P4_CAN_TX_PIN == P4_LCD_RST_PIN || P4_CAN_RX_PIN == P4_LCD_RST_PIN) {
        return false;
    }
#endif
    twai_stop();
    twai_driver_uninstall();

    twai_mode_t mode = listen_only ? TWAI_MODE_LISTEN_ONLY : TWAI_MODE_NORMAL;
    twai_general_config_t g_config = TWAI_GENERAL_CONFIG_DEFAULT(
        (gpio_num_t)P4_CAN_TX_PIN,
        (gpio_num_t)P4_CAN_RX_PIN,
        mode
    );
    g_config.rx_queue_len = 64;

    twai_timing_config_t t_config = TWAI_TIMING_CONFIG_500KBITS();
    twai_filter_config_t f_config = TWAI_FILTER_CONFIG_ACCEPT_ALL();

    if (twai_driver_install(&g_config, &t_config, &f_config) != ESP_OK) return false;
    if (twai_start() != ESP_OK) return false;
    return true;
}

// ============================================================================
// Wireless CAN Batch Receive Queue & Diagnostics (Wi-Fi UDP / ESP-NOW via C6)
// ============================================================================
static QueueHandle_t     g_espnow_rx_queue     = NULL;
static volatile uint32_t g_espnow_rx_pkt_count = 0;
static volatile uint32_t g_last_espnow_rx_ms   = 0;

static void enqueue_wireless_can_packet(const uint8_t *incoming_data, int len) {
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

#if !CONFIG_ESP_HOSTED_ENABLED
static const uint8_t     k_espnow_broadcast_mac[6] = { 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };

#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0)
static void on_espnow_recv(const esp_now_recv_info_t *recv_info, const uint8_t *incoming_data, int len)
#else
static void on_espnow_recv(const uint8_t *mac_addr, const uint8_t *incoming_data, int len)
#endif
{
    enqueue_wireless_can_packet(incoming_data, len);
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

    // Initialize Wi-Fi STA over ESP-Hosted (onboard ESP32-C6 SDIO companion chip)
    WiFi.persistent(false);
    WiFi.setAutoReconnect(false);
    WiFi.setSleep(false);
    WiFi.mode(WIFI_STA);

    uint32_t t0 = millis();
    while (!WiFi.STA.started() && (millis() - t0 < 1500)) {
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
#else
// ESP32-P4 + ESP32-C6 (ESP-Hosted): SoftAP + 50Hz Wi-Fi UDP receiver + unicast relay
static WiFiUDP       g_can_udp;
static volatile bool g_wifi_udp_ready = false;

typedef struct {
    IPAddress ip;
    uint16_t  port;
    uint32_t  last_seen_ms;
    bool      active;
} p4_udp_client_t;

static p4_udp_client_t g_p4_udp_clients[R56_UDP_MAX_CLIENTS];

static void p4_register_udp_client(IPAddress ip, uint16_t port, uint32_t now_ms) {
    if ((uint32_t)ip == 0) return;
    int free_idx = -1;
    int oldest_idx = 0;
    for (int i = 0; i < R56_UDP_MAX_CLIENTS; i++) {
        if (g_p4_udp_clients[i].active && g_p4_udp_clients[i].ip == ip) {
            g_p4_udp_clients[i].port = port;
            g_p4_udp_clients[i].last_seen_ms = now_ms;
            return;
        }
        if (!g_p4_udp_clients[i].active && free_idx < 0) {
            free_idx = i;
        }
        if (g_p4_udp_clients[i].last_seen_ms < g_p4_udp_clients[oldest_idx].last_seen_ms) {
            oldest_idx = i;
        }
    }
    int slot = (free_idx >= 0) ? free_idx : oldest_idx;
    g_p4_udp_clients[slot].ip = ip;
    g_p4_udp_clients[slot].port = port;
    g_p4_udp_clients[slot].last_seen_ms = now_ms;
    g_p4_udp_clients[slot].active = true;
}

static void init_espnow_receiver() {
    if (g_espnow_rx_queue == NULL) {
        g_espnow_rx_queue = xQueueCreate(128, sizeof(r56_espnow_can_item_t));
    }

    WiFi.persistent(false);
    WiFi.mode(WIFI_AP);
    IPAddress ap_ip(R56_WIFI_AP_IP_0, R56_WIFI_AP_IP_1, R56_WIFI_AP_IP_2, R56_WIFI_AP_IP_3);
    WiFi.softAPConfig(ap_ip, IPAddress(0, 0, 0, 0), IPAddress(255, 255, 255, 0));

    bool ap_ok = WiFi.softAP(R56_WIFI_AP_SSID, R56_WIFI_AP_PASS, R56_WIFI_AP_CHANNEL, 0, 4);
    WiFi.setSleep(false);

    if (ap_ok && g_can_udp.begin(R56_WIFI_UDP_PORT)) {
        g_wifi_udp_ready = true;
        Serial.printf("[P4] Wi-Fi SoftAP '%s' ready (IP=%s, UDP port=%d)\n",
                      R56_WIFI_AP_SSID, WiFi.softAPIP().toString().c_str(), R56_WIFI_UDP_PORT);
    } else {
        Serial.printf("[P4] Wi-Fi SoftAP/UDP init failed (ap_ok=%d)\n", ap_ok ? 1 : 0);
    }
}
#endif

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

    uint8_t f_0a8[8] = { 0, 0x40, 0x06, 0, 0, (uint8_t)(clutch ? 0x01 : 0x00), 0, 0 };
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

    // Simulate N14 Direct-Injection HPFP Rail Pressure (PID 0x23) & Ign Timing (PID 0x0E)
    float target_rail = 5.0f + ((target_rpm - 750.0f) / 5750.0f) * 4.4f + ((boost_bar + 0.65f) / 1.95f) * 2.8f;
    uint16_t raw_rail = (uint16_t)(target_rail * 100.0f);
    uint8_t f_rail[8] = { 0x04, 0x41, 0x23, (uint8_t)(raw_rail >> 8), (uint8_t)(raw_rail & 0xFF), 0, 0, 0 };
    r56_decode_can_frame(st, R56_CAN_ID_OBD_RESP_DME, 8, f_rail, now_ms);

    float ign_sim = 12.0f + (target_rpm - 2500.0f) * 0.002f - (boost_bar > 0 ? boost_bar * 3.5f : 0.0f);
    uint8_t raw_ign = (uint8_t)((ign_sim + 64.0f) * 2.0f);
    uint8_t f_ign[8] = { 0x03, 0x41, 0x0E, raw_ign, 0, 0, 0, 0 };
    r56_decode_can_frame(st, R56_CAN_ID_OBD_RESP_DME, 8, f_ign, now_ms);

    float stft_sim = 0.8f + 1.4f * sinf(t * 0.7f);
    float ltft_sim = 1.6f;
    uint8_t raw_stft = (uint8_t)(128.0f + stft_sim * 1.28f);
    uint8_t raw_ltft = (uint8_t)(128.0f + ltft_sim * 1.28f);
    uint8_t f_stft[8] = { 0x03, 0x41, 0x06, raw_stft, 0, 0, 0, 0 };
    uint8_t f_ltft[8] = { 0x03, 0x41, 0x07, raw_ltft, 0, 0, 0, 0 };
    r56_decode_can_frame(st, R56_CAN_ID_OBD_RESP_DME, 8, f_stft, now_ms);
    r56_decode_can_frame(st, R56_CAN_ID_OBD_RESP_DME, 8, f_ltft, now_ms);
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
    bool twai_ok = init_twai_driver(true);

    uint32_t last_poll_ms     = 0;
    uint32_t last_sim_ms      = 0;
#if !CONFIG_ESP_HOSTED_ENABLED
    uint32_t last_ch_check_ms = 0;
#endif
    uint8_t  poll_step        = 0;
    const uint8_t pid_cycle[8] = {
        0x0B, 0x23, 0x0E, 0x0F, 0x06, 0x07, 0x23, 0x42
    };

    for (;;) {
        uint32_t now_ms = millis();

#if CONFIG_ESP_HOSTED_ENABLED
        // 0. Drain incoming 50Hz Wi-Fi UDP CAN batch packets from ATOMS3 Lite (via ESP32-C6 SoftAP)
        if (g_wifi_udp_ready) {
            for (int i = 0; i < R56_UDP_MAX_CLIENTS; i++) {
                if (g_p4_udp_clients[i].active &&
                    (uint32_t)(now_ms - g_p4_udp_clients[i].last_seen_ms) > R56_UDP_CLIENT_TTL_MS) {
                    g_p4_udp_clients[i].active = false;
                }
            }
            uint8_t udp_buf[256];
            for (int n = 0; n < 8; n++) {
                int pkt_len = g_can_udp.parsePacket();
                if (pkt_len <= 0) break;
                int read_len = (pkt_len > (int)sizeof(udp_buf)) ? (int)sizeof(udp_buf) : pkt_len;
                int got = g_can_udp.read(udp_buf, read_len);
                IPAddress rip = g_can_udp.remoteIP();
                uint16_t rport = g_can_udp.remotePort();
                if (got >= 4 &&
                    udp_buf[0] == R56_UDP_CTRL_MAGIC_0 &&
                    udp_buf[1] == R56_UDP_CTRL_MAGIC_1 &&
                    udp_buf[2] == R56_UDP_CTRL_HELLO &&
                    udp_buf[3] == R56_UDP_CTRL_VER) {
                    if (rport == 0) rport = R56_WIFI_UDP_PORT;
                    p4_register_udp_client(rip, rport, now_ms);
                    bool p4_can_active = (g_last_espnow_rx_ms > 0 && (now_ms - g_last_espnow_rx_ms) < 1500);
                    uint8_t ack[6] = {
                        R56_UDP_CTRL_MAGIC_0,
                        R56_UDP_CTRL_MAGIC_1,
                        R56_UDP_CTRL_ACK,
                        R56_UDP_CTRL_VER,
                        R56_UDP_SRC_P4_RELAY,
                        (uint8_t)(p4_can_active ? 0x01 : 0x00)
                    };
                    if (g_can_udp.beginPacket(rip, rport)) {
                        g_can_udp.write(ack, sizeof(ack));
                        g_can_udp.endPacket();
                    }
                    continue;
                }
                if (got > 0) {
                    enqueue_wireless_can_packet(udp_buf, got);
                    for (int c = 0; c < R56_UDP_MAX_CLIENTS; c++) {
                        if (!g_p4_udp_clients[c].active || g_p4_udp_clients[c].ip == rip) continue;
                        if (g_can_udp.beginPacket(g_p4_udp_clients[c].ip, g_p4_udp_clients[c].port)) {
                            g_can_udp.write(udp_buf, got);
                            g_can_udp.endPacket();
                        }
                    }
                }
            }
        }
#endif

        // 1. Drain lock-free wireless CAN queue (from ATOMS3 Lite via onboard ESP32-C6)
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

        // 2. Drain optional wired TWAI CAN controller if connected
        if (twai_ok) {
            twai_message_t rx_msg;
            while (twai_receive(&rx_msg, pdMS_TO_TICKS(1)) == ESP_OK) {
                if (!rx_msg.rtr && xSemaphoreTake(g_state_mutex, pdMS_TO_TICKS(5)) == pdTRUE) {
                    transition_from_sim_to_live(&g_meter_state);
                    r56_decode_can_frame(&g_meter_state, rx_msg.identifier, rx_msg.data_length_code, rx_msg.data, now_ms);
                    if (sd_logger.is_recording) {
                        sd_logger.logRawCanFrame(rx_msg.identifier, rx_msg.data_length_code, rx_msg.data, now_ms);
                    }
                    xSemaphoreGive(g_state_mutex);
                }
            }
        }

#if !CONFIG_ESP_HOSTED_ENABLED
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
#endif

        if (xSemaphoreTake(g_state_mutex, pdMS_TO_TICKS(5)) == pdTRUE) {
            if (g_meter_state.playback_mode && (now_ms - last_sim_ms >= 50)) {
                last_sim_ms = now_ms;
                sd_logger.stepPlayback(&g_meter_state);
            } else if (g_meter_state.sim_mode && (now_ms - last_sim_ms >= 16)) {
                // 60Hz internal simulation step for ultra-smooth 60fps needle & ribbon motion
                last_sim_ms = now_ms;
                step_r56_simulation(&g_meter_state, now_ms);
            }

            if (twai_ok && !g_meter_state.listen_only_mode && !g_meter_state.sim_mode && !g_meter_state.playback_mode && (now_ms - last_poll_ms >= 50)) {
                last_poll_ms = now_ms;
                twai_message_t tx_msg = {};
                uint8_t pid = pid_cycle[poll_step];
                poll_step = (poll_step + 1) & 0x07;
                r56_build_obd_pid_request(pid, &tx_msg.identifier, &tx_msg.data_length_code, tx_msg.data);
                twai_transmit(&tx_msg, 0);
            }
            xSemaphoreGive(g_state_mutex);
        }
        vTaskDelay(pdMS_TO_TICKS(2));
    }
}

// ============================================================================
// Lightweight Flat Telemetry Card & Alert Primitives (1024x600 Zero-Effect Mode)
// ============================================================================
static inline uint16_t blend_rgb565(uint16_t fg, uint16_t bg, uint8_t alpha) {
    uint32_t r_fg = (fg >> 11) & 0x1F, g_fg = (fg >> 5) & 0x3F, b_fg = fg & 0x1F;
    uint32_t r_bg = (bg >> 11) & 0x1F, g_bg = (bg >> 5) & 0x3F, b_bg = bg & 0x1F;
    uint32_t inv  = 255 - alpha;
    uint32_t r = (r_fg * alpha + r_bg * inv) >> 8;
    uint32_t g = (g_fg * alpha + g_bg * inv) >> 8;
    uint32_t b = (b_fg * alpha + b_bg * inv) >> 8;
    return (uint16_t)((r << 11) | (g << 5) | b);
}

static void draw_frosted_glass_card(int x, int y, int w, int h, uint16_t accent_col, bool is_alert) {
    uint16_t surface_col = is_alert ? 0x3000 : UI_COLOR_CARD_BG;
    uint16_t border_col  = is_alert ? UI_COLOR_ACCENT_CRIT
                                    : ((accent_col == UI_COLOR_CARD_BORDER) ? UI_COLOR_CARD_BORDER : accent_col);
    canvas.fillRoundRect(x, y, w, h, 8, surface_col);
    canvas.drawRoundRect(x, y, w, h, 8, border_col);
}

static void draw_n14_predictive_alert_overlay(const r56_meter_state_t &st, uint32_t now_ms) {
    if (st.n14_alert_code == R56_N14_ALERT_NONE) return;
    if (((now_ms / 180) % 2) != 0) return;

    const int bx = 192, by = 6, bw = 640, bh = 36;
    canvas.fillRoundRect(bx, by, bw, bh, 8, 0x9000);
    canvas.drawRoundRect(bx, by, bw, bh, 8, UI_COLOR_ACCENT_CRIT);

    char warn_buf[72];
    switch (st.n14_alert_code) {
        case R56_N14_ALERT_HPFP_DROP:
            snprintf(warn_buf, sizeof(warn_buf), "! N14 ALERT: HPFP RAIL DROP %.1f / %.1f MPa !", st.rail_press_mpa, st.target_rail_mpa);
            break;
        case R56_N14_ALERT_KNOCK_RETARD:
            snprintf(warn_buf, sizeof(warn_buf), "! N14 ALERT: KNOCK RETARD -%.1f deg (IGN %+.1f) !", st.knock_retard_deg, st.ign_timing_deg);
            break;
        case R56_N14_ALERT_THERMOSTAT:
            if (st.thermostat_state == 2)
                snprintf(warn_buf, sizeof(warn_buf), "! N14 ALERT: THERMOSTAT STUCK OPEN (%.0fC) !", st.coolant_c);
            else
                snprintf(warn_buf, sizeof(warn_buf), "! N14 ALERT: COOLANT OVERHEAT %.0f C !", st.coolant_c);
            break;
        case R56_N14_ALERT_IAT_HEATSOAK:
            snprintf(warn_buf, sizeof(warn_buf), "! N14 ALERT: INTERCOOLER HEAT-SOAK IAT %.0fC !", st.iat_c);
            break;
        case R56_N14_ALERT_FUEL_TRIM:
            snprintf(warn_buf, sizeof(warn_buf), "! PRE-CEL: FUEL TRIM DRIFT %+.1f%% (AIR LEAK/PCV) !", st.fuel_trim_sum_pct);
            break;
        case R56_N14_ALERT_BOOST_LEAK:
            snprintf(warn_buf, sizeof(warn_buf), "! PRE-CEL: BOOST/DV LEAK (%+.2f vs %+.2f bar) !", st.boost_bar, st.target_boost_bar);
            break;
        case R56_N14_ALERT_ALT_WHEEL:
            snprintf(warn_buf, sizeof(warn_buf), "! PRE-CEL: ALT %.2fV / 4W SPREAD %.1fkm/h !", st.battery_v, st.wheel_spread_kmh);
            break;
        default:
            if (st.coolant_c >= 115.0f) snprintf(warn_buf, sizeof(warn_buf), "! WARNING: COOLANT %.0f C !", st.coolant_c);
            else if (st.oil_c >= 130.0f) snprintf(warn_buf, sizeof(warn_buf), "! WARNING: OIL TEMP %.0f C !", st.oil_c);
            else snprintf(warn_buf, sizeof(warn_buf), "! WARNING: OVERBOOST +%.2f x100kPa !", st.boost_bar);
            break;
    }

    canvas.setFont(UI_FONT_UI);
    canvas.setTextSize(1);
    canvas.setTextDatum(textdatum_t::middle_center);
    canvas.setTextColor(UI_COLOR_TEXT_PRIMARY);
    canvas.drawString(warn_buf, P4_LCD_WIDTH / 2, by + bh / 2);
}

// ============================================================================
// Pro Motorsport Header & Bottom Dock Bar (1024x600 Native Layout)
// ============================================================================
static void draw_bottom_dock_only(const r56_meter_state_t &st) {
    const char *mode_labels[SCREEN_MODE_COUNT] = {
        "[1: STREET 1]", "[2: STREET 2]", "[3: SPORT]", "[4: ANALOG]",
        "[5: 3D CHAS]",  "[6: STREET 3]", "[7: CAN]",   "[8: N14 DIAG]"
    };
    const int dock_xs[3] = { 28, 357, 686 };
    const int dock_w = 310, dock_h = 54, dock_y = 532;

    // Button 1: Mode Switch (Frosted-Glass HUD Pill)
    draw_frosted_glass_card(dock_xs[0], dock_y, dock_w, dock_h, UI_COLOR_BOOST_CYAN, false);
    canvas.setFont(UI_FONT_UI);
    canvas.setTextSize(1);
    canvas.setTextDatum(textdatum_t::middle_center);
    canvas.setTextColor(UI_COLOR_TEXT_PRIMARY);
    canvas.drawString(mode_labels[(int)g_screen_mode], dock_xs[0] + dock_w / 2, dock_y + dock_h / 2);

    // Button 2: Peak Reset & N14 Engine Health Guard Pill
    bool has_n14_warn = (st.n14_alert_code != R56_N14_ALERT_NONE);
    draw_frosted_glass_card(dock_xs[1], dock_y, dock_w, dock_h, has_n14_warn ? UI_COLOR_ACCENT_CRIT : UI_COLOR_ACCEL_GREEN, has_n14_warn);
    char guard_buf[36];
    snprintf(guard_buf, sizeof(guard_buf), "PEAK RST | N14:%u%%", (unsigned)st.n14_health_score);
    canvas.setTextColor(has_n14_warn ? UI_COLOR_ACCENT_CRIT : UI_COLOR_TEXT_MUTED);
    canvas.drawString(guard_buf, dock_xs[1] + dock_w / 2, dock_y + dock_h / 2);

    // Button 3: SD Log
    draw_frosted_glass_card(dock_xs[2], dock_y, dock_w, dock_h, st.sd_recording ? UI_COLOR_ACCENT_CRIT : UI_COLOR_CARD_BORDER, st.sd_recording);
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

static void draw_top_header_and_bottom_bar(const r56_meter_state_t &st, uint32_t now_ms) {
    // 1. Vehicle / CAN Status (Left)
    canvas.setFont(UI_FONT_UI);
    canvas.setTextSize(1);
    canvas.setTextDatum(textdatum_t::top_left);
    canvas.setTextColor(UI_COLOR_TEXT_MUTED);
    canvas.drawString("MINI COOPER S  R56", 28, 16);

    uint16_t dot_col = st.sim_mode ? UI_COLOR_TEXT_DIM : (st.playback_mode ? UI_COLOR_ACCENT_WARN : UI_COLOR_ACCENT_NORMAL);
    canvas.fillCircle(246, 23, 5, dot_col);

    if (g_disp_fps > 0.5f) {
        char fps_buf[16];
        snprintf(fps_buf, sizeof(fps_buf), "%.0ffps", g_disp_fps);
        canvas.setTextColor(UI_COLOR_TEXT_DIM);
        canvas.drawString(fps_buf, 260, 16);
    }

    // 2. Refined Center-Converging Shift Lights (16 LEDs: 8 pairs converging to center x=512)
    const int pair_count = 8;
    const int total_segs = pair_count * 2;
    const int seg_w = 16, seg_gap = 5;
    const int cluster_w = total_segs * seg_w + (total_segs - 1) * seg_gap;
    const int start_x = (P4_LCD_WIDTH - cluster_w) / 2;

    float shift_norm = (st.rpm - 3800.0f) / (6200.0f - 3800.0f);
    if (shift_norm < 0.0f) shift_norm = 0.0f;
    if (shift_norm > 1.0f) shift_norm = 1.0f;
    int active_pairs = (now_ms < 1800) ? (int)((st.rpm / 7000.0f) * pair_count) : (int)roundf(shift_norm * pair_count);
    bool flash_all   = (st.rpm >= R56_SHIFT_RPM_RED_FLASH) && ((now_ms / 70) % 2 == 0);

    for (int i = 0; i < total_segs; i++) {
        int dist = (i < pair_count) ? i : (total_segs - 1 - i);
        bool is_lit = (dist < active_pairs) || flash_all;
        uint16_t acol = (dist >= 5 || flash_all) ? UI_COLOR_ACCENT_CRIT : UI_COLOR_ACCENT_WARN;
        canvas.fillRoundRect(start_x + i * (seg_w + seg_gap), 11, seg_w, 22, 4, is_lit ? acol : UI_COLOR_BAR_TRACK);
    }

    // Master Warning Supervisor Banner
    if (((now_ms / 180) % 2 == 0) && (st.coolant_c >= 115.0f || st.oil_c >= 130.0f || st.boost_bar >= 1.35f)) {
        canvas.fillRoundRect(252, 7, 520, 32, 6, UI_COLOR_ACCENT_CRIT);
        canvas.setFont(UI_FONT_UI);
        canvas.setTextSize(1);
        canvas.setTextDatum(textdatum_t::middle_center);
        canvas.setTextColor(UI_COLOR_TEXT_PRIMARY);
        char warn_buf[48];
        if (st.coolant_c >= 115.0f) snprintf(warn_buf, sizeof(warn_buf), "! WARNING: COOLANT %.0f C !", st.coolant_c);
        else if (st.oil_c >= 130.0f) snprintf(warn_buf, sizeof(warn_buf), "! WARNING: OIL TEMP %.0f C !", st.oil_c);
        else snprintf(warn_buf, sizeof(warn_buf), "! WARNING: OVERBOOST +%.2f x100kPa !", st.boost_bar);
        canvas.drawString(warn_buf, P4_LCD_WIDTH / 2, 23);
    }

    // 3. Gear & Speed Capsule (Right: x=824..996)
    bool is_shift_red = (st.rpm >= R56_SHIFT_RPM_RED_FLASH);
    uint16_t gear_border = is_shift_red ? UI_COLOR_ACCENT_CRIT : (st.clutch_pressed ? UI_COLOR_TEXT_DIM : UI_COLOR_CARD_BORDER);
    canvas.fillRoundRect(824, 8, 172, 34, 6, UI_COLOR_CARD_BG);
    canvas.drawRoundRect(824, 8, 172, 34, 6, gear_border);

    char gear_spd_str[16];
    snprintf(gear_spd_str, sizeof(gear_spd_str), "[%c] %3.0f", st.gear_char, st.speed_kmh);
    canvas.setFont(UI_FONT_UI);
    canvas.setTextSize(1);
    canvas.setTextDatum(textdatum_t::middle_left);
    canvas.setTextColor(is_shift_red ? UI_COLOR_ACCENT_CRIT : UI_COLOR_TEXT_PRIMARY);
    canvas.drawString(gear_spd_str, 834, 25);

    canvas.setTextDatum(textdatum_t::middle_right);
    canvas.setTextColor(UI_COLOR_TEXT_MUTED);
    canvas.drawString("km/h", 986, 25);

    draw_bottom_dock_only(st);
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
// 7-Segment LED Digital Readout Renderer for 3-Pod Gauges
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
    int t = (w >= 24) ? 5 : 4;
    int g_y = y + (h - t) / 2;
    int top_v_y = y + t + 1;
    int top_v_h = (g_y - 1) - top_v_y;
    int bot_v_y = g_y + t + 1;
    int bot_v_h = (y + h - t - 1) - bot_v_y;
    int h_x = x + 2;
    int h_w = w - 4;
    uint8_t mask = get_seg7_mask(ch);

    struct SegRect { int sx, sy, sw, sh; };
    const SegRect segs[7] = {
        { h_x,       y,         h_w, t       }, // A (bit 0)
        { x + w - t, top_v_y,   t,   top_v_h }, // B (bit 1)
        { x + w - t, bot_v_y,   t,   bot_v_h }, // C (bit 2)
        { h_x,       y + h - t, h_w, t       }, // D (bit 3)
        { x,         bot_v_y,   t,   bot_v_h }, // E (bit 4)
        { x,         top_v_y,   t,   top_v_h }, // F (bit 5)
        { h_x,       g_y,       h_w, t       }  // G (bit 6)
    };

    // Pass 0 draws inactive ghost segments; Pass 1 draws lit segments on top
    // so dark segments never overwrite or carve notches out of lit corners.
    for (int pass = 0; pass < 2; pass++) {
        bool want_on = (pass == 1);
        uint16_t col = want_on ? active_col : ghost_col;
        for (int i = 0; i < 7; i++) {
            bool is_on = ((mask & (1 << i)) != 0);
            if (is_on == want_on && segs[i].sw > 0 && segs[i].sh > 0) {
                canvas.fillRoundRect(segs[i].sx, segs[i].sy, segs[i].sw, segs[i].sh, 1, col);
            }
        }
    }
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

    int gap     = (dw >= 22) ? 6 : 5;
    int dot_gap = (dw >= 22) ? 10 : 8;
    int total_w = 0;
    for (int i = 0; i < d_cnt; i++) {
        total_w += dw;
        if (i < d_cnt - 1) {
            total_w += has_dot[i] ? dot_gap : gap;
        } else if (has_dot[i]) {
            total_w += dot_gap / 2;
        }
    }

    bool is_x100kpa = (unit_str && strcmp(unit_str, "x100kPa") == 0);
    int unit_w = 0;
    if (is_x100kpa) {
        canvas.setFont(UI_FONT_MICRO);
        canvas.setTextSize(1);
        unit_w = canvas.textWidth("x100") + 5;
    } else if (unit_str && unit_str[0] != '\0') {
        canvas.setFont(UI_FONT_UI);
        canvas.setTextSize(1);
        unit_w = canvas.textWidth(unit_str) + 5;
    }

    int cur_x = cx - (total_w + unit_w) / 2;
    int top_y = cy - dh / 2;

    for (int i = 0; i < d_cnt; i++) {
        draw_7seg_digit(cur_x, top_y, dw, dh, digits[i], active_col, UI_COLOR_SEG_GHOST);
        cur_x += dw;
        int step = (i < d_cnt - 1) ? (has_dot[i] ? dot_gap : gap) : (has_dot[i] ? (dot_gap / 2) : 0);
        if (has_dot[i]) {
            canvas.fillCircle(cur_x + dot_gap / 2, top_y + dh - 3, 2, active_col);
        }
        cur_x += step;
    }

    if (is_x100kpa) {
        canvas.setFont(UI_FONT_MICRO);
        canvas.setTextSize(1);
        canvas.setTextDatum(textdatum_t::top_left);
        canvas.setTextColor(unit_col);
        canvas.drawString("x100", cur_x + 4, top_y + dh - 20);
        canvas.drawString("kPa",  cur_x + 4, top_y + dh - 8);
    } else if (unit_str && unit_str[0] != '\0') {
        canvas.setFont(UI_FONT_UI);
        canvas.setTextSize(1);
        canvas.setTextDatum(textdatum_t::bottom_left);
        canvas.setTextColor(unit_col);
        canvas.drawString(unit_str, cur_x + 4, top_y + dh);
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
    canvas.fillRoundRect(x + 6, y + 12, 5, h - 24, 2, active_col);

    // 2. Left Column: Sensor Short Name + Peak + Hero Number
    canvas.setFont(UI_FONT_UI);
    canvas.setTextSize(1);
    canvas.setTextDatum(textdatum_t::top_left);
    canvas.setTextColor(active_col);
    canvas.drawString(k_sensor_short_names[sensor_id % SENS_COUNT], x + 18, y + 14);

    canvas.setTextColor(is_crit ? UI_COLOR_ACCENT_CRIT : (is_warn ? UI_COLOR_ACCENT_WARN : UI_COLOR_TEXT_MUTED));
    canvas.drawString(peak_str, x + 18, y + 36);

    uint16_t num_col = is_crit ? UI_COLOR_ACCENT_CRIT : (is_warn ? UI_COLOR_ACCENT_WARN :
                       ((sensor_id == SENS_WATER || sensor_id == SENS_OIL) ? active_col : UI_COLOR_TEXT_PRIMARY));
    canvas.setFont(UI_FONT_NUM_MED);
    canvas.setTextSize(1);
    canvas.setTextColor(num_col);
    canvas.drawString(num_str, x + 18, y + 66);

    int num_px_w = canvas.textWidth(num_str);
    canvas.setFont(UI_FONT_UI);
    canvas.setTextSize(1);
    canvas.setTextColor(active_col);
    canvas.drawString(unit_str, x + 24 + num_px_w, y + 78);

    // 3. Right Column: High-Speed 60fps Historical Transition Graph (Sparkline Viewport)
    const int gx = x + 216, gy = y + 12, gw = w - 228, gh = h - 46;
    canvas.fillRoundRect(gx, gy, gw, gh, 6, UI_COLOR_DIAL_FACE);
    canvas.drawRoundRect(gx, gy, gw, gh, 6, UI_COLOR_BAR_TRACK);

    canvas.drawFastHLine(gx + 2, gy + gh / 4,     gw - 4, UI_COLOR_BAR_TRACK);
    canvas.drawFastHLine(gx + 2, gy + gh / 2,     gw - 4, UI_COLOR_BAR_TRACK);
    canvas.drawFastHLine(gx + 2, gy + gh * 3 / 4, gw - 4, UI_COLOR_BAR_TRACK);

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

            if (py < gy + gh - 3) {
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
            canvas.fillCircle(prev_px, prev_py, 3, active_col);
        }
    }

    // 4. Bottom Full-Width Continuous Precision Gauge Bar + Peak Marker
    const int bar_h = 14;
    const int bar_x = x + 18, bar_y = y + h - 24, bar_w = w - 32;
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

    float peak_norm = (peak_val - min_val) / (max_val - min_val);
    if (peak_norm < 0.0f) peak_norm = 0.0f;
    if (peak_norm > 1.0f) peak_norm = 1.0f;
    int peak_x = bar_x + (int)roundf(peak_norm * bar_w);
    if (peak_x >= bar_x && peak_x < bar_x + bar_w) {
        canvas.drawFastVLine(peak_x, bar_y - 2, bar_h + 4, UI_COLOR_ACCENT_WARN);
        canvas.drawFastVLine(peak_x + 1, bar_y - 2, bar_h + 4, UI_COLOR_ACCENT_WARN);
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

// ============================================================================
// STREET 1 (Defi DSDF Layout): Bottom-to-Top & Left-to-Right Ribbon Tachometer
// Scaled to 1024x600 IPS for MINI R56 Cooper S
// ============================================================================
static void draw_street_tacho_view(const r56_meter_state_t &st, uint32_t now_ms) {
    const float k_rpm_to_ribbon  = 9.0f / 7.0f;
    const float yellow_ribbon_t  = 5.2f * k_rpm_to_ribbon;
    const float redline_ribbon_t = 6.5f * k_rpm_to_ribbon;
    static const int8_t k_out_dx[8] = { -2, 2,  0, 0, -1,  1, -1, 1 };
    static const int8_t k_out_dy[8] = {  0, 0, -2, 2, -1, -1,  1, 1 };

    static uint8_t *s_tacho_static_fb   = nullptr;
    static bool     s_tacho_static_init = false;
    static int      s_num_x[8] = {0};
    static int      s_num_y[8] = {0};

    typedef struct {
        int8_t   lit_last;
        bool     shift_flash;
        char     spd[16];
        char     w[16];
        uint16_t w_col;
        char     boost[16];
        uint16_t boost_col;
        char     gear[4];
        uint16_t gear_col;
        uint8_t  row3_sid;
        char     row3_num[16];
        char     row3_unit[16];
        uint16_t row3_col;
        uint8_t  dock_alert;
        uint8_t  dock_health;
        bool     dock_sd_ready;
        bool     dock_sd_rec;
        uint32_t dock_sd_rows;
        int      dock_mode;
    } tacho_buf_state_t;
    static tacho_buf_state_t s_prev[2];

    if (!s_tacho_static_init) {
        s_tacho_static_init = true;
        for (int n = 0; n <= 7; n++) {
            float target_t = n * k_rpm_to_ribbon;
            float f_idx = 1.0f + target_t * 5.0f;
            int idx0 = (int)floorf(f_idx);
            int idx1 = idx0 + 1;
            if (idx0 < 0) idx0 = 0;
            if (idx1 > 49) idx1 = 49;
            float frac = f_idx - (float)idx0;
            const tacho_ribbon_pt_t &pa = k_tacho_pts[idx0];
            const tacho_ribbon_pt_t &pb = k_tacho_pts[idx1];
            float xi = SX(pa.xi) + (SX(pb.xi) - SX(pa.xi)) * frac;
            float yi = SY(pa.yi) + (SY(pb.yi) - SY(pa.yi)) * frac;
            float xo = SX(pa.xo) + (SX(pb.xo) - SX(pa.xo)) * frac;
            float yo = SY(pa.yo) + (SY(pb.yo) - SY(pa.yo)) * frac;
            s_num_x[n] = (int)(xi * 0.78f + xo * 0.22f);
            s_num_y[n] = (int)(yi * 0.78f + yo * 0.22f) - (n >= 4 ? 3 : 0);
        }

#if R56_HAS_P4_PPA
        const size_t fb_bytes = (size_t)P4_LCD_WIDTH * P4_LCD_HEIGHT * 2u;
        s_tacho_static_fb = (uint8_t *)heap_caps_aligned_alloc(64, fb_bytes, MALLOC_CAP_SPIRAM);
        if (s_tacho_static_fb) {
            LGFX_Sprite spr(&lcd);
            spr.setColorDepth(lgfx::color_depth_t::rgb565_nonswapped);
            spr.setBuffer(s_tacho_static_fb, P4_LCD_WIDTH, P4_LCD_HEIGHT, 0);
            spr.fillScreen(0x0000);

            const int chk_x0 = SX(284), chk_y0 = SY(136);
            const int chk_x1 = SX(760), chk_y1 = SY(394);
            for (int y = chk_y0; y < chk_y1; y += 8) {
                for (int x = chk_x0; x < chk_x1; x += 8) {
                    spr.fillRect(x, y, 3, 3, 0x1082);
                    spr.fillRect(x + 4, y + 4, 3, 3, 0x1082);
                }
            }

            for (int i = 0; i < 49; i++) {
                const tacho_ribbon_pt_t &p0 = k_tacho_pts[i];
                const tacho_ribbon_pt_t &p1 = k_tacho_pts[i + 1];
                int p0_xi = SX(p0.xi), p0_yi = SY(p0.yi), p0_xo = SX(p0.xo), p0_yo = SY(p0.yo);
                int p1_xi = SX(p1.xi), p1_yi = SY(p1.yi), p1_xo = SX(p1.xo), p1_yo = SY(p1.yo);
                float seg_t = p0.t;

                if (i == 43) {
                    spr.fillTriangle(p0_xi, p0_yi, p0_xo, p0_yo, p1_xo, p1_yo, 0xE800);
                    spr.fillTriangle(p0_xi, p0_yi, p1_xo, p1_yo, p1_xi, p1_yi, 0xE800);
                }
                if (seg_t >= 0.0f && seg_t > redline_ribbon_t) {
                    bool is_major = false;
                    for (int n = 0; n <= 7; n++) {
                        if (fabsf(seg_t - n * k_rpm_to_ribbon) < 0.11f) { is_major = true; break; }
                    }
                    if ((i % 2 == 1) || is_major) {
                        uint16_t tcol = is_major ? 0xCE79 : 0x632C;
                        spr.drawLine(p0_xi, p0_yi, p0_xo, p0_yo, tcol);
                        if (is_major) spr.drawLine(p0_xi + 1, p0_yi, p0_xo + 1, p0_yo, tcol);
                    }
                }
            }
            int p65_xi = SX(k_tacho_pts[43].xi);
            int pend_xi = SX(k_tacho_pts[48].xi);
            spr.fillRect(p65_xi - 5, SY(122), (pend_xi - p65_xi) + 16, 6, 0xE800);
            for (int i = 0; i < 43; i++) {
                spr.drawLine(SX(k_tacho_pts[i].xi), SY(k_tacho_pts[i].yi), SX(k_tacho_pts[i+1].xi), SY(k_tacho_pts[i+1].yi), 0x6B6D);
                spr.drawLine(SX(k_tacho_pts[i].xi), SY(k_tacho_pts[i].yi) + 1, SX(k_tacho_pts[i+1].xi), SY(k_tacho_pts[i+1].yi) + 1, 0x2124);
            }

            spr.setFont(UI_FONT_TITLE);
            spr.setTextSize(1);
            spr.setTextDatum(textdatum_t::middle_center);
            for (int n = 0; n <= 7; n++) {
                char n_str[4] = { (char)('0' + n), '\0' };
                spr.setTextColor(0x0000);
                for (int k = 0; k < 8; k++) spr.drawString(n_str, s_num_x[n] + k_out_dx[k], s_num_y[n] + k_out_dy[k]);
                spr.setTextColor(0xFFFF);
                spr.drawString(n_str, s_num_x[n], s_num_y[n]);
            }
            spr.setFont(UI_FONT_UI);
            spr.setTextDatum(textdatum_t::top_left);
            spr.setTextColor(0xFFFF);
            spr.drawString("x1000", SX(46), SY(356));
            spr.drawString("RPM",   SX(46), SY(374));

            spr.fillRect(SX(278), SY(232), SX(490), 2, 0xAD55);
            spr.fillRect(SX(278), SY(334), SX(490), 2, 0xAD55);

            spr.setFont(UI_FONT_TITLE);
            spr.setTextColor(0xFFFF);
            spr.drawString("SPEED",    SX(292), SY(138));
            spr.drawString("WATER T.", SX(538), SY(138));
            spr.drawString("IN-MF.P.", SX(292), SY(240));
            spr.drawString("GEAR",     SX(542), SY(240));

            spr.setFont(UI_FONT_UI);
            spr.setTextColor(0xCE79);
            spr.drawString("km/h",    SX(436), SY(144));
            spr.drawString("C",       SX(730), SY(144));
            spr.drawString("x100kPa", SX(436), SY(246));

            spr.fillTriangle(SX(296), SY(346), SX(486), SY(346), SX(504), SY(394), 0x4228);
            spr.fillTriangle(SX(296), SY(346), SX(504), SY(394), SX(278), SY(394), 0x4228);
            spr.fillRect(SX(514), SY(344), SX(254), 2, 0x4228);
            spr.fillRect(SX(278), SY(394), SX(490), 3, 0x6B6D);

            esp_cache_msync(s_tacho_static_fb, fb_bytes,
                            ESP_CACHE_MSYNC_FLAG_DIR_C2M |
                            ESP_CACHE_MSYNC_FLAG_INVALIDATE |
                            ESP_CACHE_MSYNC_FLAG_TYPE_DATA);
        }
#endif
    }

    float cur_rpm_k = st.rpm / 1000.0f;
    if (cur_rpm_k < 0.0f) cur_rpm_k = 0.0f;
    if (cur_rpm_k > 7.46f) cur_rpm_k = 7.46f;
    float cur_ribbon_t = cur_rpm_k * k_rpm_to_ribbon;
    bool is_shift_flash = (st.rpm >= R56_SHIFT_RPM_RED_FLASH) && ((now_ms / 65) % 2 == 0);

    int cur_lit_last = -1;
    for (int i = 0; i < 49; i++) {
        float seg_t = k_tacho_pts[i].t;
        if (seg_t < 0.0f || cur_ribbon_t > seg_t) cur_lit_last = i;
        else break;
    }

    char spd_buf[16];
    snprintf(spd_buf, sizeof(spd_buf), "%3.0f", st.speed_kmh);

    uint16_t w_col = (st.coolant_c >= R56_WARN_COOLANT_CRIT_C) ? UI_COLOR_ACCENT_CRIT :
                     ((st.coolant_c >= R56_WARN_COOLANT_WARN_C) ? 0xFFE0 : 0xFFFF);
    char w_buf[16];
    snprintf(w_buf, sizeof(w_buf), "%3.0f", st.coolant_c);

    uint16_t b_col_inmf = (st.boost_bar >= R56_WARN_BOOST_CRIT_BAR) ? UI_COLOR_ACCENT_CRIT :
                          ((st.boost_bar >= R56_WARN_BOOST_WARN_BAR) ? 0xFFE0 : 0xFFFF);
    char boost_buf[16];
    snprintf(boost_buf, sizeof(boost_buf), "%5.2f", st.boost_bar);

    char g_str[4] = { st.gear_char ? st.gear_char : 'N', '\0' };
    uint16_t g_col = is_shift_flash ? UI_COLOR_ACCENT_CRIT : 0xFFFF;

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

#if R56_HAS_P4_PPA
    if (g_p4_zero_copy_db && s_tacho_static_fb) {
        const int fb_idx = lcd.backBufferIndex() & 1;
        const uint8_t fb_bit = (uint8_t)(1u << fb_idx);
        uint8_t *dst_fb = (uint8_t *)canvas.getBuffer();
        tacho_buf_state_t &ps = s_prev[fb_idx];

        uint32_t t0 = micros();
        bool cold_init = ((g_tacho_buf_valid & fb_bit) == 0);
        if (cold_init) {
            if (!fast_blit_fullscreen(s_tacho_static_fb)) {
                memcpy(dst_fb, s_tacho_static_fb, (size_t)P4_LCD_WIDTH * P4_LCD_HEIGHT * 2u);
            }
            g_tacho_buf_valid |= fb_bit;
            ps.lit_last     = -1;
            ps.shift_flash  = false;
            ps.spd[0]       = '\0';
            ps.w[0]         = '\0';
            ps.w_col        = 0;
            ps.boost[0]     = '\0';
            ps.boost_col    = 0;
            ps.gear[0]      = '\0';
            ps.gear_col     = 0;
            ps.row3_sid     = 0xFF;
            ps.row3_num[0]  = '\0';
            ps.row3_unit[0] = '\0';
            ps.row3_col     = 0;
            ps.dock_mode    = -1;
        }
        uint32_t t1 = micros();
        uint32_t t2 = t1;

        int d_x0 = P4_LCD_WIDTH, d_y0 = P4_LCD_HEIGHT, d_x1 = -1, d_y1 = -1;
        if (ps.lit_last != cur_lit_last || ps.shift_flash != is_shift_flash) {
            bool need_erase = (cur_lit_last < ps.lit_last) ||
                              (ps.shift_flash != is_shift_flash && (ps.lit_last >= 35 || cur_lit_last >= 35));
            int er_x0 = P4_LCD_WIDTH, er_y0 = P4_LCD_HEIGHT, er_x1 = -1, er_y1 = -1;
            if (need_erase) {
                int e_lo = (cur_lit_last < ps.lit_last) ? (cur_lit_last + 1) : 35;
                int e_hi = ps.lit_last;
                if (ps.shift_flash != is_shift_flash) {
                    if (35 < e_lo) e_lo = 35;
                    if (cur_lit_last > e_hi) e_hi = cur_lit_last;
                }
                if (e_lo < 0) e_lo = 0;
                if (e_hi > 48) e_hi = 48;
                for (int k = e_lo; k <= e_hi + 1; k++) {
                    int xi = SX(k_tacho_pts[k].xi), yi = SY(k_tacho_pts[k].yi);
                    int xo = SX(k_tacho_pts[k].xo), yo = SY(k_tacho_pts[k].yo);
                    if (xi < er_x0) er_x0 = xi; if (xo < er_x0) er_x0 = xo;
                    if (xi > er_x1) er_x1 = xi; if (xo > er_x1) er_x1 = xo;
                    if (yi < er_y0) er_y0 = yi; if (yo < er_y0) er_y0 = yo;
                    if (yi > er_y1) er_y1 = yi; if (yo > er_y1) er_y1 = yo;
                }
                er_x0 -= 6; er_y0 -= 6; er_x1 += 6; er_y1 += 6;
                if (er_x0 < 0) er_x0 = 0;
                if (er_y0 < 0) er_y0 = 0;
                if (er_x1 >= P4_LCD_WIDTH)  er_x1 = P4_LCD_WIDTH - 1;
                if (er_y1 >= P4_LCD_HEIGHT) er_y1 = P4_LCD_HEIGHT - 1;
                copy_rect_from_static(s_tacho_static_fb, dst_fb, er_x0, er_y0, er_x1 - er_x0 + 1, er_y1 - er_y0 + 1);
                d_x0 = er_x0; d_y0 = er_y0; d_x1 = er_x1; d_y1 = er_y1;
            }

            for (int i = 0; i <= cur_lit_last; i++) {
                const tacho_ribbon_pt_t &p0 = k_tacho_pts[i];
                const tacho_ribbon_pt_t &p1 = k_tacho_pts[i + 1];
                float seg_t = p0.t;
                int p0_xi = SX(p0.xi), p0_yi = SY(p0.yi), p0_xo = SX(p0.xo), p0_yo = SY(p0.yo);
                int p1_xi = SX(p1.xi), p1_yi = SY(p1.yi), p1_xo = SX(p1.xo), p1_yo = SY(p1.yo);

                int s_x0 = p0_xi < p0_xo ? p0_xi : p0_xo;
                if (p1_xi < s_x0) s_x0 = p1_xi; if (p1_xo < s_x0) s_x0 = p1_xo;
                int s_x1 = p0_xi > p0_xo ? p0_xi : p0_xo;
                if (p1_xi > s_x1) s_x1 = p1_xi; if (p1_xo > s_x1) s_x1 = p1_xo;
                int s_y0 = p0_yi < p0_yo ? p0_yi : p0_yo;
                if (p1_yi < s_y0) s_y0 = p1_yi; if (p1_yo < s_y0) s_y0 = p1_yo;
                int s_y1 = p0_yi > p0_yo ? p0_yi : p0_yo;
                if (p1_yi > s_y1) s_y1 = p1_yi; if (p1_yo > s_y1) s_y1 = p1_yo;

                bool overlaps_erase = need_erase &&
                                      !(s_x1 < er_x0 || s_x0 > er_x1 || s_y1 < er_y0 || s_y0 > er_y1);
                bool flash_changed = (ps.shift_flash != is_shift_flash) && (seg_t >= yellow_ribbon_t);
                if (i <= ps.lit_last && !overlaps_erase && !flash_changed) {
                    continue;
                }

                if (i != 43) {
                    uint16_t fill_col = (is_shift_flash && seg_t >= yellow_ribbon_t) ? UI_COLOR_ACCENT_CRIT :
                                        ((seg_t >= redline_ribbon_t) ? 0xF800 :
                                         ((seg_t >= yellow_ribbon_t) ? 0xFFE0 : 0xDF1C));
                    canvas.fillTriangle(p0_xi, p0_yi, p0_xo, p0_yo, p1_xo, p1_yo, fill_col);
                    canvas.fillTriangle(p0_xi, p0_yi, p1_xo, p1_yo, p1_xi, p1_yi, fill_col);
                }
                if (seg_t >= 0.0f) {
                    bool is_major = false;
                    for (int n = 0; n <= 7; n++) {
                        if (fabsf(seg_t - n * k_rpm_to_ribbon) < 0.11f) { is_major = true; break; }
                    }
                    canvas.drawLine(p0_xi, p0_yi, p0_xo, p0_yo, 0x0000);
                    if (is_major) canvas.drawLine(p0_xi + 1, p0_yi, p0_xo + 1, p0_yo, 0x0000);
                }
                if (i < 43) {
                    canvas.drawLine(p0_xi, p0_yi, p1_xi, p1_yi, 0x6B6D);
                    canvas.drawLine(p0_xi, p0_yi + 1, p1_xi, p1_yi + 1, 0x2124);
                }
                if (s_x0 < d_x0) d_x0 = s_x0;
                if (s_y0 < d_y0) d_y0 = s_y0;
                if (s_x1 > d_x1) d_x1 = s_x1;
                if (s_y1 > d_y1) d_y1 = s_y1;
            }

            if (cur_lit_last >= 0 && cur_lit_last + 1 < 49) {
                const tacho_ribbon_pt_t &pn = k_tacho_pts[cur_lit_last + 1];
                if (pn.t >= 0.0f && pn.t <= redline_ribbon_t) {
                    int xi = SX(pn.xi), yi = SY(pn.yi), xo = SX(pn.xo), yo = SY(pn.yo);
                    canvas.drawLine(xi, yi, xo, yo, 0x0000);
                }
            }
            if (need_erase && er_x1 >= SX(k_tacho_pts[43].xi) - 6) {
                int p65_xi = SX(k_tacho_pts[43].xi);
                int pend_xi = SX(k_tacho_pts[48].xi);
                canvas.fillRect(p65_xi - 5, SY(122), (pend_xi - p65_xi) + 16, 6, 0xE800);
            }
            ps.lit_last    = (int8_t)cur_lit_last;
            ps.shift_flash = is_shift_flash;
        }

        uint32_t t3 = micros();
        if (d_x1 >= d_x0 && d_y1 >= d_y0) {
            canvas.setFont(UI_FONT_TITLE);
            canvas.setTextSize(1);
            canvas.setTextDatum(textdatum_t::middle_center);
            for (int n = 0; n <= 7; n++) {
                const int nx = s_num_x[n], ny = s_num_y[n];
                if (nx + 20 < d_x0 || nx - 20 > d_x1 || ny + 20 < d_y0 || ny - 20 > d_y1) {
                    continue;
                }
                char n_str[4] = { (char)('0' + n), '\0' };
                canvas.setTextColor(0x0000);
                for (int k = 0; k < 8; k++) canvas.drawString(n_str, nx + k_out_dx[k], ny + k_out_dy[k]);
                canvas.setTextColor(0xFFFF);
                canvas.drawString(n_str, nx, ny);
            }
        }

        uint32_t t4 = micros();
        canvas.setTextSize(1);
        if (strcmp(spd_buf, ps.spd) != 0) {
            if (!cold_init) copy_rect_from_static(s_tacho_static_fb, dst_fb, SX(380), SY(166), SX(136), SY(65));
            canvas.setFont(UI_FONT_NUM_LARGE);
            canvas.setTextDatum(textdatum_t::bottom_right);
            canvas.setTextColor(0xFFFF);
            canvas.drawString(spd_buf, SX(502), SY(224));
            snprintf(ps.spd, sizeof(ps.spd), "%s", spd_buf);
        }
        if (strcmp(w_buf, ps.w) != 0 || w_col != ps.w_col) {
            if (!cold_init) copy_rect_from_static(s_tacho_static_fb, dst_fb, SX(636), SY(166), SX(130), SY(65));
            canvas.setFont(UI_FONT_NUM_LARGE);
            canvas.setTextDatum(textdatum_t::bottom_right);
            canvas.setTextColor(w_col);
            canvas.drawString(w_buf, SX(756), SY(224));
            snprintf(ps.w, sizeof(ps.w), "%s", w_buf);
            ps.w_col = w_col;
        }
        if (strcmp(boost_buf, ps.boost) != 0 || b_col_inmf != ps.boost_col) {
            if (!cold_init) copy_rect_from_static(s_tacho_static_fb, dst_fb, SX(338), SY(268), SX(178), SY(65));
            canvas.setFont(UI_FONT_NUM_LARGE);
            canvas.setTextDatum(textdatum_t::bottom_right);
            canvas.setTextColor(b_col_inmf);
            canvas.drawString(boost_buf, SX(502), SY(326));
            snprintf(ps.boost, sizeof(ps.boost), "%s", boost_buf);
            ps.boost_col = b_col_inmf;
        }
        if (strcmp(g_str, ps.gear) != 0 || g_col != ps.gear_col) {
            if (!cold_init) copy_rect_from_static(s_tacho_static_fb, dst_fb, SX(640), SY(244), SX(126), SY(89));
            canvas.setFont(UI_FONT_NUM_HERO);
            canvas.setTextDatum(textdatum_t::bottom_right);
            canvas.setTextColor(g_col);
            canvas.drawString(g_str, SX(754), SY(326));
            snprintf(ps.gear, sizeof(ps.gear), "%s", g_str);
            ps.gear_col = g_col;
        }
        if (b_sid != ps.row3_sid) {
            if (!cold_init) copy_rect_from_static(s_tacho_static_fb, dst_fb, SX(302), SY(348), SX(182), SY(45));
            canvas.setFont(UI_FONT_TITLE);
            canvas.setTextDatum(textdatum_t::middle_center);
            canvas.setTextColor(0xFFFF);
            canvas.drawString(k_sensor_short_names[b_sid], SX(392), SY(372));
            ps.row3_sid = b_sid;
        }
        if (strcmp(b_num_str, ps.row3_num) != 0 || strcmp(b_unit_str, ps.row3_unit) != 0 || b_col != ps.row3_col) {
            if (!cold_init) copy_rect_from_static(s_tacho_static_fb, dst_fb, SX(520), SY(347), SX(246), SY(46));
            canvas.setFont(UI_FONT_NUM_MED);
            canvas.setTextDatum(textdatum_t::bottom_right);
            canvas.setTextColor(b_col);
            canvas.drawString(b_num_str, SX(700), SY(390));
            canvas.setFont(UI_FONT_UI);
            canvas.setTextDatum(textdatum_t::bottom_left);
            canvas.setTextColor(0xCE79);
            canvas.drawString(b_unit_str, SX(706), SY(386));
            snprintf(ps.row3_num, sizeof(ps.row3_num), "%s", b_num_str);
            snprintf(ps.row3_unit, sizeof(ps.row3_unit), "%s", b_unit_str);
            ps.row3_col = b_col;
        }
        if (ps.dock_mode != (int)g_screen_mode || ps.dock_alert != st.n14_alert_code ||
            ps.dock_health != st.n14_health_score || ps.dock_sd_ready != st.sd_ready ||
            ps.dock_sd_rec != st.sd_recording || ps.dock_sd_rows != st.sd_logged_rows) {
            draw_bottom_dock_only(st);
            ps.dock_mode     = (int)g_screen_mode;
            ps.dock_alert    = st.n14_alert_code;
            ps.dock_health   = st.n14_health_score;
            ps.dock_sd_ready = st.sd_ready;
            ps.dock_sd_rec   = st.sd_recording;
            ps.dock_sd_rows  = st.sd_logged_rows;
        }

        uint32_t t5 = micros();
        g_prof_fill_us = t1 - t0;
        g_prof_chk_us  = t2 - t1;
        g_prof_rib_us  = t3 - t2;
        g_prof_num_us  = t4 - t3;
        g_prof_dig_us  = t5 - t4;
        return;
    }
#endif

    // Fallback full render path when zero-copy/PPA is unavailable
    uint32_t t0 = micros();
    fast_fill_screen(0x0000);
    const int chk_x0 = SX(284), chk_y0 = SY(136);
    const int chk_x1 = SX(760), chk_y1 = SY(394);
    for (int y = chk_y0; y < chk_y1; y += 8) {
        for (int x = chk_x0; x < chk_x1; x += 8) {
            canvas.fillRect(x, y, 3, 3, 0x1082);
            canvas.fillRect(x + 4, y + 4, 3, 3, 0x1082);
        }
    }
    uint32_t t1 = micros();
    uint32_t t2 = t1;
    for (int i = 0; i < 49; i++) {
        const tacho_ribbon_pt_t &p0 = k_tacho_pts[i];
        const tacho_ribbon_pt_t &p1 = k_tacho_pts[i + 1];
        float seg_t = p0.t;
        bool is_lit = (seg_t < 0.0f) || (cur_ribbon_t > seg_t);
        bool is_red_marker = (i == 43);
        int p0_xi = SX(p0.xi), p0_yi = SY(p0.yi), p0_xo = SX(p0.xo), p0_yo = SY(p0.yo);
        int p1_xi = SX(p1.xi), p1_yi = SY(p1.yi), p1_xo = SX(p1.xo), p1_yo = SY(p1.yo);
        if (is_lit || is_red_marker) {
            uint16_t fill_col = is_red_marker ? 0xE800 :
                                ((is_shift_flash && seg_t >= yellow_ribbon_t) ? UI_COLOR_ACCENT_CRIT :
                                 (seg_t >= redline_ribbon_t) ? 0xF800 :
                                 (seg_t >= yellow_ribbon_t)  ? 0xFFE0 : 0xDF1C);
            canvas.fillTriangle(p0_xi, p0_yi, p0_xo, p0_yo, p1_xo, p1_yo, fill_col);
            canvas.fillTriangle(p0_xi, p0_yi, p1_xo, p1_yo, p1_xi, p1_yi, fill_col);
        }
        if (seg_t >= 0.0f) {
            bool is_major = false;
            for (int n = 0; n <= 7; n++) {
                if (fabsf(seg_t - n * k_rpm_to_ribbon) < 0.11f) { is_major = true; break; }
            }
            if (is_lit || seg_t <= redline_ribbon_t) {
                canvas.drawLine(p0_xi, p0_yi, p0_xo, p0_yo, 0x0000);
                if (is_major) canvas.drawLine(p0_xi + 1, p0_yi, p0_xo + 1, p0_yo, 0x0000);
            } else if ((i % 2 == 1) || is_major) {
                uint16_t tcol = is_major ? 0xCE79 : 0x632C;
                canvas.drawLine(p0_xi, p0_yi, p0_xo, p0_yo, tcol);
                if (is_major) canvas.drawLine(p0_xi + 1, p0_yi, p0_xo + 1, p0_yo, tcol);
            }
        }
    }
    int p65_xi = SX(k_tacho_pts[43].xi);
    int pend_xi = SX(k_tacho_pts[48].xi);
    canvas.fillRect(p65_xi - 5, SY(122), (pend_xi - p65_xi) + 16, 6, 0xE800);
    for (int i = 0; i < 43; i++) {
        canvas.drawLine(SX(k_tacho_pts[i].xi), SY(k_tacho_pts[i].yi), SX(k_tacho_pts[i+1].xi), SY(k_tacho_pts[i+1].yi), 0x6B6D);
        canvas.drawLine(SX(k_tacho_pts[i].xi), SY(k_tacho_pts[i].yi) + 1, SX(k_tacho_pts[i+1].xi), SY(k_tacho_pts[i+1].yi) + 1, 0x2124);
    }
    uint32_t t3 = micros();
    canvas.setFont(UI_FONT_TITLE);
    canvas.setTextSize(1);
    canvas.setTextDatum(textdatum_t::middle_center);
    for (int n = 0; n <= 7; n++) {
        char n_str[4] = { (char)('0' + n), '\0' };
        canvas.setTextColor(0x0000);
        for (int k = 0; k < 8; k++) canvas.drawString(n_str, s_num_x[n] + k_out_dx[k], s_num_y[n] + k_out_dy[k]);
        canvas.setTextColor(0xFFFF);
        canvas.drawString(n_str, s_num_x[n], s_num_y[n]);
    }
    canvas.setFont(UI_FONT_UI);
    canvas.setTextDatum(textdatum_t::top_left);
    canvas.setTextColor(0xFFFF);
    canvas.drawString("x1000", SX(46), SY(356));
    canvas.drawString("RPM",   SX(46), SY(374));
    uint32_t t4 = micros();
    canvas.fillRect(SX(278), SY(232), SX(490), 2, 0xAD55);
    canvas.fillRect(SX(278), SY(334), SX(490), 2, 0xAD55);
    canvas.setFont(UI_FONT_TITLE);
    canvas.setTextColor(0xFFFF);
    canvas.drawString("SPEED",    SX(292), SY(138));
    canvas.drawString("WATER T.", SX(538), SY(138));
    canvas.drawString("IN-MF.P.", SX(292), SY(240));
    canvas.drawString("GEAR",     SX(542), SY(240));
    canvas.setFont(UI_FONT_UI);
    canvas.setTextColor(0xCE79);
    canvas.drawString("km/h",    SX(436), SY(144));
    canvas.drawString("C",       SX(730), SY(144));
    canvas.drawString("x100kPa", SX(436), SY(246));
    canvas.fillTriangle(SX(296), SY(346), SX(486), SY(346), SX(504), SY(394), 0x4228);
    canvas.fillTriangle(SX(296), SY(346), SX(504), SY(394), SX(278), SY(394), 0x4228);
    canvas.fillRect(SX(514), SY(344), SX(254), 2, 0x4228);
    canvas.fillRect(SX(278), SY(394), SX(490), 3, 0x6B6D);
    canvas.setFont(UI_FONT_NUM_LARGE);
    canvas.setTextDatum(textdatum_t::bottom_right);
    canvas.setTextColor(0xFFFF);
    canvas.drawString(spd_buf, SX(502), SY(224));
    canvas.setTextColor(w_col);
    canvas.drawString(w_buf, SX(756), SY(224));
    canvas.setTextColor(b_col_inmf);
    canvas.drawString(boost_buf, SX(502), SY(326));
    canvas.setFont(UI_FONT_NUM_HERO);
    canvas.setTextColor(g_col);
    canvas.drawString(g_str, SX(754), SY(326));
    canvas.setFont(UI_FONT_TITLE);
    canvas.setTextDatum(textdatum_t::middle_center);
    canvas.setTextColor(0xFFFF);
    canvas.drawString(k_sensor_short_names[b_sid], SX(392), SY(372));
    canvas.setFont(UI_FONT_NUM_MED);
    canvas.setTextDatum(textdatum_t::bottom_right);
    canvas.setTextColor(b_col);
    canvas.drawString(b_num_str, SX(700), SY(390));
    canvas.setFont(UI_FONT_UI);
    canvas.setTextDatum(textdatum_t::bottom_left);
    canvas.setTextColor(0xCE79);
    canvas.drawString(b_unit_str, SX(706), SY(386));
    draw_bottom_dock_only(st);
    uint32_t t5 = micros();
    g_prof_fill_us = t1 - t0;
    g_prof_chk_us  = t2 - t1;
    g_prof_rib_us  = t3 - t2;
    g_prof_num_us  = t4 - t3;
    g_prof_dig_us  = t5 - t4;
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

    canvas.setFont(UI_FONT_UI);
    canvas.setTextDatum(textdatum_t::top_left);
    canvas.setTextColor(0xFFFF);
    canvas.drawString(k_sensor_short_names[sid], xL, yTitle);

    canvas.setTextDatum(textdatum_t::top_right);
    canvas.setTextColor(0xCE79);
    canvas.drawString(unit_str, xR, yTitle);

    canvas.setFont(UI_FONT_NUM_LARGE);
    canvas.setTextDatum(textdatum_t::bottom_right);
    canvas.setTextColor(v_col);
    canvas.drawString(num_str, xR, yVal);
}

// ============================================================================
// STREET 2 (Defi DSDF Layout): 3-Column Street Grid Display (1024x600)
// ============================================================================
static void draw_street_multi_view(const r56_meter_state_t &st, uint32_t now_ms) {
    fast_fill_screen(0x0000);

    bool is_shift_flash = (st.rpm >= R56_SHIFT_RPM_RED_FLASH) && ((now_ms / 65) % 2 == 0);

    canvas.fillRect(SX(44), SY(132), SX(712), 2, 0x9CD3);
    canvas.fillRect(SX(44), SY(236), SX(712), 2, 0x9CD3);
    canvas.fillRect(SX(44), SY(340), SX(712), 2, 0x9CD3);

    const int c1L = SX(48),  c1R = SX(256);
    const int c2L = SX(292), c2R = SX(504);
    const int c3L = SX(540), c3R = SX(752);

    // --- ROW 1: WATER T. (Fixed) | Slot 0 | Slot 1 ---
    canvas.setFont(UI_FONT_UI);
    canvas.setTextDatum(textdatum_t::top_left);
    canvas.setTextColor(0xFFFF);
    canvas.drawString("WATER T.", c1L, SY(42));
    canvas.setTextDatum(textdatum_t::top_right);
    canvas.setTextColor(0xCE79);
    canvas.drawString("C", c1R, SY(42));

    uint16_t w_col = (st.coolant_c >= R56_WARN_COOLANT_CRIT_C) ? UI_COLOR_ACCENT_CRIT :
                     ((st.coolant_c >= R56_WARN_COOLANT_WARN_C) ? 0xFFE0 : 0xFFFF);
    char w_buf[16];
    snprintf(w_buf, sizeof(w_buf), "%3.0f", st.coolant_c);
    canvas.setFont(UI_FONT_NUM_LARGE);
    canvas.setTextDatum(textdatum_t::bottom_right);
    canvas.setTextColor(w_col);
    canvas.drawString(w_buf, c1R, SY(124));

    draw_street_multi_custom_cell(st, c2L, c2R, SY(42), SY(124), g_street_multi_slots[0]);
    draw_street_multi_custom_cell(st, c3L, c3R, SY(42), SY(124), g_street_multi_slots[1]);

    // --- ROW 2: IN-MF.P. (Fixed) | GEAR (Fixed) | Slot 2 ---
    canvas.setFont(UI_FONT_UI);
    canvas.setTextDatum(textdatum_t::top_left);
    canvas.setTextColor(0xFFFF);
    canvas.drawString("IN-MF.P.", c1L, SY(146));
    canvas.setTextDatum(textdatum_t::top_right);
    canvas.setTextColor(0xCE79);
    canvas.drawString("x100kPa", c1R, SY(146));

    uint16_t b_col_inmf = (st.boost_bar >= R56_WARN_BOOST_CRIT_BAR) ? UI_COLOR_ACCENT_CRIT :
                          ((st.boost_bar >= R56_WARN_BOOST_WARN_BAR) ? 0xFFE0 : 0xFFFF);
    char boost_buf[16];
    snprintf(boost_buf, sizeof(boost_buf), "%5.2f", st.boost_bar);
    canvas.setFont(UI_FONT_NUM_LARGE);
    canvas.setTextDatum(textdatum_t::bottom_right);
    canvas.setTextColor(b_col_inmf);
    canvas.drawString(boost_buf, c1R, SY(228));

    canvas.setFont(UI_FONT_UI);
    canvas.setTextDatum(textdatum_t::top_left);
    canvas.setTextColor(0xFFFF);
    canvas.drawString("GEAR", c2L, SY(146));

    char g_str[4] = { st.gear_char ? st.gear_char : 'N', '\0' };
    canvas.setFont(UI_FONT_NUM_HERO);
    canvas.setTextDatum(textdatum_t::bottom_right);
    canvas.setTextColor(is_shift_flash ? UI_COLOR_ACCENT_CRIT : 0xFFFF);
    canvas.drawString(g_str, c2R, SY(228));

    draw_street_multi_custom_cell(st, c3L, c3R, SY(146), SY(228), g_street_multi_slots[2]);

    // --- ROW 3: OIL T. (Fixed) | Slot 3 | G-SPEED km/h (Fixed) ---
    canvas.setFont(UI_FONT_UI);
    canvas.setTextDatum(textdatum_t::top_left);
    canvas.setTextColor(0xFFFF);
    canvas.drawString("OIL T.", c1L, SY(250));
    canvas.setTextDatum(textdatum_t::top_right);
    canvas.setTextColor(0xCE79);
    canvas.drawString("C", c1R, SY(250));

    uint16_t o_col = (st.oil_c >= R56_WARN_OIL_CRIT_C) ? UI_COLOR_ACCENT_CRIT :
                     ((st.oil_c >= R56_WARN_OIL_WARN_C) ? 0xFFE0 : 0xFFFF);
    char o_buf[16];
    snprintf(o_buf, sizeof(o_buf), "%3.0f", st.oil_c);
    canvas.setFont(UI_FONT_NUM_LARGE);
    canvas.setTextDatum(textdatum_t::bottom_right);
    canvas.setTextColor(o_col);
    canvas.drawString(o_buf, c1R, SY(332));

    draw_street_multi_custom_cell(st, c2L, c2R, SY(250), SY(332), g_street_multi_slots[3]);

    canvas.setFont(UI_FONT_UI);
    canvas.setTextDatum(textdatum_t::top_left);
    canvas.setTextColor(0xFFFF);
    canvas.drawString("G-SPEED", c3L, SY(250));
    canvas.setTextDatum(textdatum_t::top_right);
    canvas.setTextColor(0xCE79);
    canvas.drawString("km/h", c3R, SY(250));

    char spd_buf[16];
    snprintf(spd_buf, sizeof(spd_buf), "%3.0f", st.speed_kmh);
    canvas.setFont(UI_FONT_NUM_LARGE);
    canvas.setTextDatum(textdatum_t::bottom_right);
    canvas.setTextColor(0xFFFF);
    canvas.drawString(spd_buf, c3R, SY(332));

    // --- ROW 4: Bottom Custom Slot 4 ---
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

    canvas.fillTriangle(SX(308), SY(354), SX(484), SY(354), SX(500), SY(396), 0x39E7);
    canvas.fillTriangle(SX(308), SY(354), SX(500), SY(396), SX(292), SY(396), 0x39E7);
    canvas.setFont(UI_FONT_TITLE);
    canvas.setTextDatum(textdatum_t::middle_center);
    canvas.setTextColor(0xFFFF);
    canvas.drawString(k_sensor_short_names[b_sid], SX(396), SY(376));

    canvas.fillRect(SX(510), SY(352), SX(244), 2, 0x4228);
    canvas.fillRect(SX(292), SY(396), SX(462), 2, 0x6B6D);

    canvas.setFont(UI_FONT_NUM_MED);
    canvas.setTextDatum(textdatum_t::bottom_right);
    canvas.setTextColor(b_col);
    canvas.drawString(b_num_str, SX(698), SY(393));

    canvas.setFont(UI_FONT_UI);
    canvas.setTextDatum(textdatum_t::bottom_left);
    canvas.setTextColor(0xCE79);
    canvas.drawString(b_unit_str, SX(704), SY(389));

    draw_bottom_dock_only(st);
}

// ============================================================================
// MODE 3: SPORT 2x3 MATRIX VIEW (1024x600)
// ============================================================================
static void draw_sport_matrix_view(const r56_meter_state_t &st, uint32_t now_ms) {
    (void)now_ms;
    fast_fill_screen(UI_COLOR_BG_DARK);
    draw_bottom_dock_only(st);

    const int col1_x = 28, col2_x = 524;
    const int row1_y = 14, row2_y = 184, row3_y = 354;
    const int cell_w = 472, cell_h = 158;

    draw_custom_sensor_cell(col1_x, row1_y, cell_w, cell_h, st, g_sport_slots[0]);
    draw_custom_sensor_cell(col2_x, row1_y, cell_w, cell_h, st, g_sport_slots[1]);
    draw_custom_sensor_cell(col1_x, row2_y, cell_w, cell_h, st, g_sport_slots[2]);
    draw_custom_sensor_cell(col2_x, row2_y, cell_w, cell_h, st, g_sport_slots[3]);
    draw_custom_sensor_cell(col1_x, row3_y, cell_w, cell_h, st, g_sport_slots[4]);
    draw_custom_sensor_cell(col2_x, row3_y, cell_w, cell_h, st, g_sport_slots[5]);
}

// ============================================================================
// MODE 4: ENLARGED 3-POD ANALOG GAUGE VIEW (r=160 on 1024x600)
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

static constexpr int kAnalogPodXs[3] = { 176, 512, 848 };
static constexpr int kAnalogPodCy    = 176;
static constexpr int kAnalogPodR     = 158;
static constexpr int kAnalogCardXs[4] = { 28, 273, 518, 764 };
static constexpr int kAnalogCardY    = 356;
static constexpr int kAnalogCardW    = 232;
static constexpr int kAnalogCardH    = 156;

static float s_analog_arc_cos[36],  s_analog_arc_sin[36];
static float s_analog_tick_cos[31], s_analog_tick_sin[31];
static bool  s_analog_lut_init = false;

static void ensure_analog_trig_lut() {
    if (s_analog_lut_init) return;
    s_analog_lut_init = true;
    const float start_rad = 135.0f * (PI / 180.0f);
    const float span_rad  = 270.0f * (PI / 180.0f);
    for (int s = 0; s < 36; s++) {
        float a_mid = start_rad + ((s + 0.5f) / 36.0f) * span_rad;
        s_analog_arc_cos[s] = cosf(a_mid);
        s_analog_arc_sin[s] = sinf(a_mid);
    }
    for (int i = 0; i <= 30; i++) {
        float ang = start_rad + ((float)i / 30.0f) * span_rad;
        s_analog_tick_cos[i] = cosf(ang);
        s_analog_tick_sin[i] = sinf(ang);
    }
}

static void draw_analog_static_scene(LovyanGFX &dst, const r56_meter_state_t &st) {
    ensure_analog_trig_lut();
    dst.fillScreen(UI_COLOR_BG_DARK);

    const float start_rad = 135.0f * (PI / 180.0f);
    const float span_rad  = 270.0f * (PI / 180.0f);
    const int r = kAnalogPodR, cy = kAnalogPodCy;

    for (int p = 0; p < 3; p++) {
        int cx = kAnalogPodXs[p];
        uint8_t sensor_id = g_analog_slots[p];
        char val_str[24], peak_str[24];
        float cur_val, peak_val, min_val, max_val, warn_t, crit_t;
        uint16_t base_col, mid_col;
        get_sensor_display_params(st, sensor_id, val_str, sizeof(val_str), peak_str, sizeof(peak_str),
                                  &cur_val, &peak_val, &min_val, &max_val, &warn_t, &crit_t, &base_col, &mid_col);

        // Deep pod bezel & matte dial face (rendered once, never per-frame)
        dst.fillCircle(cx, cy, r + 6, UI_COLOR_CARD_BG);
        dst.drawCircle(cx, cy, r + 6, UI_COLOR_CARD_BORDER);
        dst.drawCircle(cx, cy, r + 1, UI_COLOR_BAR_TRACK);
        dst.fillCircle(cx, cy, r, UI_COLOR_DIAL_FACE);

        // Unlit outer 36-segment LED track
        for (int s = 0; s < 36; s++) {
            float s_frac = (s + 0.5f) / 36.0f;
            float s_val  = min_val + s_frac * (max_val - min_val);
            uint16_t scol = (s_val >= crit_t) ? 0x4000 : UI_COLOR_BAR_TRACK;
            int ax0 = cx + (int)(s_analog_arc_cos[s] * (r - 14));
            int ay0 = cy + (int)(s_analog_arc_sin[s] * (r - 14));
            int ax1 = cx + (int)(s_analog_arc_cos[s] * (r - 4));
            int ay1 = cy + (int)(s_analog_arc_sin[s] * (r - 4));
            dst.drawLine(ax0, ay0, ax1, ay1, scol);
            dst.drawLine(ax0 + 1, ay0, ax1 + 1, ay1, scol);
        }

        // 270-degree Scale Ticks (30 ticks)
        for (int i = 0; i <= 30; i++) {
            float frac = (float)i / 30.0f;
            bool major = (i % 5 == 0);
            float tval = min_val + frac * (max_val - min_val);
            uint16_t tcol = (tval >= crit_t) ? UI_COLOR_ACCENT_CRIT : ((tval >= warn_t) ? UI_COLOR_ACCENT_WARN : (major ? UI_COLOR_TEXT_PRIMARY : UI_COLOR_TEXT_DIM));
            int r_out = r - 18;
            int r_in  = major ? (r - 32) : (r - 25);
            int x0 = cx + (int)(s_analog_tick_cos[i] * r_in),  y0 = cy + (int)(s_analog_tick_sin[i] * r_in);
            int x1 = cx + (int)(s_analog_tick_cos[i] * r_out), y1 = cy + (int)(s_analog_tick_sin[i] * r_out);
            dst.drawLine(x0, y0, x1, y1, tcol);
            if (major) {
                dst.drawLine(x0 + 1, y0, x1 + 1, y1, tcol);
            }
        }

        // Scale Tick Numbers
        ScaleTickInfo s_ticks[5];
        uint8_t tick_count = get_sensor_scale_ticks(sensor_id, s_ticks);
        dst.setFont(UI_FONT_COMPACT);
        dst.setTextSize(1);
        dst.setTextDatum(textdatum_t::middle_center);
        for (uint8_t t = 0; t < tick_count; t++) {
            float tnorm = (s_ticks[t].val - min_val) / (max_val - min_val);
            if (tnorm < 0.0f) tnorm = 0.0f;
            if (tnorm > 1.0f) tnorm = 1.0f;
            float tang = start_rad + tnorm * span_rad;
            int tx = cx + (int)(cosf(tang) * (r - 45));
            int ty = cy + (int)(sinf(tang) * (r - 45));
            dst.setTextColor(s_ticks[t].val >= crit_t ? UI_COLOR_ACCENT_CRIT : (s_ticks[t].val >= warn_t ? UI_COLOR_ACCENT_WARN : UI_COLOR_TEXT_MUTED));
            dst.drawString(s_ticks[t].label, tx, ty);
        }

        // Center disc outline
        dst.drawCircle(cx, cy, r - 58, UI_COLOR_BAR_TRACK);
    }

    // Bottom card containers & empty progress tracks
    int bar_w = kAnalogCardW - 36;
    for (int i = 0; i < 4; i++) {
        int bx = kAnalogCardXs[i];
        dst.fillRoundRect(bx, kAnalogCardY, kAnalogCardW, kAnalogCardH, 8, UI_COLOR_CARD_BG);
        dst.drawRoundRect(bx, kAnalogCardY, kAnalogCardW, kAnalogCardH, 8, UI_COLOR_CARD_BORDER);
        dst.fillRoundRect(bx + 20, kAnalogCardY + 128, bar_w, 12, 4, UI_COLOR_BAR_TRACK);
    }
}

static void draw_circular_analog_gauge_dynamic(int cx, int cy, int r, const r56_meter_state_t &st, uint8_t sensor_id) {
    ensure_analog_trig_lut();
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

    if (is_crit || is_warn) {
        canvas.drawCircle(cx, cy, r + 6, active_col);
    }

    const float start_rad = 135.0f * (PI / 180.0f);
    const float span_rad  = 270.0f * (PI / 180.0f);

    // Continuous Micro-Step Needle Damping (60fps fluid sweep)
    static float s_gauge_smooth[SENS_COUNT] = { 0 };
    static bool  s_gauge_init[SENS_COUNT] = { false };
    uint8_t sid = sensor_id % SENS_COUNT;
    if (!s_gauge_init[sid]) {
        s_gauge_smooth[sid] = cur_val;
        s_gauge_init[sid] = true;
    }

    float smooth_k = (sensor_id == SENS_RPM || sensor_id == SENS_BOOST || sensor_id == SENS_ACCEL || sensor_id == SENS_BRAKE) ? 0.35f : 0.20f;
    s_gauge_smooth[sid] += (cur_val - s_gauge_smooth[sid]) * smooth_k;
    float needle_val = s_gauge_smooth[sid];

    // Lit outer segmented LED bar ring (unlit track already in static FB)
    const int num_arc_segs = 36;
    float needle_norm = (needle_val - min_val) / (max_val - min_val);
    if (needle_norm < 0.0f) needle_norm = 0.0f;
    if (needle_norm > 1.0f) needle_norm = 1.0f;
    int active_segs = (int)roundf(needle_norm * num_arc_segs);

    for (int s = 0; s < active_segs; s++) {
        float s_frac = (s + 0.5f) / num_arc_segs;
        float s_val  = min_val + s_frac * (max_val - min_val);
        bool z_crit  = (s_val >= crit_t);
        bool z_warn  = (!z_crit && s_val >= warn_t);
        uint16_t scol = z_crit ? UI_COLOR_ACCENT_CRIT : (z_warn ? UI_COLOR_ACCENT_WARN : base_col);
        int ax0 = cx + (int)(s_analog_arc_cos[s] * (r - 14));
        int ay0 = cy + (int)(s_analog_arc_sin[s] * (r - 14));
        int ax1 = cx + (int)(s_analog_arc_cos[s] * (r - 4));
        int ay1 = cy + (int)(s_analog_arc_sin[s] * (r - 4));
        canvas.drawLine(ax0, ay0, ax1, ay1, scol);
        canvas.drawLine(ax0 + 1, ay0, ax1 + 1, ay1, scol);
    }

    // Peak Hold Outer Rim Marker Dot
    float p_norm = (peak_val - min_val) / (max_val - min_val);
    if (p_norm < 0.0f) p_norm = 0.0f;
    if (p_norm > 1.0f) p_norm = 1.0f;
    float p_ang = start_rad + p_norm * span_rad;
    canvas.fillCircle(cx + (int)(cosf(p_ang) * (r - 20)), cy + (int)(sinf(p_ang) * (r - 20)), 4, UI_COLOR_ACCENT_WARN);

    // Clean Single Red Pointer Needle (no trail)
    float n_ang  = start_rad + needle_norm * span_rad;
    float perp   = n_ang + (PI * 0.5f);
    int tip_x    = cx + (int)(cosf(n_ang) * (r - 16));
    int tip_y    = cy + (int)(sinf(n_ang) * (r - 16));
    int base_x   = cx + (int)(cosf(n_ang) * (r - 44));
    int base_y   = cy + (int)(sinf(n_ang) * (r - 44));
    int w_dx     = (int)(cosf(perp) * 5.0f);
    int w_dy     = (int)(sinf(perp) * 5.0f);
    canvas.fillTriangle(tip_x, tip_y, base_x + w_dx, base_y + w_dy, base_x - w_dx, base_y - w_dy, UI_COLOR_ACCENT_CRIT);

    // Center Display Title + 7-Segment LED Readout + Peak
    canvas.setFont(UI_FONT_UI);
    canvas.setTextSize(1);
    canvas.setTextDatum(textdatum_t::middle_center);
    canvas.setTextColor(active_col);
    canvas.drawString(k_sensor_short_names[sensor_id % SENS_COUNT], cx, cy - 44);
    canvas.fillRoundRect(cx - 30, cy - 30, 60, 2, 1, active_col);

    int d_len = strlen(num_str);
    int dw = (d_len >= 4) ? 19 : 25;
    int dh = (d_len >= 4) ? 42 : 50;
    draw_7seg_readout(cx, cy + 4, num_str, unit_str, dw, dh, active_col, base_col);

    canvas.setFont(UI_FONT_UI);
    canvas.setTextSize(1);
    canvas.setTextDatum(textdatum_t::middle_center);
    canvas.setTextColor(UI_COLOR_TEXT_MUTED);
    canvas.drawString(peak_str, cx, cy + 52);
}

static void draw_analog_gauges_view(const r56_meter_state_t &st, uint32_t now_ms) {
    (void)now_ms;
    static uint8_t *s_analog_static_fb  = nullptr;
    static uint8_t  s_cached_slots[3]   = { 0xFF, 0xFF, 0xFF };
    static bool     s_alloc_tried       = false;
    const size_t    fb_bytes            = (size_t)P4_LCD_WIDTH * P4_LCD_HEIGHT * 2u;

    if (!s_alloc_tried) {
        s_alloc_tried = true;
        s_analog_static_fb = (uint8_t *)heap_caps_aligned_alloc(64, fb_bytes, MALLOC_CAP_SPIRAM);
    }

    bool slots_changed = (s_cached_slots[0] != g_analog_slots[0] ||
                          s_cached_slots[1] != g_analog_slots[1] ||
                          s_cached_slots[2] != g_analog_slots[2]);

    if (s_analog_static_fb) {
        if (slots_changed) {
            for (int i = 0; i < 3; i++) s_cached_slots[i] = g_analog_slots[i];
            LGFX_Sprite spr(&lcd);
            spr.setColorDepth(lgfx::color_depth_t::rgb565_nonswapped);
            spr.setBuffer(s_analog_static_fb, P4_LCD_WIDTH, P4_LCD_HEIGHT, 0);
            draw_analog_static_scene(spr, st);
            esp_cache_msync(s_analog_static_fb, fb_bytes,
                            ESP_CACHE_MSYNC_FLAG_DIR_C2M |
                            ESP_CACHE_MSYNC_FLAG_INVALIDATE |
                            ESP_CACHE_MSYNC_FLAG_TYPE_DATA);
        }
        if (!fast_blit_fullscreen(s_analog_static_fb)) {
            void *dst_fb = canvas.getBuffer();
            if (dst_fb) {
                memcpy(dst_fb, s_analog_static_fb, fb_bytes);
            } else {
                draw_analog_static_scene(canvas, st);
            }
        }
    } else {
        draw_analog_static_scene(canvas, st);
    }

    draw_bottom_dock_only(st);

    for (int p = 0; p < 3; p++) {
        draw_circular_analog_gauge_dynamic(kAnalogPodXs[p], kAnalogPodCy, kAnalogPodR, st, g_analog_slots[p]);
    }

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

    int bar_w = kAnalogCardW - 36;
    for (int i = 0; i < 4; i++) {
        int bx = kAnalogCardXs[i], by = kAnalogCardY;
        canvas.fillRoundRect(bx + 6, by + 12, 5, kAnalogCardH - 24, 2, cards[i].col);

        canvas.setFont(UI_FONT_UI);
        canvas.setTextSize(1);
        canvas.setTextDatum(textdatum_t::top_left);
        canvas.setTextColor(cards[i].col);
        canvas.drawString(cards[i].name, bx + 20, by + 14);

        canvas.setTextColor(UI_COLOR_TEXT_MUTED);
        canvas.drawString(cards[i].sub, bx + 20, by + 38);

        canvas.setFont(UI_FONT_NUM_MED);
        canvas.setTextSize(1);
        canvas.setTextColor(cards[i].col);
        canvas.drawString(cards[i].val, bx + 20, by + 68);

        int nw = canvas.textWidth(cards[i].val);
        canvas.setFont(UI_FONT_UI);
        canvas.drawString(cards[i].unit, bx + 26 + nw, by + 80);

        float n = cards[i].norm;
        if (n < 0.0f) n = 0.0f;
        if (n > 1.0f) n = 1.0f;
        int fill_w = (int)roundf(n * bar_w);
        if (fill_w > 0) {
            canvas.fillRoundRect(bx + 20, by + 128, fill_w, 12, 4, cards[i].col);
        }
    }
}

// ============================================================================
// MODE 5: CHASSIS & 4-WHEEL SPEED + G-FORCE MONITOR (1024x600)
// ============================================================================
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

    canvas.fillRoundRect(wx, wy, 62, 110, 8, tire_fill);
    canvas.drawRoundRect(wx, wy, 62, 110, 8, tire_border);

    char w_buf[16];
    snprintf(w_buf, sizeof(w_buf), "%s:%.0f", label, w_kmh);
    canvas.setFont(UI_FONT_UI);
    canvas.setTextSize(1);
    canvas.setTextDatum(textdatum_t::bottom_center);
    canvas.setTextColor(UI_COLOR_TEXT_MUTED);
    canvas.drawString(w_buf, wx + 31, wy - 6);
}

static void project_3d_r56_pt(float x, float y, float z, float roll_rad, float pitch_rad, float yaw_rad, int cx, int cy, int *out_x, int *out_y) {
    // Rotate around Z (Roll: x=lateral, y=vertical, z=longitudinal)
    float cr = cosf(roll_rad), sr = sinf(roll_rad);
    float x1 = x * cr - y * sr;
    float y1 = x * sr + y * cr;
    float z1 = z;

    // Rotate around X (Pitch)
    float cp = cosf(pitch_rad), sp = sinf(pitch_rad);
    float x2 = x1;
    float y2 = y1 * cp - z1 * sp;
    float z2 = y1 * sp + z1 * cp;

    // Rotate around Y (Yaw + 3/4 Elevated Camera View Angle)
    float cy_a = cosf(yaw_rad), sy_a = sinf(yaw_rad);
    float x3 = x2 * cy_a + z2 * sy_a;
    float y3 = y2;
    float z3 = -x2 * sy_a + z2 * cy_a;

    // Camera tilt down (~24 deg top-down 3/4 view): farther +Z rises on screen (+yp)
    const float cam_tilt = 0.42f;
    float ct = cosf(cam_tilt), st = sinf(cam_tilt);
    float yp = y3 * ct + z3 * st;
    float zp = -y3 * st + z3 * ct;

    float fov = 290.0f / (380.0f + zp);
    *out_x = cx + (int)roundf(x3 * fov);
    *out_y = cy - (int)roundf(yp * fov);
}

static void draw_3d_line(float x0, float y0, float z0, float x1, float y1, float z1,
                         float r_rad, float p_rad, float y_rad, int cx, int cy, uint16_t col) {
    int sx0, sy0, sx1, sy1;
    project_3d_r56_pt(x0, y0, z0, r_rad, p_rad, y_rad, cx, cy, &sx0, &sy0);
    project_3d_r56_pt(x1, y1, z1, r_rad, p_rad, y_rad, cx, cy, &sx1, &sy1);
    canvas.drawLine(sx0, sy0, sx1, sy1, col);
}

static void draw_chassis_wheels_view(const r56_meter_state_t &st, uint32_t now_ms) {
    (void)now_ms;
    fast_fill_screen(UI_COLOR_BG_DARK);
    draw_bottom_dock_only(st);

    // Left Panel: 3D Wireframe MINI R56 Attitude & 4-Wheel Slip Monitor (x=28, y=14, w=472, h=498)
    draw_frosted_glass_card(28, 14, 472, 498, UI_COLOR_BOOST_CYAN, st.dsc_active);

    canvas.setFont(UI_FONT_UI);
    canvas.setTextSize(1);
    canvas.setTextDatum(textdatum_t::top_left);
    canvas.setTextColor(UI_COLOR_BOOST_CYAN);
    canvas.drawString("3D WIREFRAME R56 ATTITUDE & 4W GRIP", 48, 28);

    int cx = 264, cy = 246;
    float roll_deg  = -st.lat_g * 7.5f;
    if (roll_deg > 12.0f) roll_deg = 12.0f; else if (roll_deg < -12.0f) roll_deg = -12.0f;
    float pitch_deg = st.lon_g * 5.5f;
    if (pitch_deg > 8.0f) pitch_deg = 8.0f; else if (pitch_deg < -8.0f) pitch_deg = -8.0f;
    float steer_yaw = st.steering_deg / 45.0f;
    if (steer_yaw > 8.0f) steer_yaw = 8.0f; else if (steer_yaw < -8.0f) steer_yaw = -8.0f;
    float yaw_deg   = 28.0f + steer_yaw;
    float r_rad = roll_deg * 0.0174533f;
    float p_rad = pitch_deg * 0.0174533f;
    float y_rad = yaw_deg * 0.0174533f;

    // 3D Ground Reference Grid (flat horizon at y = -38)
    for (int gz = -126; gz <= 126; gz += 63) {
        draw_3d_line(-84, -38, (float)gz, 84, -38, (float)gz, 0, 0, y_rad, cx, cy, UI_COLOR_BAR_TRACK);
    }
    for (int gx_i = -84; gx_i <= 84; gx_i += 42) {
        draw_3d_line((float)gx_i, -38, -126, (float)gx_i, -38, 126, 0, 0, y_rad, cx, cy, UI_COLOR_BAR_TRACK);
    }

    // MINI R56 3D Wireframe Chassis Geometry (z: -112 Front .. +112 Rear)
    uint16_t wire_col = UI_COLOR_BOOST_CYAN;
    uint16_t roof_col = UI_COLOR_TEXT_PRIMARY;
    // Lower Sill Box (y = -24)
    draw_3d_line(-64, -24, -112,  64, -24, -112, r_rad, p_rad, y_rad, cx, cy, wire_col);
    draw_3d_line(-64, -24,  112,  64, -24,  112, r_rad, p_rad, y_rad, cx, cy, wire_col);
    draw_3d_line(-64, -24, -112, -64, -24,  112, r_rad, p_rad, y_rad, cx, cy, wire_col);
    draw_3d_line( 64, -24, -112,  64, -24,  112, r_rad, p_rad, y_rad, cx, cy, wire_col);

    // Beltline / Shoulder (y = +8)
    draw_3d_line(-62,   8, -108,  62,   8, -108, r_rad, p_rad, y_rad, cx, cy, wire_col);
    draw_3d_line(-64,   8,  -36,  64,   8,  -36, r_rad, p_rad, y_rad, cx, cy, wire_col);
    draw_3d_line(-62,   8,  108,  62,   8,  108, r_rad, p_rad, y_rad, cx, cy, wire_col);
    draw_3d_line(-62,   8, -108, -62,   8,  108, r_rad, p_rad, y_rad, cx, cy, wire_col);
    draw_3d_line( 62,   8, -108,  62,   8,  108, r_rad, p_rad, y_rad, cx, cy, wire_col);

    // Corner Body Vertical Struts (Bumper & Rear)
    draw_3d_line(-64, -24, -112, -62,   8, -108, r_rad, p_rad, y_rad, cx, cy, wire_col);
    draw_3d_line( 64, -24, -112,  62,   8, -108, r_rad, p_rad, y_rad, cx, cy, wire_col);
    draw_3d_line(-64, -24,  112, -62,   8,  108, r_rad, p_rad, y_rad, cx, cy, wire_col);
    draw_3d_line( 64, -24,  112,  62,   8,  108, r_rad, p_rad, y_rad, cx, cy, wire_col);

    // MINI Iconic Floating Roof & Greenhouse (y = +44, z = -20..+96)
    draw_3d_line(-52,  44,  -20,  52,  44,  -20, r_rad, p_rad, y_rad, cx, cy, roof_col);
    draw_3d_line(-50,  44,   96,  50,  44,   96, r_rad, p_rad, y_rad, cx, cy, roof_col);
    draw_3d_line(-52,  44,  -20, -50,  44,   96, r_rad, p_rad, y_rad, cx, cy, roof_col);
    draw_3d_line( 52,  44,  -20,  50,  44,   96, r_rad, p_rad, y_rad, cx, cy, roof_col);
    // A-Pillars & C-Pillars
    draw_3d_line(-64,   8,  -36, -52,  44,  -20, r_rad, p_rad, y_rad, cx, cy, roof_col);
    draw_3d_line( 64,   8,  -36,  52,  44,  -20, r_rad, p_rad, y_rad, cx, cy, roof_col);
    draw_3d_line(-62,   8,  108, -50,  44,   96, r_rad, p_rad, y_rad, cx, cy, roof_col);
    draw_3d_line( 62,   8,  108,  50,  44,   96, r_rad, p_rad, y_rad, cx, cy, roof_col);
    // Cooper S Hood Scoop & Front Grille Marker
    draw_3d_line(-22,  10,  -80,  22,  10,  -80, r_rad, p_rad, y_rad, cx, cy, UI_COLOR_ACCENT_CRIT);
    draw_3d_line(-34,  -8, -110,  34,  -8, -110, r_rad, p_rad, y_rad, cx, cy, UI_COLOR_ACCENT_WARN);

    // Corner 4-Wheel Widgets
    draw_wheel_widget(48,  84,  "FL", st.wheel_fl_kmh, st.speed_kmh);
    draw_wheel_widget(418, 84,  "FR", st.wheel_fr_kmh, st.speed_kmh);
    draw_wheel_widget(48,  274, "RL", st.wheel_rl_kmh, st.speed_kmh);
    draw_wheel_widget(418, 274, "RR", st.wheel_rr_kmh, st.speed_kmh);

    char att_buf[64];
    snprintf(att_buf, sizeof(att_buf), "ROLL:%+4.1f deg  PITCH:%+4.1f deg  STEER:%+4.0f deg", roll_deg, pitch_deg, st.steering_deg);
    canvas.setFont(UI_FONT_COMPACT);
    canvas.setTextSize(1);
    canvas.setTextDatum(textdatum_t::top_left);
    canvas.setTextColor(UI_COLOR_TEXT_PRIMARY);
    canvas.drawString(att_buf, 48, 430);

    char str_buf[48];
    snprintf(str_buf, sizeof(str_buf), "YAW:%+5.1fd/s  SPD:%3.0fkm/h", st.yaw_rate_dps, st.speed_kmh);
    canvas.setFont(UI_FONT_TITLE);
    canvas.setTextColor(UI_COLOR_BOOST_CYAN);
    canvas.drawString(str_buf, 48, 462);

    // Right Panel: Lightweight G-Force Circle (x=524, y=14, w=472, h=498)
    draw_frosted_glass_card(524, 14, 472, 498, UI_COLOR_ACCENT_WARN, false);

    canvas.setFont(UI_FONT_UI);
    canvas.setTextSize(1);
    canvas.setTextDatum(textdatum_t::top_left);
    canvas.setTextColor(UI_COLOR_TEXT_MUTED);
    canvas.drawString("G-FORCE FRICTION CIRCLE", 548, 28);

    int gx = 760, gy = 224, gr = 148;
    canvas.drawCircle(gx, gy, gr, UI_COLOR_BAR_TRACK);
    canvas.drawCircle(gx, gy, gr / 2, UI_COLOR_BAR_TRACK);
    canvas.drawFastHLine(gx - gr, gy, gr * 2, UI_COLOR_BAR_TRACK);
    canvas.drawFastVLine(gx, gy - gr, gr * 2, UI_COLOR_BAR_TRACK);

    canvas.setFont(UI_FONT_UI);
    canvas.setTextColor(UI_COLOR_TEXT_DIM);
    canvas.drawString("1.5G",  gx + 6, gy - gr + 6);
    canvas.drawString("0.75G", gx + 6, gy - (gr / 2) + 6);

    float norm_gx = st.lat_g / 1.5f;
    float norm_gy = st.lon_g / 1.5f;
    float mag = sqrtf(norm_gx * norm_gx + norm_gy * norm_gy);
    if (mag > 1.0f) {
        norm_gx /= mag;
        norm_gy /= mag;
    }

    int dot_x = gx + (int)roundf(norm_gx * (float)(gr - 8));
    int dot_y = gy - (int)roundf(norm_gy * (float)(gr - 8));

    if (dot_x != gx || dot_y != gy) {
        canvas.drawLine(gx, gy, dot_x, dot_y, UI_COLOR_ACCENT_WARN);
    }
    canvas.fillCircle(dot_x, dot_y, 10, UI_COLOR_ACCENT_CRIT);
    canvas.drawCircle(dot_x, dot_y, 12, UI_COLOR_TEXT_PRIMARY);

    char g_buf[48];
    snprintf(g_buf, sizeof(g_buf), "LAT: %+4.2fG   LON: %+4.2fG", st.lat_g, st.lon_g);
    canvas.setFont(UI_FONT_TITLE);
    canvas.setTextSize(1);
    canvas.setTextDatum(textdatum_t::top_left);
    canvas.setTextColor(UI_COLOR_TEXT_PRIMARY);
    canvas.drawString(g_buf, 548, 412);

    char pk_buf[36];
    snprintf(pk_buf, sizeof(pk_buf), "PEAK G: %.2fG / %.2fG", st.peak_lat_g, st.peak_lon_g);
    canvas.setFont(UI_FONT_UI);
    canvas.setTextColor(UI_COLOR_TEXT_MUTED);
    canvas.drawString(pk_buf, 548, 456);
}

// ============================================================================
// MODE 6: STREET 3 DAILY VIEW (Gear & Speed Pods + 4 Customizable Cards)
// ============================================================================
static void draw_street_daily_view(const r56_meter_state_t &st, uint32_t now_ms) {
    (void)now_ms;
    fast_fill_screen(UI_COLOR_BG_DARK);
    draw_bottom_dock_only(st);

    // Left Hero Card (x=28, y=14, w=472, h=498)
    canvas.fillRoundRect(28, 14, 472, 498, 8, UI_COLOR_CARD_BG);
    canvas.drawRoundRect(28, 14, 472, 498, 8, UI_COLOR_CARD_BORDER);

    canvas.setFont(UI_FONT_UI);
    canvas.setTextSize(1);
    canvas.setTextDatum(textdatum_t::top_left);
    canvas.setTextColor(UI_COLOR_TEXT_MUTED);
    canvas.drawString("GEAR & SPEED", 48, 28);

    const int gbox_x = 48,  gbox_y = 56, gbox_w = 136, gbox_h = 244;
    const int sbox_x = 196, sbox_y = 56, sbox_w = 284, sbox_h = 244;

    char cur_gear = st.gear_char ? st.gear_char : 'N';
    bool is_shift_flash = (st.rpm >= R56_SHIFT_RPM_RED_FLASH);

    // 1. Enclosed Gear Pod Box
    uint16_t g_border_col = is_shift_flash ? UI_COLOR_ACCENT_CRIT :
                           ((cur_gear == 'R') ? UI_COLOR_ACCENT_WARN : UI_COLOR_CARD_BORDER);
    uint16_t g_bg_col     = is_shift_flash ? 0x3000 : UI_COLOR_BAR_TRACK;

    canvas.fillRoundRect(gbox_x, gbox_y, gbox_w, gbox_h, 8, g_bg_col);
    canvas.drawRoundRect(gbox_x, gbox_y, gbox_w, gbox_h, 8, g_border_col);
    if (is_shift_flash) {
        canvas.drawRoundRect(gbox_x + 1, gbox_y + 1, gbox_w - 2, gbox_h - 2, 7, UI_COLOR_ACCENT_CRIT);
    }

    canvas.setFont(UI_FONT_UI);
    canvas.setTextSize(1);
    canvas.setTextDatum(textdatum_t::top_center);
    canvas.setTextColor(is_shift_flash ? UI_COLOR_ACCENT_CRIT : UI_COLOR_TEXT_MUTED);
    canvas.drawString("GEAR", gbox_x + gbox_w / 2, gbox_y + 12);
    canvas.drawFastHLine(gbox_x + 12, gbox_y + 36, gbox_w - 24, is_shift_flash ? UI_COLOR_ACCENT_CRIT : UI_COLOR_CARD_BORDER);

    char gear_str[4] = { cur_gear, '\0' };
    uint16_t g_text_col = is_shift_flash ? UI_COLOR_ACCENT_CRIT :
                          ((cur_gear == 'R') ? UI_COLOR_ACCENT_WARN :
                           ((cur_gear == 'N') ? UI_COLOR_TEXT_MUTED : UI_COLOR_TEXT_PRIMARY));
    canvas.setFont(UI_FONT_NUM_HERO);
    canvas.setTextSize(1);
    canvas.setTextDatum(textdatum_t::middle_center);
    canvas.setTextColor(g_text_col);
    canvas.drawString(gear_str, gbox_x + gbox_w / 2, gbox_y + 40 + (gbox_h - 40) / 2);

    // 2. Enclosed Speed Pod Box
    int cur_speed_int = (int)roundf(st.speed_kmh);
    canvas.fillRoundRect(sbox_x, sbox_y, sbox_w, sbox_h, 8, UI_COLOR_BAR_TRACK);
    canvas.drawRoundRect(sbox_x, sbox_y, sbox_w, sbox_h, 8, UI_COLOR_CARD_BORDER);

    canvas.setFont(UI_FONT_UI);
    canvas.setTextSize(1);
    canvas.setTextDatum(textdatum_t::top_left);
    canvas.setTextColor(UI_COLOR_TEXT_MUTED);
    canvas.drawString("SPEED", sbox_x + 18, sbox_y + 12);

    canvas.setTextDatum(textdatum_t::top_right);
    canvas.drawString("km/h", sbox_x + sbox_w - 18, sbox_y + 12);
    canvas.drawFastHLine(sbox_x + 12, sbox_y + 36, sbox_w - 24, UI_COLOR_CARD_BORDER);

    char spd_str[16];
    snprintf(spd_str, sizeof(spd_str), "%d", cur_speed_int);
    canvas.setFont(UI_FONT_NUM_HERO);
    canvas.setTextSize(1);
    canvas.setTextDatum(textdatum_t::middle_center);
    canvas.setTextColor(UI_COLOR_TEXT_PRIMARY);
    canvas.drawString(spd_str, sbox_x + sbox_w / 2, sbox_y + 40 + (sbox_h - 40) / 2);

    // 3. Secondary Vital Card Below (with Sparkline & Gauge Bar)
    draw_custom_sensor_cell(48, 316, 432, 178, st, g_street_slots[3]);

    // 4. Right 3 Priority Custom Cards
    draw_custom_sensor_cell(524, 14,  472, 158, st, g_street_slots[0]);
    draw_custom_sensor_cell(524, 184, 472, 158, st, g_street_slots[1]);
    draw_custom_sensor_cell(524, 354, 472, 158, st, g_street_slots[2]);
}

// ============================================================================
// MODE 7: CAN BUS & ESP-NOW PACKET MONITOR (1024x600)
// ============================================================================
static void draw_can_monitor(const r56_meter_state_t &st, uint32_t now_ms) {
    fast_fill_screen(UI_COLOR_BG_DARK);
    draw_top_header_and_bottom_bar(st, now_ms);

    canvas.fillRoundRect(28, 56, 968, 456, 8, UI_COLOR_CARD_BG);
    canvas.drawRoundRect(28, 56, 968, 456, 8, UI_COLOR_CARD_BORDER);

    canvas.setFont(UI_FONT_UI);
    canvas.setTextSize(1);
    canvas.setTextDatum(textdatum_t::top_left);
    canvas.setTextColor(UI_COLOR_BOOST_CYAN);
    canvas.drawString("PT-CAN / WIRELESS TELEMETRY FRAMES", 50, 72);

    char link_str[64];
    const char *wireless_lbl = CONFIG_ESP_HOSTED_ENABLED ? "UDP-C6" : "ESPNOW";
    const char *mode_tag = st.sim_mode ? "DEMO" : (st.playback_mode ? "PLAY" : ((g_espnow_rx_pkt_count > 0) ? wireless_lbl : "PT-CAN"));
    snprintf(link_str, sizeof(link_str), "[%s] RX:%lu | %.1f FPS (%.1fms)",
             mode_tag, (unsigned long)g_espnow_rx_pkt_count, g_disp_fps, g_disp_render_ms);
    canvas.setTextDatum(textdatum_t::top_right);
    canvas.setTextColor(st.sim_mode ? UI_COLOR_ACCENT_WARN : UI_COLOR_ACCEL_GREEN);
    canvas.drawString(link_str, 974, 72);

    canvas.setTextColor(UI_COLOR_TEXT_MUTED);
    canvas.setTextDatum(textdatum_t::top_left);
    canvas.drawString("CAN ID", 50, 102);
    canvas.drawString("DLC", 165, 102);
    canvas.drawString("DATA (HEX)", 235, 102);
    canvas.setTextDatum(textdatum_t::top_right);
    canvas.drawString("RX COUNT", 770, 102);
    canvas.drawString("AGE (ms)", 974, 102);
    canvas.drawFastHLine(48, 124, 928, UI_COLOR_CARD_BORDER);

    for (uint8_t i = 0; i < st.can_log_count && i < 14; i++) {
        const r56_can_log_entry_t &e = st.can_log[i];
        int y = 132 + i * 27;
        char id_str[12], dlc_str[8], d_str[32] = "", rx_str[16], age_str[16];
        snprintf(id_str, sizeof(id_str), "0x%03lX", (unsigned long)e.can_id);
        snprintf(dlc_str, sizeof(dlc_str), "%u", e.dlc);
        for (uint8_t b = 0; b < e.dlc; b++) {
            char b_buf[6];
            snprintf(b_buf, sizeof(b_buf), "%02X ", e.data[b]);
            strncat(d_str, b_buf, sizeof(d_str) - strlen(d_str) - 1);
        }
        snprintf(rx_str, sizeof(rx_str), "%lu", (unsigned long)e.rx_count);
        snprintf(age_str, sizeof(age_str), "%lums", (unsigned long)(now_ms - e.last_seen_ms));

        canvas.setTextColor(UI_COLOR_TEXT_PRIMARY);
        canvas.setTextDatum(textdatum_t::top_left);
        canvas.drawString(id_str, 50, y);
        canvas.drawString(dlc_str, 165, y);
        canvas.drawString(d_str, 235, y);
        canvas.setTextDatum(textdatum_t::top_right);
        canvas.drawString(rx_str, 770, y);
        canvas.drawString(age_str, 974, y);
    }
    canvas.setTextDatum(textdatum_t::top_left);
}

// ============================================================================
// MODE 8: MINI R56 N14B16A PRE-CEL SENSOR HEALTH & PCV / VACUUM LEAK MONITOR
// ============================================================================
static float g_rail_hist[SENSOR_HIST_LEN] = { 0 };

static void draw_n14_card_header(int x, int y, int w, const char *title, uint16_t title_col, const char *badge, uint16_t badge_col) {
    canvas.setFont(UI_FONT_COMPACT);
    canvas.setTextDatum(textdatum_t::top_left);
    canvas.setTextColor(title_col);
    canvas.drawString(title, x + 16, y + 6);
    canvas.setTextDatum(textdatum_t::top_right);
    canvas.setTextColor(badge_col);
    canvas.drawString(badge, x + w - 16, y + 6);
    canvas.setTextDatum(textdatum_t::top_left);
}

static void draw_n14_card_values(int x, int y, int w, const char *main_val, const char *sub_val) {
    canvas.setFont(UI_FONT_UI);
    canvas.setTextDatum(textdatum_t::top_left);
    canvas.setTextColor(UI_COLOR_TEXT_PRIMARY);
    canvas.drawString(main_val, x + 16, y + 26);

    canvas.setFont(UI_FONT_COMPACT);
    canvas.setTextDatum(textdatum_t::top_right);
    canvas.setTextColor(UI_COLOR_TEXT_MUTED);
    canvas.drawString(sub_val, x + w - 16, y + 28);
    canvas.setTextDatum(textdatum_t::top_left);
}

static void draw_n14_pcv_lab_view(const r56_meter_state_t &st, uint32_t now_ms) {
    (void)now_ms;
    bool pcv_crit = (st.pcv_diag_state == 3);
    bool pcv_warn = (st.pcv_diag_state == 2);
    uint16_t pcv_col = (st.pcv_diag_state == 0) ? UI_COLOR_BOOST_CYAN
                     : (pcv_crit ? UI_COLOR_ACCENT_CRIT : (pcv_warn ? UI_COLOR_ACCENT_WARN : UI_COLOR_ACCEL_GREEN));

    // Top Lab Control Header (y=48..90)
    draw_frosted_glass_card(28, 48, 968, 42, pcv_col, false);
    canvas.setFont(UI_FONT_UI);
    canvas.setTextDatum(textdatum_t::middle_left);
    canvas.setTextColor(pcv_col);
    canvas.drawString("N14 PCV & 2ND AIR LEAK LIVE LAB", 44, 69);

    // Button: [MARK BASE] (x=576..710, y=52..86)
    canvas.fillRoundRect(576, 52, 134, 34, 6, UI_COLOR_CARD_BG);
    canvas.drawRoundRect(576, 52, 134, 34, 6, g_pcv_base_set ? UI_COLOR_ACCEL_GREEN : UI_COLOR_ACCENT_WARN);
    canvas.setFont(UI_FONT_COMPACT);
    canvas.setTextDatum(textdatum_t::middle_center);
    canvas.setTextColor(g_pcv_base_set ? UI_COLOR_ACCEL_GREEN : UI_COLOR_ACCENT_WARN);
    canvas.drawString(g_pcv_base_set ? "RE-MARK BASE" : "MARK BASE", 643, 69);

    // Button: [CLR] (x=718..784, y=52..86)
    canvas.fillRoundRect(718, 52, 66, 34, 6, UI_COLOR_CARD_BG);
    canvas.drawRoundRect(718, 52, 66, 34, 6, g_pcv_base_set ? UI_COLOR_TEXT_MUTED : UI_COLOR_CARD_BORDER);
    canvas.setTextColor(g_pcv_base_set ? UI_COLOR_TEXT_PRIMARY : UI_COLOR_TEXT_DIM);
    canvas.drawString("CLR", 751, 69);

    // Button: [< 6-CARDS] (x=794..996, y=52..86)
    canvas.fillRoundRect(794, 52, 202, 34, 6, UI_COLOR_CARD_BG);
    canvas.drawRoundRect(794, 52, 202, 34, 6, UI_COLOR_BOOST_CYAN);
    canvas.setTextColor(UI_COLOR_BOOST_CYAN);
    canvas.drawString("< BACK TO 6-CARDS", 895, 69);

    // Left Telemetry & Baseline Panel (x=28, y=98, w=474, h=212)
    draw_frosted_glass_card(28, 98, 474, 212, pcv_col, pcv_crit);
    const char *diag_title = (st.pcv_diag_state == 0) ? "STATUS: WAIT OBD 0x06/07"
                           : (pcv_crit ? "STATUS: 2ND AIR / PCV LEAK!"
                           : (pcv_warn ? "STATUS: WATCH VAC / IDLE"
                           : "STATUS: VACUUM SEALED OK"));
    canvas.setFont(UI_FONT_UI);
    canvas.setTextDatum(textdatum_t::top_left);
    canvas.setTextColor(pcv_col);
    canvas.drawString(diag_title, 44, 108);

    char l1[64], l2[64], l3[64];
    snprintf(l1, sizeof(l1), "LIVE TRIM: %+.1f%% (STFT:%+.1f LTFT:%+.1f)", st.fuel_trim_sum_pct, st.stft_pct, st.ltft_pct);
    snprintf(l2, sizeof(l2), "IDLE:%+.1f%%  LOAD:%+.1f%%  DIFF:%+.1f%%", st.idle_trim_avg_pct, st.load_trim_avg_pct, st.vac_leak_delta_pct);
    snprintf(l3, sizeof(l3), "MAP: %.1fkPa (%+.2fb) | dRPM: %.0f %s",
             st.map_kpa, st.boost_bar, st.idle_rpm_jitter, st.idle_active ? "[IDLE]" : "[HOLD]");

    canvas.setFont(UI_FONT_COMPACT);
    canvas.setTextColor(UI_COLOR_TEXT_PRIMARY);
    canvas.drawString(l1, 44, 136);
    canvas.setTextColor(fabsf(st.vac_leak_delta_pct) >= 6.0f ? UI_COLOR_ACCENT_WARN : UI_COLOR_TEXT_MUTED);
    canvas.drawString(l2, 44, 160);
    canvas.setTextColor(st.idle_rpm_jitter >= 75.0f ? UI_COLOR_ACCENT_CRIT : UI_COLOR_BOOST_CYAN);
    canvas.drawString(l3, 44, 184);

    // Baseline comparison box (x=42, y=214, w=446, h=84)
    canvas.fillRoundRect(42, 214, 446, 84, 6, UI_COLOR_BG_DARK);
    canvas.drawRoundRect(42, 214, 446, 84, 6, g_pcv_base_set ? UI_COLOR_ACCEL_GREEN : UI_COLOR_CARD_BORDER);
    if (g_pcv_base_set) {
        float d_trim = st.fuel_trim_sum_pct - g_pcv_base_trim;
        float d_map  = st.map_kpa - g_pcv_base_map;
        float d_jit  = st.idle_rpm_jitter - g_pcv_base_jitter;
        char b1[72], b2[72];
        snprintf(b1, sizeof(b1), "BASE TRIM:%+.1f%%  MAP:%.0fkPa  dRPM:%.0f", g_pcv_base_trim, g_pcv_base_map, g_pcv_base_jitter);
        snprintf(b2, sizeof(b2), "VS BASE: dTRIM %+.1f%% | dMAP %+.1fkPa | dJIT %+.0f", d_trim, d_map, d_jit);
        canvas.setFont(UI_FONT_MICRO);
        canvas.setTextColor(UI_COLOR_TEXT_MUTED);
        canvas.drawString(b1, 54, 224);
        canvas.setFont(UI_FONT_COMPACT);
        canvas.setTextColor((d_trim <= -3.5f) ? UI_COLOR_ACCEL_GREEN : ((d_trim >= 3.5f) ? UI_COLOR_ACCENT_CRIT : UI_COLOR_TEXT_PRIMARY));
        canvas.drawString(b2, 54, 246);
        canvas.setFont(UI_FONT_MICRO);
        const char * verdict = (d_trim <= -3.5f) ? ">> TRIM DROPPED! PLUGGED AREA IS LEAKING <<"
                             : (d_trim >= 3.5f)  ? ">> LEANER NOW (MORE AIR ENTERING) <<"
                             : "Block PCV hole/crack or touch cap to see dTRIM";
        canvas.setTextColor((d_trim <= -3.5f) ? UI_COLOR_ACCEL_GREEN : UI_COLOR_BOOST_CYAN);
        canvas.drawString(verdict, 54, 274);
    } else {
        canvas.setFont(UI_FONT_COMPACT);
        canvas.setTextColor(UI_COLOR_ACCENT_WARN);
        canvas.drawString("BASELINE CHECK (PINPOINT LEAK TEST)", 54, 224);
        canvas.setFont(UI_FONT_MICRO);
        canvas.setTextColor(UI_COLOR_TEXT_MUTED);
        canvas.drawString("1. Idle engine and tap [MARK BASE] at top.", 54, 250);
        canvas.drawString("2. Cover crack/PCV port -> watch dTRIM drop.", 54, 272);
    }

    // Right 24-second Live Waveform Oscilloscope (x=512, y=98, w=484, h=212)
    draw_frosted_glass_card(512, 98, 484, 212, UI_COLOR_BOOST_CYAN, false);
    canvas.setFont(UI_FONT_MICRO);
    canvas.setTextColor(UI_COLOR_ACCEL_GREEN);
    canvas.drawString("24s TRACE: FUEL TRIM (STFT+LTFT: -15%..+25%)", 528, 106);

    const int gx = 528, gw = 452;
    const int ty0 = 124, th0 = 66;
    canvas.fillRect(gx, ty0, gw, th0, UI_COLOR_BG_DARK);
    canvas.drawRect(gx, ty0, gw, th0, UI_COLOR_CARD_BORDER);
    // Reference lines: +10% (warn), 0% (stoich)
    int y_0  = ty0 + th0 - (int)((15.0f / 40.0f) * th0);
    int y_10 = ty0 + th0 - (int)((25.0f / 40.0f) * th0);
    canvas.drawFastHLine(gx + 1, y_0,  gw - 2, UI_COLOR_TEXT_DIM);
    canvas.drawFastHLine(gx + 1, y_10, gw - 2, 0x6000);

    canvas.setTextColor(UI_COLOR_BOOST_CYAN);
    canvas.drawString("24s TRACE: RPM (YELLOW) & MAP kPa (CYAN)", 528, 198);
    const int ty1 = 216, th1 = 80;
    canvas.fillRect(gx, ty1, gw, th1, UI_COLOR_BG_DARK);
    canvas.drawRect(gx, ty1, gw, th1, UI_COLOR_CARD_BORDER);

    if (g_pcv_hist_count >= 2) {
        int start_off = PCV_HIST_LEN - g_pcv_hist_count;
        int prev_x = -1, prev_y_tr = -1, prev_y_rpm = -1, prev_y_map = -1;
        for (int i = 0; i < g_pcv_hist_count; i++) {
            int ridx = (g_pcv_hist_head + PCV_HIST_LEN - g_pcv_hist_count + i) % PCV_HIST_LEN;
            int px = gx + 2 + ((start_off + i) * (gw - 4)) / (PCV_HIST_LEN - 1);

            float tn = (g_pcv_trim_hist[ridx] + 15.0f) / 40.0f;
            if (tn < 0.0f) tn = 0.0f; if (tn > 1.0f) tn = 1.0f;
            int py_tr = ty0 + th0 - 2 - (int)(tn * (th0 - 4));

            float rn = (g_pcv_rpm_hist[ridx] - 500.0f) / 1000.0f;
            if (rn < 0.0f) rn = 0.0f; if (rn > 1.0f) rn = 1.0f;
            int py_rpm = ty1 + th1 - 2 - (int)(rn * (th1 - 4));

            float mn = (g_pcv_map_hist[ridx] - 20.0f) / 60.0f;
            if (mn < 0.0f) mn = 0.0f; if (mn > 1.0f) mn = 1.0f;
            int py_map = ty1 + th1 - 2 - (int)(mn * (th1 - 4));

            if (prev_x >= 0) {
                uint16_t tc = (fabsf(g_pcv_trim_hist[ridx]) >= 10.0f) ? UI_COLOR_ACCENT_CRIT : UI_COLOR_ACCEL_GREEN;
                canvas.drawLine(prev_x, prev_y_tr,  px, py_tr,  tc);
                canvas.drawLine(prev_x, prev_y_map, px, py_map, UI_COLOR_BOOST_CYAN);
                canvas.drawLine(prev_x, prev_y_rpm, px, py_rpm, UI_COLOR_ACCENT_WARN);
            }
            prev_x = px; prev_y_tr = py_tr; prev_y_rpm = py_rpm; prev_y_map = py_map;
        }
    }

    // Bottom Field Guide Card (x=28, y=318, w=968, h=196)
    draw_frosted_glass_card(28, 318, 968, 196, UI_COLOR_CARD_BORDER, false);
    canvas.setFont(UI_FONT_COMPACT);
    canvas.setTextColor(UI_COLOR_BOOST_CYAN);
    canvas.drawString("N14B16A PCV DIAPHRAGM & 2ND AIR DIAGNOSIS GUIDE", 44, 328);

    const char *guides[4][2] = {
        { "1. VACUUM LEAK SIGNATURE (IDLE vs LOAD)", "True 2nd air leak shows IDLE TRIM +8%~+25% while LOAD TRIM drops near 0% (DIFF >= +6%)." },
        { "2. PCV VALVE / FILLER CAP SUCTION TEST",  "Torn PCV membrane routes manifold vacuum (-0.65b) into crankcase -> heavy cap suction + hiss." },
        { "3. IDLE INSTABILITY & MAP CHECK",        "Healthy warm idle: dRPM < 50rpm, MAP 28-42 kPa. Cracked cover/leak: dRPM > 75rpm & MAP > 44kPa." },
        { "4. HOW TO CONFIRM CRACK / LEAK SPOT",    "Idle -> [MARK BASE] -> tape/plug upper valve cover seam or PCV vent -> if dTRIM drops, confirmed!" }
    };
    for (int g = 0; g < 4; g++) {
        int gy = 354 + g * 40;
        canvas.setFont(UI_FONT_COMPACT);
        canvas.setTextColor(UI_COLOR_ACCENT_WARN);
        canvas.drawString(guides[g][0], 44, gy);
        canvas.setFont(UI_FONT_MICRO);
        canvas.setTextColor(UI_COLOR_TEXT_MUTED);
        canvas.drawString(guides[g][1], 56, gy + 19);
    }
}

static void draw_f1_n14_guard_view(const r56_meter_state_t &st, uint32_t now_ms) {
    fast_fill_screen(UI_COLOR_BG_DARK);
    draw_top_header_and_bottom_bar(st, now_ms);

    if (g_n14_pcv_lab_mode) {
        draw_n14_pcv_lab_view(st, now_ms);
        return;
    }

    // 2x3 Compact Card Grid (y=48..348, ch=96) + PCV Panel (y=354..458) + Bus Strip (y=464..514)
    const int cw = 476, ch = 96;
    const int cxs[2] = { 28, 520 };
    const int cys[3] = { 48, 152, 256 };
    const int bw = cw - 32;

    // --- CARD 1 (Col 0, Row 0): HPFP Rail Sensor (PID 0x23) ---
    bool hpfp_eng_off = (st.rpm < 450.0f);
    bool hpfp_alert   = (!hpfp_eng_off && (st.n14_confirmed_mask & (1U << R56_N14_ALERT_HPFP_DROP)) != 0);
    bool hpfp_warn    = (!hpfp_eng_off && !hpfp_alert && st.hpfp_health_pct < 86.0f && st.alert_cond_since_ms[R56_N14_ALERT_HPFP_DROP] != 0);
    uint16_t c1_col   = hpfp_alert ? UI_COLOR_ACCENT_CRIT : (hpfp_warn ? UI_COLOR_ACCENT_WARN : (hpfp_eng_off ? UI_COLOR_TEXT_MUTED : UI_COLOR_OIL_AMBER));
    draw_frosted_glass_card(cxs[0], cys[0], cw, ch, c1_col, hpfp_alert);
    draw_n14_card_header(cxs[0], cys[0], cw, "1. HPFP RAIL (0x23)", c1_col,
                         hpfp_eng_off ? "[ENG OFF]" : (hpfp_alert ? "[DROP ALERT!]" : (hpfp_warn ? "[WEAK PUMP]" : "[SENSOR OK]")),
                         hpfp_eng_off ? UI_COLOR_TEXT_MUTED : (hpfp_alert ? UI_COLOR_ACCENT_CRIT : (hpfp_warn ? UI_COLOR_ACCENT_WARN : UI_COLOR_ACCEL_GREEN)));
    char c1_v[32], c1_sub[64];
    snprintf(c1_v, sizeof(c1_v), "%.1f MPa", st.rail_press_mpa);
    if (hpfp_eng_off) {
        snprintf(c1_sub, sizeof(c1_sub), "LIFT PUMP (ACC/IG-ON)");
    } else {
        snprintf(c1_sub, sizeof(c1_sub), "TGT: %.1f MPa (EFF: %.0f%%)", st.target_rail_mpa, st.hpfp_health_pct);
    }
    draw_n14_card_values(cxs[0], cys[0], cw, c1_v, c1_sub);

    canvas.fillRoundRect(cxs[0] + 16, cys[0] + 50, bw, 10, 3, UI_COLOR_BAR_TRACK);
    int hp_w = (int)roundf((st.rail_press_mpa / 14.0f) * bw);
    if (hp_w > bw) hp_w = bw;
    if (hp_w > 0) canvas.fillRoundRect(cxs[0] + 16, cys[0] + 50, hp_w, 10, 3, c1_col);
    int hp_tgt_x = cxs[0] + 16 + (int)roundf((st.target_rail_mpa / 14.0f) * bw);
    if (hp_tgt_x > cxs[0] + 16 + bw) hp_tgt_x = cxs[0] + 16 + bw;
    canvas.drawFastVLine(hp_tgt_x, cys[0] + 47, 16, UI_COLOR_TEXT_PRIMARY);
    canvas.setFont(UI_FONT_COMPACT);
    canvas.setTextColor(hpfp_alert ? UI_COLOR_ACCENT_CRIT : UI_COLOR_TEXT_MUTED);
    canvas.drawString(hpfp_eng_off ? "ACC/IG-ON: Lift pump (HPFP >=450rpm)"
                                   : (hpfp_alert ? "Pre-CEL: Diaphragm/solenoid pressure drop!" : "Pre-CEL: Cold >4.5MPa / WOT >11.5MPa"),
                      cxs[0] + 16, cys[0] + 68);

    // --- CARD 2 (Col 1, Row 0): Fuel Trim & O2 (PID 0x06/0x07) ---
    bool trim_alert = ((st.n14_confirmed_mask & (1U << R56_N14_ALERT_FUEL_TRIM)) != 0);
    bool trim_warn  = (!trim_alert && fabsf(st.fuel_trim_sum_pct) >= 12.0f);
    uint16_t c2_col = trim_alert ? UI_COLOR_ACCENT_CRIT : (trim_warn ? UI_COLOR_ACCENT_WARN : UI_COLOR_ACCEL_GREEN);
    draw_frosted_glass_card(cxs[1], cys[0], cw, ch, c2_col, trim_alert);
    draw_n14_card_header(cxs[1], cys[0], cw, "2. FUEL TRIM & O2 (0x06/07)", c2_col,
                         trim_alert ? (st.fuel_trim_sum_pct > 0 ? "[LEAN DRIFT!]" : "[RICH DRIFT!]") : (trim_warn ? "[TRIM SHIFT]" : "[STOICH OK]"),
                         trim_alert ? UI_COLOR_ACCENT_CRIT : (trim_warn ? UI_COLOR_ACCENT_WARN : UI_COLOR_ACCEL_GREEN));
    char c2_v[32], c2_sub[64];
    snprintf(c2_v, sizeof(c2_v), "%+.1f%%", st.fuel_trim_sum_pct);
    snprintf(c2_sub, sizeof(c2_sub), "STFT:%+.1f%% LTFT:%+.1f%%", st.stft_pct, st.ltft_pct);
    draw_n14_card_values(cxs[1], cys[0], cw, c2_v, c2_sub);

    canvas.fillRoundRect(cxs[1] + 16, cys[0] + 50, bw, 10, 3, UI_COLOR_BAR_TRACK);
    int mid_x = cxs[1] + 16 + bw / 2;
    int tr_w  = (int)roundf((st.fuel_trim_sum_pct / 25.0f) * (bw / 2));
    if (tr_w > bw / 2) tr_w = bw / 2;
    if (tr_w < -(bw / 2)) tr_w = -(bw / 2);
    if (tr_w > 0) canvas.fillRoundRect(mid_x, cys[0] + 50, tr_w, 10, 3, c2_col);
    else if (tr_w < 0) canvas.fillRoundRect(mid_x + tr_w, cys[0] + 50, -tr_w, 10, 3, c2_col);
    canvas.drawFastVLine(mid_x, cys[0] + 47, 16, UI_COLOR_TEXT_PRIMARY);
    canvas.setFont(UI_FONT_COMPACT);
    canvas.setTextColor(trim_alert ? UI_COLOR_ACCENT_CRIT : UI_COLOR_TEXT_MUTED);
    canvas.drawString(trim_alert ? "Pre-CEL: Check PCV / 2nd air intake leak!" : "Pre-CEL: Monitors STFT+LTFT lean/rich", cxs[1] + 16, cys[0] + 68);

    // --- CARD 3 (Col 0, Row 1): Boost / DV & MAP Sensor (PID 0x0B/0x33) ---
    bool bst_leak = ((st.n14_confirmed_mask & (1U << R56_N14_ALERT_BOOST_LEAK)) != 0);
    uint16_t c3_col = bst_leak ? UI_COLOR_ACCENT_CRIT : UI_COLOR_BOOST_CYAN;
    draw_frosted_glass_card(cxs[0], cys[1], cw, ch, c3_col, bst_leak);
    draw_n14_card_header(cxs[0], cys[1], cw, "3. BOOST / DV & MAP (0x0B/33)", c3_col,
                         bst_leak ? "[DV/BOOST LEAK!]" : "[SEALED OK]",
                         bst_leak ? UI_COLOR_ACCENT_CRIT : UI_COLOR_ACCEL_GREEN);
    char c3_v[32], c3_sub[64];
    snprintf(c3_v, sizeof(c3_v), "%+.2f bar", st.boost_bar);
    snprintf(c3_sub, sizeof(c3_sub), "EXP:%+.2f DEV:%+.2f | %.0fkPa", st.target_boost_bar, st.boost_dev_bar, st.map_kpa);
    draw_n14_card_values(cxs[0], cys[1], cw, c3_v, c3_sub);

    canvas.fillRoundRect(cxs[0] + 16, cys[1] + 50, bw, 10, 3, UI_COLOR_BAR_TRACK);
    int b_act_w = (int)roundf(((st.boost_bar + 0.8f) / 2.4f) * bw);
    if (b_act_w < 0) b_act_w = 0; if (b_act_w > bw) b_act_w = bw;
    if (b_act_w > 0) canvas.fillRoundRect(cxs[0] + 16, cys[1] + 50, b_act_w, 10, 3, c3_col);
    int b_tgt_x = cxs[0] + 16 + (int)roundf(((st.target_boost_bar + 0.8f) / 2.4f) * bw);
    if (b_tgt_x < cxs[0] + 16) b_tgt_x = cxs[0] + 16; if (b_tgt_x > cxs[0] + 16 + bw) b_tgt_x = cxs[0] + 16 + bw;
    canvas.drawFastVLine(b_tgt_x, cys[1] + 47, 16, UI_COLOR_TEXT_PRIMARY);
    canvas.setFont(UI_FONT_COMPACT);
    canvas.setTextColor(bst_leak ? UI_COLOR_ACCENT_CRIT : UI_COLOR_TEXT_MUTED);
    canvas.drawString(bst_leak ? "Pre-CEL: DV diaphragm or hose leak!" : "Pre-CEL: Monitors DV seal & wastegate", cxs[0] + 16, cys[1] + 68);

    // --- CARD 4 (Col 1, Row 1): Map Thermostat & Water/Oil Temp (0x1D0) ---
    bool thm_alert = ((st.n14_confirmed_mask & (1U << R56_N14_ALERT_THERMOSTAT)) != 0);
    float temp_delta = fabsf(st.coolant_c - st.oil_c);
    bool thm_warn  = (!thm_alert && temp_delta > 22.0f && st.oil_c > 75.0f);
    uint16_t c4_col = thm_alert ? UI_COLOR_ACCENT_CRIT : (thm_warn ? UI_COLOR_ACCENT_WARN : UI_COLOR_WATER_BLUE);
    draw_frosted_glass_card(cxs[1], cys[1], cw, ch, c4_col, thm_alert);
    draw_n14_card_header(cxs[1], cys[1], cw, "4. MAP THERMOSTAT (0x1D0)", c4_col,
                         thm_alert ? (st.thermostat_state == 2 ? "[STUCK OPEN!]" : "[OVERHEAT!]") : "[MAP 90-105C OK]",
                         thm_alert ? UI_COLOR_ACCENT_CRIT : (thm_warn ? UI_COLOR_ACCENT_WARN : UI_COLOR_ACCEL_GREEN));
    char c4_v[32], c4_sub[64];
    snprintf(c4_v, sizeof(c4_v), "W:%.0fC / O:%.0fC", st.coolant_c, st.oil_c);
    snprintf(c4_sub, sizeof(c4_sub), "DELTA:%.0fC | %s", temp_delta,
             st.thermostat_state == 0 ? "WARMUP" : (st.coolant_c < 96.0f ? "SPORT 90C" : "ECO 105C"));
    draw_n14_card_values(cxs[1], cys[1], cw, c4_v, c4_sub);

    canvas.fillRoundRect(cxs[1] + 16, cys[1] + 50, bw, 10, 3, UI_COLOR_BAR_TRACK);
    int w_bar = (int)roundf(((st.coolant_c - 40.0f) / 90.0f) * bw);
    if (w_bar < 0) w_bar = 0; if (w_bar > bw) w_bar = bw;
    if (w_bar > 0) canvas.fillRoundRect(cxs[1] + 16, cys[1] + 50, w_bar, 10, 3, c4_col);
    canvas.setFont(UI_FONT_COMPACT);
    canvas.setTextColor(thm_alert ? UI_COLOR_ACCENT_CRIT : UI_COLOR_TEXT_MUTED);
    canvas.drawString((thm_alert && st.thermostat_state == 2) ? "Pre-CEL: Thermostat seal (<74C overcool)!" : "Pre-CEL: Checks thermostat seal & drift", cxs[1] + 16, cys[1] + 68);

    // --- CARD 5 (Col 0, Row 2): Ignition Knock Retard & IAT (PID 0x0E/0x0F) ---
    bool knk_confirmed = ((st.n14_confirmed_mask & (1U << R56_N14_ALERT_KNOCK_RETARD)) != 0);
    bool iat_confirmed = ((st.n14_confirmed_mask & (1U << R56_N14_ALERT_IAT_HEATSOAK)) != 0);
    bool knk_alert = (knk_confirmed || iat_confirmed);
    bool knk_warn  = (!knk_alert && (st.knock_retard_deg >= 2.0f || st.iat_c >= 54.0f));
    uint16_t c5_col = knk_alert ? UI_COLOR_ACCENT_CRIT : (knk_warn ? UI_COLOR_ACCENT_WARN : UI_COLOR_ACCENT_NORMAL);
    draw_frosted_glass_card(cxs[0], cys[2], cw, ch, c5_col, knk_alert);
    draw_n14_card_header(cxs[0], cys[2], cw, "5. KNOCK & IAT (0x0E/0F)", c5_col,
                         knk_confirmed ? "[KNOCK RETARD!]" : (iat_confirmed ? "[IC HEATSOAK!]" : "[IGNITION OK]"),
                         knk_alert ? UI_COLOR_ACCENT_CRIT : (knk_warn ? UI_COLOR_ACCENT_WARN : UI_COLOR_ACCEL_GREEN));
    char c5_v[32], c5_sub[64];
    snprintf(c5_v, sizeof(c5_v), "RET: -%.1fd", st.knock_retard_deg);
    snprintf(c5_sub, sizeof(c5_sub), "IGN:%+.1fd | IAT:%.0fC", st.ign_timing_deg, st.iat_c);
    draw_n14_card_values(cxs[0], cys[2], cw, c5_v, c5_sub);

    canvas.fillRoundRect(cxs[0] + 16, cys[2] + 50, bw, 10, 3, UI_COLOR_BAR_TRACK);
    int k_bar = (int)roundf((st.knock_retard_deg / 8.0f) * bw);
    if (k_bar < 0) k_bar = 0; if (k_bar > bw) k_bar = bw;
    if (k_bar > 0) canvas.fillRoundRect(cxs[0] + 16, cys[2] + 50, k_bar, 10, 3, knk_alert ? UI_COLOR_ACCENT_CRIT : UI_COLOR_ACCENT_WARN);
    canvas.setFont(UI_FONT_COMPACT);
    canvas.setTextColor(knk_alert ? UI_COLOR_ACCENT_CRIT : UI_COLOR_TEXT_MUTED);
    canvas.drawString(knk_alert ? "Pre-CEL: Coil/plug wear or valve carbon!" : "Pre-CEL: Detects weak coil, plug & knock", cxs[0] + 16, cys[2] + 68);

    // --- CARD 6 (Col 1, Row 2): Alternator Voltage & 4W ABS Speed Drift ---
    bool alt_alert = ((st.n14_confirmed_mask & (1U << R56_N14_ALERT_ALT_WHEEL)) != 0);
    bool alt_warn  = (!alt_alert && ((st.rpm > 700.0f && st.battery_v < 13.3f) || st.wheel_spread_kmh >= 1.8f));
    uint16_t c6_col = alt_alert ? UI_COLOR_ACCENT_CRIT : (alt_warn ? UI_COLOR_ACCENT_WARN : UI_COLOR_ACCEL_GREEN);
    draw_frosted_glass_card(cxs[1], cys[2], cw, ch, c6_col, alt_alert);
    draw_n14_card_header(cxs[1], cys[2], cw, "6. ALT / IBS & ABS (0x3B4)", c6_col,
                         alt_alert ? (st.wheel_spread_kmh >= 2.2f ? "[ABS/TIRE DRIFT!]" : "[ALT VOLT ERR!]") : "[CHASSIS OK]",
                         alt_alert ? UI_COLOR_ACCENT_CRIT : (alt_warn ? UI_COLOR_ACCENT_WARN : UI_COLOR_ACCEL_GREEN));
    char c6_v[32], c6_sub[64];
    snprintf(c6_v, sizeof(c6_v), "%.2f V", st.battery_v);
    snprintf(c6_sub, sizeof(c6_sub), "4W SPREAD:%.1fkm/h (<1.5)", st.wheel_spread_kmh);
    draw_n14_card_values(cxs[1], cys[2], cw, c6_v, c6_sub);

    canvas.fillRoundRect(cxs[1] + 16, cys[2] + 50, bw, 10, 3, UI_COLOR_BAR_TRACK);
    int v_bar = (int)roundf(((st.battery_v - 11.0f) / 4.5f) * bw);
    if (v_bar < 0) v_bar = 0; if (v_bar > bw) v_bar = bw;
    if (v_bar > 0) canvas.fillRoundRect(cxs[1] + 16, cys[2] + 50, v_bar, 10, 3, c6_col);
    canvas.setFont(UI_FONT_COMPACT);
    canvas.setTextColor(alt_alert ? UI_COLOR_ACCENT_CRIT : UI_COLOR_TEXT_MUTED);
    canvas.drawString(alt_alert ? "Pre-CEL: Check alternator or tire psi!" : "Pre-CEL: Alternator brush & ABS ring", cxs[1] + 16, cys[2] + 68);

    // --- PANEL 7 (Full Width, y=354..458, h=104): PCV VALVE & 2ND AIR (VACUUM LEAK) MONITOR ---
    const int px = 28, py = 354, pw = 968, ph = 104;
    bool pcv_crit = (st.pcv_diag_state == 3);
    bool pcv_warn = (st.pcv_diag_state == 2);
    uint16_t pcv_col = (st.pcv_diag_state == 0) ? UI_COLOR_BOOST_CYAN
                     : (pcv_crit ? UI_COLOR_ACCENT_CRIT : (pcv_warn ? UI_COLOR_ACCENT_WARN : UI_COLOR_ACCEL_GREEN));
    draw_frosted_glass_card(px, py, pw, ph, pcv_col, pcv_crit);

    canvas.setFont(UI_FONT_COMPACT);
    canvas.setTextDatum(textdatum_t::top_left);
    canvas.setTextColor(pcv_col);
    canvas.drawString("7. PCV / 2ND AIR (VACUUM LEAK)", px + 14, py + 8);

    canvas.setFont(UI_FONT_UI);
    canvas.setTextColor(pcv_col);
    const char *pcv_badge = (st.pcv_diag_state == 0) ? "[WAIT OBD 06/07]"
                          : (pcv_crit ? "[2ND AIR LEAK!]" : (pcv_warn ? "[VAC/IDLE WATCH]" : "[PCV / VAC OK]"));
    canvas.drawString(pcv_badge, px + 14, py + 29);

    canvas.setFont(UI_FONT_COMPACT);
    canvas.setTextColor(pcv_crit ? UI_COLOR_TEXT_PRIMARY : UI_COLOR_TEXT_MUTED);
    const char *pcv_reason = (st.pcv_diag_state == 0) ? "Connect car OBD for live STFT/LTFT"
                           : (pcv_crit ? (st.idle_rpm_jitter >= 75.0f ? "Idle hunting + lean trim!" : "Idle lean + vac diff -> Leak!")
                           : (pcv_warn ? "Moderate trim shift or dRPM jitter" : "No unmetered air leak detected"));
    canvas.drawString(pcv_reason, px + 14, py + 55);

    canvas.setFont(UI_FONT_MICRO);
    canvas.setTextColor(UI_COLOR_BOOST_CYAN);
    canvas.drawString("[TAP PANEL -> LIVE LAB & 24s WAVE]", px + 14, py + 80);

    // 4 sub-metric boxes inside Panel 7 (x=366, 522, 678, 834; w=146; h=86; y=363)
    const int bxs[4] = { 366, 522, 678, 834 };
    const int mbw = 146, mbh = 86, mby = py + 9;
    for (int i = 0; i < 4; i++) {
        canvas.fillRoundRect(bxs[i], mby, mbw, mbh, 6, UI_COLOR_BG_DARK);
        canvas.drawRoundRect(bxs[i], mby, mbw, mbh, 6, UI_COLOR_CARD_BORDER);
    }

    // Box 0: IDLE vs LOAD Trim Comparison (Vacuum leak signature)
    canvas.setFont(UI_FONT_MICRO);
    canvas.setTextColor(UI_COLOR_TEXT_MUTED);
    canvas.drawString("IDLE vs LOAD TRIM", bxs[0] + 8, mby + 6);
    char b0_v[24], b0_s[24], b0_d[24];
    snprintf(b0_v, sizeof(b0_v), "ID:%+.1f%%", st.idle_trim_samples > 0 ? st.idle_trim_avg_pct : st.fuel_trim_sum_pct);
    snprintf(b0_s, sizeof(b0_s), "LD:%+.1f%% (%s)", st.load_trim_avg_pct, st.load_trim_samples > 0 ? "OK" : "--");
    snprintf(b0_d, sizeof(b0_d), "DIFF:%+.1f%%", st.vac_leak_delta_pct);
    canvas.setFont(UI_FONT_COMPACT);
    canvas.setTextColor(UI_COLOR_TEXT_PRIMARY);
    canvas.drawString(b0_v, bxs[0] + 8, mby + 22);
    canvas.setFont(UI_FONT_MICRO);
    canvas.setTextColor(UI_COLOR_TEXT_MUTED);
    canvas.drawString(b0_s, bxs[0] + 8, mby + 44);
    canvas.setFont(UI_FONT_COMPACT);
    canvas.setTextColor(st.vac_leak_delta_pct >= 6.0f ? UI_COLOR_ACCENT_CRIT : UI_COLOR_BOOST_CYAN);
    canvas.drawString(b0_d, bxs[0] + 8, mby + 61);

    // Box 1: Idle Vacuum (MAP)
    float map_show = (st.idle_trim_samples > 0 && !st.idle_active) ? st.idle_map_kpa : st.map_kpa;
    bool weak_vac = (map_show >= 44.0f && st.idle_active);
    canvas.setFont(UI_FONT_MICRO);
    canvas.setTextColor(UI_COLOR_TEXT_MUTED);
    canvas.drawString("IDLE VAC (MAP)", bxs[1] + 8, mby + 6);
    char b1_v[24], b1_s[24];
    snprintf(b1_v, sizeof(b1_v), "%.0f kPa", map_show);
    snprintf(b1_s, sizeof(b1_s), "(%+.2f bar)", (map_show - st.baro_kpa) * 0.01f);
    canvas.setFont(UI_FONT_COMPACT);
    canvas.setTextColor(weak_vac ? UI_COLOR_ACCENT_WARN : UI_COLOR_TEXT_PRIMARY);
    canvas.drawString(b1_v, bxs[1] + 8, mby + 22);
    canvas.setFont(UI_FONT_MICRO);
    canvas.setTextColor(UI_COLOR_TEXT_MUTED);
    canvas.drawString(b1_s, bxs[1] + 8, mby + 44);
    canvas.setTextColor(weak_vac ? UI_COLOR_ACCENT_CRIT : UI_COLOR_ACCEL_GREEN);
    canvas.drawString(weak_vac ? "[WEAK VACUUM!]" : "[NORM 28-42kPa]", bxs[1] + 8, mby + 64);

    // Box 2: Idle RPM Stability (2.4s peak-to-peak jitter from 100Hz 0x0AA)
    bool hunting = (st.idle_rpm_jitter >= 75.0f);
    canvas.setFont(UI_FONT_MICRO);
    canvas.setTextColor(UI_COLOR_TEXT_MUTED);
    canvas.drawString("IDLE dRPM (2.4s)", bxs[2] + 8, mby + 6);
    char b2_v[24];
    snprintf(b2_v, sizeof(b2_v), "d:%.0f rpm", st.idle_rpm_jitter);
    canvas.setFont(UI_FONT_COMPACT);
    canvas.setTextColor(hunting ? UI_COLOR_ACCENT_CRIT : UI_COLOR_TEXT_PRIMARY);
    canvas.drawString(b2_v, bxs[2] + 8, mby + 22);
    canvas.setFont(UI_FONT_MICRO);
    canvas.setTextColor(st.idle_active ? UI_COLOR_BOOST_CYAN : UI_COLOR_TEXT_MUTED);
    canvas.drawString(st.idle_active ? "LIVE: IDLING" : "HOLD (DRIVING)", bxs[2] + 8, mby + 44);
    canvas.setTextColor(hunting ? UI_COLOR_ACCENT_CRIT : UI_COLOR_ACCEL_GREEN);
    canvas.drawString(hunting ? "[UNSTABLE / HUNT]" : "[STABLE <65rpm]", bxs[2] + 8, mby + 64);

    // Box 3: Live STFT / LTFT Split + Mini Bar
    canvas.setFont(UI_FONT_MICRO);
    canvas.setTextColor(UI_COLOR_TEXT_MUTED);
    canvas.drawString("LIVE TRIM 06/07", bxs[3] + 8, mby + 6);
    char b3_v[24], b3_s[24];
    snprintf(b3_v, sizeof(b3_v), "ST:%+.1f%%", st.stft_pct);
    snprintf(b3_s, sizeof(b3_s), "LT:%+.1f%%", st.ltft_pct);
    canvas.setFont(UI_FONT_COMPACT);
    canvas.setTextColor(pcv_col);
    canvas.drawString(b3_v, bxs[3] + 8, mby + 22);
    canvas.setFont(UI_FONT_MICRO);
    canvas.setTextColor(UI_COLOR_TEXT_MUTED);
    canvas.drawString(b3_s, bxs[3] + 8, mby + 44);
    int mb_bw = mbw - 16, mb_mid = bxs[3] + 8 + mb_bw / 2;
    canvas.fillRoundRect(bxs[3] + 8, mby + 66, mb_bw, 8, 2, UI_COLOR_BAR_TRACK);
    int mtr_w = (int)roundf((st.fuel_trim_sum_pct / 25.0f) * (mb_bw / 2));
    if (mtr_w > mb_bw / 2) mtr_w = mb_bw / 2;
    if (mtr_w < -(mb_bw / 2)) mtr_w = -(mb_bw / 2);
    if (mtr_w > 0) canvas.fillRoundRect(mb_mid, mby + 66, mtr_w, 8, 2, pcv_col);
    else if (mtr_w < 0) canvas.fillRoundRect(mb_mid + mtr_w, mby + 66, -mtr_w, 8, 2, pcv_col);
    canvas.drawFastVLine(mb_mid, mby + 63, 14, UI_COLOR_TEXT_PRIMARY);

    // --- BOTTOM STRIP: ECU/Sensor Bus Alive & Pre-CEL Freeze-Frame (y=464, h=50) ---
    const int fx = 28, fy = 464, fw = 968, fh = 50;
    draw_frosted_glass_card(fx, fy, fw, fh, st.ff_captured ? UI_COLOR_ACCENT_WARN : UI_COLOR_BOOST_CYAN, st.ff_captured);

    bool dme_ok = st.sim_mode || (now_ms - st.last_dme_ms < 500);
    bool dsc_ok = st.sim_mode || (now_ms - st.last_dsc_ms < 500);
    bool obd_ok = st.sim_mode || (now_ms - st.last_obd_ms < 1500);

    canvas.setFont(UI_FONT_COMPACT);
    canvas.setTextDatum(textdatum_t::top_left);
    canvas.setTextColor(st.ff_captured ? UI_COLOR_ACCENT_WARN : UI_COLOR_BOOST_CYAN);
    canvas.drawString("BUS ALIVE & PRE-CEL FREEZE-FRAME", fx + 16, fy + 6);

    char bus_str[80];
    snprintf(bus_str, sizeof(bus_str), "DME:%s | DSC:%s | OBD:%s | HEALTH:%u%%",
             dme_ok ? "OK" : "ERR", dsc_ok ? "OK" : "ERR", obd_ok ? "OK" : "WAIT", (unsigned)st.n14_health_score);
    canvas.setTextDatum(textdatum_t::top_right);
    canvas.setTextColor((dme_ok && dsc_ok) ? UI_COLOR_ACCEL_GREEN : UI_COLOR_ACCENT_WARN);
    canvas.drawString(bus_str, fx + fw - 16, fy + 6);

    canvas.setTextDatum(textdatum_t::top_left);
    if (!st.ff_captured) {
        canvas.setTextColor(UI_COLOR_ACCEL_GREEN);
        canvas.drawString("ALL 6 GROUPS WITHIN PRE-CEL LIMITS  |  Tap Panel 7 for Live PCV / 2nd Air Lab", fx + 16, fy + 26);
    } else {
        const char *alert_names[9] = {
            "NONE", "HPFP RAIL DROP", "KNOCK RETARD", "THERMOSTAT DRIFT", "IC HEAT-SOAK",
            "CRITICAL TEMP", "FUEL TRIM DRIFT", "DV/BOOST LEAK", "ALT/WHEEL DRIFT"
        };
        uint8_t ac = (st.ff_alert_code <= 8) ? st.ff_alert_code : 0;
        char ff_line[128];
        snprintf(ff_line, sizeof(ff_line), "LOCKED [%s @ %.1fs]: %.0frpm | %+.2fb | %.1fMPa | TRIM:%+.1f%% | IGN:%+.1fd",
                 alert_names[ac], (float)st.ff_timestamp_ms * 0.001f,
                 st.ff_rpm, st.ff_boost_bar, st.ff_rail_mpa, st.ff_trim_pct, st.ff_ign_deg);
        canvas.setTextColor(UI_COLOR_ACCENT_CRIT);
        canvas.drawString(ff_line, fx + 16, fy + 26);
    }
}

// ============================================================================
// REVERSE GEAR ('R') ACTIVE STEERING-LINKED BACKUP CAMERA HUD (USB UVC MJPEG)
// Target Hardware: GS-U100-CA01 (1/2.9" Low-Lux CMOS, 120° FOV, IP67 Waterproof)
// Supports Hardware MJPEG Decode (P4 163Mpixels/s) with Dynamic Resolution Switch
// ============================================================================
static void draw_reverse_camera_hud(const r56_meter_state_t &st, uint32_t now_ms) {
    const r56_uvc_res_spec_t *spec = r56_uvc_cam_get_spec(&g_cam_state);

    bool has_live_frame = r56_uvc::render_to_framebuffer(
        &g_cam_state,
        canvas.getBuffer(),
        P4_LCD_WIDTH,
        P4_LCD_HEIGHT,
#if R56_HAS_P4_PPA
        g_ppa_srm_client,
        g_ppa_fill_client
#else
        nullptr,
        nullptr
#endif
    );

    if (!has_live_frame) {
        // Fallback background + live diagnostic status card while waiting for USB UVC stream
        fast_fill_screen(0x0861);
        canvas.fillRect(0, 0, P4_LCD_WIDTH, 165, 0x10C3);
        canvas.drawFastHLine(0, 165, P4_LCD_WIDTH, UI_COLOR_CARD_BORDER);

        draw_frosted_glass_card(182, 220, 660, 130,
                                g_cam_state.connected ? UI_COLOR_BOOST_CYAN : UI_COLOR_ACCENT_WARN,
                                false);
        canvas.setFont(UI_FONT_TITLE);
        canvas.setTextDatum(textdatum_t::middle_center);
        canvas.setTextColor(g_cam_state.connected ? UI_COLOR_BOOST_CYAN : UI_COLOR_ACCENT_WARN);
        canvas.drawString(g_cam_state.connected ? "UVC CAMERA CONNECTED - STARTING..." : "NO USB UVC CAMERA DETECTED",
                          512, 256);

        canvas.setFont(UI_FONT_UI);
        canvas.setTextColor(UI_COLOR_TEXT_PRIMARY);
        canvas.drawString(g_cam_state.status_msg, 512, 294);
        canvas.setTextColor(UI_COLOR_TEXT_MUTED);
        canvas.drawString("Plug camera into USB HIGH-SPEED OTG port", 512, 326);
    }

    // Top Frosted-Glass Telemetry & Camera Control Bar (Tap to toggle Resolution / Mirror / Guide)
    draw_frosted_glass_card(28, 12, 968, 44, UI_COLOR_ACCENT_WARN, false);
    canvas.setFont(UI_FONT_UI);
    canvas.setTextDatum(textdatum_t::middle_left);
    canvas.setTextColor(UI_COLOR_ACCENT_WARN);
    canvas.drawString("< [R] UVC CAM (GS-U100 IP67)", 40, 34);

    // Pill 1: Resolution Selector (Tap area x=340..540)
    canvas.fillRoundRect(340, 18, 200, 32, 6, UI_COLOR_CARD_BG);
    canvas.drawRoundRect(340, 18, 200, 32, 6, UI_COLOR_BOOST_CYAN);
    canvas.setTextDatum(textdatum_t::middle_center);
    canvas.setTextColor(UI_COLOR_BOOST_CYAN);
    char res_buf[32];
    snprintf(res_buf, sizeof(res_buf), "RES: %s", spec->label);
    canvas.drawString(res_buf, 440, 34);

    // Pill 2: Mirror Flip Toggle (Tap area x=550..680)
    canvas.fillRoundRect(550, 18, 130, 32, 6, UI_COLOR_CARD_BG);
    canvas.drawRoundRect(550, 18, 130, 32, 6, g_cam_state.mirror_flip ? UI_COLOR_ACCEL_GREEN : UI_COLOR_CARD_BORDER);
    canvas.setTextColor(g_cam_state.mirror_flip ? UI_COLOR_ACCEL_GREEN : UI_COLOR_TEXT_MUTED);
    canvas.drawString(g_cam_state.mirror_flip ? "MIRROR: ON" : "MIRROR: OFF", 615, 34);

    // Pill 3: Active Guidelines Toggle (Tap area x=690..810)
    canvas.fillRoundRect(690, 18, 120, 32, 6, UI_COLOR_CARD_BG);
    canvas.drawRoundRect(690, 18, 120, 32, 6, g_cam_state.show_guidelines ? UI_COLOR_ACCEL_GREEN : UI_COLOR_CARD_BORDER);
    canvas.setTextColor(g_cam_state.show_guidelines ? UI_COLOR_ACCEL_GREEN : UI_COLOR_TEXT_MUTED);
    canvas.drawString(g_cam_state.show_guidelines ? "GUIDE: ON" : "GUIDE: OFF", 750, 34);

    // Right: Steer Angle & Speed
    char r_info[48];
    snprintf(r_info, sizeof(r_info), "S:%+4.0fd %3.0fkm/h", st.steering_deg, st.speed_kmh);
    canvas.setTextDatum(textdatum_t::middle_right);
    canvas.setTextColor(UI_COLOR_TEXT_PRIMARY);
    canvas.drawString(r_info, 982, 34);

    // Camera Hardware Status Bottom Banner (Live P4 HW-JPEG + PPA Telemetry)
    char hw_buf[112];
    const uint16_t disp_w = g_cam_state.active_width  ? g_cam_state.active_width  : spec->width;
    const uint16_t disp_h = g_cam_state.active_height ? g_cam_state.active_height : spec->height;
    const char *fmt_str   = (g_cam_state.active_format == 2) ? "YUY2" : "MJPEG";
    snprintf(hw_buf, sizeof(hw_buf),
             "P4 HW-JPEG: %lums | %ux%u @ %.1ffps %s | F:%lu D:%lu | PPA %s",
             (unsigned long)g_cam_state.decode_time_ms,
             (unsigned)disp_w, (unsigned)disp_h,
             g_cam_state.measured_fps, fmt_str,
             (unsigned long)g_cam_state.frame_count,
             (unsigned long)g_cam_state.dropped_frames,
             g_cam_state.mirror_flip ? "MIRROR" : "NORMAL");
    draw_frosted_glass_card(28, 488, 968, 34, UI_COLOR_CARD_BORDER, false);
    canvas.setFont(UI_FONT_UI);
    canvas.setTextDatum(textdatum_t::middle_left);
    canvas.setTextColor(has_live_frame ? UI_COLOR_TEXT_PRIMARY : UI_COLOR_TEXT_MUTED);
    canvas.drawString(hw_buf, 40, 505);

    // Active Steering-Linked Trajectory Guidelines (0.5m Red, 1.0m Amber, 2.0m Green)
    // Calibrated to MINI R56 Cooper S + GS-U100 on rear hatch (measured d=1.72m @ y=347, horizon y=235)
    if (g_cam_state.show_guidelines) {
        // BMW/MINI PT-CAN 0x0C4: Left (CCW) > 0, Right (CW) < 0.
        // In MIRROR: ON mode, turning Right (steering_deg < 0) curves rear trajectory Right (+X).
        float steer_norm = -st.steering_deg / 450.0f;
        if (steer_norm < -1.0f) steer_norm = -1.0f;
        if (steer_norm >  1.0f) steer_norm =  1.0f;
        if (!g_cam_state.mirror_flip) steer_norm = -steer_norm;

        const float y_h        = 235.0f;
        const float d0         = 1.275f;
        const float k_y        = 335.5f;
        const float px_per_m_k = 1.0268f; // ~2.1m corridor width (R56 body + mirror clearance)
        const float d_start    = 0.25f;
        const float d_end      = 3.00f;
        const int   steps      = 24;

        auto eval_guide = [&](float d_m, int *out_y, float *out_hw, float *out_curve) {
            float y  = y_h + k_y / (d_m + d0);
            float hw = px_per_m_k * (y - y_h);
            float u  = (d_m - d_start) / (d_end - d_start);
            *out_y     = (int)roundf(y);
            *out_hw    = hw;
            *out_curve = steer_norm * 115.0f * (u * u);
        };

        for (int i = 0; i < steps; i++) {
            float d_a = d_start + (d_end - d_start) * ((float)i / steps);
            float d_b = d_start + (d_end - d_start) * ((float)(i + 1) / steps);
            int y0 = 0, y1 = 0;
            float half_w0 = 0.0f, half_w1 = 0.0f, curve0 = 0.0f, curve1 = 0.0f;
            eval_guide(d_a, &y0, &half_w0, &curve0);
            eval_guide(d_b, &y1, &half_w1, &curve1);

            // Static straight reference lines
            canvas.drawLine(512 - (int)half_w0, y0, 512 - (int)half_w1, y1, UI_COLOR_TEXT_DIM);
            canvas.drawLine(512 + (int)half_w0, y0, 512 + (int)half_w1, y1, UI_COLOR_TEXT_DIM);

            // Dynamic steering-bent trajectory lines
            float d_mid = 0.5f * (d_a + d_b);
            uint16_t gcol = (d_mid <= 0.50f) ? UI_COLOR_ACCENT_CRIT : ((d_mid <= 1.00f) ? UI_COLOR_ACCENT_WARN : UI_COLOR_ACCEL_GREEN);

            int lx0 = 512 - (int)half_w0 + (int)curve0;
            int lx1 = 512 - (int)half_w1 + (int)curve1;
            int rx0 = 512 + (int)half_w0 + (int)curve0;
            int rx1 = 512 + (int)half_w1 + (int)curve1;

            for (int w = -2; w <= 2; w++) {
                canvas.drawLine(lx0 + w, y0, lx1 + w, y1, gcol);
                canvas.drawLine(rx0 + w, y0, rx1 + w, y1, gcol);
            }
        }

        // Exact Distance Cross-Rungs at 0.5m, 1.0m, 2.0m
        struct RungSpec { float dist_m; uint16_t col; const char *label; };
        const RungSpec rungs[3] = {
            { 0.50f, UI_COLOR_ACCENT_CRIT,  "0.5m STOP" },
            { 1.00f, UI_COLOR_ACCENT_WARN,  "1.0m" },
            { 2.00f, UI_COLOR_ACCEL_GREEN,  "2.0m" },
        };
        for (int r = 0; r < 3; r++) {
            int ry = 0;
            float rhw = 0.0f, rcurve = 0.0f;
            eval_guide(rungs[r].dist_m, &ry, &rhw, &rcurve);
            int lx = 512 - (int)rhw + (int)rcurve;
            int rx = 512 + (int)rhw + (int)rcurve;
            canvas.drawLine(lx, ry, rx, ry, rungs[r].col);
            canvas.drawLine(lx, ry + 1, rx, ry + 1, rungs[r].col);
            canvas.setTextDatum(textdatum_t::bottom_center);
            canvas.setTextColor(rungs[r].col);
            canvas.drawString(rungs[r].label, (lx + rx) / 2, ry - 4);
        }
    }

    draw_bottom_dock_only(st);
    draw_n14_predictive_alert_overlay(st, now_ms);
}

// ============================================================================
// INTERACTIVE SENSOR PICKER MODAL (1024x600)
// ============================================================================
static void draw_sensor_picker_modal(const r56_meter_state_t &st) {
    (void)st;
    canvas.fillRoundRect(28, 32, 968, 536, 12, UI_COLOR_BG_DARK);
    canvas.drawRoundRect(28, 32, 968, 536, 12, UI_COLOR_CARD_BORDER);

    char title[48];
    snprintf(title, sizeof(title), "SELECT SENSOR FOR SLOT #%u", (unsigned)(g_picker_slot_idx + 1));
    canvas.setFont(UI_FONT_TITLE);
    canvas.setTextSize(1);
    canvas.setTextDatum(textdatum_t::middle_left);
    canvas.setTextColor(UI_COLOR_TEXT_PRIMARY);
    canvas.drawString(title, 60, 68);

    canvas.fillRoundRect(836, 46, 128, 44, 8, UI_COLOR_CARD_BG);
    canvas.drawRoundRect(836, 46, 128, 44, 8, UI_COLOR_CARD_BORDER);
    canvas.setFont(UI_FONT_UI);
    canvas.setTextDatum(textdatum_t::middle_center);
    canvas.setTextColor(UI_COLOR_TEXT_MUTED);
    canvas.drawString("CLOSE", 900, 68);

    const int gx = 60, gy = 108, bw = 214, bh = 96, gap_x = 16, gap_y = 14;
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

        canvas.fillRoundRect(bx, by, bw, bh, 8, UI_COLOR_CARD_BG);
        canvas.drawRoundRect(bx, by, bw, bh, 8, sel ? UI_COLOR_ACCENT_NORMAL : UI_COLOR_CARD_BORDER);

        canvas.setFont(UI_FONT_UI);
        canvas.setTextDatum(textdatum_t::middle_center);
        canvas.setTextColor(sel ? UI_COLOR_TEXT_PRIMARY : UI_COLOR_TEXT_MUTED);
        canvas.drawString(k_sensor_short_names[i], bx + bw / 2, by + bh / 2);
    }
}

void setup() {
    Serial.begin(115200);
    delay(400);
    p4_init_board_peripherals();

    lcd.init();
    if (lcd.touch()) {
        bool touch_ok = lcd.touch()->init();
        auto tcfg = lcd.touch()->config();
        Serial.printf("[P4] Touch init=%d addr=0x%02X SDA=%d SCL=%d\n",
                      touch_ok ? 1 : 0, tcfg.i2c_addr, tcfg.pin_sda, tcfg.pin_scl);
    } else {
        Serial.println("[P4] lcd.touch() is NULL!");
    }
    lcd.setRotation(0);
    canvas.setRotation(0);
    canvas.setColorDepth(lgfx::color_depth_t::rgb565_nonswapped);
#if defined(CONFIG_IDF_TARGET_ESP32P4)
    g_p4_zero_copy_db = lcd.initDoubleBuffer();
    Serial.printf("[P4] Display zero-copy double buffer: %s\n", g_p4_zero_copy_db ? "ON" : "OFF");
#if R56_HAS_P4_PPA
    init_p4_ppa();
#endif
#endif
    if (!g_p4_zero_copy_db) {
        canvas.setPsram(true);
        canvas.createSprite(P4_LCD_WIDTH, P4_LCD_HEIGHT);
    }

    g_state_mutex = xSemaphoreCreateMutex();
    r56_state_init(&g_meter_state, true);
    r56_uvc_cam_init_state(&g_cam_state, true);
    r56_uvc::init(&g_cam_state);

    xTaskCreatePinnedToCore(can_task, "can_task", 8192, NULL, 5, NULL, 0);

    if (sd_logger.begin()) {
        if (xSemaphoreTake(g_state_mutex, pdMS_TO_TICKS(50)) == pdTRUE) {
            g_meter_state.sd_ready = true;
            xSemaphoreGive(g_state_mutex);
        }
    }

    init_espnow_receiver();
}

void loop() {
    static uint32_t last_touch_ms      = 0;
    static uint32_t last_touch_poll_ms = 0;
    static uint32_t last_sd_log_ms     = 0;
    static uint32_t fps_win_start_ms   = 0;
    static uint32_t fps_frames         = 0;
    static uint64_t fps_render_us_sum  = 0;
    static uint64_t fps_acq_us_sum     = 0;
    static uint64_t fps_draw_us_sum    = 0;
    static uint64_t fps_pres_us_sum    = 0;
    static uint32_t last_fps_log_ms    = 0;
    uint32_t now_ms = millis();

    // Optional serial bench commands: 'r' toggles Reverse Camera HUD, 's' prints UVC status
    while (Serial.available() > 0) {
        int ch = Serial.read();
        if (ch == 'r' || ch == 'R') {
            if (xSemaphoreTake(g_state_mutex, pdMS_TO_TICKS(10)) == pdTRUE) {
                g_meter_state.reverse_engaged = !g_meter_state.reverse_engaged;
                Serial.printf("[P4] Bench reverse_engaged=%d\n", g_meter_state.reverse_engaged ? 1 : 0);
                xSemaphoreGive(g_state_mutex);
            }
        } else if (ch == 's' || ch == 'S') {
            Serial.printf("[UVC] conn=%d stream=%d %ux%u fmt=%u fps=%.1f frames=%lu drop=%lu msg=%s\n",
                          g_cam_state.connected ? 1 : 0, g_cam_state.streaming ? 1 : 0,
                          (unsigned)g_cam_state.active_width, (unsigned)g_cam_state.active_height,
                          (unsigned)g_cam_state.active_format, g_cam_state.measured_fps,
                          (unsigned long)g_cam_state.frame_count, (unsigned long)g_cam_state.dropped_frames,
                          g_cam_state.status_msg);
        }
    }

    uint16_t tx = 0, ty = 0;
    bool got_touch = false;
    if (now_ms - last_touch_poll_ms >= 25) {
        last_touch_poll_ms = now_ms;
        got_touch = lcd.getTouch(&tx, &ty);
    }
    if (got_touch && (now_ms - last_touch_ms > 220)) {
        last_touch_ms = now_ms;

        if (g_meter_state.reverse_engaged) {
            // GS-U100 UVC Camera Controls when Reverse Gear is Active
            if (ty >= 12 && ty <= 56) {
                if (tx >= 340 && tx <= 540) {
                    // Tap Resolution Pill: Cycle 720P -> 1080P -> 800x600 -> VGA -> 360P -> 320x240
                    r56_uvc_cam_cycle_resolution(&g_cam_state);
                    r56_uvc::request_reconfig();
                } else if (tx >= 550 && tx <= 680) {
                    // Tap Mirror Flip Pill: Toggle Horizontal Inversion
                    g_cam_state.mirror_flip = !g_cam_state.mirror_flip;
                } else if (tx >= 690 && tx <= 810) {
                    // Tap Guidelines Pill: Toggle Trajectory Overlay
                    g_cam_state.show_guidelines = !g_cam_state.show_guidelines;
                }
            } else if (ty >= 520 && tx < 346) {
                // Quick reverse dismiss / gear change tap in bench / simulation mode
                if (xSemaphoreTake(g_state_mutex, pdMS_TO_TICKS(10)) == pdTRUE) {
                    g_meter_state.reverse_engaged = false;
                    xSemaphoreGive(g_state_mutex);
                }
            }
        } else if (!g_picker_active && g_meter_state.sim_mode &&
                   ty <= 46 && tx >= 824 && tx <= 996 &&
                   g_screen_mode != SCREEN_SPORT_MATRIX &&
                   g_screen_mode != SCREEN_ANALOG_GAUGES &&
                   g_screen_mode != SCREEN_STREET_DAILY) {
            // Bench preview: tap Gear & Speed capsule in demo mode to open Reverse Camera HUD
            if (xSemaphoreTake(g_state_mutex, pdMS_TO_TICKS(10)) == pdTRUE) {
                g_meter_state.reverse_engaged = true;
                xSemaphoreGive(g_state_mutex);
            }
        } else if (g_picker_active) {
            if (tx >= 836 && tx <= 964 && ty >= 46 && ty <= 90) {
                g_picker_active = false;
                g_tacho_buf_valid = 0;
            } else {
                const int gx = 60, gy = 108, bw = 214, bh = 96, gap_x = 16, gap_y = 14;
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
                        g_tacho_buf_valid = 0;
                        break;
                    }
                }
            }
        } else if (ty >= 520) {
            if (tx < 346) {
                g_screen_mode = (ScreenMode)(((int)g_screen_mode + 1) % SCREEN_MODE_COUNT);
            } else if (tx >= 346 && tx < 678) {
                if (xSemaphoreTake(g_state_mutex, pdMS_TO_TICKS(10)) == pdTRUE) {
                    r56_state_reset_peaks(&g_meter_state);
                    xSemaphoreGive(g_state_mutex);
                }
            } else if (tx >= 678) {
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
        } else if (g_screen_mode == SCREEN_SPORT_MATRIX && ty >= 14 && ty <= 512) {
            int col = (tx < 512) ? 0 : 1;
            int row = (ty >= 348) ? 2 : ((ty >= 178) ? 1 : 0);
            g_picker_slot_idx = row * 2 + col;
            g_picker_active = true;
        } else if (g_screen_mode == SCREEN_ANALOG_GAUGES && ty >= 10 && ty <= 342) {
            g_picker_slot_idx = (tx >= 680) ? 2 : ((tx >= 344) ? 1 : 0);
            g_picker_active = true;
        } else if (g_screen_mode == SCREEN_STREET_DAILY && ty >= 14 && ty <= 512) {
            if (tx >= 518) {
                int row = (ty >= 348) ? 2 : ((ty >= 178) ? 1 : 0);
                g_picker_slot_idx = row;
                g_picker_active = true;
            } else if (ty >= 312 && ty <= 500 && tx >= 48 && tx <= 486) {
                g_picker_slot_idx = 3;
                g_picker_active = true;
            }
        } else if (g_screen_mode == SCREEN_STREET_TACHO) {
            if (tx >= SX(275) && tx <= SX(772) && ty >= SY(340) && ty <= SY(405)) {
                g_picker_slot_idx = 0;
                g_picker_active = true;
            }
        } else if (g_screen_mode == SCREEN_STREET_MULTI) {
            if (tx >= SX(285) && tx <= SX(515) && ty >= SY(34) && ty <= SY(132)) {
                g_picker_slot_idx = 0; g_picker_active = true;
            } else if (tx >= SX(530) && tx <= SX(760) && ty >= SY(34) && ty <= SY(132)) {
                g_picker_slot_idx = 1; g_picker_active = true;
            } else if (tx >= SX(530) && tx <= SX(760) && ty >= SY(136) && ty <= SY(236)) {
                g_picker_slot_idx = 2; g_picker_active = true;
            } else if (tx >= SX(285) && tx <= SX(515) && ty >= SY(240) && ty <= SY(340)) {
                g_picker_slot_idx = 3; g_picker_active = true;
            } else if (tx >= SX(285) && tx <= SX(760) && ty >= SY(344) && ty <= SY(406)) {
                g_picker_slot_idx = 4; g_picker_active = true;
            }
        } else if (g_screen_mode == SCREEN_F1_N14_GUARD) {
            if (!g_n14_pcv_lab_mode) {
                if (tx >= 28 && tx <= 996 && ty >= 354 && ty <= 458) {
                    g_n14_pcv_lab_mode = true;
                }
            } else if (ty >= 46 && ty <= 94) {
                if (tx >= 576 && tx <= 710) {
                    if (xSemaphoreTake(g_state_mutex, pdMS_TO_TICKS(10)) == pdTRUE) {
                        g_pcv_base_trim   = g_meter_state.fuel_trim_sum_pct;
                        g_pcv_base_map    = g_meter_state.map_kpa;
                        g_pcv_base_jitter = g_meter_state.idle_rpm_jitter;
                        g_pcv_base_set    = true;
                        xSemaphoreGive(g_state_mutex);
                    }
                } else if (tx >= 718 && tx <= 784) {
                    g_pcv_base_set = false;
                } else if (tx >= 794 && tx <= 996) {
                    g_n14_pcv_lab_mode = false;
                }
            }
        }
    }

    r56_meter_state_t snapshot;
    if (xSemaphoreTake(g_state_mutex, pdMS_TO_TICKS(10)) == pdTRUE) {
        if (sd_logger.is_recording && (now_ms - last_sd_log_ms >= 50)) {
            last_sd_log_ms = now_ms;
            sd_logger.logTelemetrySnapshot(g_meter_state, now_ms);
            g_meter_state.sd_logged_rows = sd_logger.logged_rows;
        }
        snapshot = g_meter_state;
        xSemaphoreGive(g_state_mutex);
    }

    // Record 20Hz rolling history for 60fps Matrix Transition Graphs (Sparklines)
    if (now_ms - g_last_hist_ms >= 50) {
        g_last_hist_ms = now_ms;
        for (uint8_t s = 0; s < SENS_COUNT; s++) {
            char vb[16], pb[16];
            float cv, pv, mnv, mxv, wt, ct;
            uint16_t bc, mc;
            get_sensor_display_params(snapshot, s, vb, sizeof(vb), pb, sizeof(pb), &cv, &pv, &mnv, &mxv, &wt, &ct, &bc, &mc);
            g_sensor_hist[s][g_sensor_hist_head] = cv;
        }
        g_rail_hist[g_sensor_hist_head] = snapshot.rail_press_mpa;
        g_sensor_hist_head = (g_sensor_hist_head + 1) % SENSOR_HIST_LEN;
        if (g_sensor_hist_count < SENSOR_HIST_LEN) g_sensor_hist_count++;
    }

    // Record 5Hz x 120 samples (24s window) for N14 PCV / Vacuum Leak Live Lab
    if (now_ms - g_last_pcv_hist_ms >= 200) {
        g_last_pcv_hist_ms = now_ms;
        g_pcv_trim_hist[g_pcv_hist_head] = snapshot.fuel_trim_sum_pct;
        g_pcv_map_hist[g_pcv_hist_head]  = snapshot.map_kpa;
        g_pcv_rpm_hist[g_pcv_hist_head]  = snapshot.rpm;
        g_pcv_hist_head = (g_pcv_hist_head + 1) % PCV_HIST_LEN;
        if (g_pcv_hist_count < PCV_HIST_LEN) g_pcv_hist_count++;
    }

    uint32_t acq_t0_us = micros();
    if (g_p4_zero_copy_db) {
        void *back_fb = lcd.acquireBackBuffer();
        if (back_fb) {
            canvas.setBuffer(back_fb, P4_LCD_WIDTH, P4_LCD_HEIGHT, 0);
        }
    }
    uint32_t acq_dt_us = micros() - acq_t0_us;

    uint32_t render_t0_us = micros();

    if (snapshot.reverse_engaged || g_screen_mode != SCREEN_STREET_TACHO ||
        g_picker_active || snapshot.n14_alert_code != R56_N14_ALERT_NONE) {
        g_tacho_buf_valid = 0;
    }

    if (snapshot.reverse_engaged) {
        r56_uvc::set_active(true);
        draw_reverse_camera_hud(snapshot, now_ms);
    } else {
        r56_uvc::set_active(false);
        switch (g_screen_mode) {
            case SCREEN_STREET_TACHO:   draw_street_tacho_view(snapshot, now_ms); break;
            case SCREEN_STREET_MULTI:   draw_street_multi_view(snapshot, now_ms); break;
            case SCREEN_SPORT_MATRIX:   draw_sport_matrix_view(snapshot, now_ms); break;
            case SCREEN_ANALOG_GAUGES:  draw_analog_gauges_view(snapshot, now_ms); break;
            case SCREEN_CHASSIS_WHEELS: draw_chassis_wheels_view(snapshot, now_ms); break;
            case SCREEN_STREET_DAILY:   draw_street_daily_view(snapshot, now_ms); break;
            case SCREEN_CAN_MONITOR:    draw_can_monitor(snapshot, now_ms); break;
            case SCREEN_F1_N14_GUARD:   draw_f1_n14_guard_view(snapshot, now_ms); break;
            default: break;
        }
        draw_n14_predictive_alert_overlay(snapshot, now_ms);
    }

    if (g_picker_active) {
        draw_sensor_picker_modal(snapshot);
    }

    // Overlays draw directly into the current back-buffer over STREET 1's cached base,
    // so never leave that buffer marked valid for future incremental dirty-rect updates.
    if (g_picker_active || snapshot.reverse_engaged || snapshot.n14_alert_code != R56_N14_ALERT_NONE) {
        g_tacho_buf_valid = 0;
    }

    uint32_t pres_t0_us = micros();
    uint32_t draw_dt_us = pres_t0_us - render_t0_us;

    // Present directly to MIPI-DSI back-buffer (Zero-Copy Flip) or fallback sprite copy
    if (g_p4_zero_copy_db) {
        lcd.presentBackBuffer();
    } else {
        canvas.pushSprite(0, 0);
    }

    uint32_t end_us       = micros();
    uint32_t pres_dt_us   = end_us - pres_t0_us;
    uint32_t render_dt_us = end_us - render_t0_us;
    fps_render_us_sum += render_dt_us;
    fps_acq_us_sum    += acq_dt_us;
    fps_draw_us_sum   += draw_dt_us;
    fps_pres_us_sum   += pres_dt_us;
    fps_frames++;
    if (fps_win_start_ms == 0) {
        fps_win_start_ms = now_ms;
    } else if (now_ms - fps_win_start_ms >= 500) {
        uint32_t win_ms = now_ms - fps_win_start_ms;
        g_disp_fps       = (float)fps_frames * 1000.0f / (float)win_ms;
        g_disp_render_ms = (float)fps_render_us_sum / (float)(fps_frames * 1000.0f);
        float avg_acq_ms  = (float)fps_acq_us_sum  / (float)(fps_frames * 1000.0f);
        float avg_draw_ms = (float)fps_draw_us_sum / (float)(fps_frames * 1000.0f);
        float avg_pres_ms = (float)fps_pres_us_sum / (float)(fps_frames * 1000.0f);
        fps_frames        = 0;
        fps_render_us_sum = 0;
        fps_acq_us_sum    = 0;
        fps_draw_us_sum   = 0;
        fps_pres_us_sum   = 0;
        fps_win_start_ms  = now_ms;
        if (now_ms - last_fps_log_ms >= 2000) {
            last_fps_log_ms = now_ms;
            Serial.printf("[P4] FPS=%.1f (acq=%.2f draw=%.2f pres=%.2f ms) [fill=%lu chk=%lu rib=%lu num=%lu dig=%lu us] fb=%p\n",
                          g_disp_fps, avg_acq_ms, avg_draw_ms, avg_pres_ms,
                          (unsigned long)g_prof_fill_us, (unsigned long)g_prof_chk_us,
                          (unsigned long)g_prof_rib_us, (unsigned long)g_prof_num_us,
                          (unsigned long)g_prof_dig_us, canvas.getBuffer());
        }
    }
}
