#include <Arduino.h>
#include <Preferences.h>
#include <driver/twai.h>
#include "board_waveshare_43b.h"
#include "copen_can_decoder.h"
#include "gr_logo_bitmap.h"

static LGFX_Waveshare_43B lcd;
static LGFX_Sprite canvas;

static copen_meter_state_t g_meter_state;
static SemaphoreHandle_t g_state_mutex = NULL;

// 8 Selectable Screen Modes (R35 GR Cluster + Defi Street/Circuit/Sport/Analog + R56 S3 CHASSIS)
enum ScreenMode {
    SCREEN_R35_CLUSTER    = 0,
    SCREEN_STREET_TACHO   = 1,
    SCREEN_STREET_MULTI   = 2,
    SCREEN_DEFI_CIRCUIT   = 3,
    SCREEN_SPORT_MATRIX   = 4,
    SCREEN_ANALOG_GAUGES  = 5,
    SCREEN_CHASSIS_WHEELS = 6,
    SCREEN_CAN_MONITOR    = 7,
    SCREEN_MODE_COUNT     = 8
};
static volatile ScreenMode g_screen_mode = SCREEN_R35_CLUSTER;
static bool                g_lang_ja     = false;

// ============================================================================
// Human-Centric Automotive OEM Palette (16-bit RGB565)
// Designed for High Legibility & Zero Glare at Night and Track
// ============================================================================
#define UI_COLOR_BG_DARK        0x0882  // RGB(14, 17, 22) - Deep velvet obsidian
#define UI_COLOR_CARD_BG        0x10C4  // RGB(22, 26, 35) - Muted dark slate surface
#define UI_COLOR_CARD_BORDER    0x2987  // RGB(40, 48, 62) - Subtle clean card border
#define UI_COLOR_BAR_TRACK      0x1905  // RGB(28, 34, 46) - Inactive gauge bar track

#define UI_COLOR_TEXT_PRIMARY   0xF7BF  // RGB(241, 245, 249) - Crisp off-white
#define UI_COLOR_TEXT_MUTED     0x7C53  // RGB(125, 138, 158) - Muted slate gray
#define UI_COLOR_TEXT_DIM       0x320A  // RGB(55, 65, 81) - Subtle secondary / inactive

#define UI_COLOR_ACCENT_NORMAL  0xCEBC  // RGB(203, 213, 225) - Cool slate white
#define UI_COLOR_ACCENT_WARN    0xF4E1  // RGB(245, 158, 11) - Warm Amber
#define UI_COLOR_ACCENT_CRIT    0xD924  // RGB(220, 38, 38) - Racing Crimson
#define UI_COLOR_ACCENT_BLUE    0x3C1E  // RGB(59, 130, 246) - Subtle OEM cool blue

// Semantic Sensor Identity Colors (Muted Automotive LED Tones)
#define UI_COLOR_WATER_BLUE     0x3DFF  // #38bdf8 - Sky/Ice Blue for Water Temp
#define UI_COLOR_OIL_AMBER      0xFC87  // #fb923c - Warm Amber-Orange for Oil Temp
#define UI_COLOR_BOOST_CYAN     0x7E9F  // #7dd3fc - Cool Ice Cyan-White for Boost
#define UI_COLOR_ACCEL_GREEN    0x3693  // #34d399 - Soft Emerald for Accel
#define UI_COLOR_BRAKE_RED      0xFB8E  // #f87171 - Coral Red for Brake
#define UI_COLOR_SEG_GHOST      0x10E4  // #161c26 - Unlit 7-segment ghost background
#define UI_COLOR_DIAL_FACE      0x0841  // #080a0e - Deep matte analog dial face

// R35 Cluster Specific Palette (Matches esp32-r35-meter/index.html)
#define R35_COLOR_DASH_BG       0x0021  // #05070B
#define R35_COLOR_DIAL_BG       0x0862  // #0B0D12
#define R35_COLOR_BEZEL_OUTER   0x73AE  // #727578 Gunmetal highlight
#define R35_COLOR_BEZEL_MID     0x39E8  // #3A3D43 Gunmetal mid
#define R35_COLOR_BEZEL_INNER   0x18E4  // #1B1C20 Inner dark rim
#define R35_COLOR_BLUE_RING     0x451A  // #45A1D6 Cool pale-blue inner glow ring
#define R35_COLOR_TICK_MINOR    0x9D5B  // #9AA9D8 Cool silver-blue minor ticks
#define R35_COLOR_REDLINE       0xF943  // #FF2A18 Racing redline
#define R35_COLOR_NEEDLE_CORE   0xF9C3  // #FF3919 Glowing orange-red needle
#define R35_COLOR_NEEDLE_GLOW   0xFCA8  // #FF9442 Needle highlight spine
#define R35_COLOR_CAP_RIM       0x2124  // Subtle dark charcoal rim blending into dial
#define R35_COLOR_CAP_CORE      0x0841  // Deep matte obsidian matching dial face
#define R35_COLOR_CAP_INNER     0x1083  // Subtle recessed inner ring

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

static uint8_t g_sport_slots[6]        = { SENS_RPM, SENS_BOOST, SENS_ACCEL, SENS_BRAKE, SENS_WATER, SENS_IAT };
static uint8_t g_analog_slots[3]       = { SENS_BOOST, SENS_WATER, SENS_IAT };
static uint8_t g_street_tacho_slots[1] = { SENS_OIL };
static uint8_t g_street_multi_slots[5] = { SENS_RPM, SENS_IAT, SENS_BATT, SENS_ACCEL, SENS_IGN };
static uint8_t g_defi_circuit_slots[4] = { SENS_BATT, SENS_ACCEL, SENS_IAT, SENS_BOOST };
static bool    g_has_seen_live_can     = false;

static void load_slot_array(Preferences &prefs, const char *key, uint8_t *dst, size_t count) {
    uint8_t tmp[8];
    if (count > sizeof(tmp)) return;
    if (prefs.getBytesLength(key) != count) return;
    if (prefs.getBytes(key, tmp, count) != count) return;
    for (size_t i = 0; i < count; i++) {
        if (tmp[i] >= SENS_COUNT) return;
    }
    memcpy(dst, tmp, count);
}

static void load_user_prefs() {
    Preferences prefs;
    if (!prefs.begin("grcopen_cfg", true)) return;
    if (prefs.getUChar("ver", 0) != 1) {
        prefs.end();
        return;
    }
    uint8_t saved_mode = prefs.getUChar("mode", (uint8_t)g_screen_mode);
    if (saved_mode < SCREEN_MODE_COUNT) {
        g_screen_mode = (ScreenMode)saved_mode;
    }
    g_lang_ja = (prefs.getUChar("lang", 0) != 0);
    load_slot_array(prefs, "sport",  g_sport_slots,        6);
    load_slot_array(prefs, "analog", g_analog_slots,       3);
    load_slot_array(prefs, "st1",    g_street_tacho_slots, 1);
    load_slot_array(prefs, "st2",    g_street_multi_slots, 5);
    load_slot_array(prefs, "cir",    g_defi_circuit_slots, 4);
    prefs.end();
}

static void save_user_prefs(bool include_mode) {
    Preferences prefs;
    if (!prefs.begin("grcopen_cfg", false)) return;
    prefs.putUChar("ver", 1);
    prefs.putUChar("lang", g_lang_ja ? 1 : 0);
    prefs.putBytes("sport",  g_sport_slots,        6);
    prefs.putBytes("analog", g_analog_slots,       3);
    prefs.putBytes("st1",    g_street_tacho_slots, 1);
    prefs.putBytes("st2",    g_street_multi_slots, 5);
    prefs.putBytes("cir",    g_defi_circuit_slots, 4);
    if (include_mode) {
        prefs.putUChar("mode", (uint8_t)g_screen_mode);
    }
    prefs.end();
}

static void save_mode_pref(ScreenMode mode) {
    Preferences prefs;
    if (!prefs.begin("grcopen_cfg", false)) return;
    prefs.putUChar("ver", 1);
    prefs.putUChar("mode", (uint8_t)mode);
    prefs.end();
}

// Rolling History Ring-Buffer for Matrix Transition Graphs (Sparklines)
#define SENSOR_HIST_LEN 44
static float    g_sensor_hist[SENS_COUNT][SENSOR_HIST_LEN];
static uint8_t  g_sensor_hist_count = 0;
static uint8_t  g_sensor_hist_head  = 0;
static uint32_t g_last_hist_ms      = 0;

// G-Force Trail History for CHASSIS G-Force Circle
#define G_TRAIL_LEN 20
static float    g_trail_lat[G_TRAIL_LEN];
static float    g_trail_lon[G_TRAIL_LEN];
static uint8_t  g_trail_count = 0;
static uint8_t  g_trail_head  = 0;
static uint32_t g_last_g_trail_ms = 0;

static bool    g_picker_active   = false;
static uint8_t g_picker_slot_idx = 0;

static const char * const k_sensor_short_names[SENS_COUNT] = {
    "ENGINE RPM", "BOOST bar",   "ACCEL POS",  "BRAKE POS",
    "WATER TEMP", "OIL TEMP",    "INTAKE IAT", "SPEED km/h",
    "STEER ANGL", "LATERAL G",   "LONGITUD G", "ENG TORQUE",
    "IGN TIMING", "MAP PRESS",   "BATTERY V",  "WHEEL SLIP"
};

static const char * const k_sensor_short_names_ja[SENS_COUNT] = {
    "回転数",   "ブースト", "アクセル", "ブレーキ",
    "水温",     "油温",     "吸気温",   "車速",
    "舵角",     "横G",      "前後G",    "トルク",
    "点火時期", "吸気圧",   "電圧",     "スリップ"
};

static const char * const k_mode_labels[SCREEN_MODE_COUNT] = {
    "[1: R35 GR]",
    "[2: STREET 1]",
    "[3: STREET 2]",
    "[4: CIRCUIT]",
    "[5: SPORT]",
    "[6: ANALOG]",
    "[7: CHASSIS]",
    "[8: CAN]"
};

static const char * const k_mode_labels_ja[SCREEN_MODE_COUNT] = {
    "[1: R35 GR]",
    "[2: ストリート1]",
    "[3: ストリート2]",
    "[4: サーキット]",
    "[5: スポーツ]",
    "[6: アナログ]",
    "[7: シャーシ/G]",
    "[8: CANモニタ]"
};

static inline const char* ui_str(const char *en, const char *ja) {
    return g_lang_ja ? ja : en;
}

static inline const lgfx::IFont* ui_font_xs() {
    return g_lang_ja ? (const lgfx::IFont *)&fonts::lgfxJapanGothicP_12 : (const lgfx::IFont *)&fonts::Font0;
}

static inline const lgfx::IFont* ui_font_sm() {
    return g_lang_ja ? (const lgfx::IFont *)&fonts::lgfxJapanGothicP_16 : (const lgfx::IFont *)&fonts::Font2;
}

static inline const lgfx::IFont* ui_font_md() {
    return g_lang_ja ? (const lgfx::IFont *)&fonts::lgfxJapanGothicP_24 : (const lgfx::IFont *)&fonts::Font4;
}

static inline const char* sensor_short_name(uint8_t sid) {
    uint8_t idx = sid % SENS_COUNT;
    return g_lang_ja ? k_sensor_short_names_ja[idx] : k_sensor_short_names[idx];
}

static inline const char* current_mode_label() {
    return g_lang_ja ? k_mode_labels_ja[(int)g_screen_mode] : k_mode_labels[(int)g_screen_mode];
}

static bool init_twai_driver(bool listen_only) {
    twai_stop();
    twai_driver_uninstall();

    twai_mode_t mode = listen_only ? TWAI_MODE_LISTEN_ONLY : TWAI_MODE_NORMAL;
    twai_general_config_t g_config = TWAI_GENERAL_CONFIG_DEFAULT(
        (gpio_num_t)WS43B_CAN_TX_PIN,
        (gpio_num_t)WS43B_CAN_RX_PIN,
        mode
    );
    g_config.rx_queue_len = 128;

    twai_timing_config_t t_config = TWAI_TIMING_CONFIG_500KBITS();
    twai_filter_config_t f_config = TWAI_FILTER_CONFIG_ACCEPT_ALL();

    if (twai_driver_install(&g_config, &t_config, &f_config) != ESP_OK) return false;
    if (twai_start() != ESP_OK) return false;
    return true;
}

static void step_copen_simulation(copen_meter_state_t *st, uint32_t now_ms) {
    // 1.8s Defi/R35-Style Opening Ceremony Full-Scale Sweep on startup
    if (now_ms < 1800) {
        float sweep = (now_ms < 900) ? ((float)now_ms / 900.0f) : (1.0f - ((float)(now_ms - 900) / 900.0f));
        float ease = sweep * sweep * (3.0f - 2.0f * sweep);
        st->rpm          = ease * 8000.0f;
        st->speed_kmh    = ease * 180.0f;
        st->boost_bar    = -1.0f + ease * 3.0f;
        st->map_kpa      = st->baro_kpa + st->boost_bar * 100.0f;
        st->coolant_c    = 50.0f + ease * 80.0f;
        st->iat_c        = ease * 80.0f;
        st->oil_c        = 50.0f + ease * 90.0f;
        st->throttle_pct = ease * 100.0f;
        st->brake_pct    = ease * 100.0f;
        st->lat_g        = sinf(ease * 6.283f) * 1.1f;
        st->lon_g        = cosf(ease * 6.283f) * 0.9f;
        st->gear_char    = '8';
        return;
    }
    copen_step_simulation(st, now_ms);
}

static inline void transition_from_sim_to_live(copen_meter_state_t *st) {
    if (st->sim_mode) {
        st->sim_mode           = false;
        st->rpm                = 0.0f;
        st->speed_kmh          = 0.0f;
        st->boost_bar          = -0.60f;
        st->map_kpa            = st->baro_kpa - 60.0f;
        st->throttle_pct       = 0.0f;
        st->brake_pct          = 0.0f;
        st->steering_deg       = 0.0f;
        st->lat_g              = 0.0f;
        st->lon_g              = 0.0f;
        st->yaw_rate_dps       = 0.0f;
        st->coolant_c          = 0.0f;
        st->oil_c              = 0.0f;
        st->iat_c              = 0.0f;
        st->ign_timing_deg     = 0.0f;
        st->engine_torque_nm   = 0.0f;
        st->gear_char          = 'N';
        st->gear_num           = 0;
        st->reverse_engaged    = false;
        st->clutch_pressed     = false;
        st->brake_pressed      = false;
        st->vsc_active         = false;
        st->prev_speed_ms      = 0;
        st->prev_speed_kmh     = 0.0f;
        st->spd_win_head       = 0;
        st->spd_win_count      = 0;
        st->has_native_rpm     = false;
        st->has_native_wheels  = false;
        st->has_native_g_sensor = false;
        st->has_native_lat_g    = false;
        st->has_native_brake    = false;
        st->has_obd_coolant    = false;
        st->has_obd_oil        = false;
        st->has_obd_map        = false;
        st->has_obd_iat        = false;
        st->has_obd_ign        = false;
        st->has_obd_batt       = false;
        st->has_obd_thr_abs    = false;
        st->has_obd_rel_thr    = false;
        st->has_obd_pedal_d    = false;
        st->has_live_rpm       = false;
        st->has_live_speed     = false;
        st->has_live_thr       = false;
        copen_clear_peaks_to_min(st);
    }
}

static void can_task(void *pvParameters) {
    (void)pvParameters;
    bool current_listen_only = false;
    init_twai_driver(current_listen_only);

    uint32_t last_poll_ms     = 0;
    uint32_t last_probe_ms    = 0;
    uint32_t last_sim_ms      = 0;
    uint32_t last_bus_chk_ms  = 0;
    uint32_t poll_tick        = 0;
    uint8_t  fast_idx         = 0;
    uint8_t  slow_step        = 0;
    const uint8_t fast_pids[4] = { 0x0C, 0x0D, 0x0B, 0x11 }; // RPM, Speed, MAP/Boost, Throttle
    const uint8_t slow_pids[8] = { 0x05, 0x0F, 0x0E, 0x42, 0x33, 0x5C, 0x45, 0x49 }; // Coolant, IAT, Ign, Batt, Baro, Oil, RelThr, PedalD

    for (;;) {
        uint32_t now_ms = millis();

        // 1. Drain onboard wired TWAI CAN controller (OBD-II Pin 6 CANH / Pin 14 CANL)
        twai_message_t rx_msg;
        while (twai_receive(&rx_msg, pdMS_TO_TICKS(1)) == ESP_OK) {
            if (!rx_msg.rtr && xSemaphoreTake(g_state_mutex, pdMS_TO_TICKS(5)) == pdTRUE) {
                g_has_seen_live_can = true;
                transition_from_sim_to_live(&g_meter_state);
                copen_decode_can_frame(&g_meter_state, rx_msg.identifier, rx_msg.data_length_code, rx_msg.data, now_ms);
                xSemaphoreGive(g_state_mutex);
            }
        }

        // 2. Fast auto-recovery from any Bus-Off / Glitch when plugging OBD cable (200ms check)
        if (now_ms - last_bus_chk_ms >= 200) {
            last_bus_chk_ms = now_ms;
            twai_status_info_t twai_st;
            if (twai_get_status_info(&twai_st) == ESP_OK) {
                if (twai_st.state == TWAI_STATE_BUS_OFF) {
                    twai_initiate_recovery();
                } else if (twai_st.state == TWAI_STATE_STOPPED) {
                    twai_start();
                }
            }
        }

        if (xSemaphoreTake(g_state_mutex, pdMS_TO_TICKS(5)) == pdTRUE) {
            if (g_meter_state.listen_only_mode != current_listen_only) {
                current_listen_only = g_meter_state.listen_only_mode;
                init_twai_driver(current_listen_only);
            }

            if (!g_has_seen_live_can && g_meter_state.sim_mode) {
                if (now_ms - last_sim_ms >= 40) {
                    last_sim_ms = now_ms;
                    step_copen_simulation(&g_meter_state, now_ms);
                }
                // Gentle OBD-II Mode 01 probe (every 500ms after opening sweep) to detect live GR Copen ECU
                if (!g_meter_state.listen_only_mode && now_ms >= 2000 && (now_ms - last_probe_ms >= 500)) {
                    last_probe_ms = now_ms;
                    twai_message_t tx_msg = {};
                    copen_build_obd_pid_request(0x0C, &tx_msg.identifier, &tx_msg.data_length_code, tx_msg.data);
                    twai_transmit(&tx_msg, 0);
                }
            } else if (g_has_seen_live_can) {
                if (now_ms - g_meter_state.last_rx_ms > 2000) {
                    g_meter_state.rpm          = 0.0f;
                    g_meter_state.speed_kmh    = 0.0f;
                    g_meter_state.throttle_pct = 0.0f;
                    g_meter_state.gear_char    = 'N';
                }
            }

            // Active OBD-II ISO 15765-4 PID polling on live car
            if (!g_meter_state.listen_only_mode && g_has_seen_live_can && !g_meter_state.sim_mode) {
                uint32_t poll_interval = g_meter_state.has_native_rpm ? 90 : 30;
                if (now_ms - last_poll_ms >= poll_interval) {
                    last_poll_ms = now_ms;
                    uint8_t pid;
                    if (!g_meter_state.has_native_rpm) {
                        // Interleave fast powertrain PIDs (4:1) with slow thermal/volt/ext-thr PIDs
                        if ((poll_tick % 5) == 4) {
                            pid = slow_pids[slow_step++ % 8];
                        } else {
                            uint8_t fslot = fast_idx++ & 0x03;
                            pid = fast_pids[fslot];
                            if (fslot == 3) {
                                if (g_meter_state.has_obd_rel_thr) {
                                    pid = 0x45;
                                } else if (g_meter_state.has_obd_pedal_d && !g_meter_state.has_obd_thr_abs) {
                                    pid = 0x49;
                                }
                            }
                        }
                    } else {
                        if ((poll_tick & 1U) == 0) {
                            pid = 0x0B; // Keep Boost/MAP fast even if native RPM/Speed is present
                        } else {
                            pid = slow_pids[slow_step++ % 8];
                        }
                    }
                    poll_tick++;
                    twai_message_t tx_msg = {};
                    copen_build_obd_pid_request(pid, &tx_msg.identifier, &tx_msg.data_length_code, tx_msg.data);
                    twai_transmit(&tx_msg, 0);
                }
            }
            xSemaphoreGive(g_state_mutex);
        }
        vTaskDelay(pdMS_TO_TICKS(g_has_seen_live_can ? 2 : 5));
    }
}

// ============================================================================
// Shared Internal-SRAM (DRAM) Text Scratch Sprite & Per-Buffer Cache Helpers
// Eliminates SPI-Flash-to-PSRAM MSPI turnarounds & full-screen clears
// ============================================================================
static LGFX_Sprite s_sram_txt_spr;
static bool        s_sram_txt_ok = false;

static int8_t   s_fb_mode[2]     = { -1, -1 };
static uint32_t s_fb_dock_sig[2] = { 0xFFFFFFFFu, 0xFFFFFFFFu };
static bool     s_hdr_prev_warn[2] = { false, false };

static void invalidate_all_fb_caches() {
    s_fb_mode[0]       = -1;
    s_fb_mode[1]       = -1;
    s_fb_dock_sig[0]   = 0xFFFFFFFFu;
    s_fb_dock_sig[1]   = 0xFFFFFFFFu;
    s_hdr_prev_warn[0] = false;
    s_hdr_prev_warn[1] = false;
}

static void safe_clear_screen(uint16_t col) {
    for (int y = 0; y < 480; y += 30) {
        int h = (y + 30 <= 480) ? 30 : (480 - y);
        canvas.fillRect(0, y, 800, h, col);
        esp_rom_delay_us(150);
    }
}

static void strip_plus_for_font6(const char *src, char *dst, size_t dst_len) {
    size_t j = 0;
    for (size_t i = 0; src[i] != '\0' && j + 1 < dst_len; i++) {
        if (src[i] == '+') continue;
        dst[j++] = src[i];
    }
    dst[j] = '\0';
}

static bool blit_sram_spr_to_canvas(int x, int y, int w, int h) {
    uint16_t *dst_fb = (uint16_t *)canvas.getBuffer();
    if (!s_sram_txt_ok || !dst_fb || w <= 0 || h <= 0 || w > 340 || h > 60) return false;
    const uint16_t *src_sram = (const uint16_t *)s_sram_txt_spr.getBuffer();
    if (!src_sram) return false;
    int spr_stride = s_sram_txt_spr.width();
    int x0 = (x < 0) ? 0 : x;
    int y0 = (y < 0) ? 0 : y;
    int x1 = (x + w > 800) ? 800 : (x + w);
    int y1 = (y + h > 480) ? 480 : (y + h);
    int copy_w = x1 - x0;
    if (copy_w <= 0 || y0 >= y1) return false;
    int sx_off = x0 - x;
    size_t row_bytes = (size_t)copy_w * sizeof(uint16_t);
    for (int row = y0; row < y1; row++) {
        memcpy(dst_fb + row * 800 + x0,
               src_sram + (row - y) * spr_stride + sx_off,
               row_bytes);
    }
    return true;
}

static void draw_sram_text_box(
    int x, int y, int w, int h, uint16_t bg_col,
    const lgfx::IFont *font, const char *txt, uint16_t fg_col,
    textdatum_t datum, int rel_tx, int rel_ty
) {
    if (w <= 0 || h <= 0) return;
    if (s_sram_txt_ok && w <= 340 && h <= 60) {
        s_sram_txt_spr.fillRect(0, 0, w, h, bg_col);
        s_sram_txt_spr.setFont(font);
        s_sram_txt_spr.setTextSize(1);
        s_sram_txt_spr.setTextDatum(datum);
        s_sram_txt_spr.setTextColor(fg_col);
        s_sram_txt_spr.drawString(txt, rel_tx, rel_ty);
        if (blit_sram_spr_to_canvas(x, y, w, h)) return;
    }
    canvas.fillRect(x, y, w, h, bg_col);
    canvas.setFont(font);
    canvas.setTextSize(1);
    canvas.setTextDatum(datum);
    canvas.setTextColor(fg_col);
    canvas.drawString(txt, x + rel_tx, y + rel_ty);
}

// ============================================================================
// Pro Motorsport Header & Bottom Dock Bar (Shared across views)
// ============================================================================
static uint32_t g_peak_reset_flash_ms = 0;

static void draw_bottom_dock_only(const copen_meter_state_t &st) {
    (void)st;
    const int dock_xs[3] = { 22, 279, 536 };
    const int dock_w = 242, dock_h = 44, dock_y = 426;
    bool rst_flash = (g_peak_reset_flash_ms != 0 && (uint32_t)(millis() - g_peak_reset_flash_ms) < 900UL);

    // 1. Mode / Tab Switch Button
    canvas.fillRoundRect(dock_xs[0], dock_y, dock_w, dock_h, 6, UI_COLOR_CARD_BG);
    canvas.drawRoundRect(dock_xs[0], dock_y, dock_w, dock_h, 6, UI_COLOR_ACCENT_NORMAL);
    canvas.setFont(ui_font_sm());
    canvas.setTextSize(1);
    canvas.setTextDatum(textdatum_t::middle_center);
    canvas.setTextColor(UI_COLOR_TEXT_PRIMARY);
    canvas.drawString(current_mode_label(), dock_xs[0] + dock_w / 2, dock_y + dock_h / 2);

    // 2. Peak Reset Button (Active Amber border + Bright White label + Green confirmation flash)
    uint16_t rst_border = rst_flash ? UI_COLOR_ACCEL_GREEN : UI_COLOR_ACCENT_WARN;
    uint16_t rst_text   = rst_flash ? UI_COLOR_ACCEL_GREEN : UI_COLOR_TEXT_PRIMARY;
    canvas.fillRoundRect(dock_xs[1], dock_y, dock_w, dock_h, 6, UI_COLOR_CARD_BG);
    canvas.drawRoundRect(dock_xs[1], dock_y, dock_w, dock_h, 6, rst_border);
    canvas.setFont(ui_font_sm());
    canvas.setTextColor(rst_text);
    canvas.drawString(rst_flash ? ui_str("RESET OK!", "リセット完了!") : ui_str("PEAK RESET", "ピークリセット"),
                      dock_xs[1] + dock_w / 2, dock_y + dock_h / 2);

    // 3. Language Toggle Button (EN / 日本語)
    canvas.fillRoundRect(dock_xs[2], dock_y, dock_w, dock_h, 6, UI_COLOR_CARD_BG);
    canvas.drawRoundRect(dock_xs[2], dock_y, dock_w, dock_h, 6, g_lang_ja ? 0x05FF : UI_COLOR_CARD_BORDER);
    canvas.setFont(&fonts::lgfxJapanGothicP_16);
    canvas.setTextColor(g_lang_ja ? 0x05FF : UI_COLOR_TEXT_PRIMARY);
    canvas.drawString(g_lang_ja ? "言語: 日本語 / EN" : "LANG: EN / 日本語", dock_xs[2] + dock_w / 2, dock_y + dock_h / 2);
}

static void update_dock_if_needed(const copen_meter_state_t &st, uint8_t buf_idx, bool force) {
    bool rst_flash = (g_peak_reset_flash_ms != 0 && (uint32_t)(millis() - g_peak_reset_flash_ms) < 900UL);
    uint32_t dock_sig = ((uint32_t)g_screen_mode & 0x0Fu) | (g_lang_ja ? 0x10u : 0u) | (rst_flash ? 0x20u : 0u);
    if (force || dock_sig != s_fb_dock_sig[buf_idx]) {
        s_fb_dock_sig[buf_idx] = dock_sig;
        draw_bottom_dock_only(st);
    }
}

static void draw_top_header_dynamic(const copen_meter_state_t &st, uint32_t now_ms, uint8_t buf_idx, bool full_init) {
    if (full_init) {
        canvas.setFont(&fonts::Font2);
        canvas.setTextSize(1);
        canvas.setTextDatum(textdatum_t::top_left);
        canvas.setTextColor(UI_COLOR_TEXT_MUTED);
        canvas.drawString("GR COPEN LA400A", 24, 12);
    }

    uint16_t dot_col = st.sim_mode ? UI_COLOR_TEXT_DIM : UI_COLOR_ACCEL_GREEN;
    canvas.fillCircle(176, 19, 4, dot_col);

    const int pair_count = 8;
    const int total_segs = pair_count * 2;
    const int seg_w = 12, seg_gap = 4;
    const int cluster_w = total_segs * seg_w + (total_segs - 1) * seg_gap;
    const int start_x = (800 - cluster_w) / 2;

    float eff_shift_rpm = (st.coolant_c < COPEN_COLD_COOLANT_LIMIT_C) ? (float)COPEN_COLD_SHIFT_RPM : (float)COPEN_SHIFT_RPM_RED_FLASH;
    float eff_start_rpm = (st.coolant_c < COPEN_COLD_COOLANT_LIMIT_C) ? (float)COPEN_COLD_SHIFT_START : (float)COPEN_SHIFT_RPM_START;
    float shift_norm = (st.rpm - eff_start_rpm) / (eff_shift_rpm - eff_start_rpm);
    if (shift_norm < 0.0f) shift_norm = 0.0f;
    if (shift_norm > 1.0f) shift_norm = 1.0f;
    int active_pairs = (now_ms < 1800) ? (int)((st.rpm / (float)COPEN_MAX_RPM) * pair_count) : (int)roundf(shift_norm * pair_count);
    bool flash_all   = (st.rpm >= eff_shift_rpm) && ((now_ms / 70) % 2 == 0);

    bool cold_rev_warn = (st.coolant_c < COPEN_COLD_COOLANT_LIMIT_C && st.rpm >= COPEN_COLD_SHIFT_RPM);
    bool warn_on = (((now_ms / 180) % 2 == 0) && (st.coolant_c >= COPEN_WARN_COOLANT_CRIT_C || st.oil_c >= COPEN_WARN_OIL_CRIT_C || st.boost_bar >= COPEN_WARN_BOOST_CRIT_BAR || cold_rev_warn));

    if (s_hdr_prev_warn[buf_idx] && !warn_on) {
        canvas.fillRect(220, 5, 360, 26, UI_COLOR_BG_DARK);
    }

    for (int i = 0; i < total_segs; i++) {
        int dist = (i < pair_count) ? i : (total_segs - 1 - i);
        bool is_lit = (dist < active_pairs) || flash_all;
        uint16_t acol = (dist >= 5 || flash_all) ? UI_COLOR_ACCENT_CRIT : UI_COLOR_ACCENT_WARN;
        canvas.fillRoundRect(start_x + i * (seg_w + seg_gap), 9, seg_w, 18, 3, is_lit ? acol : UI_COLOR_BAR_TRACK);
    }

    if (warn_on) {
        canvas.fillRoundRect(220, 5, 360, 26, 6, UI_COLOR_ACCENT_CRIT);
        canvas.setFont(ui_font_sm());
        canvas.setTextSize(1);
        canvas.setTextDatum(textdatum_t::middle_center);
        canvas.setTextColor(UI_COLOR_TEXT_PRIMARY);
        char warn_buf[64];
        if (st.coolant_c >= COPEN_WARN_COOLANT_CRIT_C) snprintf(warn_buf, sizeof(warn_buf), ui_str("! WARNING: COOLANT %.0f C !", "! 警告: 水温異常 %.0f C !"), st.coolant_c);
        else if (st.oil_c >= COPEN_WARN_OIL_CRIT_C) snprintf(warn_buf, sizeof(warn_buf), ui_str("! WARNING: OIL TEMP %.0f C !", "! 警告: 油温異常 %.0f C !"), st.oil_c);
        else if (st.boost_bar >= COPEN_WARN_BOOST_CRIT_BAR) snprintf(warn_buf, sizeof(warn_buf), ui_str("! WARNING: OVERBOOST %+.2f !", "! 警告: 過給圧異常 %+.2f !"), st.boost_bar);
        else snprintf(warn_buf, sizeof(warn_buf), ui_str("! COLD ENGINE REV LIMIT %.0f C !", "! 冷間高回転注意 %.0f C !"), st.coolant_c);
        canvas.drawString(warn_buf, 400, 18);
    }
    s_hdr_prev_warn[buf_idx] = warn_on;

    bool is_shift_red = (st.rpm >= eff_shift_rpm);
    uint16_t gear_border = is_shift_red ? UI_COLOR_ACCENT_CRIT : (st.clutch_pressed ? UI_COLOR_TEXT_DIM : UI_COLOR_CARD_BORDER);
    canvas.fillRoundRect(644, 6, 134, 28, 6, UI_COLOR_CARD_BG);
    canvas.drawRoundRect(644, 6, 134, 28, 6, gear_border);

    char gear_spd_str[20];
    snprintf(gear_spd_str, sizeof(gear_spd_str), "[%c] %3.0f", st.gear_char, st.speed_kmh);
    draw_sram_text_box(650, 9, 82, 22, UI_COLOR_CARD_BG, &fonts::Font2, gear_spd_str,
                       is_shift_red ? UI_COLOR_ACCENT_CRIT : UI_COLOR_TEXT_PRIMARY,
                       textdatum_t::middle_left, 2, 11);

    canvas.setFont(&fonts::Font2);
    canvas.setTextSize(1);
    canvas.setTextDatum(textdatum_t::middle_left);
    canvas.setTextColor(UI_COLOR_TEXT_MUTED);
    canvas.drawString("km/h", 736, 20);
}

static void get_sensor_display_params(
    const copen_meter_state_t &st, uint8_t sensor_id,
    char *val_buf, size_t val_len,
    char *peak_buf, size_t peak_len,
    float *cur_val, float *peak_val, float *min_val, float *max_val,
    float *warn_t, float *crit_t, uint16_t *base_col, uint16_t *mid_col
) {
    *base_col = UI_COLOR_ACCENT_NORMAL; *mid_col = UI_COLOR_ACCENT_WARN;
    switch (sensor_id) {
        case SENS_RPM:
            *cur_val = st.rpm; *peak_val = st.peak_rpm; *min_val = 0; *max_val = 8000; *warn_t = 6500.0f; *crit_t = 7000.0f;
            *base_col = UI_COLOR_TEXT_PRIMARY;
            snprintf(val_buf, val_len, "%4.0f rpm", st.rpm);
            snprintf(peak_buf, peak_len, "PK:%4.0f", st.peak_rpm);
            break;
        case SENS_BOOST: {
            float pb = (st.peak_boost_bar > -1.0f) ? st.peak_boost_bar : st.boost_bar;
            *cur_val = st.boost_bar; *peak_val = pb; *min_val = -1.0f; *max_val = 2.0f; *warn_t = COPEN_WARN_BOOST_WARN_BAR; *crit_t = COPEN_WARN_BOOST_CRIT_BAR;
            *base_col = UI_COLOR_BOOST_CYAN; *mid_col = UI_COLOR_ACCENT_WARN;
            snprintf(val_buf, val_len, "%+5.2f bar", st.boost_bar);
            snprintf(peak_buf, peak_len, "PK:%+4.2f", pb);
            break;
        }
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
        case SENS_WATER: {
            float pw = (st.peak_coolant_c > -39.0f) ? st.peak_coolant_c : st.coolant_c;
            *cur_val = st.coolant_c; *peak_val = pw; *min_val = 40; *max_val = 130; *warn_t = COPEN_WARN_COOLANT_WARN_C; *crit_t = COPEN_WARN_COOLANT_CRIT_C;
            *base_col = UI_COLOR_WATER_BLUE; *mid_col = UI_COLOR_ACCENT_WARN;
            snprintf(val_buf, val_len, "%3.0f C", st.coolant_c);
            snprintf(peak_buf, peak_len, "PK:%3.0fC", pw);
            break;
        }
        case SENS_OIL: {
            float po = (st.peak_oil_c > -39.0f) ? st.peak_oil_c : st.oil_c;
            *cur_val = st.oil_c; *peak_val = po; *min_val = 40; *max_val = 140; *warn_t = COPEN_WARN_OIL_WARN_C; *crit_t = COPEN_WARN_OIL_CRIT_C;
            *base_col = UI_COLOR_OIL_AMBER; *mid_col = UI_COLOR_ACCENT_WARN;
            snprintf(val_buf, val_len, "%3.0f C", st.oil_c);
            snprintf(peak_buf, peak_len, "PK:%3.0fC", po);
            break;
        }
        case SENS_IAT: {
            float pi = (st.peak_iat_c > -39.0f) ? st.peak_iat_c : st.iat_c;
            *cur_val = st.iat_c; *peak_val = pi; *min_val = 0; *max_val = 80; *warn_t = COPEN_WARN_IAT_WARN_C; *crit_t = COPEN_WARN_IAT_CRIT_C;
            *base_col = UI_COLOR_WATER_BLUE; *mid_col = UI_COLOR_ACCENT_WARN;
            snprintf(val_buf, val_len, "%3.0f C", st.iat_c);
            snprintf(peak_buf, peak_len, "PK:%3.0fC", pi);
            break;
        }
        case SENS_SPEED:
            *cur_val = st.speed_kmh; *peak_val = st.peak_speed_kmh; *min_val = 0; *max_val = 180; *warn_t = 181; *crit_t = 182;
            snprintf(val_buf, val_len, "%3.0f km/h", st.speed_kmh);
            snprintf(peak_buf, peak_len, "PK:%3.0f", st.peak_speed_kmh);
            break;
        case SENS_STEER:
            *cur_val = st.steering_deg; *peak_val = st.peak_steer_deg; *min_val = -360; *max_val = 360; *warn_t = 361; *crit_t = 362;
            snprintf(val_buf, val_len, "%+4.0f deg", st.steering_deg);
            snprintf(peak_buf, peak_len, "PK:%3.0fd", st.peak_steer_deg);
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
            *cur_val = st.engine_torque_nm; *peak_val = st.peak_torque_nm; *min_val = 0; *max_val = 140; *warn_t = 141; *crit_t = 142;
            snprintf(val_buf, val_len, "%3.0f Nm", st.engine_torque_nm);
            snprintf(peak_buf, peak_len, "PK:%3.0fNm", st.peak_torque_nm);
            break;
        case SENS_IGN: {
            float pign = (st.peak_ign_deg > -63.0f) ? st.peak_ign_deg : st.ign_timing_deg;
            *cur_val = st.ign_timing_deg; *peak_val = pign; *min_val = -10; *max_val = 45; *warn_t = 46; *crit_t = 47;
            snprintf(val_buf, val_len, "%+4.1f deg", st.ign_timing_deg);
            snprintf(peak_buf, peak_len, "PK:%+.0fd", pign);
            break;
        }
        case SENS_MAP:
            *cur_val = st.map_kpa; *peak_val = st.peak_map_kpa; *min_val = 20; *max_val = 260; *warn_t = 225; *crit_t = 250;
            snprintf(val_buf, val_len, "%3.0f kPa", st.map_kpa);
            snprintf(peak_buf, peak_len, "PK:%3.0fkPa", st.peak_map_kpa);
            break;
        case SENS_BATT: {
            float pbat = (st.peak_batt_v > 0.1f) ? st.peak_batt_v : st.battery_v;
            *cur_val = st.battery_v; *peak_val = pbat; *min_val = 11.0f; *max_val = 15.5f; *warn_t = 14.8f; *crit_t = 15.2f;
            *base_col = UI_COLOR_ACCEL_GREEN;
            snprintf(val_buf, val_len, "%4.2f V", st.battery_v);
            snprintf(peak_buf, peak_len, "PK:%4.2fV", pbat);
            break;
        }
        default: {
            float slip = fabsf(fmaxf(st.wheel_fl_kmh, st.wheel_fr_kmh) - fminf(st.wheel_rl_kmh, st.wheel_rr_kmh));
            *cur_val = slip; *peak_val = st.peak_slip_kmh; *min_val = 0; *max_val = 15.0f; *warn_t = 3.5f; *crit_t = 7.0f;
            snprintf(val_buf, val_len, "%4.1f km/h", slip);
            snprintf(peak_buf, peak_len, "PK:%4.1f", st.peak_slip_kmh);
            break;
        }
    }
}

static float get_sensor_raw_value(const copen_meter_state_t &st, uint8_t sensor_id) {
    switch (sensor_id) {
        case SENS_RPM:    return st.rpm;
        case SENS_BOOST:  return st.boost_bar;
        case SENS_ACCEL:  return st.throttle_pct;
        case SENS_BRAKE:  return st.brake_pct;
        case SENS_WATER:  return st.coolant_c;
        case SENS_OIL:    return st.oil_c;
        case SENS_IAT:    return st.iat_c;
        case SENS_SPEED:  return st.speed_kmh;
        case SENS_STEER:  return st.steering_deg;
        case SENS_LAT_G:  return fabsf(st.lat_g);
        case SENS_LON_G:  return fabsf(st.lon_g);
        case SENS_TORQUE: return st.engine_torque_nm;
        case SENS_IGN:    return st.ign_timing_deg;
        case SENS_MAP:    return st.map_kpa;
        case SENS_BATT:   return st.battery_v;
        default:          return fabsf(fmaxf(st.wheel_fl_kmh, st.wheel_fr_kmh) - fminf(st.wheel_rl_kmh, st.wheel_rr_kmh));
    }
}

static void format_sensor_num_and_unit(const copen_meter_state_t &st, uint8_t sensor_id, char *num_buf, size_t nlen, const char **unit_out) {
    switch (sensor_id) {
        case SENS_RPM:    snprintf(num_buf, nlen, "%.0f", st.rpm);              *unit_out = "rpm"; break;
        case SENS_BOOST:  snprintf(num_buf, nlen, "%+.2f", st.boost_bar);       *unit_out = "bar"; break;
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

// ============================================================================
// MODE 0 (STARTUP): R35 GT-R STYLE GR COPEN CLUSTER + GR LOGO + BOTTOM DOCK
// Faithfully matches esp32-r35-meter/index.html, shifted -30px vertically
// so all 5 dials + GR logo sit cleanly above the permanent bottom dock (y>=426)
// ============================================================================
static LGFX_Sprite s_r35_bg_spr;
static bool        s_r35_bg_tried = false;
static bool        s_r35_bg_ready = false;

static float r35_val_to_deg(float val, float min_v, float max_v, float start_deg, float sweep_deg) {
    float c = val;
    if (c < min_v) c = min_v;
    if (c > max_v) c = max_v;
    return start_deg + ((c - min_v) / (max_v - min_v)) * sweep_deg;
}

template <typename GFX>
static void r35_draw_arc_band(GFX &gfx, int cx, int cy, int r_in, int r_out, float start_deg, float end_deg, uint16_t col) {
    float span = end_deg - start_deg;
    int steps = (int)ceilf(fabsf(span) / 3.0f);
    if (steps < 1) steps = 1;
    float prev_rad = start_deg * (PI / 180.0f);
    int x0i = cx + (int)roundf(cosf(prev_rad) * r_in);
    int y0i = cy + (int)roundf(sinf(prev_rad) * r_in);
    int x0o = cx + (int)roundf(cosf(prev_rad) * r_out);
    int y0o = cy + (int)roundf(sinf(prev_rad) * r_out);
    for (int i = 1; i <= steps; i++) {
        float deg = start_deg + (span * (float)i) / (float)steps;
        float rad = deg * (PI / 180.0f);
        int x1i = cx + (int)roundf(cosf(rad) * r_in);
        int y1i = cy + (int)roundf(sinf(rad) * r_in);
        int x1o = cx + (int)roundf(cosf(rad) * r_out);
        int y1o = cy + (int)roundf(sinf(rad) * r_out);
        gfx.fillTriangle(x0i, y0i, x0o, y0o, x1o, y1o, col);
        gfx.fillTriangle(x0i, y0i, x1o, y1o, x1i, y1i, col);
        x0i = x1i; y0i = y1i; x0o = x1o; y0o = y1o;
    }
}

template <typename GFX>
static void r35_draw_gunmetal_bezel(GFX &gfx, int cx, int cy, int r_outer, int r_dial) {
    gfx.fillCircle(cx, cy, r_outer, R35_COLOR_BEZEL_MID);
    // Top-left & bottom-right metallic specular highlights
    r35_draw_arc_band(gfx, cx, cy, r_outer - 4, r_outer, 195.0f, 310.0f, R35_COLOR_BEZEL_OUTER);
    r35_draw_arc_band(gfx, cx, cy, r_outer - 4, r_outer, 20.0f, 95.0f, R35_COLOR_BEZEL_OUTER);
    gfx.fillCircle(cx, cy, r_outer - 4, R35_COLOR_BEZEL_INNER);
    gfx.fillCircle(cx, cy, r_dial, R35_COLOR_DIAL_BG);
    // Subtle pale-blue inner tick glow ring
    gfx.drawCircle(cx, cy, r_dial - 1, 0x1A68);
    gfx.drawCircle(cx, cy, r_dial - 2, 0x11C6);
}

template <typename GFX>
static void r35_draw_tick_line(GFX &gfx, int cx, int cy, float deg, int r_in, int r_out, int width_px, uint16_t col) {
    float rad = deg * (PI / 180.0f);
    float cs = cosf(rad), sn = sinf(rad);
    int x0 = cx + (int)roundf(cs * r_in);
    int y0 = cy + (int)roundf(sn * r_in);
    int x1 = cx + (int)roundf(cs * r_out);
    int y1 = cy + (int)roundf(sn * r_out);
    if (width_px <= 1) {
        gfx.drawLine(x0, y0, x1, y1, col);
    } else {
        float px = -sn * ((float)width_px * 0.45f);
        float py =  cs * ((float)width_px * 0.45f);
        gfx.fillTriangle(x0 + (int)px, y0 + (int)py, x0 - (int)px, y0 - (int)py, x1 + (int)px, y1 + (int)py, col);
        gfx.fillTriangle(x1 + (int)px, y1 + (int)py, x0 - (int)px, y0 - (int)py, x1 - (int)px, y1 - (int)py, col);
    }
}

template <typename GFX>
static void r35_draw_small_gauge_static(
    GFX &gfx, int cx, int cy,
    float min_v, float max_v, float step_v, float major_step, float warn_start,
    const char * const labels_txt[], const float labels_val[], const uint16_t labels_col[], int label_cnt,
    const char *title_txt, int title_y, const char *unit_txt, int unit_y
) {
    const float start_deg = 140.0f;
    const float sweep_deg = 260.0f;
    r35_draw_gunmetal_bezel(gfx, cx, cy, 72, 67);

    float warn_deg = r35_val_to_deg(warn_start, min_v, max_v, start_deg, sweep_deg);
    float end_deg  = start_deg + sweep_deg;
    r35_draw_arc_band(gfx, cx, cy, 64, 65, start_deg, warn_deg, R35_COLOR_BLUE_RING);
    r35_draw_arc_band(gfx, cx, cy, 62, 65, warn_deg, end_deg, R35_COLOR_REDLINE);

    int count = (int)roundf((max_v - min_v) / step_v);
    for (int i = 0; i <= count; i++) {
        float val = min_v + (float)i * step_v;
        float deg = r35_val_to_deg(val, min_v, max_v, start_deg, sweep_deg);
        float mod = fmodf(val - min_v, major_step);
        bool is_major = (fabsf(mod) < 0.001f) || (fabsf(major_step - mod) < 0.001f);
        bool is_red   = (val >= warn_start - 0.001f);
        uint16_t tcol = is_red ? R35_COLOR_REDLINE : (is_major ? 0xFFFF : R35_COLOR_TICK_MINOR);
        r35_draw_tick_line(gfx, cx, cy, deg, is_major ? 57 : 60, 65, is_major ? 2 : 1, tcol);
    }

    gfx.setFont(&fonts::Font2);
    gfx.setTextSize(1);
    gfx.setTextDatum(textdatum_t::middle_center);
    for (int i = 0; i < label_cnt; i++) {
        float deg = r35_val_to_deg(labels_val[i], min_v, max_v, start_deg, sweep_deg);
        float rad = deg * (PI / 180.0f);
        int lx = cx + (int)roundf(cosf(rad) * 45.0f);
        int ly = cy + (int)roundf(sinf(rad) * 45.0f);
        gfx.setTextColor(labels_col[i]);
        gfx.drawString(labels_txt[i], lx, ly);
    }

    gfx.setFont(ui_font_xs());
    gfx.setTextSize(1);
    gfx.setTextColor(0xD6DA);
    gfx.drawString(title_txt, cx, title_y);
    if (unit_txt && unit_txt[0] != '\0') {
        gfx.setFont(&fonts::Font0);
        gfx.drawString(unit_txt, cx, unit_y);
    }
}

template <typename GFX>
static void build_r35_static_scene(GFX &gfx) {
    gfx.fillScreen(R35_COLOR_DASH_BG);

    // Subtle hood curve accent near top
    for (int x = 20; x <= 780; x += 6) {
        float nx = ((float)x - 400.0f) / 380.0f;
        int y = 4 + (int)(nx * nx * 16.0f);
        gfx.drawPixel(x, y, 0x18E4);
        gfx.drawPixel(x + 1, y, 0x18E4);
    }

    // 1. LEFT: SPEEDOMETER (0 - 180 km/h, cx=140, cy=216)
    const int sp_cx = 140, sp_cy = 216;
    const float sp_start = 68.0f, sp_sweep = 224.0f;
    r35_draw_gunmetal_bezel(gfx, sp_cx, sp_cy, 138, 131);
    r35_draw_arc_band(gfx, sp_cx, sp_cy, 127, 129, sp_start, sp_start + sp_sweep, R35_COLOR_BLUE_RING);

    gfx.setFont(&fonts::Font4);
    gfx.setTextSize(1);
    gfx.setTextDatum(textdatum_t::middle_center);
    for (int v = 0; v <= 180; v += 5) {
        float deg = r35_val_to_deg((float)v, 0.0f, 180.0f, sp_start, sp_sweep);
        bool is_major = (v % 20 == 0);
        bool is_med   = (!is_major && (v % 10 == 0));
        int r_in = is_major ? 116 : (is_med ? 120 : 123);
        r35_draw_tick_line(gfx, sp_cx, sp_cy, deg, r_in, 128, is_major ? 3 : (is_med ? 2 : 1),
                           is_major ? 0xFFFF : R35_COLOR_TICK_MINOR);
        if (is_major) {
            float rad = deg * (PI / 180.0f);
            int lx = sp_cx + (int)roundf(cosf(rad) * 95.0f);
            int ly = sp_cy + (int)roundf(sinf(rad) * 95.0f);
            char buf[8];
            snprintf(buf, sizeof(buf), "%d", v);
            gfx.setFont(&fonts::Font2);
            gfx.setTextColor(0x0000);
            gfx.drawString(buf, lx - 1, ly);
            gfx.drawString(buf, lx + 1, ly);
            gfx.setTextColor(0xFFFF);
            gfx.drawString(buf, lx, ly);
        }
    }
    gfx.setFont(&fonts::Font2);
    gfx.setTextColor(0xDEFB);
    gfx.drawString("km/h", sp_cx, sp_cy - 48);

    // 2. CENTER: TACHOMETER (0 - 8 x1000 r/min, cx=366, cy=210, overlaps Speedo)
    const int tc_cx = 366, tc_cy = 210;
    const float tc_start = 132.5f, tc_sweep = 220.0f;
    r35_draw_gunmetal_bezel(gfx, tc_cx, tc_cy, 192, 183);

    float tc_red_start = r35_val_to_deg(7.0f, 0.0f, 8.0f, tc_start, tc_sweep);
    float tc_red_end   = tc_start + tc_sweep;
    r35_draw_arc_band(gfx, tc_cx, tc_cy, 179, 181, tc_start, tc_red_start, R35_COLOR_BLUE_RING);
    r35_draw_arc_band(gfx, tc_cx, tc_cy, 176, 181, tc_red_start, tc_red_end, R35_COLOR_REDLINE);

    // MFD Cutout inside lower-right of Tachometer dial, strictly clipped inside r=176
    // (leaves a clean 3px margin inside r=179 blue/red ring & r=183..192 bezel)
    for (int y = 242; y <= 382; y++) {
        float dy = (float)(y - tc_cy);
        float max_dx2 = 176.0f * 176.0f - dy * dy;
        if (max_dx2 <= 0.0f) continue;
        int max_dx = (int)floorf(sqrtf(max_dx2));
        int x_circle_l = tc_cx - max_dx;
        int x_circle_r = tc_cx + max_dx;
        int x_poly_l = (y < 296)
            ? (int)roundf(414.0f - ((float)(y - 242) / 54.0f) * (414.0f - 366.0f))
            : (int)roundf(366.0f - ((float)(y - 296) / 86.0f) * (366.0f - 334.0f));
        int xl = (x_poly_l > x_circle_l) ? x_poly_l : x_circle_l;
        if (x_circle_r >= xl) {
            gfx.drawFastHLine(xl, y, x_circle_r - xl + 1, 0x0841);
        }
    }
    gfx.drawLine(334, 378, 366, 296, 0xCE79);
    gfx.drawLine(366, 296, 414, 242, 0xCE79);
    gfx.drawLine(414, 242, 538, 242, 0xCE79);

    // Gear box outline & "km/h" label inside MFD
    gfx.fillRoundRect(406, 254, 50, 58, 5, 0x0862);
    gfx.drawRoundRect(406, 254, 50, 58, 5, 0xAD55);
    gfx.setFont(&fonts::Font2);
    gfx.setTextDatum(textdatum_t::bottom_right);
    gfx.setTextColor(0xCE79);
    gfx.drawString("km/h", 506, 310);

    // Tachometer ticks & numerals 0..8
    gfx.setTextDatum(textdatum_t::middle_center);
    for (int i = 0; i <= 32; i++) {
        float val = (float)i * 0.25f;
        float deg = r35_val_to_deg(val, 0.0f, 8.0f, tc_start, tc_sweep);
        bool is_major = (i % 4 == 0);
        bool is_med   = (!is_major && (i % 2 == 0));
        bool is_red   = (val >= 7.0f);
        int r_in = is_major ? 163 : (is_med ? 168 : 173);
        uint16_t tcol = is_red ? R35_COLOR_REDLINE : (is_major ? 0xFFFF : R35_COLOR_TICK_MINOR);
        r35_draw_tick_line(gfx, tc_cx, tc_cy, deg, r_in, 180, is_major ? 3 : (is_med ? 2 : 1), tcol);

        if (is_major) {
            float rad = deg * (PI / 180.0f);
            int lx = tc_cx + (int)roundf(cosf(rad) * 136.0f);
            int ly = tc_cy + (int)roundf(sinf(rad) * 136.0f);
            char buf[4];
            snprintf(buf, sizeof(buf), "%d", i / 4);
            gfx.setFont(&fonts::Font4);
            gfx.setTextColor(0x0000);
            gfx.drawString(buf, lx - 1, ly);
            gfx.drawString(buf, lx + 1, ly);
            gfx.setTextColor((i / 4 == 8) ? R35_COLOR_REDLINE : 0xFFFF);
            gfx.drawString(buf, lx, ly);
        }
    }
    gfx.setFont(&fonts::Font2);
    gfx.setTextColor(0xE73C);
    gfx.drawString("x1000r/min", tc_cx, tc_cy - 106);

    // 3. TOP-LEFT SUB-GAUGE: WATER TEMP (50 - 130 C, cx=614, cy=108)
    {
        const char * const wt_txt[2] = { "C", "H" };
        const float wt_val[2] = { 50.0f, 130.0f };
        const uint16_t wt_col[2] = { 0xFFFF, R35_COLOR_REDLINE };
        r35_draw_small_gauge_static(gfx, 614, 108, 50.0f, 130.0f, 10.0f, 20.0f, 110.0f,
                                    wt_txt, wt_val, wt_col, 2, ui_str("WATER", "水温"), 132, "", 0);
        // Thermometer icon at (614, 78)
        gfx.drawLine(614, 71, 614, 80, 0xE73C);
        gfx.fillCircle(614, 82, 2, 0xE73C);
        gfx.drawLine(614, 73, 617, 73, 0xE73C);
        gfx.drawLine(614, 76, 617, 76, 0xE73C);
        gfx.drawLine(608, 86, 620, 86, 0xE73C);
    }

    // 4. MIDDLE-RIGHT SUB-GAUGE: BOOST (-1.0 to +2.0 bar, cx=726, cy=210)
    {
        const char * const bt_txt[4] = { "-1", "0", "1", "2" };
        const float bt_val[4] = { -1.0f, 0.0f, 1.0f, 2.0f };
        const uint16_t bt_col[4] = { 0xFFFF, 0xFFFF, 0xFFFF, R35_COLOR_REDLINE };
        r35_draw_small_gauge_static(gfx, 726, 210, -1.0f, 2.0f, 0.25f, 0.5f, 1.5f,
                                    bt_txt, bt_val, bt_col, 4, ui_str("BOOST", "ブースト"), 184, "bar", 233);
    }

    // 5. BOTTOM-LEFT SUB-GAUGE: INTAKE TEMP (0 - 80 C, cx=614, cy=312)
    {
        const char * const it_txt[3] = { "0", "40", "80" };
        const float it_val[3] = { 0.0f, 40.0f, 80.0f };
        const uint16_t it_col[3] = { 0xFFFF, 0xFFFF, R35_COLOR_REDLINE };
        r35_draw_small_gauge_static(gfx, 614, 312, 0.0f, 80.0f, 10.0f, 20.0f, 60.0f,
                                    it_txt, it_val, it_col, 3, ui_str("INTAKE", "吸気温"), 336, "", 0);
    }

    // 6. BOTTOM-RIGHT: GR LOGO (108x58 at x=682, y=354, strictly above dock y=426)
    gfx.pushImage(682, 354, GR_LOGO_W, GR_LOGO_H, (const lgfx::rgb565_t *)k_gr_logo_rgb565);
}

struct R35Rect {
    int16_t x;
    int16_t y;
    int16_t w;
    int16_t h;
};

static bool     s_r35_fb_synced[2]        = { false, false };
static bool     s_r35_prev_valid[2]       = { false, false };
static bool     s_r35_prev_warn[2]        = { false, false };
static R35Rect  s_r35_prev_needle_rect[2][5];
static R35Rect  s_r35_prev_bst_pk[2];
static bool     s_r35_prev_bst_pk_valid[2] = { false, false };
static uint32_t s_r35_dock_sig[2]         = { 0xFFFFFFFFu, 0xFFFFFFFFu };

static inline void r35_invalidate_fb_cache() {
    s_r35_fb_synced[0]        = false;
    s_r35_fb_synced[1]        = false;
    s_r35_prev_valid[0]       = false;
    s_r35_prev_valid[1]       = false;
    s_r35_prev_bst_pk_valid[0] = false;
    s_r35_prev_bst_pk_valid[1] = false;
    s_r35_dock_sig[0]         = 0xFFFFFFFFu;
    s_r35_dock_sig[1]         = 0xFFFFFFFFu;
}

static void r35_restore_rect(uint16_t *dst_fb, const uint16_t *src_bg, int x, int y, int w, int h) {
    if (!dst_fb || !src_bg || w <= 0 || h <= 0) return;
    int x0 = (x < 0) ? 0 : x;
    int y0 = (y < 0) ? 0 : y;
    int x1 = (x + w > 800) ? 800 : (x + w);
    int y1 = (y + h > 422) ? 422 : (y + h);
    int copy_w = x1 - x0;
    if (copy_w <= 0 || y0 >= y1) return;
    size_t row_bytes = (size_t)copy_w * sizeof(uint16_t);
    for (int row = y0; row < y1; row++) {
        memcpy(dst_fb + row * 800 + x0, src_bg + row * 800 + x0, row_bytes);
    }
}

static R35Rect r35_draw_needle_and_cap(int cx, int cy, float deg, int len_front, int len_back, int half_base, int cap_r_out, int cap_r_in) {
    (void)cap_r_in;
    float rad = deg * (PI / 180.0f);
    float cs = cosf(rad), sn = sinf(rad);
    float px = -sn, py = cs;

    int tx = cx + (int)roundf(cs * (float)len_front);
    int ty = cy + (int)roundf(sn * (float)len_front);
    int bx = cx - (int)roundf(cs * (float)len_back);
    int by = cy - (int)roundf(sn * (float)len_back);

    int b1x = bx + (int)roundf(px * (float)half_base);
    int b1y = by + (int)roundf(py * (float)half_base);
    int b2x = bx - (int)roundf(px * (float)half_base);
    int b2y = by - (int)roundf(py * (float)half_base);

    canvas.fillTriangle(tx, ty, b1x, b1y, b2x, b2y, R35_COLOR_NEEDLE_CORE);
    canvas.drawLine(cx, cy,
                    tx - (int)roundf(cs * 3.0f),
                    ty - (int)roundf(sn * 3.0f),
                    R35_COLOR_NEEDLE_GLOW);

    // Dark matte cap blending seamlessly into the dial face
    canvas.fillCircle(cx, cy, cap_r_out, R35_COLOR_CAP_CORE);
    canvas.drawCircle(cx, cy, cap_r_out, R35_COLOR_CAP_RIM);
    if (cap_r_out > 2) {
        canvas.drawCircle(cx, cy, cap_r_out - 1, R35_COLOR_CAP_INNER);
    }
    if (cap_r_out >= 14) {
        canvas.fillCircle(cx, cy, 2, R35_COLOR_CAP_RIM);
    }

    int min_x = cx - cap_r_out;
    int max_x = cx + cap_r_out;
    int min_y = cy - cap_r_out;
    int max_y = cy + cap_r_out;
    int xs[3] = { tx, b1x, b2x };
    int ys[3] = { ty, b1y, b2y };
    for (int i = 0; i < 3; i++) {
        if (xs[i] < min_x) min_x = xs[i];
        if (xs[i] > max_x) max_x = xs[i];
        if (ys[i] < min_y) min_y = ys[i];
        if (ys[i] > max_y) max_y = ys[i];
    }
    min_x -= 3; min_y -= 3; max_x += 3; max_y += 3;
    R35Rect r = {
        (int16_t)min_x,
        (int16_t)min_y,
        (int16_t)(max_x - min_x + 1),
        (int16_t)(max_y - min_y + 1)
    };
    return r;
}

static void draw_r35_cluster_view(const copen_meter_state_t &st, uint32_t now_ms) {
    static bool s_r35_bg_lang = false;
    if (!s_r35_bg_tried) {
        s_r35_bg_tried = true;
        s_r35_bg_spr.setPsram(true);
        s_r35_bg_spr.setColorDepth(lgfx::rgb565_nonswapped);
        if (s_r35_bg_spr.createSprite(800, 422)) {
            build_r35_static_scene(s_r35_bg_spr);
            s_r35_bg_lang = g_lang_ja;
            s_r35_bg_ready = true;
        }
    } else if (s_r35_bg_ready && s_r35_bg_lang != g_lang_ja) {
        build_r35_static_scene(s_r35_bg_spr);
        s_r35_bg_lang = g_lang_ja;
        r35_invalidate_fb_cache();
    }

    uint8_t buf_idx = lcd.getBackBufferIndex() & 1;
    uint16_t *dst_fb = (uint16_t *)canvas.getBuffer();
    const uint16_t *src_bg = s_r35_bg_ready ? (const uint16_t *)s_r35_bg_spr.getBuffer() : nullptr;

    if (s_r35_bg_ready && dst_fb && src_bg) {
        if (!s_r35_fb_synced[buf_idx]) {
            // Copy static background once per buffer in small chunks so RGB DMA never starves
            for (int row = 0; row < 422; row += 16) {
                int h = (row + 16 <= 422) ? 16 : (422 - row);
                memcpy(dst_fb + row * 800, src_bg + row * 800, (size_t)h * 800 * sizeof(uint16_t));
                esp_rom_delay_us(200);
            }
            canvas.fillRect(0, 422, 800, 58, R35_COLOR_DASH_BG);
            canvas.setFont(&fonts::Font0);
            canvas.setTextSize(1);
            canvas.setTextDatum(textdatum_t::top_left);
            canvas.setTextColor(UI_COLOR_TEXT_MUTED);
            canvas.drawString("GR COPEN 5MT", 22, 9);
            s_r35_fb_synced[buf_idx]        = true;
            s_r35_prev_valid[buf_idx]       = false;
            s_r35_prev_bst_pk_valid[buf_idx] = false;
            s_r35_prev_warn[buf_idx]        = false;
            s_r35_dock_sig[buf_idx]         = 0xFFFFFFFFu;
        } else {
            // Incremental restore of only dynamic regions (needles + boost peak marker + MFD + 3 sub-readouts)
            if (s_r35_prev_valid[buf_idx]) {
                for (int i = 0; i < 5; i++) {
                    const R35Rect &nr = s_r35_prev_needle_rect[buf_idx][i];
                    r35_restore_rect(dst_fb, src_bg, nr.x, nr.y, nr.w, nr.h);
                }
            }
            if (s_r35_prev_bst_pk_valid[buf_idx]) {
                const R35Rect &pk = s_r35_prev_bst_pk[buf_idx];
                r35_restore_rect(dst_fb, src_bg, pk.x, pk.y, pk.w, pk.h);
            }
            r35_restore_rect(dst_fb, src_bg, 380, 252, 140, 108); // MFD gear, speed, SHIFT pill
            r35_restore_rect(dst_fb, src_bg, 582, 140, 64, 24);   // WATER digital
            r35_restore_rect(dst_fb, src_bg, 690, 241, 72, 24);   // BOOST digital
            r35_restore_rect(dst_fb, src_bg, 582, 344, 64, 24);   // INTAKE digital
            if (s_r35_prev_warn[buf_idx]) {
                r35_restore_rect(dst_fb, src_bg, 228, 2, 344, 26); // Top warning banner
            }
        }
    } else {
        build_r35_static_scene(canvas);
        canvas.setFont(&fonts::Font0);
        canvas.setTextSize(1);
        canvas.setTextDatum(textdatum_t::top_left);
        canvas.setTextColor(UI_COLOR_TEXT_MUTED);
        canvas.drawString("GR COPEN 5MT", 22, 9);
        s_r35_dock_sig[buf_idx] = 0xFFFFFFFFu;
    }

    // Smooth needle EMA damping (bypassed during 1.8s startup sweep)
    static float s_spd = 0.0f, s_rpm = 0.0f, s_wat = 88.0f, s_bst = -0.56f, s_iat = 32.0f;
    static bool  s_init = false;
    if (!s_init || now_ms < 1800) {
        s_spd = st.speed_kmh;
        s_rpm = st.rpm;
        s_wat = st.coolant_c;
        s_bst = st.boost_bar;
        s_iat = st.iat_c;
        s_init = true;
    } else {
        s_spd += (st.speed_kmh - s_spd) * 0.35f;
        s_rpm += (st.rpm       - s_rpm) * 0.42f;
        s_wat += (st.coolant_c - s_wat) * 0.18f;
        s_bst += (st.boost_bar - s_bst) * 0.38f;
        s_iat += (st.iat_c     - s_iat) * 0.18f;
    }

    // Top-left live CAN status dot
    uint16_t dot_col = st.sim_mode ? UI_COLOR_TEXT_DIM : UI_COLOR_ACCEL_GREEN;
    canvas.fillCircle(14, 12, 3, dot_col);

    // Master critical warning banner at top center if over-temp / overboost / cold-rev
    bool cold_rev_warn = (st.coolant_c < COPEN_COLD_COOLANT_LIMIT_C && st.rpm >= COPEN_COLD_SHIFT_RPM);
    bool warn_on = (((now_ms / 180) % 2 == 0) && (st.coolant_c >= COPEN_WARN_COOLANT_CRIT_C || st.boost_bar >= COPEN_WARN_BOOST_CRIT_BAR || cold_rev_warn));
    if (warn_on) {
        canvas.fillRoundRect(230, 4, 340, 22, 5, UI_COLOR_ACCENT_CRIT);
        canvas.setFont(ui_font_sm());
        canvas.setTextDatum(textdatum_t::middle_center);
        canvas.setTextColor(0xFFFF);
        char wbuf[56];
        if (st.coolant_c >= COPEN_WARN_COOLANT_CRIT_C) snprintf(wbuf, sizeof(wbuf), ui_str("! WATER TEMP %.0f C !", "! 水温異常 %.0f C !"), st.coolant_c);
        else if (st.boost_bar >= COPEN_WARN_BOOST_CRIT_BAR) snprintf(wbuf, sizeof(wbuf), ui_str("! OVERBOOST %+.2f bar !", "! 過給圧異常 %+.2f bar !"), st.boost_bar);
        else snprintf(wbuf, sizeof(wbuf), ui_str("! COLD REV LIMIT %.0f C !", "! 冷間高回転注意 %.0f C !"), st.coolant_c);
        canvas.drawString(wbuf, 400, 15);
    }
    s_r35_prev_warn[buf_idx] = warn_on;

    // MFD Dynamic Readouts inside Tachometer (drawn BEFORE tacho needle so needle sweeps over MFD cleanly)
    float eff_shift_rpm = (st.coolant_c < COPEN_COLD_COOLANT_LIMIT_C) ? (float)COPEN_COLD_SHIFT_RPM : (float)COPEN_R35_SHIFT_PILL_RPM;
    bool shift_on = (st.rpm >= eff_shift_rpm);

    char g_str[4] = { st.gear_char ? st.gear_char : 'N', '\0' };
    draw_sram_text_box(408, 256, 46, 54, 0x0862, &fonts::FreeSansBold24pt7b, g_str,
                       shift_on ? R35_COLOR_REDLINE : 0xFFFF, textdatum_t::middle_center, 23, 27);

    char spd_buf[12];
    snprintf(spd_buf, sizeof(spd_buf), "%.0f", s_spd);
    draw_sram_text_box(458, 258, 49, 34, 0x0841, &fonts::Font4, spd_buf,
                       0xFFFF, textdatum_t::middle_right, 48, 18);

    // SHIFT indicator pill
    canvas.fillRoundRect(382, 332, 76, 24, 4, shift_on ? R35_COLOR_REDLINE : 0x1083);
    canvas.drawRoundRect(382, 332, 76, 24, 4, shift_on ? 0xFD93 : 0xCE79);
    canvas.setFont(ui_font_sm());
    canvas.setTextDatum(textdatum_t::middle_center);
    canvas.setTextColor(shift_on ? 0xFFFF : 0xE73C);
    canvas.drawString(ui_str("SHIFT", "シフト"), 420, 344);

    // Sub-gauge digital readouts (drawn BEFORE needles so needles sweep over digits)
    char sub_buf[16];
    canvas.setFont(&fonts::Font2);
    canvas.setTextDatum(textdatum_t::middle_center);

    snprintf(sub_buf, sizeof(sub_buf), "%.0fC", st.coolant_c);
    canvas.setTextColor((st.coolant_c >= 110.0f) ? R35_COLOR_REDLINE : 0xEFFD);
    canvas.drawString(sub_buf, 614, 152);

    snprintf(sub_buf, sizeof(sub_buf), "%+.2f", st.boost_bar);
    canvas.setTextColor((st.boost_bar >= 1.50f) ? R35_COLOR_REDLINE : 0xEFFD);
    canvas.drawString(sub_buf, 726, 253);

    snprintf(sub_buf, sizeof(sub_buf), "%.0fC", st.iat_c);
    canvas.setTextColor((st.iat_c >= 60.0f) ? R35_COLOR_REDLINE : 0xEFFD);
    canvas.drawString(sub_buf, 614, 356);

    // 5 Sweeping Needles + Darkened Center Caps (record bounding boxes for next frame)
    float sp_deg  = r35_val_to_deg(s_spd, 0.0f, 180.0f, 68.0f, 224.0f);
    float tc_deg  = r35_val_to_deg(s_rpm / 1000.0f, 0.0f, 8.0f, 132.5f, 220.0f);
    float wt_deg  = r35_val_to_deg(s_wat, 50.0f, 130.0f, 140.0f, 260.0f);
    float bst_deg = r35_val_to_deg(s_bst, -1.0f, 2.0f, 140.0f, 260.0f);
    float iat_deg = r35_val_to_deg(s_iat, 0.0f, 80.0f, 140.0f, 260.0f);

    s_r35_prev_needle_rect[buf_idx][0] = r35_draw_needle_and_cap(140, 216, sp_deg,  120, 0, 4, 18, 14);
    s_r35_prev_needle_rect[buf_idx][1] = r35_draw_needle_and_cap(366, 210, tc_deg,  170, 0, 4, 24, 19);
    s_r35_prev_needle_rect[buf_idx][2] = r35_draw_needle_and_cap(614, 108, wt_deg,  58,  0, 3, 10,  7);
    s_r35_prev_needle_rect[buf_idx][3] = r35_draw_needle_and_cap(726, 210, bst_deg, 58,  0, 3, 10,  7);
    s_r35_prev_needle_rect[buf_idx][4] = r35_draw_needle_and_cap(614, 312, iat_deg, 58,  0, 3, 10,  7);

    // Draw R35 Boost Peak Hold marker dot on the Boost sub-gauge
    float bst_pk_val = (st.peak_boost_bar > -1.0f) ? st.peak_boost_bar : st.boost_bar;
    float bst_pk_deg = r35_val_to_deg(bst_pk_val, -1.0f, 2.0f, 140.0f, 260.0f);
    float bst_pk_rad = bst_pk_deg * (PI / 180.0f);
    int bpk_x = 726 + (int)roundf(cosf(bst_pk_rad) * 52.0f);
    int bpk_y = 210 + (int)roundf(sinf(bst_pk_rad) * 52.0f);
    canvas.fillCircle(bpk_x, bpk_y, 3, UI_COLOR_ACCENT_WARN);
    canvas.drawCircle(bpk_x, bpk_y, 3, 0xFFFF);
    s_r35_prev_bst_pk[buf_idx]       = { (int16_t)(bpk_x - 4), (int16_t)(bpk_y - 4), 9, 9 };
    s_r35_prev_bst_pk_valid[buf_idx] = true;

    s_r35_prev_valid[buf_idx] = true;

    s_fb_mode[buf_idx] = SCREEN_R35_CLUSTER;

    // Only redraw Bottom Dock when dock state changes
    update_dock_if_needed(st, buf_idx, false);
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

static void draw_7seg_digit(LGFX_Sprite &dst, int x, int y, int w, int h, char ch, uint16_t active_col, uint16_t ghost_col) {
    int t = (w >= 20) ? 5 : ((w >= 16) ? 4 : 3);
    int half_h = h / 2;
    uint8_t mask = get_seg7_mask(ch);

    dst.fillRoundRect(x + 2,     y,                  w - 4, t,          1, (mask & (1 << 0)) ? active_col : ghost_col);
    dst.fillRoundRect(x + w - t, y + 2,              t,     half_h - 3, 1, (mask & (1 << 1)) ? active_col : ghost_col);
    dst.fillRoundRect(x + w - t, y + half_h + 1,     t,     half_h - 3, 1, (mask & (1 << 2)) ? active_col : ghost_col);
    dst.fillRoundRect(x + 2,     y + h - t,          w - 4, t,          1, (mask & (1 << 3)) ? active_col : ghost_col);
    dst.fillRoundRect(x,         y + half_h + 1,     t,     half_h - 3, 1, (mask & (1 << 4)) ? active_col : ghost_col);
    dst.fillRoundRect(x,         y + 2,              t,     half_h - 3, 1, (mask & (1 << 5)) ? active_col : ghost_col);
    dst.fillRoundRect(x + 2,     y + half_h - t / 2, w - 4, t,          1, (mask & (1 << 6)) ? active_col : ghost_col);
}

static void draw_7seg_readout_to(LGFX_Sprite &dst, int cx, int cy, const char *num_str, const char *unit_str, int dw, int dh, uint16_t active_col, uint16_t unit_col) {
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

    dst.setFont(&fonts::Font2);
    dst.setTextSize(1);
    int unit_w = (unit_str && unit_str[0] != '\0') ? (dst.textWidth(unit_str) + 6) : 0;
    int cur_x = cx - (total_w + unit_w) / 2;
    int top_y = cy - dh / 2;

    for (int i = 0; i < d_cnt; i++) {
        draw_7seg_digit(dst, cur_x, top_y, dw, dh, digits[i], active_col, UI_COLOR_SEG_GHOST);
        cur_x += dw;
        if (has_dot[i]) {
            dst.fillCircle(cur_x + 3, top_y + dh - 3, 2, active_col);
            cur_x += dot_w;
        }
        cur_x += gap;
    }

    if (unit_str && unit_str[0] != '\0') {
        dst.setFont(&fonts::Font2);
        dst.setTextSize(1);
        dst.setTextDatum(textdatum_t::bottom_left);
        dst.setTextColor(unit_col);
        dst.drawString(unit_str, cur_x - gap + 5, top_y + dh);
    }
}

static void draw_7seg_sram_box(int cx, int cy, const char *num_str, const char *unit_str, int dw, int dh, uint16_t active_col, uint16_t unit_col) {
    const int bw = 128, bh = 46;
    if (s_sram_txt_ok) {
        s_sram_txt_spr.fillRect(0, 0, bw, bh, UI_COLOR_DIAL_FACE);
        draw_7seg_readout_to(s_sram_txt_spr, bw / 2, bh / 2, num_str, unit_str, dw, dh, active_col, unit_col);
        if (blit_sram_spr_to_canvas(cx - bw / 2, cy - bh / 2, bw, bh)) return;
    }
    canvas.fillRect(cx - bw / 2, cy - bh / 2, bw, bh, UI_COLOR_DIAL_FACE);
    draw_7seg_readout_to(canvas, cx, cy, num_str, unit_str, dw, dh, active_col, unit_col);
}

static void draw_custom_sensor_cell(int x, int y, int w, int h, const copen_meter_state_t &st, uint8_t sensor_id) {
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

    canvas.fillRoundRect(x, y, w, h, 8, UI_COLOR_CARD_BG);
    canvas.drawRoundRect(x, y, w, h, 8, border_col);
    canvas.fillRoundRect(x + 5, y + 10, 4, h - 20, 2, active_col);

    canvas.setFont(ui_font_sm());
    canvas.setTextSize(1);
    canvas.setTextDatum(textdatum_t::top_left);
    canvas.setTextColor(active_col);
    canvas.drawString(sensor_short_name(sensor_id), x + 15, y + 10);

    canvas.setFont(&fonts::Font2);
    canvas.setTextColor(is_crit ? UI_COLOR_ACCENT_CRIT : (is_warn ? UI_COLOR_ACCENT_WARN : UI_COLOR_TEXT_MUTED));
    canvas.drawString(peak_str, x + 15, y + 28);

    uint16_t num_col = is_crit ? UI_COLOR_ACCENT_CRIT : (is_warn ? UI_COLOR_ACCENT_WARN :
                       ((sensor_id == SENS_WATER || sensor_id == SENS_OIL) ? active_col : UI_COLOR_TEXT_PRIMARY));
    canvas.setFont(&fonts::Font4);
    canvas.setTextSize(1);
    canvas.setTextColor(num_col);
    canvas.drawString(num_str, x + 15, y + 48);

    int num_px_w = canvas.textWidth(num_str);
    canvas.setFont(&fonts::Font2);
    canvas.setTextSize(1);
    canvas.setTextColor(active_col);
    canvas.drawString(unit_str, x + 20 + num_px_w, y + 56);

    const int gx = x + 168, gy = y + 10, gw = w - 178, gh = 66;
    canvas.fillRoundRect(gx, gy, gw, gh, 5, UI_COLOR_DIAL_FACE);
    canvas.drawRoundRect(gx, gy, gw, gh, 5, UI_COLOR_BAR_TRACK);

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

    const int bar_x = x + 15, bar_y = y + 86, bar_w = w - 25, bar_h = 10;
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
    }
}

// ============================================================================
// MODE 1: STREET 1 (Defi DSDF Style Ribbon Tachometer, 0-9 scale, 7.5k redline)
// ============================================================================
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

static uint16_t s_st1_seg_col[2][49];
static char     s_st1_cell_str[2][5][16];
static uint16_t s_st1_cell_col[2][5];

static void draw_street1_numeral(int n) {
    const tacho_ribbon_pt_t &p = k_tacho_pts[1 + n * 5];
    int nx = (int)(p.xi * 0.78f + p.xo * 0.22f);
    int ny = (int)(p.yi * 0.78f + p.yo * 0.22f) - (n >= 5 ? 2 : 0);
    char n_str[4];
    snprintf(n_str, sizeof(n_str), "%d", n);

    canvas.setFont(&fonts::Font4);
    canvas.setTextSize(1);
    canvas.setTextDatum(textdatum_t::middle_center);
    canvas.setTextColor(0x0000);
    canvas.drawString(n_str, nx - 1, ny);
    canvas.drawString(n_str, nx + 1, ny);
    canvas.drawString(n_str, nx, ny - 1);
    canvas.drawString(n_str, nx, ny + 1);
    canvas.setTextColor(0xFFFF);
    canvas.drawString(n_str, nx, ny);
}

static void draw_street_tacho_view(const copen_meter_state_t &st, uint32_t now_ms) {
    uint8_t buf_idx = lcd.getBackBufferIndex() & 1;
    bool full_init = (s_fb_mode[buf_idx] != SCREEN_STREET_TACHO);

    float cur_rpm_k = st.rpm / 1000.0f;
    if (cur_rpm_k < 0.0f) cur_rpm_k = 0.0f;
    if (cur_rpm_k > 9.6f) cur_rpm_k = 9.6f;
    bool is_shift_flash = (st.rpm >= COPEN_SHIFT_RPM_RED_FLASH) && ((now_ms / 65) % 2 == 0);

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

    if (full_init) {
        safe_clear_screen(0x0000);
        canvas.fillRect(278, 134, 490, 260, 0x0841);

        int p75_xi = (k_tacho_pts[38].xi + k_tacho_pts[39].xi) / 2;
        const tacho_ribbon_pt_t &p92 = k_tacho_pts[47];
        canvas.fillRect(p75_xi - 4, 122, (p92.xi - p75_xi) + 8, 5, 0xE800);

        for (int i = 0; i < 39; i++) {
            canvas.drawLine(k_tacho_pts[i].xi, k_tacho_pts[i].yi, k_tacho_pts[i+1].xi, k_tacho_pts[i+1].yi, 0x6B6D);
            canvas.drawLine(k_tacho_pts[i].xi, k_tacho_pts[i].yi + 1, k_tacho_pts[i+1].xi, k_tacho_pts[i+1].yi + 1, 0x2124);
        }

        canvas.setFont(&fonts::Font2);
        canvas.setTextSize(1);
        canvas.setTextDatum(textdatum_t::top_left);
        canvas.setTextColor(0xFFFF);
        canvas.drawString("x1000", 46, 356);
        canvas.drawString("RPM",   46, 374);

        canvas.fillRect(278, 232, 490, 2, 0xAD55);
        canvas.fillRect(278, 334, 490, 2, 0xAD55);

        // Static Headers & Units
        canvas.setFont(ui_font_md());
        canvas.setTextDatum(textdatum_t::top_left);
        canvas.setTextColor(0xFFFF);
        canvas.drawString(ui_str("SPEED",    "車速"),     292, 138);
        canvas.drawString(ui_str("WATER T.", "水温"),     538, 138);
        canvas.drawString(ui_str("BOOST",    "ブースト"), 292, 240);
        canvas.drawString(ui_str("GEAR",     "ギア"),     542, 240);

        canvas.setFont(&fonts::Font2);
        canvas.setTextColor(0xCE79);
        canvas.drawString("km/h",    436, 144);
        canvas.drawString("C",       730, 144);
        canvas.drawString("x100kPa", 436, 246);

        // Bottom custom slot trapezoid & unit
        canvas.fillTriangle(296, 346, 486, 346, 504, 394, 0x4228);
        canvas.fillTriangle(296, 346, 504, 394, 278, 394, 0x4228);
        canvas.setFont(ui_font_md());
        canvas.setTextDatum(textdatum_t::middle_center);
        canvas.setTextColor(0xFFFF);
        canvas.drawString(sensor_short_name(b_sid), 392, 372);

        canvas.fillRect(278, 394, 490, 3, 0x6B6D);

        canvas.setFont(&fonts::Font2);
        canvas.setTextDatum(textdatum_t::bottom_left);
        canvas.setTextColor(0xCE79);
        canvas.drawString(b_unit_str, 706, 386);

        for (int i = 0; i < 49; i++) s_st1_seg_col[buf_idx][i] = 0xFFFF;
        for (int c = 0; c < 5; c++)  { s_st1_cell_str[buf_idx][c][0] = '\0'; s_st1_cell_col[buf_idx][c] = 0xFFFF; }
        s_fb_mode[buf_idx] = SCREEN_STREET_TACHO;
    }

    // 1. Incremental Ribbon Segment Updates (only redraw segments whose color changed)
    bool numeral_dirty[10];
    for (int n = 0; n < 10; n++) numeral_dirty[n] = full_init;

    for (int i = 0; i < 49; i++) {
        const tacho_ribbon_pt_t &p0 = k_tacho_pts[i];
        const tacho_ribbon_pt_t &p1 = k_tacho_pts[i + 1];
        float seg_t = p0.t;

        bool is_lit = (seg_t < 0.0f) || (cur_rpm_k > seg_t);
        bool is_red_marker = (seg_t >= 7.35f && seg_t <= 7.55f);

        uint16_t fill_col = 0x0000;
        if (is_red_marker) {
            fill_col = 0xE800;
        } else if (is_lit) {
            if (is_shift_flash && seg_t >= 5.5f) fill_col = UI_COLOR_ACCENT_CRIT;
            else if (seg_t >= 7.5f)              fill_col = 0xF800;
            else if (seg_t >= 5.8f)              fill_col = 0xFFE0;
            else                                 fill_col = 0xDF1C;
        }

        if (!full_init && s_st1_seg_col[buf_idx][i] == fill_col) continue;
        s_st1_seg_col[buf_idx][i] = fill_col;

        canvas.fillTriangle(p0.xi, p0.yi, p0.xo, p0.yo, p1.xo, p1.yo, fill_col);
        canvas.fillTriangle(p0.xi, p0.yi, p1.xo, p1.yo, p1.xi, p1.yi, fill_col);

        if (seg_t >= 0.0f) {
            bool is_major = (fabsf(seg_t - roundf(seg_t)) < 0.05f);
            if (is_lit || seg_t <= 7.5f) {
                canvas.drawLine(p0.xi, p0.yi, p0.xo, p0.yo, 0x0000);
                if (is_major) canvas.drawLine(p0.xi + 1, p0.yi, p0.xo + 1, p0.yo, 0x0000);
            } else {
                bool is_half_or_major = (fabsf((seg_t * 2.0f) - roundf(seg_t * 2.0f)) < 0.05f);
                if (is_half_or_major) {
                    uint16_t tcol = is_major ? 0xCE79 : 0x632C;
                    canvas.drawLine(p0.xi, p0.yi, p0.xo, p0.yo, tcol);
                    if (is_major) canvas.drawLine(p0.xi + 1, p0.yi, p0.xo + 1, p0.yo, tcol);
                }
            }
        }
        int near_n = (i - 1) / 5;
        for (int dn = -1; dn <= 1; dn++) {
            int nn = near_n + dn;
            if (nn >= 0 && nn <= 9) numeral_dirty[nn] = true;
        }
    }

    for (int n = 0; n <= 9; n++) {
        if (numeral_dirty[n]) draw_street1_numeral(n);
    }
    if (full_init) {
        for (int i = 0; i < 39; i++) {
            canvas.drawLine(k_tacho_pts[i].xi, k_tacho_pts[i].yi, k_tacho_pts[i+1].xi, k_tacho_pts[i+1].yi, 0x6B6D);
        }
    }

    // 2. Dirty-Checked Internal-SRAM Text Boxes for 5 Digital Values
    char spd_buf[16], w_buf[16], boost_buf[16], clean_buf[16];
    snprintf(spd_buf, sizeof(spd_buf), "%.0f", st.speed_kmh);
    snprintf(w_buf, sizeof(w_buf), "%.0f", st.coolant_c);
    snprintf(boost_buf, sizeof(boost_buf), "%.2f", st.boost_bar);
    uint16_t w_col = (st.coolant_c >= COPEN_WARN_COOLANT_CRIT_C) ? UI_COLOR_ACCENT_CRIT :
                     ((st.coolant_c >= COPEN_WARN_COOLANT_WARN_C) ? 0xFFE0 : 0xFFFF);
    uint16_t bst_col = (st.boost_bar >= COPEN_WARN_BOOST_CRIT_BAR) ? UI_COLOR_ACCENT_CRIT : 0xFFFF;
    char g_str[4] = { st.gear_char ? st.gear_char : 'N', '\0' };
    uint16_t g_col = is_shift_flash ? UI_COLOR_ACCENT_CRIT : 0xFFFF;
    strip_plus_for_font6(b_num_str, clean_buf, sizeof(clean_buf));

    const char *vals[5]  = { spd_buf, w_buf, boost_buf, g_str, clean_buf };
    uint16_t    cols[5]  = { 0xFFFF,  w_col, bst_col,   g_col, b_col };
    const int   bx[5]    = { 300, 560, 300, 668, 514 };
    const int   by[5]    = { 170, 170, 272, 272, 340 };
    const int   bw[5]    = { 206, 200, 206,  92, 188 };
    const int   bh[5]    = {  54,  54,  54,  54,  52 };

    for (int c = 0; c < 5; c++) {
        if (full_init || strcmp(s_st1_cell_str[buf_idx][c], vals[c]) != 0 || s_st1_cell_col[buf_idx][c] != cols[c]) {
            strncpy(s_st1_cell_str[buf_idx][c], vals[c], 15);
            s_st1_cell_str[buf_idx][c][15] = '\0';
            s_st1_cell_col[buf_idx][c] = cols[c];
            const lgfx::IFont *fnt = (c == 3) ? (const lgfx::IFont *)&fonts::FreeSansBold24pt7b : (const lgfx::IFont *)&fonts::Font6;
            int rel_y = (c == 3) ? 27 : bh[c];
            textdatum_t dtm = (c == 3) ? textdatum_t::middle_right : textdatum_t::bottom_right;
            draw_sram_text_box(bx[c], by[c], bw[c], bh[c], 0x0841, fnt, vals[c], cols[c], dtm, bw[c] - 4, rel_y);
        }
    }

    update_dock_if_needed(st, buf_idx, full_init);
}

// ============================================================================
// MODE 2: STREET 2 (Zero-Flicker Incremental 3-Column Street Grid Display)
// Uses Internal SRAM scratch sprite + per-cell dirty check (no fillScreen!)
// ============================================================================
static char     s_st2_cell_str[2][10][16];
static uint16_t s_st2_cell_col[2][10];

static void format_st2_custom_cell(const copen_meter_state_t &st, uint8_t sensor_id, char *out_str, size_t len, uint16_t *out_col, const char **out_unit) {
    uint8_t sid = sensor_id % SENS_COUNT;
    char val_str[24], peak_str[24], num_str[16];
    float cv, pv, mnv, mxv, wt, ct;
    uint16_t bc, mc;
    get_sensor_display_params(st, sid, val_str, sizeof(val_str), peak_str, sizeof(peak_str),
                              &cv, &pv, &mnv, &mxv, &wt, &ct, &bc, &mc);
    format_sensor_num_and_unit(st, sid, num_str, sizeof(num_str), out_unit);
    strip_plus_for_font6(num_str, out_str, len);
    bool is_crit = (cv >= ct);
    bool is_warn = (!is_crit && cv >= wt);
    *out_col = is_crit ? UI_COLOR_ACCENT_CRIT : (is_warn ? 0xFFE0 : 0xFFFF);
}

static void draw_street_multi_view(const copen_meter_state_t &st, uint32_t now_ms) {
    uint8_t buf_idx = lcd.getBackBufferIndex() & 1;
    bool full_init = (s_fb_mode[buf_idx] != SCREEN_STREET_MULTI);
    bool is_shift_flash = (st.rpm >= COPEN_SHIFT_RPM_RED_FLASH) && ((now_ms / 65) % 2 == 0);

    const int c1L = 48,  c1R = 256;
    const int c2L = 292, c2R = 504;
    const int c3L = 540, c3R = 752;

    char cell_str[10][16];
    uint16_t cell_col[10];
    const char *u0 = "", *u1 = "", *u2 = "", *u3 = "", *u4 = "";

    // Prepare all 10 cell strings & colors
    snprintf(cell_str[0], sizeof(cell_str[0]), "%.0f", st.coolant_c);
    cell_col[0] = (st.coolant_c >= COPEN_WARN_COOLANT_CRIT_C) ? UI_COLOR_ACCENT_CRIT :
                  ((st.coolant_c >= COPEN_WARN_COOLANT_WARN_C) ? 0xFFE0 : 0xFFFF);
    format_st2_custom_cell(st, g_street_multi_slots[0], cell_str[1], sizeof(cell_str[1]), &cell_col[1], &u0);
    format_st2_custom_cell(st, g_street_multi_slots[1], cell_str[2], sizeof(cell_str[2]), &cell_col[2], &u1);

    snprintf(cell_str[3], sizeof(cell_str[3]), "%.2f", st.boost_bar);
    cell_col[3] = (st.boost_bar >= COPEN_WARN_BOOST_CRIT_BAR) ? UI_COLOR_ACCENT_CRIT : 0xFFFF;
    snprintf(cell_str[4], sizeof(cell_str[4]), "%c", st.gear_char ? st.gear_char : 'N');
    cell_col[4] = is_shift_flash ? UI_COLOR_ACCENT_CRIT : 0xFFFF;
    format_st2_custom_cell(st, g_street_multi_slots[2], cell_str[5], sizeof(cell_str[5]), &cell_col[5], &u2);

    snprintf(cell_str[6], sizeof(cell_str[6]), "%.0f", st.oil_c);
    cell_col[6] = (st.oil_c >= COPEN_WARN_OIL_CRIT_C) ? UI_COLOR_ACCENT_CRIT :
                  ((st.oil_c >= COPEN_WARN_OIL_WARN_C) ? 0xFFE0 : 0xFFFF);
    format_st2_custom_cell(st, g_street_multi_slots[3], cell_str[7], sizeof(cell_str[7]), &cell_col[7], &u3);
    snprintf(cell_str[8], sizeof(cell_str[8]), "%.0f", st.speed_kmh);
    cell_col[8] = 0xFFFF;
    format_st2_custom_cell(st, g_street_multi_slots[4], cell_str[9], sizeof(cell_str[9]), &cell_col[9], &u4);

    if (full_init) {
        safe_clear_screen(0x0000);

        canvas.fillRect(44, 132, 712, 2, 0x9CD3);
        canvas.fillRect(44, 236, 712, 2, 0x9CD3);
        canvas.fillRect(44, 340, 712, 2, 0x9CD3);

        const char *titles[9] = {
            ui_str("WATER T.", "水温"),     sensor_short_name(g_street_multi_slots[0]), sensor_short_name(g_street_multi_slots[1]),
            ui_str("BOOST",    "ブースト"), ui_str("GEAR",    "ギア"),                  sensor_short_name(g_street_multi_slots[2]),
            ui_str("OIL T.",   "油温"),     sensor_short_name(g_street_multi_slots[3]), ui_str("G-SPEED", "車速")
        };
        const char *units[9] = {
            "C",       u0, u1,
            "x100kPa", "", u2,
            "C",       u3, "km/h"
        };
        const int colL[3] = { c1L, c2L, c3L };
        const int colR[3] = { c1R, c2R, c3R };
        const int rowY[3] = { 42, 146, 250 };

        canvas.setTextSize(1);
        for (int idx = 0; idx < 9; idx++) {
            int r = idx / 3, c = idx % 3;
            canvas.setFont(ui_font_sm());
            canvas.setTextDatum(textdatum_t::top_left);
            canvas.setTextColor(0xFFFF);
            canvas.drawString(titles[idx], colL[c], rowY[r]);
            if (units[idx][0] != '\0') {
                canvas.setFont(&fonts::Font2);
                canvas.setTextDatum(textdatum_t::top_right);
                canvas.setTextColor(0xCE79);
                canvas.drawString(units[idx], colR[c], rowY[r]);
            }
        }

        // Row 4 Trapezoid + Unit
        uint8_t b_sid = g_street_multi_slots[4] % SENS_COUNT;
        canvas.fillTriangle(308, 354, 484, 354, 500, 396, 0x39E7);
        canvas.fillTriangle(308, 354, 500, 396, 292, 396, 0x39E7);
        canvas.setFont(ui_font_md());
        canvas.setTextDatum(textdatum_t::middle_center);
        canvas.setTextColor(0xFFFF);
        canvas.drawString(sensor_short_name(b_sid), 396, 376);

        canvas.fillRect(292, 396, 462, 2, 0x6B6D);

        canvas.setFont(&fonts::Font2);
        canvas.setTextDatum(textdatum_t::bottom_left);
        canvas.setTextColor(0xCE79);
        canvas.drawString(u4, 704, 389);

        for (int i = 0; i < 10; i++) {
            s_st2_cell_str[buf_idx][i][0] = '\0';
            s_st2_cell_col[buf_idx][i] = 0xFFFF;
        }
        s_fb_mode[buf_idx] = SCREEN_STREET_MULTI;
    }

    // Update ONLY changed cells using 0-wait-state Internal SRAM text sprite!
    const int box_x[10] = {  48, 292, 540,  48, 292, 540,  48, 292, 540, 504 };
    const int box_y[10] = {  68,  68,  68, 172, 172, 172, 276, 276, 276, 344 };
    const int box_w[10] = { 210, 214, 214, 210, 214, 214, 210, 214, 214, 196 };
    const int box_h[10] = {  56,  56,  56,  56,  56,  56,  56,  56,  56,  50 };

    for (int i = 0; i < 10; i++) {
        if (full_init || strcmp(s_st2_cell_str[buf_idx][i], cell_str[i]) != 0 || s_st2_cell_col[buf_idx][i] != cell_col[i]) {
            strncpy(s_st2_cell_str[buf_idx][i], cell_str[i], 15);
            s_st2_cell_str[buf_idx][i][15] = '\0';
            s_st2_cell_col[buf_idx][i] = cell_col[i];
            const lgfx::IFont *fnt = (i == 4) ? (const lgfx::IFont *)&fonts::FreeSansBold24pt7b : (const lgfx::IFont *)&fonts::Font6;
            textdatum_t dtm = (i == 4) ? textdatum_t::middle_right : textdatum_t::bottom_right;
            int rel_y = (i == 4) ? 28 : box_h[i];
            draw_sram_text_box(box_x[i], box_y[i], box_w[i], box_h[i], 0x0000, fnt, cell_str[i], cell_col[i], dtm, box_w[i] - 4, rel_y);
        }
    }

    update_dock_if_needed(st, buf_idx, full_init);
}

// ============================================================================
// MODE 3: DEFI CIRCUIT DUAL-RING TACHO VIEW (Pure Black BG + GR Center Logo)
// Outer ring: 0..9 x1000 RPM | Inner ring: 0..10 x100 RPM | Selectable aux + bottom bar
// ============================================================================
static uint16_t s_cir_out_col[2][45];
static uint16_t s_cir_in_col[2][40];
static char     s_cir_cell_str[2][5][16];
static uint16_t s_cir_cell_col[2][5];

static void draw_defi_circuit_view(const copen_meter_state_t &st, uint32_t now_ms) {
    uint8_t buf_idx = lcd.getBackBufferIndex() & 1;
    bool full_init = (s_fb_mode[buf_idx] != SCREEN_DEFI_CIRCUIT);
    bool is_shift_flash = (st.rpm >= COPEN_SHIFT_RPM_RED_FLASH) && ((now_ms / 65) % 2 == 0);

    const int cx = 232, cy = 208;
    const float out_start_deg = 125.0f, out_span_deg = 225.0f; // 0..9 x1000 RPM (45 segs @ 5 deg)
    const float in_start_deg  = 135.0f, in_span_deg  = 200.0f; // 0..10 x100 RPM (40 segs @ 5 deg)

    static bool  s_trig_ready = false;
    static float s_out_cos[46], s_out_sin[46];
    static float s_in_cos[41],  s_in_sin[41];
    if (!s_trig_ready) {
        for (int i = 0; i <= 45; i++) {
            float rad = (out_start_deg + ((float)i / 45.0f) * out_span_deg) * (PI / 180.0f);
            s_out_cos[i] = cosf(rad);
            s_out_sin[i] = sinf(rad);
        }
        for (int i = 0; i <= 40; i++) {
            float rad = (in_start_deg + ((float)i / 40.0f) * in_span_deg) * (PI / 180.0f);
            s_in_cos[i] = cosf(rad);
            s_in_sin[i] = sinf(rad);
        }
        s_trig_ready = true;
    }

    auto draw_quad = [&](float c0, float s0, float c1, float s1, int r_in, int r_out, uint16_t col) {
        int xi0 = cx + (int)roundf(c0 * r_in),  yi0 = cy + (int)roundf(s0 * r_in);
        int xo0 = cx + (int)roundf(c0 * r_out), yo0 = cy + (int)roundf(s0 * r_out);
        int xi1 = cx + (int)roundf(c1 * r_in),  yi1 = cy + (int)roundf(s1 * r_in);
        int xo1 = cx + (int)roundf(c1 * r_out), yo1 = cy + (int)roundf(s1 * r_out);
        canvas.fillTriangle(xi0, yi0, xo0, yo0, xo1, yo1, col);
        canvas.fillTriangle(xi0, yi0, xo1, yo1, xi1, yi1, col);
    };

    auto draw_outlined_label = [&](const char *txt, const lgfx::IFont *fnt, int x, int y, uint16_t fg_col) {
        uint16_t *dst_fb = (uint16_t *)canvas.getBuffer();
        const int lw = 36, lh = 32;
        if (s_sram_txt_ok && dst_fb) {
            const uint16_t k_key = 0x0001;
            s_sram_txt_spr.fillRect(0, 0, lw, lh, k_key);
            s_sram_txt_spr.setFont(fnt);
            s_sram_txt_spr.setTextSize(1);
            s_sram_txt_spr.setTextDatum(textdatum_t::middle_center);
            s_sram_txt_spr.setTextColor(0x0000);
            s_sram_txt_spr.drawString(txt, 17, 16);
            s_sram_txt_spr.drawString(txt, 19, 16);
            s_sram_txt_spr.drawString(txt, 18, 15);
            s_sram_txt_spr.drawString(txt, 18, 17);
            s_sram_txt_spr.setTextColor(fg_col);
            s_sram_txt_spr.drawString(txt, 18, 16);

            const uint16_t *src = (const uint16_t *)s_sram_txt_spr.getBuffer();
            int stride = s_sram_txt_spr.width();
            int bx = x - lw / 2;
            int by = y - lh / 2;
            for (int r = 0; r < lh; r++) {
                int dy = by + r;
                if (dy < 0 || dy >= 480) continue;
                for (int c = 0; c < lw; c++) {
                    int dx = bx + c;
                    if (dx < 0 || dx >= 800) continue;
                    uint16_t px = src[r * stride + c];
                    if (px != k_key) {
                        dst_fb[dy * 800 + dx] = px;
                    }
                }
            }
            return;
        }
        canvas.setFont(fnt);
        canvas.setTextSize(1);
        canvas.setTextDatum(textdatum_t::middle_center);
        canvas.setTextColor(0x0000);
        canvas.drawString(txt, x - 1, y);
        canvas.drawString(txt, x + 1, y);
        canvas.drawString(txt, x, y - 1);
        canvas.drawString(txt, x, y + 1);
        canvas.setTextColor(fg_col);
        canvas.drawString(txt, x, y);
    };

    auto draw_out_tick = [&](int idx) {
        if (idx < 0 || idx > 45) return;
        bool is_maj = (idx % 5 == 0);
        int r_in_t = is_maj ? 171 : 176;
        uint16_t tcol = (idx >= 37) ? 0xF800 : 0xFFFF;
        int x0 = cx + (int)roundf(s_out_cos[idx] * r_in_t), y0 = cy + (int)roundf(s_out_sin[idx] * r_in_t);
        int x1 = cx + (int)roundf(s_out_cos[idx] * 182),    y1 = cy + (int)roundf(s_out_sin[idx] * 182);
        canvas.drawLine(x0, y0, x1, y1, tcol);
        if (is_maj) canvas.drawLine(x0 + 1, y0, x1 + 1, y1, tcol);
    };

    auto draw_in_tick = [&](int idx) {
        if (idx < 0 || idx > 40) return;
        bool is_maj = (idx % 4 == 0);
        int r_in_t = is_maj ? 110 : 113;
        int x0 = cx + (int)roundf(s_in_cos[idx] * r_in_t), y0 = cy + (int)roundf(s_in_sin[idx] * r_in_t);
        int x1 = cx + (int)roundf(s_in_cos[idx] * 116),    y1 = cy + (int)roundf(s_in_sin[idx] * 116);
        canvas.drawLine(x0, y0, x1, y1, 0xFFFF);
    };

    // Prepare 5 digital cell readouts (Slot 0, Slot 1, SPEED, Slot 2, Slot 3)
    char cell_str[5][16];
    uint16_t cell_col[5];
    const char *u0 = "", *u1 = "", *u2 = "", *u3 = "";
    format_st2_custom_cell(st, g_defi_circuit_slots[0], cell_str[0], sizeof(cell_str[0]), &cell_col[0], &u0);
    format_st2_custom_cell(st, g_defi_circuit_slots[1], cell_str[1], sizeof(cell_str[1]), &cell_col[1], &u1);
    snprintf(cell_str[2], sizeof(cell_str[2]), "%.0f", st.speed_kmh);
    cell_col[2] = 0xFFFF;
    format_st2_custom_cell(st, g_defi_circuit_slots[2], cell_str[3], sizeof(cell_str[3]), &cell_col[3], &u2);
    format_st2_custom_cell(st, g_defi_circuit_slots[3], cell_str[4], sizeof(cell_str[4]), &cell_col[4], &u3);

    if (full_init) {
        safe_clear_screen(0x0000);

        // 1. Bold Solid White Outer Bezel + Crisp Divider/Scale Rims (pure black gaps)
        r35_draw_arc_band(canvas, cx, cy, 199, 201, 0.0f, 360.0f, 0xCE79);
        r35_draw_arc_band(canvas, cx, cy, 192, 199, 0.0f, 360.0f, 0xFFFF);
        r35_draw_arc_band(canvas, cx, cy, 189, 192, 0.0f, 360.0f, 0xAD55);
        r35_draw_arc_band(canvas, cx, cy, 182, 186, 125.0f, 310.0f, 0x05FF);
        r35_draw_arc_band(canvas, cx, cy, 182, 186, 310.0f, 350.0f, 0xF800);

        r35_draw_arc_band(canvas, cx, cy, 121, 123, 0.0f, 360.0f, 0xFFFF);
        r35_draw_arc_band(canvas, cx, cy, 123, 125, 125.0f, 350.0f, 0x04BF);
        r35_draw_arc_band(canvas, cx, cy, 117, 120, 135.0f, 335.0f, 0x05FF);
        r35_draw_arc_band(canvas, cx, cy, 79,  81,  0.0f, 360.0f, 0xFFFF);

        // 2. Center Orb (Pure Black only + GR Logo, no extra sheen/dots)
        canvas.fillCircle(cx, cy, 78, 0x0000);
        const int gx0 = cx - GR_LOGO_W / 2;
        const int gy0 = cy - GR_LOGO_H / 2 - 8;
        for (int py = 0; py < GR_LOGO_H; py++) {
            for (int px = 0; px < GR_LOGO_W; px++) {
                uint16_t pcol = pgm_read_word(&k_gr_logo_rgb565[py * GR_LOGO_W + px]);
                if (pcol != 0x0021) {
                    canvas.drawPixel(gx0 + px, gy0 + py, pcol);
                }
            }
        }

        // 3. RPM Unit Micro-Labels ("x100 RPM" / "x1000 RPM") above SPEED banner
        canvas.setFont(&fonts::Font0);
        canvas.setTextSize(1);
        canvas.setTextDatum(textdatum_t::top_center);
        canvas.setTextColor(0xCE79);
        canvas.drawString("x100",  348, 208);
        canvas.drawString("RPM",   348, 218);
        canvas.drawString("x1000", 402, 208);
        canvas.drawString("RPM",   402, 218);

        // 4. Right-Side Glowing Blue Divider & Auxiliary Headers (Slot 0, Slot 1)
        canvas.fillRect(426, 113, 352, 3, 0x0297);
        canvas.fillRect(444, 114, 334, 1, 0x05FF);

        canvas.setFont(ui_font_md());
        canvas.setTextDatum(textdatum_t::top_left);
        canvas.setTextColor(0xFFFF);
        canvas.drawString(sensor_short_name(g_defi_circuit_slots[0]), 462, 14);
        canvas.drawString(sensor_short_name(g_defi_circuit_slots[1]), 462, 124);

        canvas.setFont(&fonts::Font2);
        canvas.setTextDatum(textdatum_t::top_right);
        canvas.setTextColor(0xCE79);
        if (u0[0] != '\0') canvas.drawString(u0, 772, 20);
        if (u1[0] != '\0') canvas.drawString(u1, 772, 130);

        // 5. Restrained Slanted SPEED + Slot 2 Banner (clear of GR Logo)
        canvas.fillTriangle(296, 238, 784, 238, 784, 340, 0x0000);
        canvas.fillTriangle(296, 238, 784, 340, 322, 340, 0x0000);

        canvas.fillRect(296, 238, 488, 3, 0x0297);
        canvas.fillRect(297, 239, 487, 1, 0x05FF);
        canvas.fillRect(322, 338, 462, 3, 0x0297);
        canvas.fillRect(323, 339, 461, 1, 0x05FF);
        for (int dx = -1; dx <= 1; dx++) {
            canvas.drawLine(296 + dx, 238, 322 + dx, 340, (dx == 0) ? 0x05FF : 0x0297);
        }

        canvas.setFont(ui_font_md());
        canvas.setTextDatum(textdatum_t::top_left);
        canvas.setTextColor(0xFFFF);
        canvas.drawString(ui_str("SPEED", "車速"), 330, 245);
        canvas.drawString(sensor_short_name(g_defi_circuit_slots[2]), 548, 245);

        canvas.setFont(&fonts::Font2);
        canvas.setTextDatum(textdatum_t::top_right);
        canvas.setTextColor(0xCE79);
        canvas.drawString("km/h", 526, 251);
        if (u2[0] != '\0') canvas.drawString(u2, 772, 251);

        // 6. Bottom Selectable Slot Bar (TIME position -> Slot 3)
        canvas.fillRect(304, 348, 482, 62, 0x0000);
        uint8_t b_sid = g_defi_circuit_slots[3] % SENS_COUNT;
        canvas.fillTriangle(334, 354, 514, 354, 492, 404, 0x2965);
        canvas.fillTriangle(334, 354, 492, 404, 312, 404, 0x2965);
        canvas.fillRect(334, 354, 180, 2, 0x6B6D);
        canvas.fillRect(312, 404, 470, 2, 0x9CD3);
        canvas.fillRect(312, 406, 470, 1, 0x4228);

        canvas.setFont(ui_font_md());
        canvas.setTextDatum(textdatum_t::middle_center);
        canvas.setTextColor(0xFFFF);
        canvas.drawString(sensor_short_name(b_sid), 413, 379);

        canvas.setFont(&fonts::Font2);
        canvas.setTextDatum(textdatum_t::bottom_left);
        canvas.setTextColor(0xCE79);
        if (u3[0] != '\0') canvas.drawString(u3, 734, 398);

        for (int i = 0; i < 45; i++) s_cir_out_col[buf_idx][i] = 0xFFFF;
        for (int i = 0; i < 40; i++) s_cir_in_col[buf_idx][i]  = 0xFFFF;
        for (int i = 0; i < 5; i++) {
            s_cir_cell_str[buf_idx][i][0] = '\0';
            s_cir_cell_col[buf_idx][i] = 0xFFFF;
        }
        s_fb_mode[buf_idx] = SCREEN_DEFI_CIRCUIT;
    }

    // 7. Incremental Outer Ring (0..9 x1000 RPM) - Single quad + dual-edge tick redraw
    bool out_num_dirty[10];
    for (int n = 0; n < 10; n++) out_num_dirty[n] = full_init;

    for (int s = 0; s < 45; s++) {
        bool is_lit = ((float)s * 200.0f < st.rpm);
        uint16_t fill_col = 0x0000;
        if (is_lit) {
            if (s < 30) fill_col = 0xD6BA;
            else if (s < 37) fill_col = is_shift_flash ? 0xF800 : 0xFFE0;
            else fill_col = 0xF800;
        }
        if (s_cir_out_col[buf_idx][s] != fill_col) {
            s_cir_out_col[buf_idx][s] = fill_col;
            draw_quad(s_out_cos[s], s_out_sin[s], s_out_cos[s + 1], s_out_sin[s + 1], 126, 181, fill_col);
            draw_out_tick(s);
            draw_out_tick(s + 1);

            int n_lo = (s - 2) / 5;
            int n_hi = (s + 2) / 5;
            if (n_lo < 0) n_lo = 0;
            if (n_hi > 9) n_hi = 9;
            for (int n = n_lo; n <= n_hi; n++) out_num_dirty[n] = true;
        }
    }
    if (full_init) {
        for (int s = 0; s <= 45; s++) draw_out_tick(s);
    }
    for (int n = 0; n <= 9; n++) {
        if (!out_num_dirty[n]) continue;
        int idx = n * 5;
        char nbuf[4];
        snprintf(nbuf, sizeof(nbuf), "%d", n);
        int tx = cx + (int)roundf(s_out_cos[idx] * 150);
        int ty = cy + (int)roundf(s_out_sin[idx] * 150);
        draw_outlined_label(nbuf, &fonts::Font4, tx, ty, 0xFFFF);
    }

    // 8. Incremental Inner Ring (0..10 x100 RPM) - Single quad + dual-edge tick redraw
    float sub_rpm = (st.rpm > 0.0f) ? fmodf(st.rpm, 1000.0f) : 0.0f;
    bool in_num_dirty[6];
    for (int k = 0; k < 6; k++) in_num_dirty[k] = full_init;

    for (int s = 0; s < 40; s++) {
        bool is_lit = ((float)s * 25.0f < sub_rpm);
        uint16_t fill_col = is_lit ? 0x047F : 0x0000;
        if (s_cir_in_col[buf_idx][s] != fill_col) {
            s_cir_in_col[buf_idx][s] = fill_col;
            draw_quad(s_in_cos[s], s_in_sin[s], s_in_cos[s + 1], s_in_sin[s + 1], 83, 116, fill_col);
            draw_in_tick(s);
            draw_in_tick(s + 1);

            int k_lo = (s - 3) / 8;
            int k_hi = (s + 3) / 8;
            if (k_lo < 0) k_lo = 0;
            if (k_hi > 5) k_hi = 5;
            for (int k = k_lo; k <= k_hi; k++) in_num_dirty[k] = true;
        }
    }
    if (full_init) {
        for (int s = 0; s <= 40; s++) draw_in_tick(s);
    }
    for (int k = 0; k < 6; k++) {
        if (!in_num_dirty[k]) continue;
        int idx = k * 8;
        char kbuf[4];
        snprintf(kbuf, sizeof(kbuf), "%d", k * 2);
        int tx = cx + (int)roundf(s_in_cos[idx] * 97);
        int ty = cy + (int)roundf(s_in_sin[idx] * 97);
        draw_outlined_label(kbuf, &fonts::Font2, tx, ty, 0xFFFF);
    }

    // 9. Incremental Internal-SRAM Digital Cells (5 boxes)
    const int box_x[5] = { 464, 464, 328, 550, 516 };
    const int box_y[5] = {  52, 160, 278, 278, 352 };
    const int box_w[5] = { 310, 310, 200, 224, 214 };
    const int box_h[5] = {  54,  54,  54,  54,  50 };

    for (int i = 0; i < 5; i++) {
        if (full_init || strcmp(s_cir_cell_str[buf_idx][i], cell_str[i]) != 0 || s_cir_cell_col[buf_idx][i] != cell_col[i]) {
            strncpy(s_cir_cell_str[buf_idx][i], cell_str[i], 15);
            s_cir_cell_str[buf_idx][i][15] = '\0';
            s_cir_cell_col[buf_idx][i] = cell_col[i];
            draw_sram_text_box(box_x[i], box_y[i], box_w[i], box_h[i], 0x0000,
                               &fonts::Font6, cell_str[i], cell_col[i],
                               textdatum_t::bottom_right, box_w[i] - 4, box_h[i]);
        }
    }

    update_dock_if_needed(st, buf_idx, full_init);
}

// ============================================================================
// MODE 3: SPORT 2x3 MATRIX VIEW
// ============================================================================
static void draw_sport_matrix_view(const copen_meter_state_t &st, uint32_t now_ms) {
    uint8_t buf_idx = lcd.getBackBufferIndex() & 1;
    bool full_init = (s_fb_mode[buf_idx] != SCREEN_SPORT_MATRIX);
    if (full_init) {
        safe_clear_screen(UI_COLOR_BG_DARK);
        s_fb_mode[buf_idx] = SCREEN_SPORT_MATRIX;
    }

    draw_top_header_dynamic(st, now_ms, buf_idx, full_init);

    const int col1_x = 22, col2_x = 410;
    const int row1_y = 48, row2_y = 168, row3_y = 288;
    const int cell_w = 368, cell_h = 108;

    draw_custom_sensor_cell(col1_x, row1_y, cell_w, cell_h, st, g_sport_slots[0]);
    draw_custom_sensor_cell(col2_x, row1_y, cell_w, cell_h, st, g_sport_slots[1]);
    draw_custom_sensor_cell(col1_x, row2_y, cell_w, cell_h, st, g_sport_slots[2]);
    draw_custom_sensor_cell(col2_x, row2_y, cell_w, cell_h, st, g_sport_slots[3]);
    draw_custom_sensor_cell(col1_x, row3_y, cell_w, cell_h, st, g_sport_slots[4]);
    draw_custom_sensor_cell(col2_x, row3_y, cell_w, cell_h, st, g_sport_slots[5]);

    update_dock_if_needed(st, buf_idx, full_init);
}

// ============================================================================
// MODE 4: ENLARGED 3-POD GAUGE VIEW WITH 7-SEGMENT LED READOUT
// ============================================================================
struct ScaleTickInfo {
    float val;
    char label[8];
};

static uint8_t get_sensor_scale_ticks(uint8_t sensor_id, ScaleTickInfo ticks[6]) {
    switch (sensor_id) {
        case SENS_BOOST:
            ticks[0] = { -1.0f, "-1.0" };
            ticks[1] = {  0.0f, "0"    };
            ticks[2] = {  1.0f, "+1.0" };
            ticks[3] = {  2.0f, "+2.0" };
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
        case SENS_IAT:
            ticks[0] = {  0.0f, "0"  };
            ticks[1] = { 20.0f, "20" };
            ticks[2] = { 40.0f, "40" };
            ticks[3] = { 60.0f, "60" };
            ticks[4] = { 80.0f, "80" };
            return 5;
        case SENS_RPM:
            ticks[0] = {    0.0f, "0" };
            ticks[1] = { 2000.0f, "2" };
            ticks[2] = { 4000.0f, "4" };
            ticks[3] = { 6000.0f, "6" };
            ticks[4] = { 8000.0f, "8" };
            return 5;
        case SENS_SPEED:
            ticks[0] = {   0.0f, "0"   };
            ticks[1] = {  45.0f, "45"  };
            ticks[2] = {  90.0f, "90"  };
            ticks[3] = { 135.0f, "135" };
            ticks[4] = { 180.0f, "180" };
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
        case SENS_TORQUE:
            ticks[0] = {   0.0f, "0"   };
            ticks[1] = {  35.0f, "35"  };
            ticks[2] = {  70.0f, "70"  };
            ticks[3] = { 105.0f, "105" };
            ticks[4] = { 140.0f, "140" };
            return 5;
        default:
            return 0;
    }
}

struct AnalogPodCache {
    uint8_t  sid;
    int16_t  q_needle;
    int8_t   active_segs;
    int16_t  q_peak;
    uint16_t active_col;
    int16_t  tx, ty, b1x, b1y, b2x, b2y, px, py;
    float    n_ang, p_ang;
    char     num[16];
    char     peak[24];
    bool     valid;
};

static void draw_circular_analog_gauge_inc(
    int cx, int cy, int r, const copen_meter_state_t &st,
    uint8_t sensor_id, float needle_val, AnalogPodCache &pc, bool force_full
) {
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

    const float start_rad = 135.0f * (PI / 180.0f);
    const float span_rad  = 270.0f * (PI / 180.0f);

    static bool  s_trig_ready = false;
    static float s_arc_cos[36], s_arc_sin[36];
    static float s_tick_cos[31], s_tick_sin[31], s_tick_ang[31];
    if (!s_trig_ready) {
        for (int s = 0; s < 36; s++) {
            float a_mid = start_rad + ((s + 0.5f) / 36.0f) * span_rad;
            s_arc_cos[s] = cosf(a_mid);
            s_arc_sin[s] = sinf(a_mid);
        }
        for (int i = 0; i <= 30; i++) {
            float ang = start_rad + ((float)i / 30.0f) * span_rad;
            s_tick_ang[i] = ang;
            s_tick_cos[i] = cosf(ang);
            s_tick_sin[i] = sinf(ang);
        }
        s_trig_ready = true;
    }

    const int num_arc_segs = 36;
    float needle_norm = (needle_val - min_val) / (max_val - min_val);
    if (needle_norm < 0.0f) needle_norm = 0.0f;
    if (needle_norm > 1.0f) needle_norm = 1.0f;
    int8_t  active_segs = (int8_t)roundf(needle_norm * num_arc_segs);
    int16_t q_needle    = (int16_t)roundf(needle_norm * 180.0f);

    float p_norm = (peak_val - min_val) / (max_val - min_val);
    if (p_norm < 0.0f) p_norm = 0.0f;
    if (p_norm > 1.0f) p_norm = 1.0f;
    int16_t q_peak = (int16_t)roundf(p_norm * 180.0f);

    float n_ang = start_rad + needle_norm * span_rad;
    float perp  = n_ang + (PI * 0.5f);
    int16_t new_tx  = (int16_t)(cx + (int)(cosf(n_ang) * (r - 13)));
    int16_t new_ty  = (int16_t)(cy + (int)(sinf(n_ang) * (r - 13)));
    int     base_x  = cx + (int)(cosf(n_ang) * (r - 30));
    int     base_y  = cy + (int)(sinf(n_ang) * (r - 30));
    int     w_dx    = (int)(cosf(perp) * 4.0f);
    int     w_dy    = (int)(sinf(perp) * 4.0f);
    int16_t new_b1x = (int16_t)(base_x + w_dx);
    int16_t new_b1y = (int16_t)(base_y + w_dy);
    int16_t new_b2x = (int16_t)(base_x - w_dx);
    int16_t new_b2y = (int16_t)(base_y - w_dy);

    float   p_ang  = start_rad + p_norm * span_rad;
    int16_t new_px = (int16_t)(cx + (int)(cosf(p_ang) * (r - 16)));
    int16_t new_py = (int16_t)(cy + (int)(sinf(p_ang) * (r - 16)));

    bool num_changed  = (strcmp(pc.num, num_str) != 0);
    bool peak_changed = (strcmp(pc.peak, peak_str) != 0);
    bool full_pod = force_full || !pc.valid || pc.sid != sensor_id || pc.active_col != active_col;

    bool needle_moved = (pc.tx != new_tx || pc.ty != new_ty ||
                         pc.b1x != new_b1x || pc.b1y != new_b1y ||
                         pc.b2x != new_b2x || pc.b2y != new_b2y);
    bool peak_moved   = (pc.px != new_px || pc.py != new_py);

    if (!full_pod && !needle_moved && !peak_moved && pc.active_segs == active_segs &&
        !num_changed && !peak_changed) {
        return;
    }

    ScaleTickInfo s_ticks[6];
    uint8_t tick_count = get_sensor_scale_ticks(sensor_id, s_ticks);

    auto draw_arc_seg = [&](int s) {
        float s_frac = (s + 0.5f) / num_arc_segs;
        float s_val  = min_val + s_frac * (max_val - min_val);
        bool z_crit  = (s_val >= crit_t);
        bool z_warn  = (!z_crit && s_val >= warn_t);
        bool is_lit  = (s < active_segs);
        uint16_t scol = is_lit ? (z_crit ? UI_COLOR_ACCENT_CRIT : (z_warn ? UI_COLOR_ACCENT_WARN : base_col))
                               : (z_crit ? 0x4000 : UI_COLOR_BAR_TRACK);
        int ax0 = cx + (int)(s_arc_cos[s] * (r - 11));
        int ay0 = cy + (int)(s_arc_sin[s] * (r - 11));
        int ax1 = cx + (int)(s_arc_cos[s] * (r - 3));
        int ay1 = cy + (int)(s_arc_sin[s] * (r - 3));
        canvas.drawLine(ax0, ay0, ax1, ay1, scol);
        canvas.drawLine(ax0 + 1, ay0, ax1 + 1, ay1, scol);
    };

    auto draw_tick_idx = [&](int i) {
        float frac = (float)i / 30;
        bool major = (i % 5 == 0);
        float tval = min_val + frac * (max_val - min_val);
        uint16_t tcol = (tval >= crit_t) ? UI_COLOR_ACCENT_CRIT : ((tval >= warn_t) ? UI_COLOR_ACCENT_WARN : (major ? UI_COLOR_TEXT_PRIMARY : UI_COLOR_TEXT_DIM));
        int r_out = r - 14;
        int r_in  = major ? (r - 26) : (r - 20);
        int x0 = cx + (int)(s_tick_cos[i] * r_in),  y0 = cy + (int)(s_tick_sin[i] * r_in);
        int x1 = cx + (int)(s_tick_cos[i] * r_out), y1 = cy + (int)(s_tick_sin[i] * r_out);
        canvas.drawLine(x0, y0, x1, y1, tcol);
        if (major) {
            canvas.drawLine(x0 + 1, y0, x1 + 1, y1, tcol);
        }
    };

    auto draw_scale_label_idx = [&](uint8_t t) {
        float tnorm = (s_ticks[t].val - min_val) / (max_val - min_val);
        if (tnorm < 0.0f) tnorm = 0.0f;
        if (tnorm > 1.0f) tnorm = 1.0f;
        float tang = start_rad + tnorm * span_rad;
        int tx = cx + (int)(cosf(tang) * (r - 35));
        int ty = cy + (int)(sinf(tang) * (r - 35));
        canvas.setFont(&fonts::Font2);
        canvas.setTextSize(1);
        canvas.setTextDatum(textdatum_t::middle_center);
        canvas.setTextColor(s_ticks[t].val >= crit_t ? UI_COLOR_ACCENT_CRIT : (s_ticks[t].val >= warn_t ? UI_COLOR_ACCENT_WARN : UI_COLOR_TEXT_MUTED));
        canvas.drawString(s_ticks[t].label, tx, ty);
    };

    const int inner_r = r - 46;
    int d_len = strlen(num_str);
    int dw = (d_len >= 4) ? 18 : 22;
    int dh = (d_len >= 4) ? 38 : 42;

    if (full_pod) {
        canvas.fillCircle(cx, cy, r + 5, UI_COLOR_CARD_BG);
        canvas.drawCircle(cx, cy, r + 5, is_crit ? UI_COLOR_ACCENT_CRIT : (is_warn ? UI_COLOR_ACCENT_WARN : UI_COLOR_CARD_BORDER));
        canvas.drawCircle(cx, cy, r + 1, UI_COLOR_BAR_TRACK);
        canvas.fillCircle(cx, cy, r, UI_COLOR_DIAL_FACE);

        for (int s = 0; s < num_arc_segs; s++) draw_arc_seg(s);
        for (int i = 0; i <= 30; i++) draw_tick_idx(i);
        for (uint8_t t = 0; t < tick_count; t++) draw_scale_label_idx(t);

        canvas.fillCircle(cx, cy, inner_r, UI_COLOR_DIAL_FACE);
        canvas.drawCircle(cx, cy, inner_r, UI_COLOR_BAR_TRACK);

        canvas.setFont(ui_font_sm());
        canvas.setTextSize(1);
        canvas.setTextDatum(textdatum_t::middle_center);
        canvas.setTextColor(active_col);
        canvas.drawString(sensor_short_name(sensor_id), cx, cy - 35);
        canvas.fillRoundRect(cx - 24, cy - 23, 48, 2, 1, active_col);

        canvas.fillTriangle(new_tx, new_ty, new_b1x, new_b1y, new_b2x, new_b2y, UI_COLOR_ACCENT_CRIT);
        canvas.fillCircle(new_px, new_py, 4, UI_COLOR_ACCENT_WARN);
        canvas.drawCircle(new_px, new_py, 4, 0xFFFF);

        draw_7seg_sram_box(cx, cy + 3, num_str, unit_str, dw, dh, active_col, base_col);
        draw_sram_text_box(cx - 54, cy + 33, 108, 18, UI_COLOR_DIAL_FACE,
                           &fonts::Font2, peak_str, UI_COLOR_TEXT_MUTED, textdatum_t::middle_center, 54, 9);
    } else {
        if (pc.active_segs != active_segs) {
            int lo = (pc.active_segs < active_segs) ? pc.active_segs : active_segs;
            int hi = ((pc.active_segs > active_segs) ? pc.active_segs : active_segs) - 1;
            if (lo < 0) lo = 0;
            if (hi >= num_arc_segs) hi = num_arc_segs - 1;
            for (int s = lo; s <= hi; s++) draw_arc_seg(s);
        }

        if (needle_moved || peak_moved) {
            canvas.fillTriangle(pc.tx, pc.ty, pc.b1x, pc.b1y, pc.b2x, pc.b2y, UI_COLOR_DIAL_FACE);
            canvas.drawTriangle(pc.tx, pc.ty, pc.b1x, pc.b1y, pc.b2x, pc.b2y, UI_COLOR_DIAL_FACE);
            if (peak_moved) {
                canvas.fillCircle(pc.px, pc.py, 5, UI_COLOR_DIAL_FACE);
            }
            for (int i = 0; i <= 30; i++) {
                if (fabsf(s_tick_ang[i] - pc.n_ang) < 0.24f ||
                    (peak_moved && fabsf(s_tick_ang[i] - pc.p_ang) < 0.18f)) {
                    draw_tick_idx(i);
                }
            }
            for (uint8_t t = 0; t < tick_count; t++) {
                float tnorm = (s_ticks[t].val - min_val) / (max_val - min_val);
                if (tnorm < 0.0f) tnorm = 0.0f;
                if (tnorm > 1.0f) tnorm = 1.0f;
                float tang = start_rad + tnorm * span_rad;
                if (fabsf(tang - pc.n_ang) < 0.42f) {
                    draw_scale_label_idx(t);
                }
            }
            canvas.fillTriangle(new_tx, new_ty, new_b1x, new_b1y, new_b2x, new_b2y, UI_COLOR_ACCENT_CRIT);
            canvas.fillCircle(new_px, new_py, 4, UI_COLOR_ACCENT_WARN);
            canvas.drawCircle(new_px, new_py, 4, 0xFFFF);
        }

        if (num_changed) {
            draw_7seg_sram_box(cx, cy + 3, num_str, unit_str, dw, dh, active_col, base_col);
        }
        if (peak_changed) {
            draw_sram_text_box(cx - 54, cy + 33, 108, 18, UI_COLOR_DIAL_FACE,
                               &fonts::Font2, peak_str, UI_COLOR_TEXT_MUTED, textdatum_t::middle_center, 54, 9);
        }
    }

    pc.sid         = sensor_id;
    pc.active_segs = active_segs;
    pc.active_col  = active_col;
    if (full_pod || needle_moved || peak_moved) {
        pc.q_needle = q_needle;
        pc.q_peak   = q_peak;
        pc.tx = new_tx;   pc.ty  = new_ty;
        pc.b1x = new_b1x; pc.b1y = new_b1y;
        pc.b2x = new_b2x; pc.b2y = new_b2y;
        pc.px = new_px;   pc.py  = new_py;
        pc.n_ang = n_ang; pc.p_ang = p_ang;
    }
    strncpy(pc.num, num_str, sizeof(pc.num) - 1);
    pc.num[sizeof(pc.num) - 1] = '\0';
    strncpy(pc.peak, peak_str, sizeof(pc.peak) - 1);
    pc.peak[sizeof(pc.peak) - 1] = '\0';
    pc.valid = true;
}

static void draw_analog_gauges_view(const copen_meter_state_t &st, uint32_t now_ms) {
    (void)now_ms;
    uint8_t buf_idx = lcd.getBackBufferIndex() & 1;
    bool full_init = (s_fb_mode[buf_idx] != SCREEN_ANALOG_GAUGES);
    if (full_init) {
        safe_clear_screen(UI_COLOR_BG_DARK);
        s_fb_mode[buf_idx] = SCREEN_ANALOG_GAUGES;
    }

    const int r = 120, cy = 152;
    const int pod_cx[3] = { 142, 400, 658 };

    static float          s_slot_smooth[3] = { 0 };
    static uint8_t        s_slot_sid[3]    = { 0xFF, 0xFF, 0xFF };
    static AnalogPodCache s_pod_cache[2][3] = {};

    for (int i = 0; i < 3; i++) {
        uint8_t sensor_id = g_analog_slots[i];
        char val_str[24], peak_str[24];
        float cur_val, peak_val, min_val, max_val, warn_t, crit_t;
        uint16_t base_col, mid_col;
        get_sensor_display_params(st, sensor_id, val_str, sizeof(val_str), peak_str, sizeof(peak_str),
                                  &cur_val, &peak_val, &min_val, &max_val, &warn_t, &crit_t, &base_col, &mid_col);

        if (s_slot_sid[i] != sensor_id) {
            s_slot_smooth[i] = cur_val;
            s_slot_sid[i] = sensor_id;
        } else {
            float smooth_k = (sensor_id == SENS_RPM || sensor_id == SENS_BOOST || sensor_id == SENS_ACCEL || sensor_id == SENS_BRAKE) ? 0.38f : 0.25f;
            s_slot_smooth[i] += (cur_val - s_slot_smooth[i]) * smooth_k;
            if (fabsf(cur_val - s_slot_smooth[i]) < (max_val - min_val) * 0.002f) {
                s_slot_smooth[i] = cur_val;
            }
        }
        draw_circular_analog_gauge_inc(pod_cx[i], cy, r, st, sensor_id, s_slot_smooth[i], s_pod_cache[buf_idx][i], full_init);
    }

    const int card_w = 180, card_h = 104;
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
    cards[0].name = ui_str("ACCEL POS", "アクセル開度"); cards[0].unit = "%";
    snprintf(cards[0].sub, sizeof(cards[0].sub), "PK:%.0f%%", st.peak_throttle_pct);
    cards[0].norm = st.throttle_pct / 100.0f;
    cards[0].col  = UI_COLOR_ACCEL_GREEN;

    snprintf(cards[1].val, sizeof(cards[1].val), "%.0f", st.brake_pct);
    cards[1].name = ui_str("BRAKE POS", "ブレーキ圧"); cards[1].unit = "%";
    snprintf(cards[1].sub, sizeof(cards[1].sub), "PK:%.0f%%", st.peak_brake_pct);
    cards[1].norm = st.brake_pct / 100.0f;
    cards[1].col  = UI_COLOR_BRAKE_RED;

    snprintf(cards[2].val, sizeof(cards[2].val), "%.0f", st.coolant_c);
    cards[2].name = ui_str("WATER TEMP", "水温"); cards[2].unit = "C";
    snprintf(cards[2].sub, sizeof(cards[2].sub), "PK:%.0fC", st.peak_coolant_c);
    cards[2].norm = (st.coolant_c - 40.0f) / 90.0f;
    cards[2].col  = (st.coolant_c >= COPEN_WARN_COOLANT_CRIT_C) ? UI_COLOR_ACCENT_CRIT : ((st.coolant_c >= COPEN_WARN_COOLANT_WARN_C) ? UI_COLOR_ACCENT_WARN : UI_COLOR_WATER_BLUE);

    snprintf(cards[3].val, sizeof(cards[3].val), "%.0f", st.oil_c);
    cards[3].name = ui_str("OIL TEMP", "油温"); cards[3].unit = "C";
    snprintf(cards[3].sub, sizeof(cards[3].sub), "PK:%.0fC", st.peak_oil_c);
    cards[3].norm = (st.oil_c - 40.0f) / 100.0f;
    cards[3].col  = (st.oil_c >= COPEN_WARN_OIL_CRIT_C) ? UI_COLOR_ACCENT_CRIT : ((st.oil_c >= COPEN_WARN_OIL_WARN_C) ? UI_COLOR_ACCENT_WARN : UI_COLOR_OIL_AMBER);

    struct BottomCardCache {
        char     val[16];
        char     sub[16];
        int16_t  fill_w;
        uint16_t col;
        bool     valid;
    };
    static BottomCardCache s_card_cache[2][4] = {};

    for (int i = 0; i < 4; i++) {
        int bx = xs[i], by = 302;
        float n = cards[i].norm;
        if (n < 0.0f) n = 0.0f;
        if (n > 1.0f) n = 1.0f;
        int bar_w = card_w - 32;
        int fill_w = (int)roundf(n * bar_w);

        BottomCardCache &cc = s_card_cache[buf_idx][i];
        bool changed = full_init || !cc.valid || cc.col != cards[i].col || cc.fill_w != fill_w ||
                       strcmp(cc.val, cards[i].val) != 0 || strcmp(cc.sub, cards[i].sub) != 0;
        if (!changed) continue;

        if (full_init || !cc.valid || cc.col != cards[i].col) {
            canvas.fillRoundRect(bx, by, card_w, card_h, 8, UI_COLOR_CARD_BG);
            canvas.drawRoundRect(bx, by, card_w, card_h, 8, UI_COLOR_CARD_BORDER);
            canvas.fillRoundRect(bx + 5, by + 10, 4, card_h - 20, 2, cards[i].col);

            canvas.setFont(ui_font_sm());
            canvas.setTextSize(1);
            canvas.setTextDatum(textdatum_t::top_left);
            canvas.setTextColor(cards[i].col);
            canvas.drawString(cards[i].name, bx + 16, by + 12);
        }

        if (full_init || !cc.valid || strcmp(cc.sub, cards[i].sub) != 0 || cc.col != cards[i].col) {
            draw_sram_text_box(bx + 14, by + 28, card_w - 22, 18, UI_COLOR_CARD_BG,
                               &fonts::Font2, cards[i].sub, UI_COLOR_TEXT_MUTED, textdatum_t::top_left, 2, 2);
        }

        if (full_init || !cc.valid || strcmp(cc.val, cards[i].val) != 0 || cc.col != cards[i].col) {
            const int vw = card_w - 22, vh = 30;
            bool blitted = false;
            if (s_sram_txt_ok) {
                s_sram_txt_spr.fillRect(0, 0, vw, vh, UI_COLOR_CARD_BG);
                s_sram_txt_spr.setFont(&fonts::Font4);
                s_sram_txt_spr.setTextSize(1);
                s_sram_txt_spr.setTextDatum(textdatum_t::top_left);
                s_sram_txt_spr.setTextColor(cards[i].col);
                s_sram_txt_spr.drawString(cards[i].val, 2, 2);

                int nw = s_sram_txt_spr.textWidth(cards[i].val);
                s_sram_txt_spr.setFont(&fonts::Font2);
                s_sram_txt_spr.drawString(cards[i].unit, 8 + nw, 10);
                blitted = blit_sram_spr_to_canvas(bx + 14, by + 48, vw, vh);
            }
            if (!blitted) {
                canvas.fillRect(bx + 14, by + 48, vw, vh, UI_COLOR_CARD_BG);
                canvas.setFont(&fonts::Font4);
                canvas.setTextSize(1);
                canvas.setTextDatum(textdatum_t::top_left);
                canvas.setTextColor(cards[i].col);
                canvas.drawString(cards[i].val, bx + 16, by + 50);

                int nw = canvas.textWidth(cards[i].val);
                canvas.setFont(&fonts::Font2);
                canvas.drawString(cards[i].unit, bx + 22 + nw, by + 58);
            }
        }

        canvas.fillRoundRect(bx + 16, by + 86, bar_w, 6, 2, UI_COLOR_BAR_TRACK);
        if (fill_w > 0) {
            canvas.fillRoundRect(bx + 16, by + 86, fill_w, 6, 2, cards[i].col);
        }

        strncpy(cc.val, cards[i].val, sizeof(cc.val) - 1);
        cc.val[sizeof(cc.val) - 1] = '\0';
        strncpy(cc.sub, cards[i].sub, sizeof(cc.sub) - 1);
        cc.sub[sizeof(cc.sub) - 1] = '\0';
        cc.fill_w = (int16_t)fill_w;
        cc.col = cards[i].col;
        cc.valid = true;
    }

    update_dock_if_needed(st, buf_idx, full_init);
}

// ============================================================================
// MODE 5: CHASSIS & 4-WHEEL SPEED + G-FORCE MONITOR (R56 ESP32-S3 Style)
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

    canvas.fillRoundRect(wx, wy, 48, 86, 6, tire_fill);
    canvas.drawRoundRect(wx, wy, 48, 86, 6, tire_border);

    char w_buf[16];
    snprintf(w_buf, sizeof(w_buf), "%s:%.0f", label, w_kmh);
    draw_sram_text_box(wx - 10, wy - 20, 68, 18, UI_COLOR_CARD_BG,
                       &fonts::Font2, w_buf, UI_COLOR_TEXT_MUTED, textdatum_t::bottom_center, 34, 16);
}

static void draw_chassis_wheels_view(const copen_meter_state_t &st, uint32_t now_ms) {
    (void)now_ms;
    uint8_t buf_idx = lcd.getBackBufferIndex() & 1;
    bool full_init = (s_fb_mode[buf_idx] != SCREEN_CHASSIS_WHEELS);
    static bool s_chas_vsc[2] = { false, false };

    int cx = 206, cy = 196;
    if (full_init) {
        safe_clear_screen(UI_COLOR_BG_DARK);
        s_fb_mode[buf_idx] = SCREEN_CHASSIS_WHEELS;

        // Left Panel: 2D Chassis Outline (static structure)
        canvas.fillRoundRect(22, 10, 368, 396, 8, UI_COLOR_CARD_BG);
        canvas.drawRoundRect(22, 10, 368, 396, 8, st.vsc_active ? UI_COLOR_ACCENT_WARN : UI_COLOR_CARD_BORDER);
        s_chas_vsc[buf_idx] = st.vsc_active;

        canvas.setFont(ui_font_sm());
        canvas.setTextSize(1);
        canvas.setTextDatum(textdatum_t::top_left);
        canvas.setTextColor(UI_COLOR_TEXT_MUTED);
        canvas.drawString(ui_str("CHASSIS & 4-WHEEL SPEED", "シャーシ & 4輪車速"), 40, 22);

        canvas.drawRoundRect(cx - 54, cy - 114, 108, 228, 22, UI_COLOR_CARD_BORDER);
        canvas.drawFastHLine(cx - 86, cy - 68, 172, UI_COLOR_CARD_BORDER);
        canvas.drawFastHLine(cx - 86, cy + 68, 172, UI_COLOR_CARD_BORDER);

        // Right Panel: G-Force Monitor outer card (static structure)
        canvas.fillRoundRect(410, 10, 368, 396, 8, UI_COLOR_CARD_BG);
        canvas.drawRoundRect(410, 10, 368, 396, 8, UI_COLOR_CARD_BORDER);

        canvas.setFont(ui_font_sm());
        canvas.setTextSize(1);
        canvas.setTextDatum(textdatum_t::top_left);
        canvas.setTextColor(UI_COLOR_TEXT_MUTED);
        canvas.drawString(ui_str("G-FORCE MONITOR", "Gセンサーモニター"), 430, 22);
    } else if (s_chas_vsc[buf_idx] != st.vsc_active) {
        canvas.drawRoundRect(22, 10, 368, 396, 8, st.vsc_active ? UI_COLOR_ACCENT_WARN : UI_COLOR_CARD_BORDER);
        s_chas_vsc[buf_idx] = st.vsc_active;
    }

    draw_wheel_widget(cx - 118, cy - 108, "FL", st.wheel_fl_kmh, st.speed_kmh);
    draw_wheel_widget(cx + 70,  cy - 108, "FR", st.wheel_fr_kmh, st.speed_kmh);
    draw_wheel_widget(cx - 118, cy + 28,  "RL", st.wheel_rl_kmh, st.speed_kmh);
    draw_wheel_widget(cx + 70,  cy + 28,  "RR", st.wheel_rr_kmh, st.speed_kmh);

    char str_buf[64];
    snprintf(str_buf, sizeof(str_buf), ui_str("STEER: %+4.0f deg    SPD: %3.0f km/h", "舵角: %+4.0f度   車速: %3.0f km/h"), st.steering_deg, st.speed_kmh);
    draw_sram_text_box(38, 366, 336, 22, UI_COLOR_CARD_BG,
                       ui_font_sm(), str_buf, UI_COLOR_TEXT_PRIMARY, textdatum_t::top_left, 2, 2);

    // Clear ONLY inner G-circle plot area before redrawing G circle & ball
    int gx = 594, gy = 178, gr = 115;
    canvas.fillRect(gx - gr - 12, gy - gr - 12, (gr + 12) * 2, (gr + 12) * 2, UI_COLOR_CARD_BG);
    canvas.drawCircle(gx, gy, gr, UI_COLOR_BAR_TRACK);
    canvas.drawCircle(gx, gy, gr / 2, UI_COLOR_BAR_TRACK);
    canvas.drawFastHLine(gx - gr, gy, gr * 2, UI_COLOR_BAR_TRACK);
    canvas.drawFastVLine(gx, gy - gr, gr * 2, UI_COLOR_BAR_TRACK);

    canvas.setFont(&fonts::Font0);
    canvas.setTextSize(1);
    canvas.setTextDatum(textdatum_t::top_left);
    canvas.setTextColor(UI_COLOR_TEXT_DIM);
    canvas.drawString("1.5G",  gx + 4, gy - gr + 4);
    canvas.drawString("0.75G", gx + 4, gy - (gr / 2) + 4);

    // Rolling G-Force Trail Dots
    for (int i = 0; i < (int)g_trail_count; i++) {
        int ring_idx = (g_trail_head + G_TRAIL_LEN - g_trail_count + i) % G_TRAIL_LEN;
        float t_gx = g_trail_lat[ring_idx] / 1.5f;
        float t_gy = g_trail_lon[ring_idx] / 1.5f;
        float t_mag = sqrtf(t_gx * t_gx + t_gy * t_gy);
        if (t_mag > 1.0f) { t_gx /= t_mag; t_gy /= t_mag; }
        int px = gx + (int)roundf(t_gx * (float)(gr - 6));
        int py = gy - (int)roundf(t_gy * (float)(gr - 6));
        uint16_t trail_col = (i > (int)g_trail_count / 2) ? 0x8000 : 0x4000;
        canvas.fillCircle(px, py, 2, trail_col);
    }

    // Clamp live G-vector inside circle radius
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

    char g_buf[64];
    snprintf(g_buf, sizeof(g_buf), ui_str("LAT: %+4.2fG    LON: %+4.2fG", "横G: %+4.2fG   前後G: %+4.2fG"), st.lat_g, st.lon_g);
    draw_sram_text_box(428, 334, 330, 22, UI_COLOR_CARD_BG,
                       ui_font_sm(), g_buf, UI_COLOR_TEXT_PRIMARY, textdatum_t::top_left, 2, 2);

    char pk_buf[64];
    snprintf(pk_buf, sizeof(pk_buf), ui_str("PEAK G: %.2fG / %.2fG", "最大G: %.2fG / %.2fG"), st.peak_lat_g, st.peak_lon_g);
    draw_sram_text_box(428, 366, 330, 22, UI_COLOR_CARD_BG,
                       ui_font_sm(), pk_buf, UI_COLOR_TEXT_MUTED, textdatum_t::top_left, 2, 2);

    update_dock_if_needed(st, buf_idx, full_init);
}

// ============================================================================
// MODE 6: CAN BUS MONITOR
// ============================================================================
static void draw_can_monitor(const copen_meter_state_t &st, uint32_t now_ms) {
    uint8_t buf_idx = lcd.getBackBufferIndex() & 1;
    bool full_init = (s_fb_mode[buf_idx] != SCREEN_CAN_MONITOR);
    if (full_init) {
        safe_clear_screen(UI_COLOR_BG_DARK);
        s_fb_mode[buf_idx] = SCREEN_CAN_MONITOR;

        canvas.fillRoundRect(22, 48, 756, 348, 8, UI_COLOR_CARD_BG);
        canvas.drawRoundRect(22, 48, 756, 348, 8, UI_COLOR_CARD_BORDER);

        canvas.setFont(&fonts::Font2);
        canvas.setTextSize(1);
        canvas.setTextDatum(textdatum_t::top_left);
        canvas.setTextColor(UI_COLOR_TEXT_MUTED);
        canvas.drawString("CAN ID   DLC  DATA (HEX)                 COUNT     AGE(ms)", 40, 62);
    }

    draw_top_header_dynamic(st, now_ms, buf_idx, full_init);

    char link_str[64];
    const char *mode_tag = st.sim_mode ? ui_str("DEMO", "デモ")
                                       : (st.listen_only_mode ? ui_str("OBD2 PASSIVE", "OBD2 監視")
                                                              : ui_str("OBD2 ACTIVE", "OBD2 通信"));
    snprintf(link_str, sizeof(link_str), "[%s] RX:%lu", mode_tag, (unsigned long)st.total_rx_frames);
    draw_sram_text_box(556, 58, 208, 22, UI_COLOR_CARD_BG,
                       ui_font_sm(), link_str, st.sim_mode ? UI_COLOR_ACCENT_WARN : UI_COLOR_ACCEL_GREEN,
                       textdatum_t::top_right, 204, 4);

    canvas.fillRect(34, 88, 732, 294, UI_COLOR_CARD_BG);
    canvas.setFont(&fonts::Font2);
    canvas.setTextSize(1);
    canvas.setTextDatum(textdatum_t::top_left);

    uint8_t row = 0;
    for (uint8_t i = 0; i < COPEN_CAN_LOG_MAX_IDS && row < 11; i++) {
        const copen_can_log_entry_t &e = st.can_log[i];
        if (e.rx_count == 0) continue;
        int y = 92 + row * 26;
        row++;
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

    update_dock_if_needed(st, buf_idx, full_init);
}

static void draw_sensor_picker_modal(const copen_meter_state_t &st) {
    (void)st;
    canvas.fillRoundRect(22, 26, 756, 428, 10, UI_COLOR_BG_DARK);
    canvas.drawRoundRect(22, 26, 756, 428, 10, UI_COLOR_CARD_BORDER);

    char title[64];
    snprintf(title, sizeof(title), ui_str("SELECT SENSOR FOR SLOT #%u", "表示項目を選択 (スロット #%u)"), (unsigned)(g_picker_slot_idx + 1));
    canvas.setFont(ui_font_sm());
    canvas.setTextSize(1);
    canvas.setTextDatum(textdatum_t::middle_left);
    canvas.setTextColor(UI_COLOR_TEXT_PRIMARY);
    canvas.drawString(title, 48, 52);

    canvas.fillRoundRect(652, 36, 96, 32, 6, UI_COLOR_CARD_BG);
    canvas.drawRoundRect(652, 36, 96, 32, 6, UI_COLOR_CARD_BORDER);
    canvas.setTextDatum(textdatum_t::middle_center);
    canvas.setTextColor(UI_COLOR_TEXT_MUTED);
    canvas.drawString(ui_str("CLOSE", "閉じる"), 700, 52);

    const int gx = 48, gy = 82, bw = 166, bh = 76, gap_x = 12, gap_y = 12;
    uint8_t *active_arr = g_sport_slots;
    if (g_screen_mode == SCREEN_ANALOG_GAUGES) active_arr = g_analog_slots;
    else if (g_screen_mode == SCREEN_STREET_TACHO) active_arr = g_street_tacho_slots;
    else if (g_screen_mode == SCREEN_STREET_MULTI) active_arr = g_street_multi_slots;
    else if (g_screen_mode == SCREEN_DEFI_CIRCUIT) active_arr = g_defi_circuit_slots;

    for (int i = 0; i < SENS_COUNT; i++) {
        int col = i % 4, row = i / 4;
        int bx = gx + col * (bw + gap_x);
        int by = gy + row * (bh + gap_y);
        bool sel = (active_arr[g_picker_slot_idx] == i);

        canvas.fillRoundRect(bx, by, bw, bh, 6, UI_COLOR_CARD_BG);
        canvas.drawRoundRect(bx, by, bw, bh, 6, sel ? UI_COLOR_ACCENT_NORMAL : UI_COLOR_CARD_BORDER);

        canvas.setFont(ui_font_sm());
        canvas.setTextDatum(textdatum_t::middle_center);
        canvas.setTextColor(sel ? UI_COLOR_TEXT_PRIMARY : UI_COLOR_TEXT_MUTED);
        canvas.drawString(sensor_short_name(i), bx + bw / 2, by + bh / 2);
    }
}

void setup() {
    Serial.begin(115200);
    delay(300);
    ws43b_init_ch422g();

    Wire.beginTransmission(CH422G_I2C_ADDR_WR_IO);
    uint8_t ch422_err = Wire.endTransmission();

    // Restore saved slot selections & active tab from NVS before LCD init
    load_user_prefs();

    bool lcd_ok = lcd.init();
    lcd.setRotation(0);
    canvas.setColorDepth(lgfx::rgb565_nonswapped);
    canvas.setBuffer(lcd.getBackBuffer(), 800, 480);
    bool sprite_ok = (canvas.getBuffer() != nullptr);

    // Allocate shared text scratch sprite strictly in fast Internal SRAM (PSRAM=false)
    // to eliminate MSPI Flash<->PSRAM contention during glyph rasterization
    s_sram_txt_spr.setPsram(false);
    s_sram_txt_spr.setColorDepth(lgfx::rgb565_nonswapped);
    s_sram_txt_ok = s_sram_txt_spr.createSprite(340, 60);

    Serial.printf("[BOOT GR COPEN] ch422_err=%u touch_ok=%d psramFound=%d psramSize=%u freePsram=%u lcd_ok=%d sprite_ok=%d sram_txt=%d mode=%d\n",
                  (unsigned)ch422_err, (int)lcd._touch_ok, (int)psramFound(), (unsigned)ESP.getPsramSize(),
                  (unsigned)ESP.getFreePsram(), (int)lcd_ok, (int)sprite_ok, (int)s_sram_txt_ok, (int)g_screen_mode);

    g_state_mutex = xSemaphoreCreateMutex();
    copen_state_init(&g_meter_state, true);

    xTaskCreatePinnedToCore(can_task, "can_task", 4096, NULL, 5, NULL, 0);
}

void loop() {
    static uint32_t last_touch_poll_ms = 0;
    static uint32_t last_touch_ms      = 0;
    static uint32_t last_frame_ms      = 0;
    static bool     s_mode_dirty       = false;
    static uint32_t s_mode_dirty_ms    = 0;
    uint32_t now_ms = millis();

    uint16_t tx, ty;
    if ((now_ms - last_touch_poll_ms >= 60) && ((last_touch_poll_ms = now_ms), lcd.getTouch(&tx, &ty)) && (now_ms - last_touch_ms > 250)) {
        last_touch_ms = now_ms;

        if (g_picker_active) {
            if (tx >= 652 && tx <= 748 && ty >= 36 && ty <= 68) {
                g_picker_active = false;
                invalidate_all_fb_caches();
                r35_invalidate_fb_cache();
            } else {
                const int gx = 48, gy = 82, bw = 166, bh = 76, gap_x = 12, gap_y = 12;
                for (int i = 0; i < SENS_COUNT; i++) {
                    int col = i % 4, row = i / 4;
                    int bx = gx + col * (bw + gap_x);
                    int by = gy + row * (bh + gap_y);
                    if (tx >= bx && tx <= bx + bw && ty >= by && ty <= by + bh) {
                        uint8_t *target_slot = nullptr;
                        if (g_screen_mode == SCREEN_SPORT_MATRIX) target_slot = &g_sport_slots[g_picker_slot_idx];
                        else if (g_screen_mode == SCREEN_ANALOG_GAUGES) target_slot = &g_analog_slots[g_picker_slot_idx];
                        else if (g_screen_mode == SCREEN_STREET_TACHO) target_slot = &g_street_tacho_slots[g_picker_slot_idx];
                        else if (g_screen_mode == SCREEN_STREET_MULTI) target_slot = &g_street_multi_slots[g_picker_slot_idx];
                        else if (g_screen_mode == SCREEN_DEFI_CIRCUIT) target_slot = &g_defi_circuit_slots[g_picker_slot_idx];
                        bool changed = (target_slot != nullptr && *target_slot != (uint8_t)i);
                        if (target_slot) *target_slot = (uint8_t)i;
                        g_picker_active = false;
                        invalidate_all_fb_caches();
                        r35_invalidate_fb_cache();
                        if (changed) {
                            save_user_prefs(true);
                            s_mode_dirty = false;
                        }
                        break;
                    }
                }
            }
        } else if (ty >= 415) {
            if (tx < 272) {
                g_screen_mode = (ScreenMode)(((int)g_screen_mode + 1) % SCREEN_MODE_COUNT);
                invalidate_all_fb_caches();
                r35_invalidate_fb_cache();
                s_mode_dirty    = true;
                s_mode_dirty_ms = now_ms;
            } else if (tx < 528) {
                if (xSemaphoreTake(g_state_mutex, pdMS_TO_TICKS(10)) == pdTRUE) {
                    copen_reset_peaks(&g_meter_state);
                    g_trail_count = 0;
                    g_trail_head = 0;
                    xSemaphoreGive(g_state_mutex);
                }
                g_peak_reset_flash_ms = (now_ms != 0) ? now_ms : 1U;
                invalidate_all_fb_caches();
                r35_invalidate_fb_cache();
            } else {
                g_lang_ja = !g_lang_ja;
                invalidate_all_fb_caches();
                r35_invalidate_fb_cache();
                save_user_prefs(true);
                s_mode_dirty = false;
            }
        } else if (g_screen_mode == SCREEN_STREET_TACHO) {
            if (tx >= 275 && tx <= 772 && ty >= 340 && ty <= 405) {
                g_picker_slot_idx = 0;
                g_picker_active = true;
            }
        } else if (g_screen_mode == SCREEN_STREET_MULTI) {
            if (tx >= 285 && tx <= 515 && ty >= 34 && ty <= 132) {
                g_picker_slot_idx = 0;
                g_picker_active = true;
            } else if (tx >= 530 && tx <= 760 && ty >= 34 && ty <= 132) {
                g_picker_slot_idx = 1;
                g_picker_active = true;
            } else if (tx >= 530 && tx <= 760 && ty >= 136 && ty <= 236) {
                g_picker_slot_idx = 2;
                g_picker_active = true;
            } else if (tx >= 285 && tx <= 515 && ty >= 240 && ty <= 340) {
                g_picker_slot_idx = 3;
                g_picker_active = true;
            } else if (tx >= 285 && tx <= 760 && ty >= 344 && ty <= 406) {
                g_picker_slot_idx = 4;
                g_picker_active = true;
            }
        } else if (g_screen_mode == SCREEN_DEFI_CIRCUIT) {
            if (tx >= 450 && tx <= 785 && ty >= 10 && ty <= 116) {
                g_picker_slot_idx = 0;
                g_picker_active = true;
            } else if (tx >= 450 && tx <= 785 && ty >= 122 && ty <= 228) {
                g_picker_slot_idx = 1;
                g_picker_active = true;
            } else if (tx >= 540 && tx <= 785 && ty >= 236 && ty <= 340) {
                g_picker_slot_idx = 2;
                g_picker_active = true;
            } else if (tx >= 300 && tx <= 785 && ty >= 346 && ty <= 410) {
                g_picker_slot_idx = 3;
                g_picker_active = true;
            }
        } else if (g_screen_mode == SCREEN_SPORT_MATRIX && ty >= 48 && ty <= 402) {
            int col = (tx < 400) ? 0 : 1;
            int row = (ty >= 288) ? 2 : ((ty >= 168) ? 1 : 0);
            g_picker_slot_idx = row * 2 + col;
            g_picker_active = true;
        } else if (g_screen_mode == SCREEN_ANALOG_GAUGES && ty >= 20 && ty <= 290) {
            g_picker_slot_idx = (tx >= 530) ? 2 : ((tx >= 270) ? 1 : 0);
            g_picker_active = true;
        }
    }

    if (s_mode_dirty && (now_ms - s_mode_dirty_ms >= 1500)) {
        save_mode_pref(g_screen_mode);
        s_mode_dirty = false;
    }

    // Per-mode frame pacing to keep MSPI PSRAM bandwidth clear for RGB DMA
    uint32_t frame_interval_ms = 42;
    if (g_picker_active) {
        frame_interval_ms = 80;
    } else if (now_ms < 1800) {
        frame_interval_ms = 33;
    } else {
        switch (g_screen_mode) {
            case SCREEN_R35_CLUSTER:    frame_interval_ms = 42;  break;
            case SCREEN_STREET_TACHO:   frame_interval_ms = 55;  break;
            case SCREEN_DEFI_CIRCUIT:   frame_interval_ms = 70;  break;
            case SCREEN_ANALOG_GAUGES:  frame_interval_ms = 55;  break;
            case SCREEN_CHASSIS_WHEELS: frame_interval_ms = 65;  break;
            case SCREEN_STREET_MULTI:   frame_interval_ms = 100; break;
            case SCREEN_SPORT_MATRIX:   frame_interval_ms = 100; break;
            case SCREEN_CAN_MONITOR:    frame_interval_ms = 150; break;
            default:                    frame_interval_ms = 55;  break;
        }
    }
    if (now_ms - last_frame_ms < frame_interval_ms) {
        vTaskDelay(pdMS_TO_TICKS(5));
        return;
    }
    last_frame_ms = now_ms;

    static copen_meter_state_t snapshot;
    static bool s_snapshot_init = false;
    if (!s_snapshot_init) {
        copen_state_init(&snapshot, true);
        s_snapshot_init = true;
    }
    if (xSemaphoreTake(g_state_mutex, pdMS_TO_TICKS(10)) == pdTRUE) {
        snapshot = g_meter_state;
        xSemaphoreGive(g_state_mutex);
    }

    if (now_ms - g_last_hist_ms >= 100) {
        g_last_hist_ms = now_ms;
        for (uint8_t s = 0; s < SENS_COUNT; s++) {
            g_sensor_hist[s][g_sensor_hist_head] = get_sensor_raw_value(snapshot, s);
        }
        g_sensor_hist_head = (g_sensor_hist_head + 1) % SENSOR_HIST_LEN;
        if (g_sensor_hist_count < SENSOR_HIST_LEN) g_sensor_hist_count++;
    }

    if (now_ms - g_last_g_trail_ms >= 60) {
        g_last_g_trail_ms = now_ms;
        g_trail_lat[g_trail_head] = snapshot.lat_g;
        g_trail_lon[g_trail_head] = snapshot.lon_g;
        g_trail_head = (g_trail_head + 1) % G_TRAIL_LEN;
        if (g_trail_count < G_TRAIL_LEN) g_trail_count++;
    }

    canvas.setBuffer(lcd.getBackBuffer(), 800, 480);

    if (g_picker_active) {
        draw_sensor_picker_modal(snapshot);
    } else {
        if (g_screen_mode != SCREEN_R35_CLUSTER) {
            r35_invalidate_fb_cache();
        }

        switch (g_screen_mode) {
            case SCREEN_R35_CLUSTER:    draw_r35_cluster_view(snapshot, now_ms); break;
            case SCREEN_STREET_TACHO:   draw_street_tacho_view(snapshot, now_ms); break;
            case SCREEN_STREET_MULTI:   draw_street_multi_view(snapshot, now_ms); break;
            case SCREEN_DEFI_CIRCUIT:   draw_defi_circuit_view(snapshot, now_ms); break;
            case SCREEN_SPORT_MATRIX:   draw_sport_matrix_view(snapshot, now_ms); break;
            case SCREEN_ANALOG_GAUGES:  draw_analog_gauges_view(snapshot, now_ms); break;
            case SCREEN_CHASSIS_WHEELS: draw_chassis_wheels_view(snapshot, now_ms); break;
            case SCREEN_CAN_MONITOR:    draw_can_monitor(snapshot, now_ms); break;
            default: break;
        }
    }

    lcd.presentBackBuffer();
}
