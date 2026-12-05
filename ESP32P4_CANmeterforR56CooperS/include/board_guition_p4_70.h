#ifndef BOARD_GUITION_P4_70_H
#define BOARD_GUITION_P4_70_H

// ============================================================================
// Hardware Definition: Guition JC1060P470 (JC1060P470C_I_W_Y)
// 7.0-inch 1024x600 IPS MIPI-DSI Display (JD9165) + GT911 Capacitive Touch
// Dual-Chip Architecture: ESP32-P4 (400MHz Dual-Core RISC-V) + ESP32-C6 (Wi-Fi 6 / ESP-NOW)
// ============================================================================

#define P4_LCD_WIDTH              1024
#define P4_LCD_HEIGHT             600

// 1. MIPI-DSI Display Control & Backlight Pins (JD9165 - Guition JC1060P470C_I_W_Y / V2)
#define P4_LCD_RST_PIN            0
#define P4_LCD_BL_PIN             23

// 2. Shared I2C Bus (GT911 Capacitive Touch + ES8311 Audio Codec)
#define P4_I2C_SDA_PIN            7
#define P4_I2C_SCL_PIN            8
#define P4_TOUCH_INT_PIN          21
#define P4_TOUCH_RST_PIN          22

// 3. Onboard microSD Card Slot Pins (SDMMC Slot 0 / SPI Mode)
#define P4_SD_SCK_PIN             43
#define P4_SD_MOSI_PIN            44  // SD CMD
#define P4_SD_MISO_PIN            39  // SD D0
#define P4_SD_D1_PIN              40
#define P4_SD_D2_PIN              41
#define P4_SD_CS_PIN              42  // SD D3 / CS

// 4. Onboard ESP32-C6 Wireless Co-Processor (SDIO Slot 1 via ESP-Hosted)
#define P4_C6_SDIO_CLK_PIN        18
#define P4_C6_SDIO_CMD_PIN        19
#define P4_C6_SDIO_D0_PIN         14
#define P4_C6_SDIO_D1_PIN         15
#define P4_C6_SDIO_D2_PIN         16
#define P4_C6_SDIO_D3_PIN         17
#define P4_C6_RESET_PIN           54

// 5. Optional External TWAI CAN Transceiver Pins (disabled on JC1060P470 because GPIO27 is LCD_RST)
//    Primary CAN data arrives wirelessly at 50Hz via Wi-Fi UDP from M5Stack ATOMS3 Lite
#define P4_CAN_TX_PIN             -1
#define P4_CAN_RX_PIN             -1

#ifdef ARDUINO
#include <Arduino.h>
#include <Wire.h>
#include <driver/gpio.h>

#if __has_include(<esp_ldo_regulator.h>)
 #include <esp_ldo_regulator.h>
#endif

#define LGFX_USE_V1
#include <LovyanGFX.hpp>

#if defined(CONFIG_IDF_TARGET_ESP32P4) && __has_include(<lgfx/v1/platforms/esp32p4/Bus_DSI.hpp>)
#include <lgfx/v1/platforms/esp32p4/Bus_DSI.hpp>
#include <lgfx/v1/platforms/esp32p4/Panel_DSI.hpp>
#include <esp_lcd_panel_ops.h>
#if __has_include(<esp_cache.h>)
 #include <esp_cache.h>
#endif

namespace lgfx {
inline namespace v1 {

// ============================================================================
// LovyanGFX MIPI-DSI Panel Driver for Jadard JD9165 (1024x600 @ 60Hz)
// Uses ESP32-P4 MIPI-DSI 2-Lane Bus + Hardware DMA2D Acceleration
// ============================================================================
struct Panel_JD9165 : public Panel_DSI {
protected:
    const uint8_t* getInitParams(size_t listno) const override {
        // Vendor initialization sequence for Guition JC1060P470-V2 (JC1060P470C_I_W_Y) 7.0" 1024x600 IPS (JD9165)
        // Format per entry: [len(cmd + params), cmd, param0, param1, ...], terminated by 0
        static constexpr uint8_t list0[] = {
            2, 0x30, 0x00,
            5, 0xF7, 0x49, 0x61, 0x02, 0x00,
            2, 0x30, 0x01,
            2, 0x04, 0x0C,
            2, 0x05, 0x08,
            2, 0x0B, 0x11, // 2-Lane MIPI-DSI
            2, 0x20, 0x04,
            2, 0x1F, 0x05,
            2, 0x23, 0x38,
            2, 0x28, 0x18,
            2, 0x29, 0x29,
            2, 0x2A, 0x01,
            2, 0x2B, 0x29,
            2, 0x2C, 0x01,
            2, 0x30, 0x02,
            2, 0x00, 0x05,
            2, 0x01, 0x22,
            2, 0x02, 0x08,
            2, 0x03, 0x12,
            2, 0x04, 0x16,
            2, 0x05, 0x64,
            2, 0x06, 0x00,
            2, 0x07, 0x00,
            2, 0x08, 0x78,
            2, 0x09, 0x00,
            2, 0x0A, 0x04,
            12, 0x0B, 0x16, 0x17, 0x0B, 0x0D, 0x0D, 0x0D, 0x11, 0x10, 0x07, 0x07, 0x09,
            12, 0x0C, 0x09, 0x1E, 0x1E, 0x1C, 0x1C, 0x0D, 0x0D, 0x0D, 0x0D, 0x0D, 0x0D,
            12, 0x0D, 0x0A, 0x05, 0x0B, 0x0D, 0x0D, 0x0D, 0x11, 0x10, 0x06, 0x06, 0x08,
            12, 0x0E, 0x08, 0x1F, 0x1F, 0x1D, 0x1D, 0x0D, 0x0D, 0x0D, 0x0D, 0x0D, 0x0D,
            12, 0x0F, 0x0A, 0x05, 0x0D, 0x0B, 0x0D, 0x0D, 0x11, 0x10, 0x1D, 0x1D, 0x1F,
            12, 0x10, 0x1F, 0x08, 0x08, 0x06, 0x06, 0x0D, 0x0D, 0x0D, 0x0D, 0x0D, 0x0D,
            12, 0x11, 0x16, 0x17, 0x0D, 0x0B, 0x0D, 0x0D, 0x11, 0x10, 0x1C, 0x1C, 0x1E,
            12, 0x12, 0x1E, 0x09, 0x09, 0x07, 0x07, 0x0D, 0x0D, 0x0D, 0x0D, 0x0D, 0x0D,
            5, 0x13, 0x00, 0x00, 0x00, 0x00,
            5, 0x14, 0x00, 0x00, 0x41, 0x41,
            5, 0x15, 0x00, 0x00, 0x00, 0x00,
            2, 0x17, 0x00,
            2, 0x18, 0x85,
            3, 0x19, 0x06, 0x09,
            3, 0x1A, 0x05, 0x08,
            3, 0x1B, 0x0A, 0x04,
            2, 0x26, 0x00,
            2, 0x27, 0x00,
            2, 0x30, 0x06,
            15, 0x12, 0x3F, 0x25, 0x27, 0x35, 0x1D, 0x1B, 0x1B, 0x1A, 0x18, 0x0A, 0x2A, 0x21, 0x19, 0x30,
            15, 0x13, 0x3F, 0x26, 0x27, 0x35, 0x1E, 0x1C, 0x1C, 0x1A, 0x18, 0x0B, 0x2A, 0x21, 0x19, 0x30,
            2, 0x30, 0x0A,
            2, 0x02, 0x4F,
            2, 0x0B, 0x40,
            2, 0x30, 0x0D,
            2, 0x0D, 0x04,
            2, 0x10, 0x05,
            2, 0x11, 0x0C,
            2, 0x12, 0x05,
            2, 0x13, 0x0C,
            2, 0x30, 0x00,
            2, 0x3A, 0x55, // RGB565 16-bit pixel format
            1, 0x11,       // SLPOUT (Sleep Out)
            0
        };

        static constexpr uint8_t list1[] = {
            1, 0x29,       // DISPON (Display On)
            0
        };

        switch (listno) {
            case 0:  return list0;
            case 1:  return list1;
            default: return nullptr;
        }
    }

    size_t getInitDelay(size_t listno) const override {
        switch (listno) {
            case 0:  return 130; // 130ms wait after Sleep Out (>= 120ms)
            case 1:  return 50;  // 50ms wait after Display On
            default: return 0;
        }
    }

public:
    bool initDoubleBuffer() {
        if (_disp_panel_handle == nullptr) return false;
        if (_db_ready) return true;
        if (esp_lcd_dpi_panel_get_frame_buffer(_disp_panel_handle, 2, &_fbs[0], &_fbs[1]) != ESP_OK) {
            return false;
        }
        if (!_fbs[0] || !_fbs[1] || _fbs[0] == _fbs[1]) {
            return false;
        }
        if (!_fb_ready_sem) {
            _fb_ready_sem = xSemaphoreCreateBinary();
        }
        if (!_fb_ready_sem) {
            return false;
        }
        esp_lcd_dpi_panel_event_callbacks_t cbs = {};
        cbs.on_frame_buf_complete = on_fb_complete_cb;
        if (esp_lcd_dpi_panel_register_event_callbacks(_disp_panel_handle, &cbs, this) != ESP_OK) {
            return false;
        }
#if __has_include(<esp_cache.h>) && defined(ESP_CACHE_MSYNC_FLAG_DIR_C2M)
        const size_t fb_bytes = (size_t)_cfg.panel_width * (size_t)_cfg.panel_height * 2u;
        esp_cache_msync(_fbs[0], fb_bytes,
                        ESP_CACHE_MSYNC_FLAG_DIR_C2M |
                        ESP_CACHE_MSYNC_FLAG_INVALIDATE |
                        ESP_CACHE_MSYNC_FLAG_TYPE_DATA);
        esp_cache_msync(_fbs[1], fb_bytes,
                        ESP_CACHE_MSYNC_FLAG_DIR_C2M |
                        ESP_CACHE_MSYNC_FLAG_INVALIDATE |
                        ESP_CACHE_MSYNC_FLAG_TYPE_DATA);
#endif
        _back_idx = 1;
        _swap_pending = false;
        _db_ready = true;
        return true;
    }

    void* acquireBackBuffer() {
        if (!_db_ready) return nullptr;
        if (_swap_pending && _fb_ready_sem) {
            xSemaphoreTake(_fb_ready_sem, pdMS_TO_TICKS(25));
            _swap_pending = false;
        }
        return _fbs[_back_idx];
    }

    int backBufferIndex() const {
        return _db_ready ? (int)_back_idx : 0;
    }

    void presentBackBuffer() {
        if (!_db_ready) return;
        void* fb = _fbs[_back_idx];
#if __has_include(<esp_cache.h>) && defined(ESP_CACHE_MSYNC_FLAG_DIR_C2M)
        const size_t fb_bytes = (size_t)_cfg.panel_width * (size_t)_cfg.panel_height * 2u;
        esp_cache_msync(fb, fb_bytes,
                        ESP_CACHE_MSYNC_FLAG_DIR_C2M |
                        ESP_CACHE_MSYNC_FLAG_INVALIDATE |
                        ESP_CACHE_MSYNC_FLAG_TYPE_DATA);
#endif
        if (_fb_ready_sem) {
            xSemaphoreTake(_fb_ready_sem, 0);
        }
        esp_lcd_panel_draw_bitmap(_disp_panel_handle, 0, 0, _cfg.panel_width, _cfg.panel_height, fb);
        _swap_pending = true;
        _back_idx ^= 1;
    }

private:
    static bool IRAM_ATTR on_fb_complete_cb(esp_lcd_panel_handle_t panel,
                                            esp_lcd_dpi_panel_event_data_t* edata,
                                            void* user_ctx) {
        (void)panel;
        (void)edata;
        Panel_JD9165* self = static_cast<Panel_JD9165*>(user_ctx);
        if (!self || !self->_fb_ready_sem) return false;
        BaseType_t woken = pdFALSE;
        xSemaphoreGiveFromISR(self->_fb_ready_sem, &woken);
        return woken == pdTRUE;
    }

    void*             _fbs[2]       = { nullptr, nullptr };
    SemaphoreHandle_t _fb_ready_sem = nullptr;
    uint8_t           _back_idx     = 1;
    bool              _swap_pending = false;
    bool              _db_ready     = false;
};

} // namespace v1
} // namespace lgfx

#endif // CONFIG_IDF_TARGET_ESP32P4

// Power up ESP32-P4 internal LDO Channel 4 (3.3V) for SDMMC / MicroSD slot
static inline void p4_init_sd_ldo() {
#if defined(CONFIG_IDF_TARGET_ESP32P4) && __has_include(<esp_ldo_regulator.h>)
    static esp_ldo_channel_handle_t s_sd_ldo_chan = nullptr;
    if (!s_sd_ldo_chan) {
        esp_ldo_channel_config_t ldo_cfg = {};
        ldo_cfg.chan_id    = 4;
        ldo_cfg.voltage_mv = 3300;
        esp_ldo_acquire_channel(&ldo_cfg, &s_sd_ldo_chan);
    }
#endif
}

// Reset GT911 Capacitive Touch Controller & Initialize I2C Bus
static inline void p4_init_board_peripherals() {
    p4_init_sd_ldo();

    // Hardware reset sequence for GT911 Touch (Selects 0x5D I2C address)
    pinMode(P4_TOUCH_RST_PIN, OUTPUT);
    pinMode(P4_TOUCH_INT_PIN, OUTPUT);
    digitalWrite(P4_TOUCH_RST_PIN, LOW);
    digitalWrite(P4_TOUCH_INT_PIN, LOW);
    delay(15);
    digitalWrite(P4_TOUCH_RST_PIN, HIGH);
    delay(50);
    pinMode(P4_TOUCH_INT_PIN, INPUT);

    // Keep backlight OFF until lcd.init() finishes and framebuffers are cleared
    pinMode(P4_LCD_BL_PIN, OUTPUT);
    digitalWrite(P4_LCD_BL_PIN, LOW);

    // Hold LCD_RST HIGH until LGFX_Guition_P4_70::init() powers MIPI DPHY LDO3 and resets JD9165
    if (P4_LCD_RST_PIN >= 0) {
        pinMode(P4_LCD_RST_PIN, OUTPUT);
        digitalWrite(P4_LCD_RST_PIN, HIGH);
    }

    // Quick I2C scan on GPIO 7/8 for diagnostics, then release Wire so LovyanGFX owns I2C_NUM_0 cleanly
    Wire.begin(P4_I2C_SDA_PIN, P4_I2C_SCL_PIN, 400000);
    Serial.println("[P4] Scanning I2C (SDA=7, SCL=8)...");
    for (uint8_t addr = 0x08; addr < 0x78; addr++) {
        Wire.beginTransmission(addr);
        if (Wire.endTransmission() == 0) {
            Serial.printf("[P4] I2C device found at 0x%02X\n", addr);
        }
    }
    Wire.end();
}

// ============================================================================
// LovyanGFX Display Device for Guition ESP32-P4 7.0" (1024x600 MIPI-DSI @ 60fps)
// ============================================================================
class LGFX_Guition_P4_70 : public lgfx::LGFX_Device {
public:
#if defined(CONFIG_IDF_TARGET_ESP32P4) && __has_include(<lgfx/v1/platforms/esp32p4/Bus_DSI.hpp>)
    lgfx::Bus_DSI      _bus_instance;
    lgfx::Panel_JD9165 _panel_instance;
    lgfx::Light_PWM    _light_instance;
    lgfx::Touch_GT911  _touch_instance;

    LGFX_Guition_P4_70(void) {
        {
            auto bus_cfg = _bus_instance.config();
            bus_cfg.bus_id         = 0;
            bus_cfg.lane_num       = 2;
            bus_cfg.lane_mbps      = 750;  // 750Mbps per lane (1500Mbps total -> 60fps+ with wide margin)
            bus_cfg.ldo_chan_id    = 3;    // ESP32-P4 MIPI DPHY internal LDO channel 3
            bus_cfg.ldo_voltage_mv = 2500; // 2.5V for MIPI-DSI PHY
            bus_cfg.lcd_cmd_bits   = 8;
            bus_cfg.lcd_param_bits = 8;
            _bus_instance.config(bus_cfg);
        }

        {
            auto det = _panel_instance.config_detail();
            det.dpi_freq_mhz      = 52;   // 52MHz DPI Pixel Clock -> True 60.0Hz Refresh Rate at 1024x600
            det.hsync_back_porch  = 136;
            det.hsync_pulse_width = 24;
            det.hsync_front_porch = 160;
            det.vsync_back_porch  = 21;
            det.vsync_pulse_width = 2;
            det.vsync_front_porch = 12;
            _panel_instance.config_detail(det);
        }

        {
            auto cfg = _panel_instance.config();
            cfg.memory_width    = P4_LCD_WIDTH;
            cfg.memory_height   = P4_LCD_HEIGHT;
            cfg.panel_width     = P4_LCD_WIDTH;
            cfg.panel_height    = P4_LCD_HEIGHT;
            cfg.offset_x        = 0;
            cfg.offset_y        = 0;
            cfg.offset_rotation = 0;
            cfg.readable        = true;
            cfg.rgb_order       = true;
            cfg.bus_shared      = false;
            cfg.pin_cs          = GPIO_NUM_NC;
            cfg.pin_rst         = P4_LCD_RST_PIN;
            _panel_instance.config(cfg);
            _panel_instance.setBus(&_bus_instance);
        }

        {
            auto lcfg = _light_instance.config();
            lcfg.pin_bl      = P4_LCD_BL_PIN;
            lcfg.freq        = 20000;
            lcfg.pwm_channel = 0;
            lcfg.invert      = false;
            _light_instance.config(lcfg);
            _panel_instance.setLight(&_light_instance);
        }

        {
            auto tcfg = _touch_instance.config();
            tcfg.x_min           = 0;
            tcfg.x_max           = P4_LCD_WIDTH - 1;
            tcfg.y_min           = 0;
            tcfg.y_max           = P4_LCD_HEIGHT - 1;
            tcfg.pin_int         = -1; // Use polling so INT wiring/polarity variants work reliably
            tcfg.pin_rst         = -1; // Reset already performed with 50ms settle in p4_init_board_peripherals()
            tcfg.bus_shared      = false;
            tcfg.offset_rotation = 0;
            tcfg.i2c_port        = I2C_NUM_0;
            tcfg.pin_sda         = P4_I2C_SDA_PIN;
            tcfg.pin_scl         = P4_I2C_SCL_PIN;
            tcfg.freq            = 400000;
            tcfg.i2c_addr        = 0x5D; // GT911 default I2C address (falls back to 0x14 in Touch_GT911::init)
            _touch_instance.config(tcfg);
            _panel_instance.setTouch(&_touch_instance);
        }

        setPanel(&_panel_instance);
    }

    bool init(void) {
        pinMode(P4_LCD_BL_PIN, OUTPUT);
        digitalWrite(P4_LCD_BL_PIN, LOW);
        delay(20); // Allow cold-boot 3.3V LCD rail to stabilize

        if (!_bus_instance.init()) {
            return false;
        }

        // JD9165 requires >= 120ms post-reset wait before receiving MIPI-DBI init commands
        if (P4_LCD_RST_PIN >= 0) {
            pinMode(P4_LCD_RST_PIN, OUTPUT);
            digitalWrite(P4_LCD_RST_PIN, HIGH);
            delay(10);
            digitalWrite(P4_LCD_RST_PIN, LOW);
            delay(20);
            digitalWrite(P4_LCD_RST_PIN, HIGH);
            delay(130);
        }

        // Pass use_reset=false so Panel_Device does not re-pulse RST with a short 64ms delay
        bool res = LGFX_Device::init_impl(false, true);
        if (res) {
            setBrightness(255);
            // Force BL pin HIGH directly in case LEDC PWM fails on ESP32-P4
            pinMode(P4_LCD_BL_PIN, OUTPUT);
            digitalWrite(P4_LCD_BL_PIN, HIGH);
        }
        return res;
    }

    bool begin(void) {
        return init();
    }

    bool initDoubleBuffer(void) {
        return _panel_instance.initDoubleBuffer();
    }

    void* acquireBackBuffer(void) {
        return _panel_instance.acquireBackBuffer();
    }

    int backBufferIndex(void) const {
        return _panel_instance.backBufferIndex();
    }

    void presentBackBuffer(void) {
        _panel_instance.presentBackBuffer();
    }
#endif
};

#endif // ARDUINO
#endif // BOARD_GUITION_P4_70_H
