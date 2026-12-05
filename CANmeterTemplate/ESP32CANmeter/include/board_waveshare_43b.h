#ifndef BOARD_WAVESHARE_43B_H
#define BOARD_WAVESHARE_43B_H

// ============================================================================
// Hardware Definition: Waveshare ESP32-S3-Touch-LCD-4.3B (800x480, Case Ver.)
// Uses Espressif native esp_lcd_new_rgb_panel + DRAM bounce buffer for rock-solid
// ST7262 PCLK/HSYNC/VSYNC stability on ESP-IDF 5.x, with LovyanGFX Sprite & Touch
// ============================================================================

// 1. Dedicated CAN Bus Pins (Onboard TJA1051T/3 Transceiver on 4.3B)
#define WS43B_CAN_TX_PIN          15
#define WS43B_CAN_RX_PIN          16

// 2. Shared I2C Bus (CH422G I/O Expander + GT911 Capacitive Touch + RTC)
#define WS43B_I2C_SDA_PIN         8
#define WS43B_I2C_SCL_PIN         9
#define WS43B_TOUCH_INT_PIN       4

// 3. Onboard microSD Card Slot SPI Pins (CS is controlled via CH422G EXIO4)
#define WS43B_SD_MOSI_PIN         11
#define WS43B_SD_SCK_PIN          12
#define WS43B_SD_MISO_PIN         13

// 4. CH422G I2C I/O Expander Registers (Controls LCD Backlight, Touch Reset & SD_CS)
#define CH422G_I2C_ADDR_WR_SET    0x24
#define CH422G_I2C_ADDR_WR_IO     0x38

#define CH422G_BIT_DO0            (1 << 0)
#define CH422G_BIT_TP_RST         (1 << 1)
#define CH422G_BIT_LCD_BL         (1 << 2)
#define CH422G_BIT_LCD_RST        (1 << 3)
#define CH422G_BIT_SD_CS          (1 << 4)
#define CH422G_BIT_DO1            (1 << 5)

#ifdef ARDUINO
#include <Arduino.h>
#include <Wire.h>
#include <driver/gpio.h>
#include <esp_lcd_panel_ops.h>
#include <esp_lcd_panel_rgb.h>

#define LGFX_USE_V1
#include <LovyanGFX.hpp>
#include <lgfx/v1/touch/Touch_GT911.hpp>

static SemaphoreHandle_t g_ws43b_vsync_sem = NULL;

// Strengthen drive capability on all RGB + sync + PCLK lines for crisp edges
static inline void ws43b_apply_gpio_drive_cap() {
    const gpio_num_t rgb_pins[] = {
        GPIO_NUM_7, GPIO_NUM_46, GPIO_NUM_3, GPIO_NUM_5,
        GPIO_NUM_14, GPIO_NUM_38, GPIO_NUM_18, GPIO_NUM_17, GPIO_NUM_10,
        GPIO_NUM_39, GPIO_NUM_0, GPIO_NUM_45, GPIO_NUM_48, GPIO_NUM_47, GPIO_NUM_21,
        GPIO_NUM_1, GPIO_NUM_2, GPIO_NUM_42, GPIO_NUM_41, GPIO_NUM_40
    };
    for (size_t i = 0; i < sizeof(rgb_pins) / sizeof(rgb_pins[0]); ++i) {
        gpio_set_drive_capability(rgb_pins[i], GPIO_DRIVE_CAP_3);
    }
}

static IRAM_ATTR bool ws43b_lcd_on_vsync(
    esp_lcd_panel_handle_t panel,
    const esp_lcd_rgb_panel_event_data_t *edata,
    void *user_ctx
) {
    BaseType_t need_yield = pdFALSE;
    if (g_ws43b_vsync_sem) {
        xSemaphoreGiveFromISR(g_ws43b_vsync_sem, &need_yield);
    }
    return (need_yield == pdTRUE);
}

static inline bool ws43b_wait_vsync(TickType_t wait_ticks = pdMS_TO_TICKS(45)) {
    if (!g_ws43b_vsync_sem) return false;
    xSemaphoreTake(g_ws43b_vsync_sem, 0);
    return xSemaphoreTake(g_ws43b_vsync_sem, wait_ticks) == pdTRUE;
}

// Maintain current CH422G output bitmask so toggling SD_CS preserves Backlight & Touch
static uint8_t g_ch422g_io_state = (CH422G_BIT_TP_RST | CH422G_BIT_LCD_BL | CH422G_BIT_LCD_RST | CH422G_BIT_SD_CS);

static inline void ws43b_write_ch422g_io(uint8_t val) {
    g_ch422g_io_state = val;
    Wire.beginTransmission(CH422G_I2C_ADDR_WR_IO);
    Wire.write(g_ch422g_io_state);
    Wire.endTransmission();
}

static inline void ws43b_set_sd_cs_low(bool assert_low) {
    if (assert_low) {
        ws43b_write_ch422g_io(g_ch422g_io_state & ~CH422G_BIT_SD_CS);
    } else {
        ws43b_write_ch422g_io(g_ch422g_io_state | CH422G_BIT_SD_CS);
    }
}

// Initialize CH422G I/O Expander: reset both LCD & GT911, then enable Backlight
static inline void ws43b_init_ch422g() {
    Wire.begin(WS43B_I2C_SDA_PIN, WS43B_I2C_SCL_PIN, 400000);

    // Enable push-pull output mode on CH422G IO0..7
    Wire.beginTransmission(CH422G_I2C_ADDR_WR_SET);
    Wire.write(0x01);
    Wire.endTransmission();

    // Hold TP_RST and LCD_RST low briefly while keeping SD_CS high
    ws43b_write_ch422g_io(CH422G_BIT_SD_CS);
    delay(25);

    // Release LCD_RST and TP_RST, and turn ON LCD Backlight (0x1E)
    ws43b_write_ch422g_io(CH422G_BIT_TP_RST | CH422G_BIT_LCD_BL | CH422G_BIT_LCD_RST | CH422G_BIT_SD_CS);
    delay(80);
}

class LGFX_Waveshare_43B {
public:
    esp_lcd_panel_handle_t _panel     = nullptr;
    lgfx::Touch_GT911      _touch_instance;
    bool                   _touch_ok  = false;
    void                  *_fb[2]     = { nullptr, nullptr };
    uint8_t                _back_idx  = 1;

    bool init(void) {
        if (!g_ws43b_vsync_sem) {
            g_ws43b_vsync_sem = xSemaphoreCreateBinary();
        }

        esp_lcd_rgb_panel_config_t panel_config = {};
        panel_config.clk_src = LCD_CLK_SRC_DEFAULT;
        panel_config.timings.pclk_hz           = 12500000;
        panel_config.timings.h_res             = 800;
        panel_config.timings.v_res             = 480;
        panel_config.timings.hsync_pulse_width = 4;
        panel_config.timings.hsync_back_porch  = 8;
        panel_config.timings.hsync_front_porch = 8;
        panel_config.timings.vsync_pulse_width = 4;
        panel_config.timings.vsync_back_porch  = 8;
        panel_config.timings.vsync_front_porch = 8;
        panel_config.timings.flags.pclk_active_neg = 1;

        panel_config.data_width            = 16;
        panel_config.bits_per_pixel        = 16;
        panel_config.num_fbs               = 2;
        panel_config.bounce_buffer_size_px = 800 * 20;
        panel_config.dma_burst_size        = 64;
        panel_config.hsync_gpio_num        = 46;
        panel_config.vsync_gpio_num        = 3;
        panel_config.de_gpio_num           = 5;
        panel_config.pclk_gpio_num         = 7;
        panel_config.disp_gpio_num         = -1;

        const int pins[16] = {
            14, 38, 18, 17, 10,     // B0..B4
            39,  0, 45, 48, 47, 21, // G0..G5
             1,  2, 42, 41, 40      // R0..R4
        };
        for (int i = 0; i < 16; ++i) {
            panel_config.data_gpio_nums[i] = pins[i];
        }
        panel_config.flags.fb_in_psram = 1;

        if (esp_lcd_new_rgb_panel(&panel_config, &_panel) != ESP_OK) {
            return false;
        }

        esp_lcd_rgb_panel_event_callbacks_t cbs = {};
        cbs.on_vsync = ws43b_lcd_on_vsync;
        esp_lcd_rgb_panel_register_event_callbacks(_panel, &cbs, nullptr);

        if (esp_lcd_panel_reset(_panel) != ESP_OK) return false;
        if (esp_lcd_panel_init(_panel) != ESP_OK)  return false;
        if (esp_lcd_rgb_panel_get_frame_buffer(_panel, 2, &_fb[0], &_fb[1]) != ESP_OK) {
            return false;
        }
        _back_idx = 1;

        ws43b_apply_gpio_drive_cap();

        // Probe GT911 I2C address (0x5D or 0x14)
        uint8_t touch_addr = 0x5D;
        Wire.beginTransmission(0x5D);
        if (Wire.endTransmission() != 0) {
            Wire.beginTransmission(0x14);
            if (Wire.endTransmission() == 0) {
                touch_addr = 0x14;
            }
        }

        auto tcfg = _touch_instance.config();
        tcfg.x_min           = 0;
        tcfg.x_max           = 799;
        tcfg.y_min           = 0;
        tcfg.y_max           = 479;
        tcfg.pin_int         = WS43B_TOUCH_INT_PIN;
        tcfg.bus_shared      = true;
        tcfg.offset_rotation = 0;
        tcfg.i2c_port        = I2C_NUM_0;
        tcfg.pin_sda         = WS43B_I2C_SDA_PIN;
        tcfg.pin_scl         = WS43B_I2C_SCL_PIN;
        tcfg.freq            = 400000;
        tcfg.i2c_addr        = touch_addr;
        _touch_instance.config(tcfg);
        _touch_ok = _touch_instance.init();

        return true;
    }

    bool begin(void) { return init(); }
    void setRotation(uint8_t) {}

    void* getBackBuffer(void) const { return _fb[_back_idx]; }
    uint8_t getBackBufferIndex(void) const { return _back_idx; }

    bool presentBackBuffer(void) {
        if (!_panel || !_fb[_back_idx]) return false;
        bool ok = (esp_lcd_panel_draw_bitmap(_panel, 0, 0, 800, 480, _fb[_back_idx]) == ESP_OK);
        ws43b_wait_vsync();
        _back_idx ^= 1;
        return ok;
    }

    bool pushBuffer(const void *rgb565_buf) {
        if (!_panel || !rgb565_buf) return false;
        return (esp_lcd_panel_draw_bitmap(_panel, 0, 0, 800, 480, rgb565_buf) == ESP_OK);
    }

    bool getTouch(uint16_t *x, uint16_t *y) {
        if (!_touch_ok) return false;
        lgfx::touch_point_t tp;
        if (_touch_instance.getTouchRaw(&tp, 1) > 0) {
            *x = (tp.x < 0) ? 0 : ((tp.x >= 800) ? 799 : (uint16_t)tp.x);
            *y = (tp.y < 0) ? 0 : ((tp.y >= 480) ? 479 : (uint16_t)tp.y);
            return true;
        }
        return false;
    }
};
#endif // ARDUINO

#endif // BOARD_WAVESHARE_43B_H
