#ifndef BOARD_WAVESHARE_43B_H
#define BOARD_WAVESHARE_43B_H

// ============================================================================
// Hardware Definition: Waveshare ESP32-S3-Touch-LCD-4.3B (800x480, Case Ver.)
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
// CH422G uses specific I2C slave addresses per internal register:
//   0x24 : Mode configuration register (0x01 enables push-pull output on IO0..IO7)
//   0x38 : Output pin state register (EXIO0..EXIO5)
//          EXIO1 (bit 1) = TP_RST (GT911 Touch Reset, Active Low)
//          EXIO2 (bit 2) = LCD_BL (Backlight Enable, Active High)
//          EXIO4 (bit 4) = SD_CS  (TF Card Chip Select, Active Low!)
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
#include <soc/io_mux_reg.h>
#include <esp_lcd_panel_rgb.h>
#include <soc/lcd_cam_struct.h>
#include <soc/lcd_cam_reg.h>
#include <hal/lcd_ll.h>
#if __has_include(<soc/lcd_periph.h>)
 #include <soc/lcd_periph.h>
 #define WS43B_LCD_RGB_SIG(idx) (&lcd_periph_rgb_signals.panels[(idx)])
#elif __has_include(<hal/lcd_periph.h>)
 #include <hal/lcd_periph.h>
 #define WS43B_LCD_RGB_SIG(idx) (&soc_lcd_rgb_signals[(idx)])
#endif

#define LGFX_USE_V1
#include <LovyanGFX.hpp>
#include <lgfx/v1/platforms/esp32s3/Panel_RGB.hpp>
#include <lgfx/v1/platforms/esp32s3/Bus_RGB.hpp>

// VSYNC & Frame Buffer Complete Dual-Sync Semaphore
static SemaphoreHandle_t g_ws43b_vsync_sem = NULL;
static intr_handle_t     g_ws43b_intr_handle = NULL;

// 1. 最大駆動能力 (GPIO_DRIVE_CAP_3) 適用
// PCLK (GPIO 7), HSYNC (46), VSYNC (3), DE (5), および RGB16本の全ピンの駆動能力を最大にし、
// 高速信号の矩形波エッジをシャープに整形してジッターと歪みを排除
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

// 2. 割り込み同期の二重化: on_vsync と on_frame_buf_complete
static IRAM_ATTR __attribute__((unused)) bool ws43b_lcd_on_vsync(esp_lcd_panel_handle_t panel, const esp_lcd_rgb_panel_event_data_t *edata, void *user_ctx) {
    BaseType_t need_yield = pdFALSE;
    if (g_ws43b_vsync_sem) {
        xSemaphoreGiveFromISR(g_ws43b_vsync_sem, &need_yield);
    }
    return (need_yield == pdTRUE);
}

static IRAM_ATTR __attribute__((unused)) bool ws43b_lcd_on_frame_buf_complete(esp_lcd_panel_handle_t panel, const esp_lcd_rgb_panel_event_data_t *edata, void *user_ctx) {
    BaseType_t need_yield = pdFALSE;
    if (g_ws43b_vsync_sem) {
        xSemaphoreGiveFromISR(g_ws43b_vsync_sem, &need_yield);
    }
    return (need_yield == pdTRUE);
}

// LCD_CAM ペリフェラル共有 ISR:
// 注意: LovyanGFX の Bus_RGB::init() が ESP_INTR_FLAG_SHARED (非IRAM) で lcd_default_isr_handler を先に登録し、
// VSYNC_END 発生時に GDMA を _dmadesc_restart (先頭ピクセル) へリセットした上で lc_dma_int_clr をクリアする。
// ★重要修正: ws43b_lcd_cam_isr_handler 側では lc_dma_int_clr を絶対にクリアしないこと！
// 万一こちらが先に呼ばれた場合でも lc_dma_int_st の VSYNC_END ビットを保持し、
// Bus_RGB::lcd_default_isr_handler (esp_intr_alloc_intrstatus で登録) が確実に実行されて
// 毎フレーム GDMA が先頭ピクセルへリセットされることを保証する。
static volatile uint32_t g_last_vsync_micros = 0;
static void ws43b_lcd_cam_isr_handler(void *args) {
    g_last_vsync_micros = micros();
    BaseType_t need_yield = pdFALSE;
    if (g_ws43b_vsync_sem) {
        xSemaphoreGiveFromISR(g_ws43b_vsync_sem, &need_yield);
    }
    if (need_yield == pdTRUE) {
        portYIELD_FROM_ISR();
    }
}

static inline void ws43b_init_dual_sync() {
    if (!g_ws43b_vsync_sem) {
        g_ws43b_vsync_sem = xSemaphoreCreateBinary();
    }

    auto dev = &LCD_CAM;
    // 真の垂直同期 VSYNC_END (bit 0) のみを有効化
    dev->lc_dma_int_ena.val = LCD_LL_EVENT_VSYNC_END;

#if defined(WS43B_LCD_RGB_SIG)
    if (!g_ws43b_intr_handle) {
        auto sigs = WS43B_LCD_RGB_SIG(0);
        // Bus_RGB::init() と完全一致する共有フラグを使用し、GDMA VSYNCリセットISRとの共存を保証
        int isr_flags = ESP_INTR_FLAG_INTRDISABLED | ESP_INTR_FLAG_SHARED;
        esp_intr_alloc(sigs->irq_id, isr_flags, ws43b_lcd_cam_isr_handler, NULL, &g_ws43b_intr_handle);
        if (g_ws43b_intr_handle) {
            esp_intr_enable(g_ws43b_intr_handle);
        }
    }
#endif
}

// VSYNC垂直帰線期間の開始エッジを確実に同期待機してから画面転送を開始する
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

// Drive CH422G EXIO4 (SD_CS) LOW to enable SPI communication with the microSD slot
static inline void ws43b_set_sd_cs_low(bool assert_low) {
    if (assert_low) {
        ws43b_write_ch422g_io(g_ch422g_io_state & ~CH422G_BIT_SD_CS);
    } else {
        ws43b_write_ch422g_io(g_ch422g_io_state | CH422G_BIT_SD_CS);
    }
}

// Initialize CH422G I/O Expander to turn on LCD Backlight and release GT911 Reset
static inline void ws43b_init_ch422g() {
    Wire.begin(WS43B_I2C_SDA_PIN, WS43B_I2C_SCL_PIN, 400000);

    // Set CH422G IO0..7 to push-pull output mode
    Wire.beginTransmission(CH422G_I2C_ADDR_WR_SET);
    Wire.write(0x01);
    Wire.endTransmission();

    // Pulse GT911 Touch Reset low briefly, keep Backlight ON
    ws43b_write_ch422g_io(CH422G_BIT_LCD_BL | CH422G_BIT_LCD_RST | CH422G_BIT_SD_CS);
    delay(20);

    // Release GT911 Touch Reset (EXIO1 = High) and keep Backlight ON (EXIO2 = High)
    ws43b_write_ch422g_io(CH422G_BIT_TP_RST | CH422G_BIT_LCD_BL | CH422G_BIT_LCD_RST | CH422G_BIT_SD_CS);
    delay(50);
}

// LovyanGFX Display Configuration for Waveshare ESP32-S3-Touch-LCD-4.3B (800x480 RGB)
class LGFX_Waveshare_43B : public lgfx::LGFX_Device {
public:
    lgfx::Bus_RGB     _bus_instance;
    lgfx::Panel_RGB   _panel_instance;
    lgfx::Touch_GT911 _touch_instance;

    LGFX_Waveshare_43B(void) {
        {
            auto cfg = _panel_instance.config();
            cfg.memory_width  = 800;
            cfg.memory_height = 480;
            cfg.panel_width   = 800;
            cfg.panel_height  = 480;
            cfg.offset_x      = 0;
            cfg.offset_y      = 0;
            _panel_instance.config(cfg);
        }

        {
            auto cfg = _panel_instance.config_detail();
            cfg.use_psram = 1; // Allocate framebuffers in 8MB OPI PSRAM
            _panel_instance.config_detail(cfg);
        }

        {
            auto cfg = _bus_instance.config();
            cfg.panel = &_panel_instance;

            // RGB565 Data Pins on Waveshare ESP32-S3-Touch-LCD-4.3B
            cfg.pin_d0  = GPIO_NUM_14; // B0
            cfg.pin_d1  = GPIO_NUM_38; // B1
            cfg.pin_d2  = GPIO_NUM_18; // B2
            cfg.pin_d3  = GPIO_NUM_17; // B3
            cfg.pin_d4  = GPIO_NUM_10; // B4

            cfg.pin_d5  = GPIO_NUM_39; // G0
            cfg.pin_d6  = GPIO_NUM_0;  // G1
            cfg.pin_d7  = GPIO_NUM_45; // G2
            cfg.pin_d8  = GPIO_NUM_48; // G3
            cfg.pin_d9  = GPIO_NUM_47; // G4
            cfg.pin_d10 = GPIO_NUM_21; // G5

            cfg.pin_d11 = GPIO_NUM_1;  // R0
            cfg.pin_d12 = GPIO_NUM_2;  // R1
            cfg.pin_d13 = GPIO_NUM_42; // R2
            cfg.pin_d14 = GPIO_NUM_41; // R3
            cfg.pin_d15 = GPIO_NUM_40; // R4

            // Sync & Clock Signals
            cfg.pin_henable = GPIO_NUM_5;  // DE
            cfg.pin_vsync   = GPIO_NUM_3;  // VSYNC
            cfg.pin_hsync   = GPIO_NUM_46; // HSYNC
            cfg.pin_pclk    = GPIO_NUM_7;  // PCLK
            cfg.freq_write  = 14000000;    // 14MHz pixel clock (PSRAM帯域マージン確保・FIFOアンダーフロー遮断)

            // ST7262 Golden Timings (Datasheet Standard for 800x480 - ティアリング完全遮断)
            cfg.hsync_polarity    = 0;
            cfg.hsync_front_porch = 40;
            cfg.hsync_pulse_width = 48;          // 48 DCLK (ST7262最小パルス幅2.5us規格準拠)
            cfg.hsync_back_porch  = 88;          // 88 DCLK

            cfg.vsync_polarity    = 0;
            cfg.vsync_front_porch = 13;          // 13 HSYNC
            cfg.vsync_pulse_width = 3;           // 3 HSYNC
            cfg.vsync_back_porch  = 32;          // 32 HSYNC (垂直同期ブランキング期間確保)

            cfg.pclk_active_neg   = 1;
            cfg.de_idle_high      = 0;
            cfg.pclk_idle_high    = 1;           // 1: PCLKアイドルHigh（立ち下がりエッジラッチの位相マージン整合）

            _bus_instance.config(cfg);
        }
        _panel_instance.setBus(&_bus_instance);

        {
            auto cfg = _touch_instance.config();
            cfg.x_min      = 0;
            cfg.x_max      = 799;
            cfg.y_min      = 0;
            cfg.y_max      = 479;
            cfg.pin_int    = WS43B_TOUCH_INT_PIN;
            cfg.bus_shared = true;
            cfg.offset_rotation = 0;
            cfg.i2c_port   = I2C_NUM_0;
            cfg.pin_sda    = WS43B_I2C_SDA_PIN;
            cfg.pin_scl    = WS43B_I2C_SCL_PIN;
            cfg.freq       = 400000;
            cfg.i2c_addr   = 0x5D; // GT911 default I2C address (or 0x14)
            _touch_instance.config(cfg);
            _panel_instance.setTouch(&_touch_instance);
        }

        setPanel(&_panel_instance);
    }

    bool init(void) {
        bool res = init_impl(true, true);
        if (res) {
            ws43b_apply_gpio_drive_cap();
            ws43b_init_dual_sync();
        }
        return res;
    }

    bool begin(void) {
        return init();
    }
};
#endif // ARDUINO

#endif // BOARD_WAVESHARE_43B_H
