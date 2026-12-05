#ifndef R56_UVC_DRIVER_HPP
#define R56_UVC_DRIVER_HPP

#include <Arduino.h>
#include <string.h>
#include <math.h>
#include "r56_uvc_camera.h"

#if defined(CONFIG_IDF_TARGET_ESP32P4)
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_heap_caps.h"
#include "esp_err.h"
#if __has_include(<esp_cache.h>)
#include "esp_cache.h"
#endif
#include "usb/usb_host.h"
#include "usb/uvc_host.h"
#include "driver/jpeg_decode.h"
#include "driver/ppa.h"

// ============================================================================
// Real USB Host UVC + ESP32-P4 Hardware JPEG Decoder + PPA Scale/Mirror Driver
// ============================================================================

namespace r56_uvc {

static constexpr int UVC_MAX_RGB_W        = 1920;
static constexpr int UVC_MAX_RGB_H        = 1088; // 1080 rounded up to 16-px MCU boundary
static constexpr size_t UVC_JPEG_IN_MAX   = 512 * 1024;
static constexpr size_t UVC_MJPEG_FB_CAP  = 768 * 1024;

// Standard ITU-T.81 / MJPEG Define Huffman Table (420 bytes) for cameras that omit DHT
static const uint8_t k_mjpeg_dht[420] = {
    0xFF, 0xC4, 0x01, 0xA2,
    0x00, 0x00, 0x01, 0x05, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08, 0x09, 0x0A, 0x0B,
    0x10, 0x00, 0x02, 0x01, 0x03, 0x03, 0x02, 0x04, 0x03, 0x05, 0x05, 0x04, 0x04, 0x00, 0x00, 0x01, 0x7D,
    0x01, 0x02, 0x03, 0x00, 0x04, 0x11, 0x05, 0x12, 0x21, 0x31, 0x41, 0x06, 0x13, 0x51, 0x61, 0x07,
    0x22, 0x71, 0x14, 0x32, 0x81, 0x91, 0xA1, 0x08, 0x23, 0x42, 0xB1, 0xC1, 0x15, 0x52, 0xD1, 0xF0,
    0x24, 0x33, 0x62, 0x72, 0x82, 0x09, 0x0A, 0x16, 0x17, 0x18, 0x19, 0x1A, 0x25, 0x26, 0x27, 0x28,
    0x29, 0x2A, 0x34, 0x35, 0x36, 0x37, 0x38, 0x39, 0x3A, 0x43, 0x44, 0x45, 0x46, 0x47, 0x48, 0x49,
    0x4A, 0x53, 0x54, 0x55, 0x56, 0x57, 0x58, 0x59, 0x5A, 0x63, 0x64, 0x65, 0x66, 0x67, 0x68, 0x69,
    0x6A, 0x73, 0x74, 0x75, 0x76, 0x77, 0x78, 0x79, 0x7A, 0x83, 0x84, 0x85, 0x86, 0x87, 0x88, 0x89,
    0x8A, 0x92, 0x93, 0x94, 0x95, 0x96, 0x97, 0x98, 0x99, 0x9A, 0xA2, 0xA3, 0xA4, 0xA5, 0xA6, 0xA7,
    0xA8, 0xA9, 0xAA, 0xB2, 0xB3, 0xB4, 0xB5, 0xB6, 0xB7, 0xB8, 0xB9, 0xBA, 0xC2, 0xC3, 0xC4, 0xC5,
    0xC6, 0xC7, 0xC8, 0xC9, 0xCA, 0xD2, 0xD3, 0xD4, 0xD5, 0xD6, 0xD7, 0xD8, 0xD9, 0xDA, 0xE1, 0xE2,
    0xE3, 0xE4, 0xE5, 0xE6, 0xE7, 0xE8, 0xE9, 0xEA, 0xF1, 0xF2, 0xF3, 0xF4, 0xF5, 0xF6, 0xF7, 0xF8,
    0xF9, 0xFA,
    0x01, 0x00, 0x03, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08, 0x09, 0x0A, 0x0B,
    0x11, 0x00, 0x02, 0x01, 0x02, 0x04, 0x04, 0x03, 0x04, 0x07, 0x05, 0x04, 0x04, 0x00, 0x01, 0x02, 0x77,
    0x00, 0x01, 0x02, 0x03, 0x11, 0x04, 0x05, 0x21, 0x31, 0x06, 0x12, 0x41, 0x51, 0x07, 0x61, 0x71,
    0x13, 0x22, 0x32, 0x81, 0x08, 0x14, 0x42, 0x91, 0xA1, 0xB1, 0xC1, 0x09, 0x23, 0x33, 0x52, 0xF0,
    0x15, 0x62, 0x72, 0xD1, 0x0A, 0x16, 0x24, 0x34, 0xE1, 0x25, 0xF1, 0x17, 0x18, 0x19, 0x1A, 0x26,
    0x27, 0x28, 0x29, 0x2A, 0x35, 0x36, 0x37, 0x38, 0x39, 0x3A, 0x43, 0x44, 0x45, 0x46, 0x47, 0x48,
    0x49, 0x4A, 0x53, 0x54, 0x55, 0x56, 0x57, 0x58, 0x59, 0x5A, 0x63, 0x64, 0x65, 0x66, 0x67, 0x68,
    0x69, 0x6A, 0x73, 0x74, 0x75, 0x76, 0x77, 0x78, 0x79, 0x7A, 0x82, 0x83, 0x84, 0x85, 0x86, 0x87,
    0x88, 0x89, 0x8A, 0x92, 0x93, 0x94, 0x95, 0x96, 0x97, 0x98, 0x99, 0x9A, 0xA2, 0xA3, 0xA4, 0xA5,
    0xA6, 0xA7, 0xA8, 0xA9, 0xAA, 0xB2, 0xB3, 0xB4, 0xB5, 0xB6, 0xB7, 0xB8, 0xB9, 0xBA, 0xC2, 0xC3,
    0xC4, 0xC5, 0xC6, 0xC7, 0xC8, 0xC9, 0xCA, 0xD2, 0xD3, 0xD4, 0xD5, 0xD6, 0xD7, 0xD8, 0xD9, 0xDA,
    0xE2, 0xE3, 0xE4, 0xE5, 0xE6, 0xE7, 0xE8, 0xE9, 0xEA, 0xF2, 0xF3, 0xF4, 0xF5, 0xF6, 0xF7, 0xF8,
    0xF9, 0xFA
};

enum CtrlEventBits : uint32_t {
    EVT_CONNECTED    = (1u << 0),
    EVT_DISCONNECTED = (1u << 1),
    EVT_START_STOP   = (1u << 2),
    EVT_RECONFIG     = (1u << 3),
};

static r56_uvc_cam_state_t *s_cam_st       = nullptr;
static jpeg_decoder_handle_t s_jpeg_dec    = nullptr;
static uint8_t *s_jpeg_in_buf              = nullptr;
static size_t   s_jpeg_in_alloc            = 0;
static uint8_t *s_rgb_buf[2]               = { nullptr, nullptr };
static size_t   s_rgb_alloc[2]             = { 0, 0 };

static volatile int      s_latest_idx      = -1;
static volatile int      s_reading_idx     = -1;
static uint16_t          s_buf_w[2]        = { 0, 0 };
static uint16_t          s_buf_h[2]        = { 0, 0 };
static uint16_t          s_buf_stride_w[2] = { 0, 0 };
static uint16_t          s_buf_stride_h[2] = { 0, 0 };
static portMUX_TYPE      s_frame_mux       = portMUX_INITIALIZER_UNLOCKED;

static TaskHandle_t      s_ctrl_task       = nullptr;
static uvc_host_stream_hdl_t s_stream_hdl  = nullptr;
static uint8_t           s_conn_dev_addr   = 0;
static uint8_t           s_conn_stream_idx = 0;
static volatile bool     s_want_streaming  = false;
static volatile bool     s_is_streaming    = false;
static volatile bool     s_inited          = false;

static uint32_t          s_fps_win_ms      = 0;
static uint32_t          s_fps_cnt         = 0;
static volatile uint16_t s_last_enum_vid   = 0;
static volatile uint16_t s_last_enum_pid   = 0;

#if CONFIG_USB_HOST_ENABLE_ENUM_FILTER_CALLBACK
// Required since Arduino-ESP32 3.3.11+: NULL enum_filter_cb rejects all USB devices silently!
static bool on_usb_enum_filter(const usb_device_desc_t *dev_desc, uint8_t *bConfigurationValue) {
    if (dev_desc) {
        s_last_enum_vid = dev_desc->idVendor;
        s_last_enum_pid = dev_desc->idProduct;
    }
    if (bConfigurationValue) {
        *bConfigurationValue = 1;
    }
    return true;
}
#endif

static void set_status(const char *msg, esp_err_t err = ESP_OK) {
    if (!s_cam_st) return;
    s_cam_st->last_err = (int32_t)err;
    if (msg) {
        snprintf(s_cam_st->status_msg, sizeof(s_cam_st->status_msg), "%s", msg);
    }
}

static void notify_ctrl(uint32_t bits) {
    if (s_ctrl_task) {
        xTaskNotify(s_ctrl_task, bits, eSetBits);
    }
}

static size_t prepare_mjpeg_with_dht(const uint8_t *src, size_t len, uint8_t *dst, size_t dst_cap) {
    if (!src || !dst || len < 4 || len > dst_cap) return 0;
    if (src[0] != 0xFF || src[1] != 0xD8) return 0;

    bool has_dht = false;
    size_t sos_pos = 0;
    size_t i = 2;
    while (i + 3 < len) {
        if (src[i] != 0xFF) {
            i++;
            continue;
        }
        while (i < len && src[i] == 0xFF) i++;
        if (i >= len) break;
        uint8_t marker = src[i++];
        if (marker == 0x00 || (marker >= 0xD0 && marker <= 0xD9)) {
            continue;
        }
        if (marker == 0xC4) {
            has_dht = true;
            break;
        }
        if (marker == 0xDA) { // Start of Scan
            sos_pos = i - 2;
            break;
        }
        if (i + 1 >= len) break;
        uint16_t seg_len = ((uint16_t)src[i] << 8) | src[i + 1];
        if (seg_len < 2) break;
        i += seg_len;
    }

    if (has_dht || sos_pos == 0 || (len + sizeof(k_mjpeg_dht)) > dst_cap) {
        memcpy(dst, src, len);
        return len;
    }

    // Insert standard MJPEG DHT right before SOS (0xFF 0xDA)
    memcpy(dst, src, sos_pos);
    memcpy(dst + sos_pos, k_mjpeg_dht, sizeof(k_mjpeg_dht));
    memcpy(dst + sos_pos + sizeof(k_mjpeg_dht), src + sos_pos, len - sos_pos);
    return len + sizeof(k_mjpeg_dht);
}

static inline uint16_t yuv_to_rgb565(int y, int u, int v) {
    int c = y - 16;
    int d = u - 128;
    int e = v - 128;
    int r = (298 * c + 409 * e + 128) >> 8;
    int g = (298 * c - 100 * d - 208 * e + 128) >> 8;
    int b = (298 * c + 516 * d + 128) >> 8;
    if (r < 0) r = 0; else if (r > 255) r = 255;
    if (g < 0) g = 0; else if (g > 255) g = 255;
    if (b < 0) b = 0; else if (b > 255) b = 255;
    return (uint16_t)(((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3));
}

static void convert_yuy2_to_rgb565(const uint8_t *src, uint16_t *dst, int w, int h) {
    const int pairs = (w * h) / 2;
    for (int i = 0; i < pairs; i++) {
        int y0 = src[0];
        int u  = src[1];
        int y1 = src[2];
        int v  = src[3];
        src += 4;
        dst[0] = yuv_to_rgb565(y0, u, v);
        dst[1] = yuv_to_rgb565(y1, u, v);
        dst += 2;
    }
}

static bool on_uvc_frame(const uvc_host_frame_t *frame, void *user_ctx) {
    (void)user_ctx;
    if (!frame || !frame->data || frame->data_len == 0) {
        return true;
    }
    if (!s_want_streaming || !s_rgb_buf[0] || !s_rgb_buf[1]) {
        return true;
    }

    // Pick a write buffer that is NOT currently being read by PPA SRM
    int write_idx = -1;
    portENTER_CRITICAL(&s_frame_mux);
    int cand = (s_latest_idx == 0) ? 1 : 0;
    if (cand != s_reading_idx) {
        write_idx = cand;
    }
    portEXIT_CRITICAL(&s_frame_mux);

    if (write_idx < 0) {
        // Brief wait if PPA blit is mid-flight (~1ms)
        vTaskDelay(pdMS_TO_TICKS(2));
        portENTER_CRITICAL(&s_frame_mux);
        cand = (s_latest_idx == 0) ? 1 : 0;
        if (cand != s_reading_idx) {
            write_idx = cand;
        }
        portEXIT_CRITICAL(&s_frame_mux);
    }

    if (write_idx < 0) {
        if (s_cam_st) s_cam_st->dropped_frames++;
        return true;
    }

    uint32_t t0_us = (uint32_t)micros();
    bool decoded = false;
    uint16_t dec_w = 0, dec_h = 0, stride_w = 0, stride_h = 0;

    if (frame->vs_format.format == UVC_VS_FORMAT_MJPEG && s_jpeg_dec && s_jpeg_in_buf) {
        size_t in_len = prepare_mjpeg_with_dht(frame->data, frame->data_len, s_jpeg_in_buf, s_jpeg_in_alloc);
        if (in_len > 0) {
#if __has_include(<esp_cache.h>) && defined(ESP_CACHE_MSYNC_FLAG_DIR_C2M)
            size_t sync_sz = (in_len + 63u) & ~63u;
            if (sync_sz > s_jpeg_in_alloc) sync_sz = s_jpeg_in_alloc;
            esp_cache_msync(s_jpeg_in_buf, sync_sz, ESP_CACHE_MSYNC_FLAG_DIR_C2M | ESP_CACHE_MSYNC_FLAG_TYPE_DATA);
#endif
            jpeg_decode_picture_info_t pic = {};
            esp_err_t err = jpeg_decoder_get_info(s_jpeg_in_buf, (uint32_t)in_len, &pic);
            if (err == ESP_OK && pic.width > 0 && pic.height > 0 &&
                pic.width <= UVC_MAX_RGB_W && pic.height <= UVC_MAX_RGB_H) {
                uint32_t aw = (pic.width + 15u) & ~15u;
                uint32_t ah = (pic.height + 15u) & ~15u;
                if ((size_t)aw * (size_t)ah * 2u <= s_rgb_alloc[write_idx]) {
                    jpeg_decode_cfg_t cfg = {};
                    cfg.output_format = JPEG_DECODE_OUT_FORMAT_RGB565;
                    cfg.rgb_order     = JPEG_DEC_RGB_ELEMENT_ORDER_BGR;
                    cfg.conv_std      = JPEG_YUV_RGB_CONV_STD_BT601;

                    uint32_t out_size = 0;
                    err = jpeg_decoder_process(s_jpeg_dec, &cfg,
                                               s_jpeg_in_buf, (uint32_t)in_len,
                                               s_rgb_buf[write_idx], (uint32_t)s_rgb_alloc[write_idx],
                                               &out_size);
                    if (err == ESP_OK && out_size > 0) {
                        dec_w    = (uint16_t)pic.width;
                        dec_h    = (uint16_t)pic.height;
                        stride_w = (uint16_t)aw;
                        stride_h = (uint16_t)(out_size / (aw * 2u));
                        if (stride_h < dec_h) stride_h = (uint16_t)ah;
                        decoded = true;
                    } else if (s_cam_st) {
                        if (s_cam_st->dropped_frames < 5 || (s_cam_st->dropped_frames % 30) == 0) {
                            Serial.printf("[UVC] HW JPEG decode err=%s (%d) len=%u %lux%lu\n",
                                          esp_err_to_name(err), (int)err, (unsigned)in_len,
                                          (unsigned long)pic.width, (unsigned long)pic.height);
                        }
                        s_cam_st->dropped_frames++;
                        set_status("JPEG DECODE ERR", err);
                    }
                }
            } else if (s_cam_st) {
                s_cam_st->dropped_frames++;
            }
        } else if (s_cam_st) {
            s_cam_st->dropped_frames++;
        }
    } else if (frame->vs_format.format == UVC_VS_FORMAT_YUY2) {
        int w = (int)frame->vs_format.h_res;
        int h = (int)frame->vs_format.v_res;
        if (w > 0 && h > 0 && w <= UVC_MAX_RGB_W && h <= UVC_MAX_RGB_H &&
            frame->data_len >= (size_t)(w * h * 2) &&
            (size_t)(w * h * 2) <= s_rgb_alloc[write_idx]) {
            convert_yuy2_to_rgb565(frame->data, (uint16_t *)s_rgb_buf[write_idx], w, h);
#if __has_include(<esp_cache.h>) && defined(ESP_CACHE_MSYNC_FLAG_DIR_C2M)
            size_t sync_sz = ((size_t)w * (size_t)h * 2u + 63u) & ~63u;
            if (sync_sz > s_rgb_alloc[write_idx]) sync_sz = s_rgb_alloc[write_idx];
            esp_cache_msync(s_rgb_buf[write_idx], sync_sz, ESP_CACHE_MSYNC_FLAG_DIR_C2M | ESP_CACHE_MSYNC_FLAG_TYPE_DATA);
#endif
            dec_w = stride_w = (uint16_t)w;
            dec_h = stride_h = (uint16_t)h;
            decoded = true;
        }
    }

    if (decoded) {
        uint32_t dt_ms = (micros() - t0_us + 500u) / 1000u;
        portENTER_CRITICAL(&s_frame_mux);
        s_buf_w[write_idx]        = dec_w;
        s_buf_h[write_idx]        = dec_h;
        s_buf_stride_w[write_idx] = stride_w;
        s_buf_stride_h[write_idx] = stride_h;
        s_latest_idx              = write_idx;
        portEXIT_CRITICAL(&s_frame_mux);

        if (s_cam_st) {
            s_cam_st->decode_time_ms = dt_ms;
            s_cam_st->frame_count++;
            s_cam_st->active_width   = dec_w;
            s_cam_st->active_height  = dec_h;
            s_cam_st->active_format  = (frame->vs_format.format == UVC_VS_FORMAT_MJPEG) ? 1 : 2;
            s_cam_st->streaming      = true;
            s_fps_cnt++;
            uint32_t now_ms = millis();
            if (s_fps_win_ms == 0) s_fps_win_ms = now_ms;
            else if (now_ms - s_fps_win_ms >= 500) {
                s_cam_st->measured_fps = (float)s_fps_cnt * 1000.0f / (float)(now_ms - s_fps_win_ms);
                s_fps_cnt = 0;
                s_fps_win_ms = now_ms;
            }
            snprintf(s_cam_st->status_msg, sizeof(s_cam_st->status_msg),
                     "%s %ux%u %.1ffps",
                     (s_cam_st->active_format == 1) ? "MJPEG" : "YUY2",
                     (unsigned)dec_w, (unsigned)dec_h, s_cam_st->measured_fps);
            s_cam_st->last_err = 0;
        }
    }

    return true;
}

static void on_uvc_stream_event(const uvc_host_stream_event_data_t *event, void *user_ctx) {
    (void)user_ctx;
    if (!event) return;
    switch (event->type) {
        case UVC_HOST_TRANSFER_ERROR:
            Serial.printf("[UVC] Transfer error: %s\n", esp_err_to_name(event->transfer_error.error));
            if (s_cam_st) s_cam_st->dropped_frames++;
            break;
        case UVC_HOST_DEVICE_DISCONNECTED:
            Serial.println("[UVC] Device disconnected");
            notify_ctrl(EVT_DISCONNECTED);
            break;
        case UVC_HOST_FRAME_BUFFER_OVERFLOW:
            if (s_cam_st) s_cam_st->dropped_frames++;
            break;
        case UVC_HOST_FRAME_BUFFER_UNDERFLOW:
            if (s_cam_st) s_cam_st->dropped_frames++;
            break;
        default:
            break;
    }
}

static void on_uvc_driver_event(const uvc_host_driver_event_data_t *event, void *user_ctx) {
    (void)user_ctx;
    if (!event) return;
    if (event->type == UVC_HOST_DRIVER_EVENT_DEVICE_CONNECTED) {
        s_conn_dev_addr   = event->device_connected.dev_addr;
        s_conn_stream_idx = event->device_connected.uvc_stream_index;
        Serial.printf("[UVC] Camera connected! addr=%u stream_idx=%u formats=%u\n",
                      (unsigned)s_conn_dev_addr, (unsigned)s_conn_stream_idx,
                      (unsigned)event->device_connected.frame_info_num);
        notify_ctrl(EVT_CONNECTED);
    }
}

static bool pick_best_uvc_format(uint8_t dev_addr, uint8_t stream_idx,
                                 const r56_uvc_res_spec_t *want,
                                 uvc_host_stream_format_t *out_fmt) {
    uvc_host_frame_info_t list[32];
    size_t count = 32;
    esp_err_t err = uvc_host_get_frame_list(dev_addr, stream_idx, (uvc_host_frame_info_t (*)[])list, &count);
    if (err != ESP_OK || count == 0) {
        Serial.printf("[UVC] get_frame_list failed: %s (count=%u)\n", esp_err_to_name(err), (unsigned)count);
        out_fmt->h_res  = want->width;
        out_fmt->v_res  = want->height;
        out_fmt->fps    = 0; // Device default
        out_fmt->format = UVC_VS_FORMAT_MJPEG;
        return false;
    }

    Serial.printf("[UVC] Supported formats (%u):\n", (unsigned)count);
    int best_idx = -1;
    int best_score = -1000000;
    const uint32_t target_px = (uint32_t)want->width * (uint32_t)want->height;

    for (size_t i = 0; i < count; i++) {
        const char *fn = (list[i].format == UVC_VS_FORMAT_MJPEG) ? "MJPEG" :
                         (list[i].format == UVC_VS_FORMAT_YUY2)  ? "YUY2"  : "OTHER";
        float def_fps = (list[i].default_interval > 0) ? (10000000.0f / (float)list[i].default_interval) : 0.0f;
        Serial.printf("  [%u] %s %ux%u @ %.1ffps\n", (unsigned)i, fn, list[i].h_res, list[i].v_res, def_fps);

        if (list[i].format != UVC_VS_FORMAT_MJPEG && list[i].format != UVC_VS_FORMAT_YUY2) {
            continue;
        }
        if (list[i].h_res > UVC_MAX_RGB_W || list[i].v_res > UVC_MAX_RGB_H) {
            continue;
        }

        int score = (list[i].format == UVC_VS_FORMAT_MJPEG) ? 10000000 : 0;
        if (list[i].h_res == want->width && list[i].v_res == want->height) {
            score += 5000000;
        } else {
            uint32_t px = (uint32_t)list[i].h_res * (uint32_t)list[i].v_res;
            int diff = (int)((px > target_px) ? (px - target_px) : (target_px - px));
            score -= diff / 100;
            // Slightly prefer 1280x720 / 800x600 / 640x480 over tiny resolutions
            if (list[i].h_res >= 640) score += 200000;
        }
        if (score > best_score) {
            best_score = score;
            best_idx = (int)i;
        }
    }

    if (best_idx < 0) {
        out_fmt->h_res  = want->width;
        out_fmt->v_res  = want->height;
        out_fmt->fps    = 0;
        out_fmt->format = UVC_VS_FORMAT_MJPEG;
        return false;
    }

    out_fmt->h_res  = list[best_idx].h_res;
    out_fmt->v_res  = list[best_idx].v_res;
    out_fmt->fps    = 0; // 0 = let driver pick device's default interval for that resolution
    out_fmt->format = list[best_idx].format;
    return true;
}

static void sync_res_enum_to_actual(r56_uvc_cam_state_t *st, unsigned w, unsigned h) {
    if (!st) return;
    for (int i = 0; i < UVC_RES_COUNT; i++) {
        if (k_uvc_resolutions[i].width == w && k_uvc_resolutions[i].height == h) {
            st->current_res = (r56_uvc_res_mode_t)i;
            return;
        }
    }
}

static void close_uvc_stream() {
    if (s_stream_hdl) {
        if (s_is_streaming) {
            uvc_host_stream_stop(s_stream_hdl);
            s_is_streaming = false;
        }
        uvc_host_stream_close(s_stream_hdl);
        s_stream_hdl = nullptr;
    }
    portENTER_CRITICAL(&s_frame_mux);
    s_latest_idx = -1;
    portEXIT_CRITICAL(&s_frame_mux);
    s_last_enum_vid = 0;
    s_last_enum_pid = 0;
    if (s_cam_st) {
        s_cam_st->connected     = false;
        s_cam_st->streaming     = false;
        s_cam_st->measured_fps  = 0.0f;
        s_cam_st->active_width  = 0;
        s_cam_st->active_height = 0;
        s_cam_st->active_format = 0;
        set_status("WAITING FOR USB UVC CAM...");
    }
}

static void open_uvc_stream() {
    if (s_stream_hdl) {
        close_uvc_stream();
    }
    const r56_uvc_res_spec_t *want = r56_uvc_cam_get_spec(s_cam_st);
    uvc_host_stream_format_t fmt = {};
    pick_best_uvc_format(s_conn_dev_addr, s_conn_stream_idx, want, &fmt);

    uvc_host_stream_config_t cfg = {};
    cfg.event_cb               = on_uvc_stream_event;
    cfg.frame_cb               = on_uvc_frame;
    cfg.user_ctx               = nullptr;
    cfg.usb.dev_addr           = s_conn_dev_addr;
    cfg.usb.vid                = UVC_HOST_ANY_VID;
    cfg.usb.pid                = UVC_HOST_ANY_PID;
    cfg.usb.uvc_stream_index   = s_conn_stream_idx;
    cfg.vs_format              = fmt;
    cfg.advanced.number_of_frame_buffers = 3;
    cfg.advanced.frame_size              = (fmt.format == UVC_VS_FORMAT_MJPEG) ? UVC_MJPEG_FB_CAP : 0;
    cfg.advanced.frame_heap_caps         = MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT;
    cfg.advanced.number_of_urbs          = 3;
    cfg.advanced.urb_size                = 0;
    cfg.advanced.user_frame_buffers      = nullptr;

    esp_err_t err = uvc_host_stream_open(&cfg, pdMS_TO_TICKS(1500), &s_stream_hdl);
    if (err != ESP_OK && cfg.advanced.frame_size != 0) {
        // Retry using negotiated dwMaxVideoFrameSize if driver requires it
        cfg.advanced.frame_size = 0;
        err = uvc_host_stream_open(&cfg, pdMS_TO_TICKS(1500), &s_stream_hdl);
    }
    if (err != ESP_OK) {
        Serial.printf("[UVC] stream_open failed: %s (%d)\n", esp_err_to_name(err), (int)err);
        s_stream_hdl = nullptr;
        char msg[64];
        snprintf(msg, sizeof(msg), "UVC OPEN ERR: %s", esp_err_to_name(err));
        set_status(msg, err);
        return;
    }

    uvc_host_stream_format_t actual = {};
    if (uvc_host_stream_format_get(s_stream_hdl, &actual) == ESP_OK) {
        fmt = actual;
    }
    Serial.printf("[UVC] Stream opened: %s %ux%u @ %.1ffps\n",
                  (fmt.format == UVC_VS_FORMAT_MJPEG) ? "MJPEG" : "YUY2",
                  fmt.h_res, fmt.v_res, fmt.fps);

    if (s_cam_st) {
        s_cam_st->connected     = true;
        s_cam_st->streaming     = false;
        s_cam_st->active_width  = (uint16_t)fmt.h_res;
        s_cam_st->active_height = (uint16_t)fmt.v_res;
        s_cam_st->active_format = (fmt.format == UVC_VS_FORMAT_MJPEG) ? 1 : 2;
        sync_res_enum_to_actual(s_cam_st, fmt.h_res, fmt.v_res);
        char msg[64];
        snprintf(msg, sizeof(msg), "CAM READY (%ux%u)", fmt.h_res, fmt.v_res);
        set_status(msg, ESP_OK);
    }

    if (s_want_streaming) {
        err = uvc_host_stream_start(s_stream_hdl);
        if (err == ESP_OK) {
            s_is_streaming = true;
            if (s_cam_st) s_cam_st->streaming = true;
            set_status("STREAM STARTING...", ESP_OK);
        } else {
            Serial.printf("[UVC] stream_start failed: %s\n", esp_err_to_name(err));
            char msg[64];
            snprintf(msg, sizeof(msg), "START ERR: %s", esp_err_to_name(err));
            set_status(msg, err);
        }
    }
}

static void usb_host_lib_task(void *arg) {
    (void)arg;
    for (;;) {
        uint32_t event_flags = 0;
        esp_err_t err = usb_host_lib_handle_events(portMAX_DELAY, &event_flags);
        if (err == ESP_OK) {
            if (event_flags & USB_HOST_LIB_EVENT_FLAGS_NO_CLIENTS) {
                usb_host_device_free_all();
            }
        }
    }
}

static void uvc_ctrl_task(void *arg) {
    (void)arg;
    uint32_t bits = 0;
    uint16_t logged_vid = 0, logged_pid = 0;
    for (;;) {
        xTaskNotifyWait(0, 0xFFFFFFFFu, &bits, pdMS_TO_TICKS(150));

        if (s_last_enum_vid != logged_vid || s_last_enum_pid != logged_pid) {
            logged_vid = s_last_enum_vid;
            logged_pid = s_last_enum_pid;
            Serial.printf("[USBH] Enumerated USB device VID=0x%04X PID=0x%04X\n",
                          (unsigned)logged_vid, (unsigned)logged_pid);
            if (!s_stream_hdl && s_cam_st) {
                char msg[64];
                snprintf(msg, sizeof(msg), "USB %04X:%04X FOUND (OPENING UVC)",
                         (unsigned)logged_vid, (unsigned)logged_pid);
                set_status(msg, ESP_OK);
            }
        }

        if (bits & EVT_DISCONNECTED) {
            close_uvc_stream();
        }
        if (bits & EVT_CONNECTED) {
            open_uvc_stream();
        }
        if ((bits & EVT_RECONFIG) && s_stream_hdl) {
            const r56_uvc_res_spec_t *want = r56_uvc_cam_get_spec(s_cam_st);
            uvc_host_stream_format_t fmt = {};
            pick_best_uvc_format(s_conn_dev_addr, s_conn_stream_idx, want, &fmt);
            esp_err_t err = uvc_host_stream_format_select(s_stream_hdl, &fmt);
            if (err == ESP_OK) {
                if (s_cam_st) {
                    s_cam_st->active_width  = (uint16_t)fmt.h_res;
                    s_cam_st->active_height = (uint16_t)fmt.v_res;
                    s_cam_st->active_format = (fmt.format == UVC_VS_FORMAT_MJPEG) ? 1 : 2;
                    sync_res_enum_to_actual(s_cam_st, fmt.h_res, fmt.v_res);
                }
                Serial.printf("[UVC] Format switched to %ux%u\n", fmt.h_res, fmt.v_res);
            } else {
                Serial.printf("[UVC] format_select(%ux%u) failed: %s\n",
                              fmt.h_res, fmt.v_res, esp_err_to_name(err));
            }
        }
        if (s_stream_hdl) {
            if (s_want_streaming && !s_is_streaming) {
                esp_err_t err = uvc_host_stream_start(s_stream_hdl);
                if (err == ESP_OK) {
                    s_is_streaming = true;
                    s_fps_win_ms = millis();
                    s_fps_cnt = 0;
                    if (s_cam_st) s_cam_st->streaming = true;
                    set_status("STREAMING...", ESP_OK);
                } else {
                    char msg[64];
                    snprintf(msg, sizeof(msg), "START ERR: %s", esp_err_to_name(err));
                    set_status(msg, err);
                }
            } else if (!s_want_streaming && s_is_streaming) {
                uvc_host_stream_stop(s_stream_hdl);
                s_is_streaming = false;
                portENTER_CRITICAL(&s_frame_mux);
                s_latest_idx = -1;
                portEXIT_CRITICAL(&s_frame_mux);
                if (s_cam_st) {
                    s_cam_st->streaming = false;
                    s_cam_st->measured_fps = 0.0f;
                    set_status("CAM STANDBY", ESP_OK);
                }
            }
        }
        bits = 0;
    }
}

static bool init(r56_uvc_cam_state_t *cam_st) {
    if (s_inited) return true;
    s_cam_st = cam_st;

    // 1. Hardware JPEG decoder engine
    jpeg_decode_engine_cfg_t eng_cfg = {};
    eng_cfg.intr_priority = 0;
    eng_cfg.timeout_ms    = 45;
    esp_err_t err = jpeg_new_decoder_engine(&eng_cfg, &s_jpeg_dec);
    if (err != ESP_OK) {
        Serial.printf("[UVC] jpeg_new_decoder_engine failed: %s\n", esp_err_to_name(err));
        set_status("HW JPEG INIT ERR", err);
        return false;
    }

    s_jpeg_in_alloc = UVC_JPEG_IN_MAX;
    s_jpeg_in_buf   = (uint8_t *)heap_caps_aligned_alloc(64, s_jpeg_in_alloc, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);

    const size_t rgb_req = (((size_t)UVC_MAX_RGB_W * (size_t)UVC_MAX_RGB_H * 2u) + 63u) & ~63u;
    s_rgb_alloc[0] = rgb_req;
    s_rgb_alloc[1] = rgb_req;
    s_rgb_buf[0]   = (uint8_t *)heap_caps_aligned_alloc(64, rgb_req, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    s_rgb_buf[1]   = (uint8_t *)heap_caps_aligned_alloc(64, rgb_req, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);

    if (!s_jpeg_in_buf || !s_rgb_buf[0] || !s_rgb_buf[1]) {
        Serial.printf("[UVC] PSRAM alloc failed (free=%lu)\n",
                      (unsigned long)heap_caps_get_free_size(MALLOC_CAP_SPIRAM));
        set_status("PSRAM ALLOC ERR", ESP_ERR_NO_MEM);
        return false;
    }

    // 2. USB Host Library (Default peripheral 0 = ESP32-P4 USB 2.0 High-Speed OTG)
    usb_host_config_t host_cfg = {};
    host_cfg.skip_phy_setup      = false;
    host_cfg.root_port_unpowered = false;
    host_cfg.intr_flags          = ESP_INTR_FLAG_LEVEL1;
    host_cfg.peripheral_map      = 0;
#if CONFIG_USB_HOST_ENABLE_ENUM_FILTER_CALLBACK
    host_cfg.enum_filter_cb      = on_usb_enum_filter;
#endif

    err = usb_host_install(&host_cfg);
    if (err != ESP_OK) {
        Serial.printf("[UVC] usb_host_install failed: %s\n", esp_err_to_name(err));
        set_status("USB HOST INIT ERR", err);
        return false;
    }

    xTaskCreatePinnedToCore(usb_host_lib_task, "usb_host_lib", 4096, NULL, 6, NULL, 0);
    xTaskCreatePinnedToCore(uvc_ctrl_task, "uvc_ctrl", 6144, NULL, 5, &s_ctrl_task, 0);

    // 3. UVC Host Class Driver
    uvc_host_driver_config_t uvc_cfg = {};
    uvc_cfg.driver_task_stack_size = 6144;
    uvc_cfg.driver_task_priority   = 6;
    uvc_cfg.xCoreID                = 0;
    uvc_cfg.create_background_task = true;
    uvc_cfg.event_cb               = on_uvc_driver_event;
    uvc_cfg.user_ctx               = nullptr;

    err = uvc_host_install(&uvc_cfg);
    if (err != ESP_OK) {
        Serial.printf("[UVC] uvc_host_install failed: %s\n", esp_err_to_name(err));
        set_status("UVC DRIVER INIT ERR", err);
        return false;
    }

    s_inited = true;
    set_status("WAITING FOR USB UVC CAM...", ESP_OK);
    Serial.printf("[UVC] USB Host + UVC + HW JPEG ready (PSRAM free=%lu KB)\n",
                  (unsigned long)(heap_caps_get_free_size(MALLOC_CAP_SPIRAM) / 1024u));
    return true;
}

static void set_active(bool active) {
    if (s_want_streaming != active) {
        s_want_streaming = active;
        notify_ctrl(EVT_START_STOP);
    }
}

static void request_reconfig() {
    notify_ctrl(EVT_RECONFIG);
}

static bool render_to_framebuffer(const r56_uvc_cam_state_t *cam_st,
                                  void *dst_fb, int dst_w, int dst_h,
                                  ppa_client_handle_t ppa_srm,
                                  ppa_client_handle_t ppa_fill) {
    if (!dst_fb || !cam_st) return false;

    int idx = -1;
    uint16_t src_w = 0, src_h = 0, stride_w = 0, stride_h = 0;
    portENTER_CRITICAL(&s_frame_mux);
    idx = s_latest_idx;
    if (idx >= 0) {
        s_reading_idx = idx;
        src_w    = s_buf_w[idx];
        src_h    = s_buf_h[idx];
        stride_w = s_buf_stride_w[idx];
        stride_h = s_buf_stride_h[idx];
    }
    portEXIT_CRITICAL(&s_frame_mux);

    if (idx < 0 || !s_rgb_buf[idx] || src_w == 0 || src_h == 0) {
        return false;
    }

    bool ok = false;
    if (ppa_srm) {
        // PPA SRM scales in multiples of 1/16th. Compute step_x, step_y keeping output <= dst.
        int step_x = (int)floorf(((float)dst_w / (float)src_w) * 16.0f);
        int step_y = (int)floorf(((float)dst_h / (float)src_h) * 16.0f);
        int step = (step_x < step_y) ? step_x : step_y;
        if (step < 1) step = 1;

        // If 16:9 source (e.g. 1280x720) would fill >96% width with +1 step and <=2.5% horizontal crop,
        // allow +1 step for nearly edge-to-edge 1024x600 display.
        if (step == step_x && ((dst_w * 16) / (step + 1)) >= (int)(src_w * 97 / 100) &&
            ((src_h * (step + 1) + 15) / 16) <= dst_h) {
            step++;
        }

        float scale = (float)step / 16.0f;
        int blk_w = (int)src_w;
        int max_blk_w = ((dst_w * 16) / step) & ~1;
        if (blk_w > max_blk_w) blk_w = max_blk_w;
        int blk_h = (int)src_h;
        int max_blk_h = ((dst_h * 16) / step) & ~1;
        if (blk_h > max_blk_h) blk_h = max_blk_h;

        blk_w &= ~1;
        blk_h &= ~1;
        int in_off_x = (((int)src_w - blk_w) / 2) & ~1;
        int in_off_y = (((int)src_h - blk_h) / 2) & ~1;

        int out_w = (blk_w * step) / 16;
        int out_h = (blk_h * step) / 16;
        int out_off_x = ((dst_w - out_w) / 2) & ~1;
        int out_off_y = ((dst_h - out_h) / 2) & ~1;
        if (out_off_x < 0) out_off_x = 0;
        if (out_off_y < 0) out_off_y = 0;

        // Clear borders to black if camera aspect ratio doesn't cover 100% of 1024x600
        if (ppa_fill && (out_w < dst_w - 4 || out_h < dst_h - 4)) {
            ppa_fill_oper_config_t fcfg = {};
            fcfg.out.buffer         = dst_fb;
            fcfg.out.buffer_size    = (uint32_t)dst_w * (uint32_t)dst_h * 2u;
            fcfg.out.pic_w          = (uint32_t)dst_w;
            fcfg.out.pic_h          = (uint32_t)dst_h;
            fcfg.out.block_offset_x = 0;
            fcfg.out.block_offset_y = 0;
            fcfg.out.fill_cm        = PPA_FILL_COLOR_MODE_RGB565;
            fcfg.fill_block_w       = (uint32_t)dst_w;
            fcfg.fill_block_h       = (uint32_t)dst_h;
            fcfg.fill_argb_color.a  = 0xFF;
            fcfg.mode               = PPA_TRANS_MODE_BLOCKING;
            ppa_do_fill(ppa_fill, &fcfg);
        }

        ppa_srm_oper_config_t scfg = {};
        scfg.in.buffer         = s_rgb_buf[idx];
        scfg.in.pic_w          = stride_w;
        scfg.in.pic_h          = stride_h;
        scfg.in.block_w        = (uint32_t)blk_w;
        scfg.in.block_h        = (uint32_t)blk_h;
        scfg.in.block_offset_x = (uint32_t)in_off_x;
        scfg.in.block_offset_y = (uint32_t)in_off_y;
        scfg.in.srm_cm         = PPA_SRM_COLOR_MODE_RGB565;

        scfg.out.buffer         = dst_fb;
        scfg.out.buffer_size    = (uint32_t)dst_w * (uint32_t)dst_h * 2u;
        scfg.out.pic_w          = (uint32_t)dst_w;
        scfg.out.pic_h          = (uint32_t)dst_h;
        scfg.out.block_offset_x = (uint32_t)out_off_x;
        scfg.out.block_offset_y = (uint32_t)out_off_y;
        scfg.out.srm_cm         = PPA_SRM_COLOR_MODE_RGB565;

        scfg.rotation_angle    = PPA_SRM_ROTATION_ANGLE_0;
        scfg.scale_x           = scale;
        scfg.scale_y           = scale;
        scfg.mirror_x          = cam_st->mirror_flip;
        scfg.mirror_y          = false;
        scfg.alpha_update_mode = PPA_ALPHA_NO_CHANGE;
        scfg.mode              = PPA_TRANS_MODE_BLOCKING;

        esp_err_t err = ppa_do_scale_rotate_mirror(ppa_srm, &scfg);
        if (err == ESP_OK) {
            ok = true;
        } else {
            Serial.printf("[UVC] PPA SRM failed (%s): src=%ux%u stride=%ux%u blk=%dx%d scale=%.4f off=%d,%d\n",
                          esp_err_to_name(err), src_w, src_h, stride_w, stride_h, blk_w, blk_h, scale, out_off_x, out_off_y);
        }
    }

    portENTER_CRITICAL(&s_frame_mux);
    s_reading_idx = -1;
    portEXIT_CRITICAL(&s_frame_mux);
    return ok;
}

} // namespace r56_uvc

#else
namespace r56_uvc {
static inline bool init(r56_uvc_cam_state_t *) { return false; }
static inline void set_active(bool) {}
static inline void request_reconfig() {}
static inline bool render_to_framebuffer(const r56_uvc_cam_state_t *, void *, int, int, void *, void *) { return false; }
}
#endif // CONFIG_IDF_TARGET_ESP32P4

#endif // R56_UVC_DRIVER_HPP
