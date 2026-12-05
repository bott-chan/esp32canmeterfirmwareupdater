#ifndef R56_UVC_CAMERA_H
#define R56_UVC_CAMERA_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

// ============================================================================
// MINI R56 Cooper S USB UVC Reverse Camera Driver & Configuration
// Target Hardware: GS-U100-CA01 (1/2.9" Low-Lux CMOS, 120° FOV, IP67 Waterproof)
// Supported Protocols: USB 2.0 High-Speed UVC (OTG), Hardware MJPEG Decode
// ============================================================================

typedef enum {
    UVC_RES_720P = 0,    // 1280x720 @ 30fps (Recommended for ESP32-P4 1024x600 Display)
    UVC_RES_1080P,       // 1920x1080 @ 30fps (Full HD High Quality)
    UVC_RES_800X600,     // 800x600 @ 30fps (4:3 SVGA)
    UVC_RES_640X480,     // 640x480 @ 30fps (VGA, Recommended for ESP32-S3 800x480 Display)
    UVC_RES_640X360,     // 640x360 @ 30fps (16:9 Low Latency)
    UVC_RES_320X240,     // 320x240 @ 30fps (QVGA Ultra Low Bandwidth)
    UVC_RES_COUNT
} r56_uvc_res_mode_t;

typedef struct {
    r56_uvc_res_mode_t mode;
    uint16_t width;
    uint16_t height;
    uint8_t  fps;
    const char *label;
    const char *desc;
} r56_uvc_res_spec_t;

static const r56_uvc_res_spec_t k_uvc_resolutions[UVC_RES_COUNT] = {
    { UVC_RES_720P,    1280, 720,  30, "720P 30FPS",   "1280x720 (16:9 P4 Recommended)" },
    { UVC_RES_1080P,   1920, 1080, 30, "1080P 30FPS",  "1920x1080 (2MP Full HD)" },
    { UVC_RES_800X600,  800, 600,  30, "800x600 30FPS", "800x600 (4:3 High Res)" },
    { UVC_RES_640X480,  640, 480,  30, "VGA 30FPS",     "640x480 (S3 Recommended)" },
    { UVC_RES_640X360,  640, 360,  30, "360P 30FPS",   "640x360 (Ultra-Fast 0ms Lag)" },
    { UVC_RES_320X240,  320, 240,  30, "QVGA 30FPS",   "320x240 (Minimal Overhead)" }
};

#include <stdio.h>

typedef struct {
    r56_uvc_res_mode_t current_res;
    bool  mirror_flip;        // True: Mirror image (standard rear-view backup mirror)
    bool  show_guidelines;    // True: Overlay CAN 0x0C4 steering-bent active trajectory
    uint8_t brightness;       // 0..100 (Default 50)
    uint8_t contrast;         // 0..100 (Default 50)
    uint8_t saturation;       // 0..100 (Default 50)
    bool  connected;          // USB UVC Device Attached
    bool  streaming;          // Active MJPEG/YUY2 Video Stream
    float measured_fps;       // Actual received frame rate
    uint32_t decode_time_ms;  // Hardware/Software JPEG decode duration
    uint32_t frame_count;     // Total frames captured
    uint32_t dropped_frames;  // USB FIFO / decode drops
    uint16_t active_width;    // Actual negotiated stream width
    uint16_t active_height;   // Actual negotiated stream height
    uint8_t  active_format;   // 0=NONE, 1=MJPEG, 2=YUY2
    int32_t  last_err;        // Last ESP/UVC error code (0 = OK)
    char     status_msg[64];  // Live diagnostic status string
} r56_uvc_cam_state_t;

static inline void r56_uvc_cam_init_state(r56_uvc_cam_state_t *st, bool is_p4) {
    if (!st) return;
    st->current_res     = is_p4 ? UVC_RES_720P : UVC_RES_640X480;
    st->mirror_flip     = true;   // Reverse cameras must default to mirror reflection
    st->show_guidelines = true;   // Steering trajectory enabled
    st->brightness      = 50;
    st->contrast        = 50;
    st->saturation      = 50;
    st->connected       = false;
    st->streaming       = false;
    st->measured_fps    = 0.0f;
    st->decode_time_ms  = 0;
    st->frame_count     = 0;
    st->dropped_frames  = 0;
    st->active_width    = 0;
    st->active_height   = 0;
    st->active_format   = 0;
    st->last_err        = 0;
    snprintf(st->status_msg, sizeof(st->status_msg), "WAITING FOR USB UVC CAM...");
}

static inline void r56_uvc_cam_cycle_resolution(r56_uvc_cam_state_t *st) {
    if (!st) return;
    st->current_res = (r56_uvc_res_mode_t)(((int)st->current_res + 1) % UVC_RES_COUNT);
}

static inline const r56_uvc_res_spec_t* r56_uvc_cam_get_spec(const r56_uvc_cam_state_t *st) {
    if (!st || st->current_res >= UVC_RES_COUNT) return &k_uvc_resolutions[0];
    return &k_uvc_resolutions[st->current_res];
}

#ifdef __cplusplus
}
#endif

#endif // R56_UVC_CAMERA_H
