#ifndef R56_ESPNOW_PROTOCOL_H
#define R56_ESPNOW_PROTOCOL_H

#include <stdint.h>

// ============================================================================
// ESP-NOW Wireless CAN Bridge Protocol (M5Stack ATOMS3 Lite -> Waveshare 4.3B)
// ============================================================================
// Uses Latest-Value Mailbox + 50Hz Batch Packing to prevent ESP-NOW TX queue
// overflow and keep end-to-end wireless latency under 20ms.
// Max payload size: 4 + (12 * 12) = 148 bytes (well within ESP-NOW 250B limit).
// ============================================================================
#define R56_ESPNOW_WIFI_CHANNEL    1
#define R56_ESPNOW_MAGIC           0x5235  // 'R5'
#define R56_ESPNOW_VERSION_V1      0x01    // v1: Legacy single-frame packet
#define R56_ESPNOW_VERSION         0x02    // v2: Multi-frame batch support
#define R56_ESPNOW_MAX_BATCH_ITEMS 12

// Legacy v1 single CAN frame packet (16 bytes) for backward compatibility
typedef struct __attribute__((packed)) {
    uint16_t magic;      // R56_ESPNOW_MAGIC (0x5235)
    uint8_t  version;    // 0x01
    uint8_t  dlc;        // Data Length Code (1..8)
    uint32_t can_id;     // 11-bit/29-bit CAN Identifier
    uint8_t  data[8];    // CAN Payload Bytes
} r56_espnow_v1_pkt_t;

// Single packed CAN frame entry (12 bytes)
typedef struct __attribute__((packed)) {
    uint16_t can_id;     // 11-bit standard CAN Identifier (0x000..0x7FF)
    uint8_t  dlc;        // Data Length Code (1..8)
    uint8_t  reserved;   // Alignment / flags (0x80 = keepalive heartbeat)
    uint8_t  data[8];    // CAN Payload Bytes
} r56_espnow_can_item_t;

// Batch packet transmitted at 50Hz (every 20ms) over ESP-NOW
typedef struct __attribute__((packed)) {
    uint16_t              magic;      // Must be R56_ESPNOW_MAGIC (0x5235)
    uint8_t               version;    // Must be R56_ESPNOW_VERSION (0x02)
    uint8_t               count;      // Number of valid items in frames[] (1..12)
    r56_espnow_can_item_t frames[R56_ESPNOW_MAX_BATCH_ITEMS];
} r56_espnow_batch_pkt_t;

#endif // R56_ESPNOW_PROTOCOL_H
