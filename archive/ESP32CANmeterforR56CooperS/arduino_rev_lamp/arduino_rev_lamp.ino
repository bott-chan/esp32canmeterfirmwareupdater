// ============================================================================
// MINI R56 Cooper S (6MT) — Arduino UNO Programmable Shift Indicator (Rev Lamp)
// ============================================================================
// Supports 4 to 10 discrete LEDs (Default: 8 LEDs on D2..D9)
// Communicates at 115200 bps over USB Serial (with PC Simulator via Web Serial)
// or Hardware UART (D0/D1) with Waveshare ESP32-S3 CAN Meter.
//
// Features:
//  1. Per-Gear Programmable Shift Points (N/R, 1st, 2nd, 3rd, 4th, 5th, 6th)
//     - Start RPM (first LED lights up)
//     - Shift RPM (all LEDs flash rapidly at programmable Hz)
//  2. 3 Selectable Lighting Patterns:
//     - Pattern 0: Progressive Bar (Left -> Right: D2 -> D9)
//     - Pattern 1: F1 / GT Center Convergence (Outside -> Inside: D2+D9 -> D5+D6)
//     - Pattern 2: 3-Stage Color Zone (Stage 1 Green -> Stage 2 Yellow -> Stage 3 Red)
//  3. Coolant Cold-Engine Rev Warning (optional automatic lower shift point when cold)
//  4. Persistent EEPROM Storage (retains settings after power off)
//  5. Built-in Opening Ceremony & Standalone Demo Sweep Mode ("$TEST:1")
// ============================================================================

#include <Arduino.h>
#include <EEPROM.h>

// Maximum supported LEDs on Arduino UNO digital pins D2..D11
#define MAX_LEDS          10
#define DEFAULT_NUM_LEDS  8
#define NUM_GEARS         7   // 0=N/R, 1=1st, 2=2nd, 3=3rd, 4=4th, 5=5th, 6=6th

// Pin mapping: LED 1 -> D2, LED 2 -> D3, ..., LED 8 -> D9, LED 9 -> D10, LED 10 -> D11
const uint8_t LED_PINS[MAX_LEDS] = { 2, 3, 4, 5, 6, 7, 8, 9, 10, 11 };

// Lighting pattern constants
enum ShiftPattern : uint8_t {
    PATTERN_PROGRESSIVE_BAR    = 0, // Left to Right (D2 -> D9)
    PATTERN_F1_CENTER_CONVERGE = 1, // Outside to Center (D2+D9 -> D5+D6)
    PATTERN_THREE_STAGE_ZONE   = 2  // 3 Block Stages (Green block -> Yellow block -> Red block)
};

// EEPROM Configuration Structure
#define EEPROM_MAGIC_HEADER  0x5256 // 'RV'
#define EEPROM_STRUCT_VER    0x01

struct RevLampConfig {
    uint16_t magic;
    uint8_t  version;
    uint8_t  num_leds;               // 4..10 (default 8)
    uint8_t  pattern;                // 0=Bar, 1=F1 Center, 2=3-Stage Zone
    uint8_t  flash_hz;               // Shift flash frequency in Hz (default 8Hz)
    uint16_t start_rpm[NUM_GEARS];   // RPM where 1st LED turns ON per gear (0=N, 1..6=Gear)
    uint16_t shift_rpm[NUM_GEARS];   // RPM where all LEDs flash per gear   (0=N, 1..6=Gear)
    uint16_t cold_water_limit_c;     // Coolant temp threshold for cold warning (e.g. 60C, 0=off)
    uint16_t cold_shift_rpm;         // Reduced shift RPM when coolant < cold_water_limit_c
};

RevLampConfig g_cfg;

// Live Telemetry State
static uint16_t g_current_rpm       = 0;
static uint8_t  g_current_gear      = 0;   // 0=N/R, 1..6=1st..6th
static int16_t  g_current_coolant_c = 90;
static uint32_t g_last_rx_ms        = 0;
static bool     g_self_test_mode    = false;

// Serial input line buffer
static char     g_rx_buf[160];
static uint8_t  g_rx_len = 0;

// ============================================================================
// Factory Default Settings for MINI R56 Cooper S (6MT)
// ============================================================================
void loadDefaultConfig() {
    g_cfg.magic              = EEPROM_MAGIC_HEADER;
    g_cfg.version            = EEPROM_STRUCT_VER;
    g_cfg.num_leds           = DEFAULT_NUM_LEDS;
    g_cfg.pattern            = PATTERN_PROGRESSIVE_BAR;
    g_cfg.flash_hz           = 8;

    // Gear 0 (Neutral / Reverse revving)
    g_cfg.start_rpm[0]       = 3000;
    g_cfg.shift_rpm[0]       = 5200;

    // 1st Gear (fast revving, earlier shift light)
    g_cfg.start_rpm[1]       = 4000;
    g_cfg.shift_rpm[1]       = 5800;

    // 2nd Gear
    g_cfg.start_rpm[2]       = 4300;
    g_cfg.shift_rpm[2]       = 6000;

    // 3rd Gear
    g_cfg.start_rpm[3]       = 4500;
    g_cfg.shift_rpm[3]       = 6200;

    // 4th Gear
    g_cfg.start_rpm[4]       = 4700;
    g_cfg.shift_rpm[4]       = 6300;

    // 5th Gear
    g_cfg.start_rpm[5]       = 4800;
    g_cfg.shift_rpm[5]       = 6300;

    // 6th Gear
    g_cfg.start_rpm[6]       = 4800;
    g_cfg.shift_rpm[6]       = 6300;

    // Cold engine protection (below 65C water temp -> flash at 4500 rpm)
    g_cfg.cold_water_limit_c = 65;
    g_cfg.cold_shift_rpm     = 4500;
}

void saveConfigToEEPROM() {
    g_cfg.magic   = EEPROM_MAGIC_HEADER;
    g_cfg.version = EEPROM_STRUCT_VER;
    EEPROM.put(0, g_cfg);
}

void loadConfigFromEEPROM() {
    EEPROM.get(0, g_cfg);
    if (g_cfg.magic != EEPROM_MAGIC_HEADER || g_cfg.version != EEPROM_STRUCT_VER) {
        loadDefaultConfig();
        saveConfigToEEPROM();
    }
    if (g_cfg.num_leds < 4 || g_cfg.num_leds > MAX_LEDS) {
        g_cfg.num_leds = DEFAULT_NUM_LEDS;
    }
    if (g_cfg.pattern > 2) {
        g_cfg.pattern = PATTERN_PROGRESSIVE_BAR;
    }
    if (g_cfg.flash_hz < 2 || g_cfg.flash_hz > 25) {
        g_cfg.flash_hz = 8;
    }
}

// ============================================================================
// Hardware LED Output Helpers
// ============================================================================
void clearAllLeds() {
    for (uint8_t i = 0; i < MAX_LEDS; i++) {
        digitalWrite(LED_PINS[i], LOW);
    }
    digitalWrite(LED_BUILTIN, LOW);
}

void setLedMask(uint16_t mask) {
    uint8_t n = g_cfg.num_leds;
    for (uint8_t i = 0; i < MAX_LEDS; i++) {
        if (i < n && (mask & (1 << i))) {
            digitalWrite(LED_PINS[i], HIGH);
        } else {
            digitalWrite(LED_PINS[i], LOW);
        }
    }
    // Mirror shift light activity on Arduino UNO onboard L LED (D13)
    digitalWrite(LED_BUILTIN, (mask != 0) ? HIGH : LOW);
}

// ============================================================================
// Opening Ceremony (Knight Rider / Motorsport Sweep on Startup)
// ============================================================================
void playOpeningCeremony() {
    uint8_t n = g_cfg.num_leds;

    // 1. Progressive sweep Left -> Right
    for (uint8_t i = 0; i < n; i++) {
        setLedMask((1 << (i + 1)) - 1);
        delay(45);
    }
    // 2. Flash All 3 times
    for (uint8_t f = 0; f < 3; f++) {
        setLedMask((1 << n) - 1);
        delay(70);
        clearAllLeds();
        delay(70);
    }
    // 3. Sweep Right -> Left off
    for (int8_t i = n - 1; i >= 0; i--) {
        setLedMask((1 << i) - 1);
        delay(40);
    }
    clearAllLeds();
}

// Short confirmation flash when EEPROM settings are updated
void playConfigSavedAck() {
    uint8_t n = g_cfg.num_leds;
    for (uint8_t i = 0; i < 2; i++) {
        setLedMask((1 << n) - 1);
        delay(60);
        clearAllLeds();
        delay(60);
    }
}

// ============================================================================
// Core Shift Lamp Pattern Calculation
// ============================================================================
void updateRevLampLeds(uint32_t now_ms) {
    uint8_t n = g_cfg.num_leds;
    uint8_t gear = (g_current_gear < NUM_GEARS) ? g_current_gear : 0;

    uint16_t start_rpm = g_cfg.start_rpm[gear];
    uint16_t shift_rpm = g_cfg.shift_rpm[gear];

    // Apply cold-engine protection if enabled and coolant is cold
    if (g_cfg.cold_water_limit_c > 0 && g_current_coolant_c < (int16_t)g_cfg.cold_water_limit_c) {
        if (g_cfg.cold_shift_rpm < shift_rpm) {
            shift_rpm = g_cfg.cold_shift_rpm;
            start_rpm = (shift_rpm > 1200) ? (shift_rpm - 1200) : (shift_rpm / 2);
        }
    }

    if (shift_rpm <= start_rpm + 100) {
        shift_rpm = start_rpm + 100;
    }

    // Below start_rpm: all LEDs OFF
    if (g_current_rpm < start_rpm) {
        clearAllLeds();
        return;
    }

    // At or above shift_rpm: High-speed shift flash!
    if (g_current_rpm >= shift_rpm) {
        uint32_t half_period_ms = 500 / g_cfg.flash_hz;
        if (half_period_ms < 20) half_period_ms = 20;
        bool flash_on = ((now_ms / half_period_ms) % 2) == 0;
        setLedMask(flash_on ? ((1 << n) - 1) : 0);
        return;
    }

    // Between start_rpm and shift_rpm: Calculate active stage according to pattern
    uint32_t span = shift_rpm - start_rpm;
    uint32_t pos  = g_current_rpm - start_rpm;
    uint16_t mask = 0;

    if (g_cfg.pattern == PATTERN_PROGRESSIVE_BAR) {
        // Pattern 0: Left -> Right (1 to N LEDs progressively)
        uint8_t lit_count = (uint8_t)((pos * n) / span) + 1;
        if (lit_count > n) lit_count = n;
        mask = (1 << lit_count) - 1;

    } else if (g_cfg.pattern == PATTERN_F1_CENTER_CONVERGE) {
        // Pattern 1: Outside -> Center (Symmetric pairs)
        uint8_t pairs = (n + 1) / 2;
        uint8_t active_pairs = (uint8_t)((pos * pairs) / span) + 1;
        if (active_pairs > pairs) active_pairs = pairs;
        for (uint8_t p = 0; p < active_pairs; p++) {
            mask |= (1 << p);
            mask |= (1 << (n - 1 - p));
        }

    } else {
        // Pattern 2: 3-Stage Color Zone (Green block -> Yellow block -> Red block)
        // Stage 1 (0..49%): First 50% of LEDs (e.g. LED 1..4 Green)
        // Stage 2 (50..79%): First 75% of LEDs (e.g. LED 1..6 Green+Yellow)
        // Stage 3 (80..99%): All LEDs solid ON (LED 1..8 Green+Yellow+Red) before flash
        uint8_t pct = (uint8_t)((pos * 100UL) / span);
        uint8_t green_cnt  = n / 2;                 // 4 LEDs when n=8
        uint8_t yellow_cnt = (n * 3) / 4;           // 6 LEDs when n=8
        if (green_cnt < 1) green_cnt = 1;
        if (yellow_cnt <= green_cnt) yellow_cnt = green_cnt + 1;

        uint8_t lit_count = green_cnt;
        if (pct >= 80) {
            lit_count = n;
        } else if (pct >= 45) {
            lit_count = yellow_cnt;
        }
        mask = (1 << lit_count) - 1;
    }

    setLedMask(mask);
}

// ============================================================================
// Serial Protocol Reporting & Command Parser
// ============================================================================
void sendCurrentConfigOverSerial() {
    // Format: @CFG:<num_leds>,<pattern>,<flash_hz>,<cold_c>,<cold_rpm>,<s0>,<f0>,...,<s6>,<f6>
    Serial.print(F("@CFG:"));
    Serial.print(g_cfg.num_leds);
    Serial.print(',');
    Serial.print(g_cfg.pattern);
    Serial.print(',');
    Serial.print(g_cfg.flash_hz);
    Serial.print(',');
    Serial.print(g_cfg.cold_water_limit_c);
    Serial.print(',');
    Serial.print(g_cfg.cold_shift_rpm);
    for (uint8_t g = 0; g < NUM_GEARS; g++) {
        Serial.print(',');
        Serial.print(g_cfg.start_rpm[g]);
        Serial.print(',');
        Serial.print(g_cfg.shift_rpm[g]);
    }
    Serial.println();
}

uint8_t parseGearChar(const char *p) {
    if (*p >= '1' && *p <= '6') return (uint8_t)(*p - '0');
    return 0; // 'N', 'R', '0', etc. -> Gear 0 table
}

void processSerialLine(char *line, uint32_t now_ms) {
    // Trim leading spaces
    while (*line == ' ' || *line == '\t') line++;
    if (*line == '\0') return;

    // 1. Live Telemetry Frame:
    //    Format A: "!R:5400,G:3,W:95"
    //    Format B: "!5400,3,95" (compact high-speed streaming from simulator/ESP32)
    if (line[0] == '!') {
        g_self_test_mode = false;
        g_last_rx_ms = now_ms;

        if (line[1] == 'R' && line[2] == ':') {
            char *r_ptr = strstr(line, "R:");
            char *g_ptr = strstr(line, "G:");
            char *w_ptr = strstr(line, "W:");
            if (r_ptr) g_current_rpm = (uint16_t)atoi(r_ptr + 2);
            if (g_ptr) g_current_gear = parseGearChar(g_ptr + 2);
            if (w_ptr) g_current_coolant_c = (int16_t)atoi(w_ptr + 2);
        } else {
            // Compact CSV: !<rpm>,<gear>,<coolant>
            char *tok = strtok(line + 1, ",");
            if (tok) {
                g_current_rpm = (uint16_t)atoi(tok);
                tok = strtok(NULL, ",");
                if (tok) {
                    g_current_gear = parseGearChar(tok);
                    tok = strtok(NULL, ",");
                    if (tok) {
                        g_current_coolant_c = (int16_t)atoi(tok);
                    }
                }
            }
        }
        return;
    }

    // 2. Query Configuration: "$GET"
    if (strncmp(line, "$GET", 4) == 0) {
        sendCurrentConfigOverSerial();
        return;
    }

    // 3. Reset to Factory Defaults: "$RST"
    if (strncmp(line, "$RST", 4) == 0) {
        loadDefaultConfig();
        saveConfigToEEPROM();
        playConfigSavedAck();
        sendCurrentConfigOverSerial();
        return;
    }

    // 4. Trigger Opening Ceremony: "$SWEEP"
    if (strncmp(line, "$SWEEP", 6) == 0) {
        playOpeningCeremony();
        return;
    }

    // 5. Standalone Demo Sweep Mode: "$TEST:1" / "$TEST:0" or "TEST"
    if (strncmp(line, "$TEST", 5) == 0 || strncmp(line, "TEST", 4) == 0) {
        char *colon = strchr(line, ':');
        if (colon) {
            g_self_test_mode = (atoi(colon + 1) != 0);
        } else {
            g_self_test_mode = !g_self_test_mode;
        }
        if (!g_self_test_mode) {
            g_current_rpm = 0;
            clearAllLeds();
        }
        Serial.print(F("@TEST:"));
        Serial.println(g_self_test_mode ? 1 : 0);
        return;
    }

    // 6. Save Programmable Configuration to EEPROM:
    //    "$CFG:<num_leds>,<pattern>,<flash_hz>,<cold_c>,<cold_rpm>,<s0>,<f0>,...,<s6>,<f6>"
    if (strncmp(line, "$CFG:", 5) == 0) {
        int vals[20];
        uint8_t count = 0;
        char *tok = strtok(line + 5, ",");
        while (tok != NULL && count < 20) {
            vals[count++] = atoi(tok);
            tok = strtok(NULL, ",");
        }
        if (count >= 19) {
            g_cfg.num_leds           = (uint8_t)constrain(vals[0], 4, MAX_LEDS);
            g_cfg.pattern            = (uint8_t)constrain(vals[1], 0, 2);
            g_cfg.flash_hz           = (uint8_t)constrain(vals[2], 2, 25);
            g_cfg.cold_water_limit_c = (uint16_t)constrain(vals[3], 0, 110);
            g_cfg.cold_shift_rpm     = (uint16_t)constrain(vals[4], 2500, 7000);
            for (uint8_t g = 0; g < NUM_GEARS; g++) {
                uint16_t s = (uint16_t)constrain(vals[5 + g * 2],     1500, 6800);
                uint16_t f = (uint16_t)constrain(vals[5 + g * 2 + 1], s + 200, 7000);
                g_cfg.start_rpm[g] = s;
                g_cfg.shift_rpm[g] = f;
            }
            saveConfigToEEPROM();
            playConfigSavedAck();
            Serial.println(F("@OK:SAVED"));
            sendCurrentConfigOverSerial();
        } else {
            Serial.println(F("@ERR:BAD_CFG_LEN"));
        }
        return;
    }
}

// ============================================================================
// Built-in Standalone Demo Sweep (when "$TEST:1" or "TEST" is sent)
// ============================================================================
void stepSelfTestSweep(uint32_t now_ms) {
    // Simulate a 2nd -> 3rd -> 4th gear acceleration pull from 3200 to 6500 RPM
    uint32_t cycle_ms = now_ms % 6000;
    g_current_gear = 2 + ((now_ms / 6000) % 3); // Cycles 2nd, 3rd, 4th gear
    g_current_coolant_c = 95;

    if (cycle_ms < 4500) {
        // Accelerate 3200 -> 6500 RPM
        g_current_rpm = 3200 + (uint16_t)((cycle_ms * 3300UL) / 4500UL);
    } else {
        // Hold in shift flash zone briefly then drop for gear shift
        if (cycle_ms < 5400) {
            g_current_rpm = 6450;
        } else {
            g_current_rpm = 4200;
        }
    }
}

// ============================================================================
// Arduino Setup & Main Loop
// ============================================================================
void setup() {
    Serial.begin(115200);

    pinMode(LED_BUILTIN, OUTPUT);
    for (uint8_t i = 0; i < MAX_LEDS; i++) {
        pinMode(LED_PINS[i], OUTPUT);
        digitalWrite(LED_PINS[i], LOW);
    }

    loadConfigFromEEPROM();
    playOpeningCeremony();

    Serial.println(F("@READY:R56_UNO_REV_LAMP_V1"));
    sendCurrentConfigOverSerial();
}

void loop() {
    uint32_t now_ms = millis();

    // Read incoming serial commands non-blockingly
    while (Serial.available() > 0) {
        char c = (char)Serial.read();
        if (c == '\n' || c == '\r') {
            if (g_rx_len > 0) {
                g_rx_buf[g_rx_len] = '\0';
                processSerialLine(g_rx_buf, now_ms);
                g_rx_len = 0;
            }
        } else if (g_rx_len < sizeof(g_rx_buf) - 1) {
            g_rx_buf[g_rx_len++] = c;
        }
    }

    // Run standalone demo if active
    if (g_self_test_mode) {
        stepSelfTestSweep(now_ms);
    } else if (now_ms - g_last_rx_ms > 2500 && g_current_rpm > 0) {
        // Safety timeout: turn off LEDs if serial stream stops for >2.5 seconds
        g_current_rpm = 0;
    }

    // Update shift indicator LEDs
    updateRevLampLeds(now_ms);
}
