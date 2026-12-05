#ifndef SD_LOGGER_H
#define SD_LOGGER_H

#ifdef ARDUINO
#include <Arduino.h>
#include <SPI.h>
#include <SD.h>
#include "board_waveshare_43b.h"
#include "rx8_can_decoder.h"

class Rx8SdLogger {
public:
    bool is_mounted    = false;
    bool is_recording  = false;
    bool is_playing    = false;
    uint32_t logged_rows = 0;
    char telemetry_filename[32] = "";
    char raw_can_filename[32]   = "";

    bool begin() {
        ws43b_set_sd_cs_low(true);
        delay(10);

        SPI.begin(WS43B_SD_SCK_PIN, WS43B_SD_MISO_PIN, WS43B_SD_MOSI_PIN, -1);

        if (!SD.begin(255, SPI, 20000000)) {
            is_mounted = false;
            return false;
        }
        if (SD.cardType() == CARD_NONE) {
            is_mounted = false;
            return false;
        }

        is_mounted = true;
        return true;
    }

    bool startNewSession() {
        if (is_playing) stopPlayback();
        if (!is_mounted && !begin()) {
            return false;
        }

        for (int idx = 1; idx < 1000; idx++) {
            snprintf(telemetry_filename, sizeof(telemetry_filename), "/rx8_telemetry_%03d.csv", idx);
            snprintf(raw_can_filename, sizeof(raw_can_filename), "/rx8_can_raw_%03d.csv", idx);
            if (!SD.exists(telemetry_filename)) {
                break;
            }
        }

        _tel_file = SD.open(telemetry_filename, FILE_WRITE);
        _raw_file = SD.open(raw_can_filename, FILE_WRITE);

        if (!_tel_file || !_raw_file) {
            if (_tel_file) _tel_file.close();
            if (_raw_file) _raw_file.close();
            is_recording = false;
            return false;
        }

        // Write full 21-column Circuit Telemetry CSV Header
        _tel_file.println(
            "timestamp_ms,gear,rpm,speed_kmh,boost_bar,map_kpa,throttle_pct,brake_pct,clutch,"
            "steering_deg,lat_g,lon_g,yaw_dps,fl_kmh,fr_kmh,rl_kmh,rr_kmh,"
            "coolant_c,oil_c,iat_c,ign_deg,battery_v"
        );
        _tel_file.flush();

        _raw_file.println("timestamp_ms,can_id_hex,dlc,b0,b1,b2,b3,b4,b5,b6,b7");
        _raw_file.flush();

        logged_rows = 0;
        _last_flush_ms = millis();
        is_recording = true;
        return true;
    }

    void stopSession() {
        if (_tel_file) {
            _tel_file.flush();
            _tel_file.close();
        }
        if (_raw_file) {
            _raw_file.flush();
            _raw_file.close();
        }
        is_recording = false;
    }

    // Record 20Hz complete circuit telemetry row
    void logTelemetrySnapshot(const rx8_meter_state_t &st, uint32_t now_ms) {
        if (!is_recording || !_tel_file) return;

        _tel_file.printf(
            "%lu,%c,%.0f,%.1f,%.2f,%.1f,%.1f,%.1f,%d,%.1f,%.2f,%.2f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.2f\n",
            (unsigned long)now_ms,
            st.gear_char ? st.gear_char : 'N',
            st.rpm,
            st.speed_kmh,
            st.boost_bar,
            st.map_kpa,
            st.throttle_pct,
            st.brake_pct,
            st.clutch_pressed ? 1 : 0,
            st.steering_deg,
            st.lat_g,
            st.lon_g,
            st.yaw_rate_dps,
            st.wheel_fl_kmh,
            st.wheel_fr_kmh,
            st.wheel_rl_kmh,
            st.wheel_rr_kmh,
            st.coolant_c,
            st.oil_c,
            st.iat_c,
            st.ign_timing_deg,
            st.battery_v
        );
        logged_rows++;

        if (now_ms - _last_flush_ms >= 2000) {
            _last_flush_ms = now_ms;
            _tel_file.flush();
            if (_raw_file) _raw_file.flush();
        }
    }

    void logRawCanFrame(uint32_t can_id, uint8_t dlc, const uint8_t *data, uint32_t now_ms) {
        if (!is_recording || !_raw_file) return;

        _raw_file.printf("%lu,0x%03lX,%u", (unsigned long)now_ms, (unsigned long)can_id, dlc);
        for (uint8_t i = 0; i < 8; i++) {
            if (i < dlc) _raw_file.printf(",%02X", data[i]);
            else         _raw_file.print(",");
        }
        _raw_file.println();
    }

    // Start playing back the latest recorded telemetry CSV from microSD
    bool startPlayback(rx8_meter_state_t *st) {
        if (is_recording) stopSession();
        if (!is_mounted && !begin()) return false;

        if (telemetry_filename[0] == '\0' || !SD.exists(telemetry_filename)) {
            // Find highest numbered log file on SD card
            for (int idx = 999; idx >= 1; idx--) {
                char candidate[32];
                snprintf(candidate, sizeof(candidate), "/rx8_telemetry_%03d.csv", idx);
                if (SD.exists(candidate)) {
                    strncpy(telemetry_filename, candidate, sizeof(telemetry_filename));
                    break;
                }
            }
        }
        if (telemetry_filename[0] == '\0') return false;

        _play_file = SD.open(telemetry_filename, FILE_READ);
        if (!_play_file) return false;

        // Skip header line
        _play_file.readStringUntil('\n');
        is_playing = true;
        st->playback_mode = true;
        st->sim_mode = false;
        return true;
    }

    void stopPlayback() {
        if (_play_file) _play_file.close();
        is_playing = false;
    }

    // Read next 20Hz CSV line and populate rx8_meter_state_t for live visual playback
    bool stepPlayback(rx8_meter_state_t *st) {
        if (!is_playing || !_play_file) return false;
        if (!_play_file.available()) {
            // Loop back to beginning of file
            _play_file.seek(0);
            _play_file.readStringUntil('\n');
        }
        String line = _play_file.readStringUntil('\n');
        if (line.length() < 10) return false;

        unsigned long ts = 0;
        char gear_c = 'N';
        int clutch_i = 0;
        sscanf(
            line.c_str(),
            "%lu,%c,%f,%f,%f,%f,%f,%f,%d,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f",
            &ts, &gear_c, &st->rpm, &st->speed_kmh, &st->boost_bar, &st->map_kpa,
            &st->throttle_pct, &st->brake_pct, &clutch_i, &st->steering_deg,
            &st->lat_g, &st->lon_g, &st->yaw_rate_dps,
            &st->wheel_fl_kmh, &st->wheel_fr_kmh, &st->wheel_rl_kmh, &st->wheel_rr_kmh,
            &st->coolant_c, &st->oil_c, &st->iat_c, &st->ign_timing_deg, &st->battery_v
        );
        st->gear_char = gear_c;
        st->clutch_pressed = (clutch_i != 0);
        rx8_update_peaks(st);
        return true;
    }

private:
    File _tel_file;
    File _raw_file;
    File _play_file;
    uint32_t _last_flush_ms = 0;
};

#endif // ARDUINO
#endif // SD_LOGGER_H
