#ifndef SD_LOGGER_H
#define SD_LOGGER_H

#ifdef ARDUINO
#include <Arduino.h>
#include <SPI.h>
#include <SD.h>
#include "board_guition_p4_70.h"
#include "r56_can_decoder.h"

class R56SdLogger {
public:
    bool is_mounted    = false;
    bool is_recording  = false;
    bool is_playing    = false;
    uint32_t logged_rows = 0;
    char telemetry_filename[32] = "";
    char raw_can_filename[32]   = "";

    bool begin() {
        if (is_mounted) return true;

        p4_init_sd_ldo();

        pinMode(P4_SD_CS_PIN, OUTPUT);
        digitalWrite(P4_SD_CS_PIN, HIGH);
        delay(5);

        SPI.end();
        SPI.begin(P4_SD_SCK_PIN, P4_SD_MISO_PIN, P4_SD_MOSI_PIN, P4_SD_CS_PIN);

        // Send 80+ dummy clock cycles with CS HIGH per SD specification
        SPI.beginTransaction(SPISettings(400000, MSBFIRST, SPI_MODE0));
        for (int i = 0; i < 16; i++) {
            SPI.transfer(0xFF);
        }
        SPI.endTransaction();

        if (!SD.begin(P4_SD_CS_PIN, SPI, 20000000, "/sd", 5, false)) {
            SD.end();
            delay(10);
            if (!SD.begin(P4_SD_CS_PIN, SPI, 4000000, "/sd", 5, false)) {
                is_mounted = false;
                return false;
            }
        }
        if (SD.cardType() == CARD_NONE) {
            SD.end();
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
            snprintf(telemetry_filename, sizeof(telemetry_filename), "/r56_telemetry_%03d.csv", idx);
            snprintf(raw_can_filename, sizeof(raw_can_filename), "/r56_can_raw_%03d.csv", idx);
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

        // Write full telemetry + N14 PCV / Secondary Air diagnostic CSV Header (36 columns)
        _tel_file.println(
            "timestamp_ms,gear,rpm,speed_kmh,boost_bar,map_kpa,throttle_pct,brake_pct,clutch,"
            "steering_deg,lat_g,lon_g,yaw_dps,fl_kmh,fr_kmh,rl_kmh,rr_kmh,"
            "coolant_c,oil_c,iat_c,ign_deg,battery_v,"
            "rail_mpa,hpfp_eff_pct,stft_pct,ltft_pct,trim_sum_pct,"
            "idle_active,idle_map_kpa,idle_drpm_jitter,idle_trim_pct,load_trim_pct,vac_leak_diff_pct,"
            "pcv_status,n14_health_pct,n14_alert"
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

    // Record 20Hz complete telemetry + N14 Pre-CEL / PCV Vacuum Leak diagnostic row
    void logTelemetrySnapshot(const r56_meter_state_t &st, uint32_t now_ms) {
        if (!is_recording || !_tel_file) return;

        char row[360];
        snprintf(
            row, sizeof(row),
            "%lu,%c,%.0f,%.1f,%.2f,%.1f,%.1f,%.1f,%d,"
            "%.1f,%.2f,%.2f,%.1f,%.1f,%.1f,%.1f,%.1f,"
            "%.1f,%.1f,%.1f,%.1f,%.2f,"
            "%.2f,%.0f,%.1f,%.1f,%.1f,"
            "%d,%.1f,%.0f,%.1f,%.1f,%.1f,"
            "%s,%u,%s\n",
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
            st.battery_v,
            st.rail_press_mpa,
            st.hpfp_health_pct,
            st.stft_pct,
            st.ltft_pct,
            st.fuel_trim_sum_pct,
            st.idle_active ? 1 : 0,
            st.idle_map_kpa,
            st.idle_rpm_jitter,
            st.idle_trim_avg_pct,
            st.load_trim_avg_pct,
            st.vac_leak_delta_pct,
            pcvStatusLabel(st.pcv_diag_state),
            (unsigned)st.n14_health_score,
            n14AlertLabel(st.n14_alert_code)
        );
        _tel_file.print(row);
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
    bool startPlayback(r56_meter_state_t *st) {
        if (is_recording) stopSession();
        if (!is_mounted && !begin()) return false;

        if (telemetry_filename[0] == '\0' || !SD.exists(telemetry_filename)) {
            for (int idx = 999; idx >= 1; idx--) {
                char candidate[32];
                snprintf(candidate, sizeof(candidate), "/r56_telemetry_%03d.csv", idx);
                if (SD.exists(candidate)) {
                    strncpy(telemetry_filename, candidate, sizeof(telemetry_filename));
                    break;
                }
            }
        }
        if (telemetry_filename[0] == '\0') return false;

        _play_file = SD.open(telemetry_filename, FILE_READ);
        if (!_play_file) return false;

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

    // Read next 20Hz CSV line and populate r56_meter_state_t (supports both legacy 22-col & extended 36-col logs)
    bool stepPlayback(r56_meter_state_t *st) {
        if (!is_playing || !_play_file) return false;
        if (!_play_file.available()) {
            _play_file.seek(0);
            _play_file.readStringUntil('\n');
        }
        String line = _play_file.readStringUntil('\n');
        if (line.length() < 10) return false;

        unsigned long ts = 0;
        char gear_c = 'N';
        int clutch_i = 0;
        int idle_i = 0;
        char pcv_buf[24] = "";
        unsigned health_u = 100;
        char alert_buf[24] = "";

        int parsed = sscanf(
            line.c_str(),
            "%lu,%c,%f,%f,%f,%f,%f,%f,%d,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,"
            "%f,%f,%f,%f,%f,%d,%f,%f,%f,%f,%f,%23[^,],%u,%23s",
            &ts, &gear_c, &st->rpm, &st->speed_kmh, &st->boost_bar, &st->map_kpa,
            &st->throttle_pct, &st->brake_pct, &clutch_i, &st->steering_deg,
            &st->lat_g, &st->lon_g, &st->yaw_rate_dps,
            &st->wheel_fl_kmh, &st->wheel_fr_kmh, &st->wheel_rl_kmh, &st->wheel_rr_kmh,
            &st->coolant_c, &st->oil_c, &st->iat_c, &st->ign_timing_deg, &st->battery_v,
            &st->rail_press_mpa, &st->hpfp_health_pct, &st->stft_pct, &st->ltft_pct, &st->fuel_trim_sum_pct,
            &idle_i, &st->idle_map_kpa, &st->idle_rpm_jitter,
            &st->idle_trim_avg_pct, &st->load_trim_avg_pct, &st->vac_leak_delta_pct,
            pcv_buf, &health_u, alert_buf
        );
        if (parsed < 22) return false;

        st->gear_char = gear_c;
        st->clutch_pressed = (clutch_i != 0);
        if (parsed >= 34) {
            st->has_direct_rail_p = true;
            st->has_direct_trims  = true;
            st->idle_active       = (idle_i != 0);
            st->pcv_diag_state    = parsePcvStatusLabel(pcv_buf);
            st->n14_health_score   = (uint8_t)health_u;
            st->n14_alert_code     = (parsed >= 36) ? parseN14AlertLabel(alert_buf) : R56_N14_ALERT_NONE;
            st->n14_confirmed_mask = (st->n14_alert_code != R56_N14_ALERT_NONE)
                                   ? (uint16_t)(1U << st->n14_alert_code) : 0;
        }
        r56_update_peaks(st);
        return true;
    }

private:
    static const char *pcvStatusLabel(uint8_t state) {
        switch (state) {
            case 1:  return "SEALED_OK";
            case 2:  return "WATCH";
            case 3:  return "2ND_AIR_LEAK";
            default: return "WAIT_OBD";
        }
    }

    static uint8_t parsePcvStatusLabel(const char *s) {
        if (strcmp(s, "SEALED_OK") == 0)    return 1;
        if (strcmp(s, "WATCH") == 0)        return 2;
        if (strcmp(s, "2ND_AIR_LEAK") == 0) return 3;
        return 0;
    }

    static const char *n14AlertLabel(uint8_t code) {
        switch (code) {
            case R56_N14_ALERT_HPFP_DROP:     return "HPFP_DROP";
            case R56_N14_ALERT_KNOCK_RETARD:  return "KNOCK_RETARD";
            case R56_N14_ALERT_THERMOSTAT:    return "THERMOSTAT";
            case R56_N14_ALERT_IAT_HEATSOAK:  return "IAT_HEATSOAK";
            case R56_N14_ALERT_CRITICAL_TEMP: return "CRIT_TEMP";
            case R56_N14_ALERT_FUEL_TRIM:     return "FUEL_TRIM";
            case R56_N14_ALERT_BOOST_LEAK:    return "BOOST_LEAK";
            case R56_N14_ALERT_ALT_WHEEL:     return "ALT_WHEEL";
            default:                          return "NONE";
        }
    }

    static uint8_t parseN14AlertLabel(const char *s) {
        if (strcmp(s, "HPFP_DROP") == 0)    return R56_N14_ALERT_HPFP_DROP;
        if (strcmp(s, "KNOCK_RETARD") == 0) return R56_N14_ALERT_KNOCK_RETARD;
        if (strcmp(s, "THERMOSTAT") == 0)   return R56_N14_ALERT_THERMOSTAT;
        if (strcmp(s, "IAT_HEATSOAK") == 0) return R56_N14_ALERT_IAT_HEATSOAK;
        if (strcmp(s, "CRIT_TEMP") == 0)    return R56_N14_ALERT_CRITICAL_TEMP;
        if (strcmp(s, "FUEL_TRIM") == 0)    return R56_N14_ALERT_FUEL_TRIM;
        if (strcmp(s, "BOOST_LEAK") == 0)   return R56_N14_ALERT_BOOST_LEAK;
        if (strcmp(s, "ALT_WHEEL") == 0)    return R56_N14_ALERT_ALT_WHEEL;
        return R56_N14_ALERT_NONE;
    }

    File _tel_file;
    File _raw_file;
    File _play_file;
    uint32_t _last_flush_ms = 0;
};

#endif // ARDUINO
#endif // SD_LOGGER_H
