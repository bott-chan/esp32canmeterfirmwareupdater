import csv
import math

def regenerate_telemetry(raw_path, out_path):
    print(f"Reprocessing {raw_path} -> {out_path}...")
    
    # State tracking
    rpm = 0.0
    speed_kmh = 0.0
    boost_bar = -0.65
    map_kpa = 36.0
    baro_kpa = 101.3
    throttle_pct = 0.0
    brake_pct = 0.0
    clutch_pressed = False
    reverse_engaged = False
    gear_char = 'N'
    gear_num = 0
    steering_deg = 0.0
    lat_g = 0.0
    lon_g = 0.0
    yaw_rate_dps = 0.0
    fl_kmh = 0.0
    fr_kmh = 0.0
    rl_kmh = 0.0
    rr_kmh = 0.0
    coolant_c = 25.0
    oil_c = 25.0
    iat_c = 28.0
    ign_timing_deg = 12.0
    battery_v = 14.1
    has_direct_oil = False
    prev_spd = 0.0
    prev_t_ms = 0

    def update_gear():
        nonlocal gear_char, gear_num
        if reverse_engaged:
            gear_char = 'R'
            gear_num = 7
            return
        if clutch_pressed or speed_kmh < 3.0 or rpm < 500.0:
            gear_char = 'N'
            gear_num = 0
            return
        ratio = rpm / speed_kmh
        if ratio > 155.0 or ratio < 16.0:
            gear_char = 'N'
            gear_num = 0
        elif ratio >= 88.0:
            gear_char = '1'
            gear_num = 1
        elif ratio >= 56.0:
            gear_char = '2'
            gear_num = 2
        elif ratio >= 40.0:
            gear_char = '3'
            gear_num = 3
        elif ratio >= 31.8:
            gear_char = '4'
            gear_num = 4
        elif ratio >= 26.2:
            gear_char = '5'
            gear_num = 5
        else:
            gear_char = '6'
            gear_num = 6

    # 20Hz output accumulator
    last_log_ms = 0
    rows_written = 0

    with open(raw_path, 'r', encoding='utf-8', errors='ignore') as f_in, \
         open(out_path, 'w', newline='', encoding='utf-8') as f_out:
        
        reader = csv.reader(f_in)
        writer = csv.writer(f_out)
        header = next(reader)
        
        # Telemetry header matching sd_logger.h
        writer.writerow([
            "timestamp_ms","gear","rpm","speed_kmh","boost_bar","map_kpa","throttle_pct","brake_pct","clutch",
            "steering_deg","lat_g","lon_g","yaw_dps","fl_kmh","fr_kmh","rl_kmh","rr_kmh",
            "coolant_c","oil_c","iat_c","ign_deg","battery_v"
        ])

        for row in reader:
            if not row or len(row) < 3:
                continue
            
            now_ms = int(row[0])
            cid = row[1]
            dlc = int(row[2])
            data = [int(x, 16) for x in row[3:3+dlc]] if dlc > 0 else []

            if cid == '0x0A8' and len(data) >= 6:
                clutch_pressed = ((data[5] & 0x01) != 0) # Fixed!
                update_gear()
            elif cid == '0x0AA' and len(data) >= 6:
                raw_rpm = (data[5] << 8) | data[4]
                rpm = raw_rpm * 0.25
                throttle_pct = min(100.0, (data[3] / 254.0) * 100.0)
                update_gear()
            elif cid == '0x0C4' and len(data) >= 2:
                raw_steer = (data[1] << 8) | data[0]
                if raw_steer >= 32768:
                    raw_steer -= 65536
                steering_deg = raw_steer * 0.04395
            elif cid == '0x0CE' and len(data) >= 8:
                fl_kmh = ((data[1] << 8) | data[0]) * 0.0625
                fr_kmh = ((data[3] << 8) | data[2]) * 0.0625
                rl_kmh = ((data[5] << 8) | data[4]) * 0.0625
                rr_kmh = ((data[7] << 8) | data[6]) * 0.0625
                v_left = ((fl_kmh + rl_kmh) * 0.5) / 3.6
                v_right = ((fr_kmh + rr_kmh) * 0.5) / 3.6
                v_avg = (v_left + v_right) * 0.5
                if v_avg >= 0.4:
                    yaw_wheel_rad_s = (v_right - v_left) / 1.459
                    lat_g_wheel = (v_avg * yaw_wheel_rad_s) / 9.80665
                    road_wheel_rad = (steering_deg / 14.1) * 0.01745329
                    lat_g_steer = (v_avg * v_avg * math.tan(road_wheel_rad) / 2.467) / 9.80665
                    lat_g_est = (lat_g_steer * 0.65 + lat_g_wheel * 0.35) if abs(steering_deg) > 0.5 else lat_g_wheel
                    lat_g_est = max(-1.8, min(1.8, lat_g_est))
                    lat_g = lat_g * 0.70 + lat_g_est * 0.30
                    yaw_rate_dps = yaw_wheel_rad_s * 57.29578
            elif cid == '0x19E' and len(data) >= 7:
                raw_brk = data[6] - 1 if data[6] > 1 else 0
                brake_pct = min(100.0, (raw_brk / 90.0) * 100.0)
            elif cid == '0x1A0' and len(data) >= 7:
                raw_spd = ((data[1] & 0x0F) << 8) | data[0]
                speed_kmh = min(300.0, raw_spd * 0.1)
                if speed_kmh < 1.0:
                    lon_g = 0.0
                elif prev_t_ms > 0 and now_ms > prev_t_ms:
                    dt_ms = now_ms - prev_t_ms
                    if 8 <= dt_ms <= 500:
                        dv = (speed_kmh - prev_spd) / 3.6
                        inst_g = (dv / (dt_ms * 0.001)) / 9.80665
                        if -1.8 <= inst_g <= 1.8:
                            lon_g = lon_g * 0.75 + inst_g * 0.25
                prev_spd = speed_kmh
                prev_t_ms = now_ms
                update_gear()
            elif cid == '0x1D0' and len(data) >= 2:
                coolant_c = data[0] - 48.0
                if data[1] != 0xFF and data[1] > 0:
                    oil_c = data[1] - 48.0
                    has_direct_oil = True
                elif not has_direct_oil:
                    target_oil = coolant_c + 5.0
                    oil_c = oil_c * 0.88 + target_oil * 0.12
            elif cid == '0x3B0' and len(data) >= 1:
                reverse_engaged = (data[0] == 0xFE) # Fixed!
                update_gear()
            elif cid == '0x3B4' and len(data) >= 2:
                if not (data[0] == 0xFF and data[1] == 0xFF):
                    v = (((data[1] & 0x03) << 8) | data[0]) / 68.0
                    if 8.0 <= v <= 18.0:
                        battery_v = v
            elif cid == '0x7E8' and len(data) >= 4 and data[1] == 0x41:
                pid = data[2]
                A = data[3]
                B = data[4] if len(data) > 4 else 0
                if pid == 0x0B:
                    map_kpa = float(A)
                    boost_bar = (map_kpa - baro_kpa) * 0.01
                elif pid == 0x0F:
                    iat_c = float(A - 40)
                elif pid == 0x0E:
                    ign_timing_deg = (float(A) * 0.5) - 64.0
                elif pid == 0x42 and len(data) > 4:
                    battery_v = float((A << 8) | B) / 1000.0

            # Output row at ~20Hz (50ms interval)
            if now_ms - last_log_ms >= 50:
                last_log_ms = now_ms
                rows_written += 1
                writer.writerow([
                    now_ms, gear_char, f"{rpm:.0f}", f"{speed_kmh:.1f}", f"{boost_bar:.2f}",
                    f"{map_kpa:.1f}", f"{throttle_pct:.1f}", f"{brake_pct:.1f}", 1 if clutch_pressed else 0,
                    f"{steering_deg:.1f}", f"{lat_g:.2f}", f"{lon_g:.2f}", f"{yaw_rate_dps:.1f}",
                    f"{fl_kmh:.1f}", f"{fr_kmh:.1f}", f"{rl_kmh:.1f}", f"{rr_kmh:.1f}",
                    f"{coolant_c:.1f}", f"{oil_c:.1f}", f"{iat_c:.1f}", f"{ign_timing_deg:.1f}", f"{battery_v:.2f}"
                ])

    print(f"Done! Written {rows_written} rows to {out_path}.")

if __name__ == '__main__':
    regenerate_telemetry('D:/r56_can_raw_004.csv', 'D:/r56_telemetry_004_fixed.csv')
