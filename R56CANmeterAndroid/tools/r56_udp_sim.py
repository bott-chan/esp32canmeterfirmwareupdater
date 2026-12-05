#!/usr/bin/env python3
"""
PC-side 50Hz UDP simulator for R56 CAN Meter (Android & ESP32-P4).
Emits `r56_espnow_batch_pkt_t` (v2) packets to UDP port 5235.

Examples:
  python r56_udp_sim.py --target 192.168.1.50 --fault none
  python r56_udp_sim.py --target 255.255.255.255 --fault hpfp
"""

import argparse
import math
import socket
import struct
import time

MAGIC = 0x5235
VERSION_V2 = 0x02
UDP_PORT = 5235


def build_batch_packet(frames):
    count = min(len(frames), 12)
    header = struct.pack("<HBB", MAGIC, VERSION_V2, count)
    body = bytearray()
    for can_id, data in frames[:count]:
        padded = bytes(data[:8]).ljust(8, b"\x00")
        body += struct.pack("<HBB", can_id, len(data), 0) + padded
    return header + bytes(body)


def main():
    parser = argparse.ArgumentParser(description="R56 50Hz UDP CAN Batch Simulator")
    parser.add_argument("--target", default="255.255.255.255", help="Target IP (default: 255.255.255.255)")
    parser.add_argument("--port", type=int, default=UDP_PORT, help="Target UDP port (default: 5235)")
    parser.add_argument(
        "--fault",
        choices=["none", "hpfp", "overheat", "knock"],
        default="none",
        help="Fault injection scenario",
    )
    args = parser.parse_args()

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)

    print(f"Sending 50Hz R56 UDP packets to {args.target}:{args.port} (fault={args.fault}). Ctrl+C to stop.")
    t0 = time.monotonic()
    seq = 0
    try:
        while True:
            t = time.monotonic() - t0
            phase = (math.sin(t * 1.1) + 1.0) * 0.5

            if args.fault in ("hpfp", "knock"):
                rpm = 4800.0 + phase * 1400.0
                throttle = 90.0
                boost_bar = 1.05
            else:
                rpm = 1600.0 + phase * 4600.0
                throttle = 20.0 + phase * 75.0
                boost_bar = -0.35 + phase * 1.45

            speed_kmh = rpm / 46.0
            map_kpa = max(30, min(245, round(101.3 + boost_bar * 100.0)))
            coolant_c = 118 if args.fault == "overheat" else round(94 + phase * 6)
            oil_c = 132 if args.fault == "overheat" else round(102 + phase * 8)
            iat_c = 64 if args.fault == "knock" else round(34 + phase * 10)
            ign_deg = -3.5 if args.fault == "knock" else (11.0 - boost_bar * 3.0)
            rail_mpa = 4.4 if args.fault == "hpfp" else (5.5 + phase * 6.0)

            raw_rpm = int(rpm * 4)
            raw_thr = max(0, min(254, int(throttle * 254 / 100)))
            f_0aa = bytes([0x50, 0, 0, raw_thr, raw_rpm & 0xFF, (raw_rpm >> 8) & 0xFF, 0, 0])

            raw_spd = int(speed_kmh * 10)
            f_1a0 = bytes([raw_spd & 0xFF, (raw_spd >> 8) & 0x0F, 136, 128, 0, 0, 0, 0])
            f_1d0 = bytes([coolant_c + 48, oil_c + 48, 0x80, 0, 0, 0, 0, 0])

            raw_rail = int(rail_mpa * 100)
            f_rail = bytes([0x04, 0x41, 0x23, (raw_rail >> 8) & 0xFF, raw_rail & 0xFF, 0, 0, 0])
            f_map = bytes([0x03, 0x41, 0x0B, map_kpa, 0, 0, 0, 0])
            f_iat = bytes([0x03, 0x41, 0x0F, iat_c + 40, 0, 0, 0, 0])
            raw_ign = max(0, min(255, int((ign_deg + 64.0) * 2.0)))
            f_ign = bytes([0x03, 0x41, 0x0E, raw_ign, 0, 0, 0, 0])
            f_batt = bytes([0x04, 0x41, 0x42, 0x37, 0x14, 0, 0, 0])

            pkt = build_batch_packet([
                (0x0AA, f_0aa),
                (0x1A0, f_1a0),
                (0x1D0, f_1d0),
                (0x7E8, f_rail),
                (0x7E8, f_map),
                (0x7E8, f_iat),
                (0x7E8, f_ign),
                (0x7E8, f_batt),
            ])
            sock.sendto(pkt, (args.target, args.port))
            seq += 1
            time.sleep(0.02)
    except KeyboardInterrupt:
        print(f"\nStopped after {seq} packets.")


if __name__ == "__main__":
    main()
