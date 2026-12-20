#!/usr/bin/env python3
"""
Kiểm tra trạng thái cảm biến trước khi bay (telemetry text port 8889).

Chỉ in các giá trị cần để biết cảm biến có ổn không:
  - roll / pitch / yaw  : thái độ từ IMU + Mahony
  - ToF (dist_mm)       : khoảng cách thô từ VL53L0X (mm)
  - z_state             : độ cao đã lọc (m)
  - squal               : chất lượng bề mặt optical-flow PMW3901

Chạy:  python3 log.py
"""

import socket
import struct
import time
import os

DRONE_IP = os.environ.get("DRONE_IP", "192.168.0.2")
CMD_PORT = 8888
TELEM_PORT = 8889

# 30 trường theo thứ tự firmware gửi (main.c)
FIELDS = [
    "roll", "pitch", "yaw",
    "z_tgt", "z_state", "u_z",
    "vx", "vy", "tgt_pitch", "tgt_roll",
    "roll_deg", "pitch_deg", "tgt_rate_roll", "tgt_rate_pitch",
    "gx", "gy", "gz", "u_roll", "u_pitch", "u_yaw",
    "m1", "m2", "m3", "m4",
    "ax_world", "ay_world", "flow_raw_vx", "flow_raw_vy",
    "dist_mm", "squal", "vbat", "vz",
    "accel_bias_x", "accel_bias_y",
    "raw_dx", "raw_dy", "motion_occ", "dt_mon", "z_flow", "flow_upd", "flow_skip",
    "x", "y",
]


def parse_telem(line: str):
    if not (line.startswith("/*") and line.endswith("*/")):
        return None
    try:
        return [float(x) for x in line[2:-2].split(",")]
    except ValueError:
        return None


def register():
    """Gửi vài lệnh disarm để firmware gửi telemetry về đúng IP này."""
    tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    pkt = struct.pack("<4fBB", 0.0, 0.0, 0.0, 0.0, 0, 0)
    for _ in range(8):
        tx.sendto(pkt, (DRONE_IP, CMD_PORT))
        time.sleep(0.02)
    tx.close()


def main():
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.bind(("0.0.0.0", TELEM_PORT))
    sock.settimeout(0.5)

    print("=== KIỂM TRA CẢM BIẾN (xoay/tilt tay để test dấu gyro) ===")
    register()
    print("Đang nghe... (Ctrl+C để thoát)\n")
    print("roll   pitch  yaw      gx    gy    gz    ToF(mm)  z_state  squal  vbat(V)")

    try:
        while True:
            try:
                data, _ = sock.recvfrom(1024)
            except socket.timeout:
                continue

            line = data.decode("ascii", errors="ignore").strip()
            vals = parse_telem(line)
            if not vals or len(vals) != len(FIELDS):
                continue

            d = dict(zip(FIELDS, vals))
            print(f"{d['roll']:+6.2f} {d['pitch']:+6.2f} {d['yaw']:+7.2f} "
                  f"{d['gx']:+6.0f} {d['gy']:+6.0f} {d['gz']:+6.0f} "
                  f"{d['dist_mm']:7.0f} {d['z_state']:8.3f} {d['squal']:5.0f} "
                  f"{d.get('vbat', 0.0):7.2f}")
    except KeyboardInterrupt:
        print("\n[LOG] Đã dừng.")
    finally:
        sock.close()


if __name__ == "__main__":
    main()
