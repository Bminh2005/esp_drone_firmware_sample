#!/usr/bin/env python3
"""
PID TUNING ONLINE — chỉnh hệ số PID của drone ngay lúc chạy, KHÔNG cần build/flash lại.

Giao thức: UDP tới drone port 8887, packet 5 byte: <uint8 param_id, float value>.
Firmware sẽ in log "PARAM id=... -> value" ra serial để xác nhận.

Cách dùng:
    python3 pid_tune.py
    > list                     # xem bảng param + id
    > set rate_roll_kp 0.0012  # đổi hệ số
    > show                     # xem giá trị vừa set (không đọc ngược được từ drone)
    > help
    > exit

Lưu ý:
- Giá trị chỉ có hiệu lực trong RAM (reset khi reboot). Khi tìm được bộ tốt,
  ghi lại rồi sửa vào flight_control.c để lưu vĩnh viễn.
- Nên ARM rồi test từ từ; đổi 1 tham số mỗi lần để biết tác dụng.
"""

import socket
import struct
import sys
import os

DRONE_IP = os.environ.get("DRONE_IP", "192.168.0.2")
PARAM_PORT = 8887

# id -> (tên, giá trị mặc định hiện tại trong firmware)
PARAMS = {
    0: ("rate_roll_kp", 0.0004),
    1: ("rate_roll_ki", 0.003),
    2: ("rate_roll_kd", 0.00006),
    3: ("rate_roll_i_max", 0.08),
    4: ("rate_roll_out_max", 0.20),
    5: ("rate_pitch_kp", 0.0004),
    6: ("rate_pitch_ki", 0.003),
    7: ("rate_pitch_kd", 0.00006),
    8: ("rate_pitch_i_max", 0.08),
    9: ("rate_pitch_out_max", 0.20),
    10: ("rate_yaw_kp", 0.020),
    11: ("rate_yaw_ki", 0.010),
    12: ("rate_yaw_i_max", 0.12),
    13: ("rate_yaw_out_max", 0.40),
    14: ("angle_roll_kp", 3.0),
    15: ("angle_roll_out_max", 80.0),
    16: ("angle_pitch_kp", 3.0),
    17: ("angle_pitch_out_max", 80.0),
    18: ("pos_x_kp", 1.4),
    19: ("pos_x_ki", 0.02),
    20: ("pos_y_kp", 1.4),
    21: ("pos_y_ki", 0.02),
    22: ("vel_x_kp", 16.0),
    23: ("vel_y_kp", 16.0),
    24: ("alt_pos_kp", 0.25),
    25: ("alt_pos_out_max", 0.12),
    26: ("alt_vel_kp", 0.18),
    27: ("alt_vel_ki", 0.03),
    28: ("roll_trim", -0.08),
    29: ("pitch_trim", 0.05),
    30: ("alt_vel_kd", 0.06),
    31: ("yaw_trim", 0.0),
    32: ("accel_bias_x", 0.0),
    33: ("accel_bias_y", 0.0),
    34: ("accel_bias_auto", 1.0),
    40: ("notch_frot_max", 250.0),
    41: ("notch_q", 4.0),
    42: ("notch_enable", 1.0),
    # --- Relay Auto-Tune (gửi lệnh khởi động) ---
    100: ("autotune_roll", 0.12),
    101: ("autotune_pitch", 0.12),
    102: ("autotune_yaw", 0.10),
    103: ("autotune_stop", 0.0),
}

NAME_TO_ID = {v[0]: k for k, v in PARAMS.items()}
CURRENT = {k: v[1] for k, v in PARAMS.items()}

sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)


def send_param(pid: int, value: float):
    pkt = struct.pack("<Bf", pid, value)
    sock.sendto(pkt, (DRONE_IP, PARAM_PORT))


def cmd_list():
    print(f"\n{'id':>3}  {'name':<22} {'current':>10}")
    print("-" * 40)
    for pid in sorted(PARAMS):
        name, _ = PARAMS[pid]
        print(f"{pid:>3}  {name:<22} {CURRENT[pid]:>10.6f}")


def cmd_set(name: str, val_str: str):
    if name not in NAME_TO_ID:
        print(f"[!] Không có param '{name}'. Gõ 'list' để xem tên.")
        return
    try:
        value = float(val_str)
    except ValueError:
        print(f"[!] Giá trị '{val_str}' không hợp lệ.")
        return
    pid = NAME_TO_ID[name]
    send_param(pid, value)
    CURRENT[pid] = value
    print(f"[OK] {name} = {value:.6f}  (id={pid}, đã gửi)")


def cmd_show():
    print(f"\n{'name':<22} {'current':>10}")
    print("-" * 34)
    for pid in sorted(PARAMS):
        name, _ = PARAMS[pid]
        print(f"{name:<22} {CURRENT[pid]:>10.6f}")


def cmd_help():
    print(
        """
Lệnh:
  list                      xem bảng param + id
  set <name> <value>        đổi hệ số (vd: set rate_roll_kp 0.0012)
  show                      xem giá trị đang dùng
  help                      trợ giúp
  exit                      thoát

Gợi ý tuning (theo tài liệu ESP-Drone):
  1. Rate trước: set angle_roll_kp 0, angle_pitch_kp 0, rate_*_ki 0, rate_*_kd 0
  2. Tăng rate_roll_kp/pitch_kp tới khi rung, rồi giảm 5-10%.
  3. Tăng rate_*_ki tới ~80% kp.
  4. Cuối cùng bật lại angle_*_kp (bắt đầu 3.5) và tinh chỉnh.
"""
    )


def main():
    print("=" * 55)
    print(" PID TUNING ONLINE — gửi tới", f"{DRONE_IP}:{PARAM_PORT}")
    print(" (drone phải đang chạy firmware mới có task port 8887)")
    print("=" * 55)
    cmd_list()

    while True:
        try:
            line = input("\n> ").strip()
        except EOFError:
            break
        if not line:
            continue
        parts = line.split()
        cmd = parts[0].lower()
        if cmd in ("exit", "quit"):
            break
        elif cmd == "list":
            cmd_list()
        elif cmd == "show":
            cmd_show()
        elif cmd == "help":
            cmd_help()
        elif cmd == "set":
            if len(parts) < 3:
                print("[!] Dùng: set <name> <value>")
            else:
                cmd_set(parts[1], parts[2])
        else:
            print(f"[!] Lệnh '{cmd}' không hợp lệ. Gõ 'help'.")

    sock.close()
    print("Đã thoát.")


if __name__ == "__main__":
    main()
