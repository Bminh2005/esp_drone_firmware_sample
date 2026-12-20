#!/usr/bin/env python3
"""
TEST TỪNG MOTOR RIÊNG LẺ (M1..M4) để tìm motor yếu/hỏng.

Gửi lệnh motor_test qua UDP port 8888 với mask chọn motor:
  bit0 = M1 (Front-Right, CCW)
  bit1 = M2 (Rear-Right,  CW)
  bit2 = M3 (Rear-Left,   CCW)
  bit3 = M4 (Front-Left,  CW)

Cách dùng:
  python3 drone_motor_test.py            # test lần lượt M1→M4 @15%
  python3 drone_motor_test.py 25         # test @25%
  python3 drone_motor_test.py 25 all     # test cả 4 cùng lúc @25%

AN TOÀN:
  - Đặt drone ở nơi thoáng, KHÔNG để tay/đồ vật vào cánh.
  - Nên tháo cánh khi test motor (nếu chỉ nghe tiếng), hoặc giữ chắc drone
    khi còn cánh (để cảm nhận lực đẩy).
  - Tool tự hạ ga về 0 sau mỗi motor.
"""

import socket
import struct
import sys
import time
import os

DRONE_IP = os.environ.get("DRONE_IP", "192.168.0.2")
CMD_PORT = 8888

MOTOR_INFO = {
    1: "M1 Front-Right (CCW)",
    2: "M2 Rear-Right  (CW)",
    3: "M3 Rear-Left   (CCW)",
    4: "M4 Front-Left  (CW)",
}

sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)


def send_motor_thrust(thrust: float, mask: int, active: bool = True):
    """
    Packet 24 byte, layout firmware đọc:
      byte 0-15 : 4 float (vx, vy, yaw, z)
      byte 16   : armed  (0x02 = motor test active)
      byte 17   : calib_req
      byte 18   : motor mask  (bit0..3 = M1..M4, 0 = all)
      byte 19   : pad
      byte 20-23: motor_test_thrust (float)
    """
    flags = 0x02 if active else 0
    pkt = struct.pack("<4fBBBBf", 0.0, 0.0, 0.0, 0.0, flags, 0, mask & 0x0F, 0, thrust)
    sock.sendto(pkt, (DRONE_IP, CMD_PORT))


def ramp(thrust: float, mask: int, up: bool, steps: int = 25):
    for i in range(steps + 1):
        k = i / steps
        v = thrust * k if up else thrust * (1.0 - k)
        send_motor_thrust(v, mask, True)
        time.sleep(0.02)


def hold(thrust: float, mask: int, seconds: float):
    t0 = time.time()
    while time.time() - t0 < seconds:
        send_motor_thrust(thrust, mask, True)
        time.sleep(0.02)


def stop_all():
    for _ in range(3):
        send_motor_thrust(0.0, 0, False)
        time.sleep(0.03)


def test_one(motor: int, thrust: float, seconds: float):
    mask = 1 << (motor - 1)
    print(f"\n>>> Motor {motor}: {MOTOR_INFO[motor]}  @{thrust*100:.0f}% trong {seconds:.0f}s")
    ramp(thrust, mask, up=True)
    hold(thrust, mask, seconds)
    ramp(thrust, mask, up=False, steps=20)
    send_motor_thrust(0.0, mask, False)
    print("    -> đã dừng. Quan sát: tiếng rè? lực đẩy mạnh/yếu? rung?")


def test_all(thrust: float, seconds: float):
    print(f"\n>>> CẢ 4 MOTOR @{thrust*100:.0f}% trong {seconds:.0f}s")
    ramp(thrust, 0x0F, up=True)
    hold(thrust, 0x0F, seconds)
    ramp(thrust, 0x0F, up=False, steps=20)
    send_motor_thrust(0.0, 0x0F, False)
    print("    -> đã dừng.")


def main():
    thrust = 0.15
    mode = "each"
    if len(sys.argv) > 1:
        thrust = max(0.05, min(0.40, float(sys.argv[1]) / 100.0))
    if len(sys.argv) > 2 and sys.argv[2].lower() == "all":
        mode = "all"

    print("=" * 60)
    print(" TEST MOTOR RIÊNG LẺ")
    print(f" Ga: {thrust*100:.0f}%   Chế độ: {mode}")
    print(" Đặt drone nơi thoáng, không để tay vào cánh!")
    print("=" * 60)
    input("Nhấn Enter khi đã sẵn sàng (Ctrl+C để huỷ)...")

    try:
        if mode == "all":
            test_all(thrust, 3.0)
        else:
            for m in (1, 2, 3, 4):
                test_one(m, thrust, 2.0)
                time.sleep(1.5)
                input(f"Nhấn Enter để test motor tiếp theo (motor {m+1 if m<4 else 'xong'})...")
    except KeyboardInterrupt:
        print("\n[!] Huỷ giữa chừng.")
    finally:
        stop_all()
        print("\n[OK] Đã dừng tất cả motor.")

    print(
        """
Cách đánh giá:
  - Nghe tiếng: motor rè/rít/rung khác 3 con kia -> có vấn đề.
  - Cảm nhận lực đẩy (tay dưới cánh): con yếu hơn rõ rệt -> motor/cánh hỏng.
  - Nhìn trục: cánh quay không tròn (lắc đảo) -> trục cong / cánh lệch.
"""
    )


if __name__ == "__main__":
    main()
