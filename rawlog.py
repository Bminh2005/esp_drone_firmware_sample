#!/usr/bin/env python3
"""Log RAW gyro/accel/motor @250Hz từ drone (UDP 8891) để FFT nhiễu motor/cánh quạt.

Gói raw (44 byte): <I10f = t_us, gx, gy, gz (°/s), ax, ay, az (g), m1..m4 (PWM 0..1)

Dùng:
  # baseline: motor tắt (không bay)
  python3 rawlog.py --duration 10

  # KẸP drone chắc, cánh quay, motor test 25% (an toàn, không bay)
  python3 rawlog.py --duration 10 --motor-test 0.25
  python3 rawlog.py --duration 10 --motor-test 0.25 --mask 0xF

  # bay hover z=0.30 (cẩn thận, có người giám sát)
  python3 rawlog.py --duration 10 --hover 0.30

Kết quả: CSV trong ~/drone_logs/raw_<HHMMSS>.csv
Sau đó chạy: python3 fft_gyro.py <file.csv>
"""
import argparse
import os
import socket
import struct
import threading
import time
from datetime import datetime

DRONE_IP = os.environ.get("DRONE_IP", "192.168.0.2")
CMD_PORT = 8888
RAW_PORT = 8891

FMT = "<I10f"          # uint32 t_us + 10 float = 44 byte (khớp uav_raw_t)
SIZE = struct.calcsize(FMT)
LOG_DIR = os.path.expanduser("~/drone_logs")
os.makedirs(LOG_DIR, exist_ok=True)


def cmd_thread(mode, thrust, mask, hover_z, stop):
    """Gửi lệnh điều khiển 50Hz: giữ client đăng ký + chạy motor/hover."""
    tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    while not stop.is_set():
        if mode == "motortest":
            pkt = struct.pack("<4fBBBBf", 0.0, 0.0, 0.0, 0.0,
                              0x02, 0, mask & 0x0F, 0, thrust)
        elif mode == "hover":
            pkt = struct.pack("<4fBB", 0.0, 0.0, 0.0, hover_z, 1, 0)
        else:
            pkt = struct.pack("<4fBB", 0.0, 0.0, 0.0, 0.0, 0, 0)
        try:
            tx.sendto(pkt, (DRONE_IP, CMD_PORT))
        except OSError:
            pass
        time.sleep(0.02)
    # kết thúc: disarm + tắt motor test
    for _ in range(10):
        try:
            tx.sendto(struct.pack("<4fBB", 0.0, 0.0, 0.0, 0.0, 0, 0),
                      (DRONE_IP, CMD_PORT))
        except OSError:
            pass
        time.sleep(0.02)
    tx.close()


def main():
    ap = argparse.ArgumentParser(description="Log raw gyro 250Hz (UDP 8891)")
    ap.add_argument("--duration", type=float, default=10.0, help="giây")
    ap.add_argument("--motor-test", type=float, default=None,
                    help="throttle 0..0.5 (kẹp drone, KHÔNG bay)")
    ap.add_argument("--mask", type=int, default=0xF,
                    help="bitmask motor (bit0=M1..bit3=M4, 0xF=all)")
    ap.add_argument("--hover", type=float, default=None,
                    help="z_target để bay hover (cẩn thận)")
    ap.add_argument("--out", default=None, help="file CSV")
    args = ap.parse_args()

    if args.motor_test is not None:
        mode = "motortest"
    elif args.hover is not None:
        mode = "hover"
    else:
        mode = "idle"

    filename = args.out or os.path.join(
        LOG_DIR, f"raw_{datetime.now():%H%M%S}.csv")

    rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    rx.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    rx.bind(("0.0.0.0", RAW_PORT))
    rx.settimeout(0.2)

    stop = threading.Event()
    th = threading.Thread(target=cmd_thread,
                          args=(mode, args.motor_test or 0.0,
                                args.mask, args.hover or 0.0, stop),
                          daemon=True)
    th.start()
    time.sleep(0.3)          # chờ client được đăng ký

    print(f"[RAW] mode={mode} duration={args.duration}s DRONE_IP={DRONE_IP} "
          f"port={RAW_PORT} -> {filename}")
    print("      (nếu n=0 suốt quá trình: firmware chưa có raw stream / sai IP / khác mạng)")
    count = 0
    t0 = None
    t_start = time.time()
    last_print = time.time()
    with open(filename, "w", newline="") as f:
        f.write("t,t_us,gx,gy,gz,ax,ay,az,m1,m2,m3,m4,thr\n")
        while time.time() - t_start < args.duration:
            try:
                data, _ = rx.recvfrom(256)
            except socket.timeout:
                continue
            if len(data) != SIZE:
                continue
            vals = struct.unpack(FMT, data)
            t_us = vals[0]
            if t0 is None:
                t0 = time.time()
            t = time.time() - t0
            gx, gy, gz, ax, ay, az, m1, m2, m3, m4 = vals[1:]
            thr = (m1 + m2 + m3 + m4) * 0.25
            f.write(f"{t:.4f},{t_us},{gx:.2f},{gy:.2f},{gz:.2f},"
                    f"{ax:.4f},{ay:.4f},{az:.4f},"
                    f"{m1:.3f},{m2:.3f},{m3:.3f},{m4:.3f},{thr:.3f}\n")
            count += 1
            if time.time() - last_print > 1.0:
                last_print = time.time()
                print(f"  t={t:.1f}s  n={count}  gy={gy:+.1f} gx={gx:+.1f} "
                      f"gz={gz:+.1f}  thr={thr:.2f}")
    stop.set()
    th.join(timeout=1.0)
    rx.close()
    print(f"[OK] {count} mẫu trong {time.time()-t_start:.1f}s -> {filename}")
    if count == 0:
        print("\n[!] KHÔNG nhận được raw packet nào. Kiểm tra:")
        print("   1) Đã flash firmware có raw stream (port 8891) chưa?")
        print(f"   2) DRONE_IP={DRONE_IP} có đúng không? (STA=192.168.0.2 / AP=192.168.4.1)")
        print("      AP: export DRONE_IP=192.168.4.1")
        print("   3) PC cùng mạng drone? thử: python3 debug.py")
        print("   4) Firmware có log 'UDP Binary State @ 250Hz' không?")
    else:
        print(f"     FFT: python3 fft_gyro.py {filename}")


if __name__ == "__main__":
    main()
