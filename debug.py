#!/usr/bin/env python3
"""Debug từng layer - chạy để tìm chính xác lỗi ở đâu"""
import socket, struct, time

DRONE_IP = os.environ.get("DRONE_IP", "192.168.0.2")
CMD_PORT = 8888
STATE_PORT = 8890

print("=" * 60)
print("STEP 1: Kiểm tra kết nối WiFi")
print("=" * 60)
import subprocess
import os
result = subprocess.run(["ping", "-c", "2", "-W", "1", DRONE_IP],
                       capture_output=True, text=True)
if result.returncode != 0:
    print(f"[FAIL] Không ping được {DRONE_IP}")
    print(result.stdout)
    print(result.stderr)
    exit(1)
print(f"[OK] Ping {DRONE_IP} thành công")

print("\n" + "=" * 60)
print("STEP 2: Bind port 8890")
print("=" * 60)
sock_rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
sock_rx.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
try:
    sock_rx.bind(("0.0.0.0", STATE_PORT))
    print(f"[OK] Bound port {STATE_PORT}")
except Exception as e:
    print(f"[FAIL] Bind port {STATE_PORT}: {e}")
    exit(1)
sock_rx.settimeout(2)

print("\n" + "=" * 60)
print("STEP 3: Thử nhận packet binary KHÔNG gửi lệnh (2s)")
print("=" * 60)
print("(Nếu firmware có task streamer riêng, phải nhận ngay)")
try:
    data, addr = sock_rx.recvfrom(256)
    print(f"[OK] Nhận ngay {len(data)} bytes từ {addr}")
    has_streamer = True
except socket.timeout:
    print("[i] Không nhận gì (có thể chưa gửi lệnh 24-byte)")
    has_streamer = False

print("\n" + "=" * 60)
print("STEP 4: Gửi lệnh 24-byte để trigger s_client_connected")
print("=" * 60)
sock_tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
pkt = struct.pack('<4fBBxxf', 0,0,0,0, 0x02, 0, 0.15)
# Gửi 10 lần trong 1s
for _ in range(10):
    sock_tx.sendto(pkt, (DRONE_IP, CMD_PORT))
    time.sleep(0.1)
print(f"[OK] Đã gửi 10 lệnh 24-byte tới {DRONE_IP}:{CMD_PORT}")

print("\n" + "=" * 60)
print("STEP 5: Nhận packet binary sau khi gửi lệnh (2s)")
print("=" * 60)
count = 0
size_set = set()
t0 = time.time()
while time.time() - t0 < 2.0:
    try:
        data, addr = sock_rx.recvfrom(256)
        count += 1
        size_set.add(len(data))
        if count <= 3:
            print(f"  Packet #{count}: {len(data)} bytes từ {addr}")
    except socket.timeout:
        pass

print(f"\n[KẾT QUẢ] {count} packet trong 2s")
if count == 0:
    print("[FAIL] Không có packet binary")
    print("\nCần kiểm tra:")
    print("  1. Firmware có task 'udp_state_streamer_task' chưa?")
    print("  2. Task có được tạo trong app_main chưa?")
    print("  3. Firmware build mới nhất đã flash chưa?")
elif 64 not in size_set:
    print(f"[FAIL] Nhận packet size {size_set}, không phải 64")
    print("→ Kiểm tra sizeof(uav_state_t) trong serial log")
else:
    print(f"[OK] Nhận packet 64 bytes → {count/2:.0f}Hz")
    print(f"  Size các packet: {size_set}")

print("\n" + "=" * 60)
print("STEP 6: Test parse struct")
print("=" * 60)
if count > 0:
    sock_rx.settimeout(1)
    try:
        data, _ = sock_rx.recvfrom(256)
        if len(data) == 64:
            FMT = '<15fHB?'
            FIELDS = ['roll','pitch','yaw','roll_deg','pitch_deg','yaw_deg',
                     'gyro_x','gyro_y','gyro_z','x','y','z','vx','vy','vz',
                     'dist_mm','squal','is_initialized']
            vals = struct.unpack(FMT, data)
            state = dict(zip(FIELDS, vals))
            print(f"[OK] Parse thành công:")
            print(f"  roll={state['roll_deg']:.2f}° pitch={state['pitch_deg']:.2f}°")
            print(f"  gyro_x={state['gyro_x']*57.3:.2f}°/s (raw rad/s)")
            print(f"  z={state['z']*100:.1f}cm dist_mm={state['dist_mm']}")
            print(f"  initialized={state['is_initialized']}")
    except socket.timeout:
        print("[!] Không nhận thêm được packet")