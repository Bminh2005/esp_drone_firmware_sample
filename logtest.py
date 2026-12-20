# debug_telem.py
import socket, time
import os

DRONE_IP = os.environ.get("DRONE_IP", "192.168.0.2")

sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
sock.bind(("0.0.0.0", 8889))
sock.settimeout(3)

# Gửi lệnh armed (18-byte) để trigger firmware gửi telemetry
import struct
tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
pkt = struct.pack('<4fBB', 0, 0, 0, 0, 1, 0)  # armed=True, z=0
for _ in range(30):
    tx.sendto(pkt, (DRONE_IP, 8888))
    time.sleep(0.02)

print("Đã gửi lệnh ARM. Đang chờ telemetry trong 3s...")

count = 0
t0 = time.time()
while time.time() - t0 < 3:
    try:
        data, addr = sock.recvfrom(512)
        count += 1
        line = data.decode('ascii', errors='ignore').strip()
        print(f"[{count}] {line[:80]}...")
    except socket.timeout:
        pass

# Disarm
pkt = struct.pack('<4fBB', 0, 0, 0, 0, 0, 0)
for _ in range(20):
    tx.sendto(pkt, (DRONE_IP, 8888))
    time.sleep(0.02)

print(f"\nNhận được {count} packet trong 3s")