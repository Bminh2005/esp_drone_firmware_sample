#!/usr/bin/env python3
"""
Drone test tool - giao tiếp qua UDP với ESP32 drone
Protocol:
  - Gửi lệnh: port 8888, packet 18 bytes (4 floats + armed + calib_req)
  - Nhận telemetry text: port 8889
  - Nhận state binary: port 8890
"""

import socket
import struct
import time
import sys
import signal
import csv
from datetime import datetime
from pathlib import Path
import os

DRONE_IP = os.environ.get("DRONE_IP", "192.168.0.2")
CMD_PORT = 8888
TELEM_PORT = 8889
STATE_PORT = 8890

LOG_DIR = Path.home() / "drone_logs"
LOG_DIR.mkdir(exist_ok=True)

# ========== GLOBAL ==========
running = True
last_cmd = dict(vx=0.0, vy=0.0, yaw=0.0, z=0.0, armed=False, calib=0)

def handle_sigint(sig, frame):
    global running
    print("\n[!] Ctrl+C - DISARM & THOÁT")
    running = False
    send_cmd(armed=False, z=0.0)

signal.signal(signal.SIGINT, handle_sigint)

# ========== SOCKETS ==========
sock_tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
sock_rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
sock_rx.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
sock_rx.bind(("0.0.0.0", TELEM_PORT))
sock_rx.settimeout(0.5)

def send_cmd(vx=0.0, vy=0.0, yaw=0.0, z=0.0, armed=False, calib=0):
    """Gửi lệnh 18-byte tới drone"""
    packet = struct.pack('<4fBB', vx, vy, yaw, z, int(armed), int(calib))
    sock_tx.sendto(packet, (DRONE_IP, CMD_PORT))
    last_cmd.update(vx=vx, vy=vy, yaw=yaw, z=z, armed=armed, calib=calib)

def parse_telem(line):
    """Parse '/*a,b,c,...*/' thành list float"""
    if not (line.startswith("/*") and line.endswith("*/")):
        return None
    try:
        return [float(x) for x in line[2:-2].split(',')]
    except ValueError:
        return None

def land_and_disarm(timeout=8.0):
    """Hạ cánh từ từ: gửi z=0 (armed), chờ drone chạm đất rồi mới disarm.
    Tránh disarm khi drone còn trên không -> rơi bụp."""
    print("  Hạ cánh từ từ...")
    t0 = time.time()
    while time.time() - t0 < timeout and running:
        send_cmd(armed=True, z=0.0)
        try:
            data, _ = sock_rx.recvfrom(512)
            line = data.decode('ascii', errors='ignore').strip()
            vals = parse_telem(line)
            if vals and len(vals) >= 5 and vals[4] < 0.05:
                break
        except socket.timeout:
            pass
        time.sleep(0.02)
    print("  [LAND] Đã chạm đất → DISARM")
    for _ in range(20):
        send_cmd(armed=False, z=0.0)
        time.sleep(0.02)

# Telemetry fields (24 giá trị theo thứ tự firmware)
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
    "x", "y"
]

# ========== TEST 1: STATIC GYRO ==========
def test_static(duration=10.0, motor_percent=0):
    print(f"\n=== TEST STATIC: motor={motor_percent}%, {duration}s ===")
    filename = LOG_DIR / f"static_{motor_percent}pct_{datetime.now():%H%M%S}.csv"
    
    with open(filename, 'w', newline='') as f:
        writer = csv.writer(f)
        writer.writerow(["t"] + FIELDS)
        
        # Gửi lệnh motor (giả lập qua thrust bằng cách... 
        # CHÚ Ý: firmware hiện tại không có lệnh motor trực tiếp, 
        # chỉ qua thrust trong armed + z_target. Dùng hack: gửi armed + z_target rất nhỏ
        # HOẶC test với motor=0 để đo baseline
        if motor_percent > 0:
            print(f"  [!] Firmware hiện tại không có lệnh motor test trực tiếp")
            print(f"  [i] Test với motor=0 (baseline IMU)")
        
        t0 = time.time()
        while time.time() - t0 < duration and running:
            send_cmd(armed=False)  # disarm, không motor chạy
            
            try:
                data, _ = sock_rx.recvfrom(512)
                line = data.decode('ascii', errors='ignore').strip()
                vals = parse_telem(line)
                if vals and len(vals) >= 24:
                    t = time.time() - t0
                    writer.writerow([t] + vals)
                    if int(t * 10) % 5 == 0:  # in mỗi 0.5s
                        print(f"  t={t:.1f}s gx={vals[14]:.2f} gy={vals[15]:.2f} gz={vals[16]:.2f} °/s")
            except socket.timeout:
                pass
            time.sleep(0.05)
    
    print(f"[OK] Log: {filename}")
    return filename

# ========== TEST 2: HOVER ==========
def test_hover(target_z=0.5, duration=30.0):
    print(f"\n=== TEST HOVER: z={target_z}m, {duration}s ===")
    filename = LOG_DIR / f"hover_z{int(target_z*100)}cm_{datetime.now():%H%M%S}.csv"
    
    with open(filename, 'w', newline='') as f:
        writer = csv.writer(f)
        writer.writerow(["t"] + FIELDS)
        
        # Bước 1: ARM
        print("  [1/3] ARM...")
        for _ in range(20):
            send_cmd(armed=True, z=0.0)
            time.sleep(0.02)
        
        # Bước 2: Takeoff
        print(f"  [2/3] Takeoff lên {target_z}m...")
        t0 = time.time()
        while time.time() - t0 < duration and running:
            send_cmd(armed=True, z=target_z)
            try:
                data, _ = sock_rx.recvfrom(512)
                line = data.decode('ascii', errors='ignore').strip()
                vals = parse_telem(line)
                if vals and len(vals) >= 24:
                    t = time.time() - t0
                    writer.writerow([t] + vals)
                    print(f"  t={t:.2f}s z={vals[4]:.2f} roll={vals[0]:.1f} pitch={vals[1]:.1f} "
                          f"m=[{vals[20]:.0f},{vals[21]:.0f},{vals[22]:.0f},{vals[23]:.0f}]%")
            except socket.timeout:
                pass
            time.sleep(0.05)
        
        # Bước 3: Hạ cánh
        print("  [3/3] Hạ cánh + DISARM...")
        land_and_disarm()
    
    print(f"[OK] Log: {filename}")
    return filename

# ========== TEST 3: ALT HOLD ==========
def test_alt_hold(target_z=0.5, duration=8.0):
    """Test takeoff ổn định + giữ độ cao (đã bật pos hold)"""
    print(f"\n=== TEST ALT HOLD: z={target_z}m, {duration}s ===")
    filename = LOG_DIR / f"althold_{datetime.now():%H%M%S}.csv"
    
    with open(filename, 'w', newline='') as f:
        writer = csv.writer(f)
        writer.writerow(["t", "z_target", "z_state", "vz", "u_z"] + FIELDS)
        
        # ARM
        for _ in range(20):
            send_cmd(armed=True, z=0.0); time.sleep(0.02)
        
        # Takeoff
        print(f"  Takeoff lên {target_z}m...")
        t0 = time.time()
        while time.time() - t0 < duration and running:
            send_cmd(armed=True, z=target_z)
            try:
                data, _ = sock_rx.recvfrom(512)
                line = data.decode('ascii', errors='ignore').strip()
                vals = parse_telem(line)
                if vals and len(vals) >= 24:
                    t = time.time() - t0
                    writer.writerow([t, target_z, vals[4], 0, vals[5]] + vals)
            except socket.timeout:
                pass
            time.sleep(0.05)
        
        # Hạ + disarm
        land_and_disarm()
    
    print(f"[OK] Log: {filename}")
    return filename

# ========== TEST 4: POS HOLD ==========
def test_pos_hold(target_z=0.5, duration=10.0):
    """Bay lên, giữ vị trí, đẩy ngang nhẹ để test có về vị trí không"""
    print(f"\n=== TEST POS HOLD: z={target_z}m, {duration}s ===")
    filename = LOG_DIR / f"poshold_{datetime.now():%H%M%S}.csv"
    
    with open(filename, 'w', newline='') as f:
        writer = csv.writer(f)
        writer.writerow(["t", "vx_target", "vy_target"] + FIELDS)
        
        # ARM + takeoff
        for _ in range(20):
            send_cmd(armed=True, z=0.0); time.sleep(0.02)
        
        t0 = time.time()
        phase = "takeoff"
        while time.time() - t0 < duration and running:
            t = time.time() - t0
            
            # Phase 1: takeoff 2s
            if t < 2.0:
                vx, vy = 0.0, 0.0
                phase = "takeoff"
            # Phase 2: giữ yên 3s
            elif t < 5.0:
                vx, vy = 0.0, 0.0
                phase = "hold"
            # Phase 3: đẩy +x 0.3 m/s trong 1s
            elif t < 6.0:
                vx, vy = 0.3, 0.0
                phase = "push_x"
            # Phase 4: thả về 0, xem có dừng không
            else:
                vx, vy = 0.0, 0.0
                phase = "release"
            
            send_cmd(armed=True, z=target_z, vx=vx, vy=vy)
            
            try:
                data, _ = sock_rx.recvfrom(512)
                line = data.decode('ascii', errors='ignore').strip()
                vals = parse_telem(line)
                if vals and len(vals) >= 24:
                    writer.writerow([t, vx, vy] + vals)
                    if int(t*10) % 5 == 0:
                        print(f"  t={t:.1f}s [{phase}] x={vals[0]:.0f} y={vals[1]:.0f} "
                              f"vx={vals[6]:.2f} vy={vals[7]:.2f} z={vals[4]:.2f}")
            except socket.timeout:
                pass
            time.sleep(0.05)
        
        # Hạ + disarm
        land_and_disarm()
    
    print(f"[OK] Log: {filename}")
    return filename

# ========== PHÂN TÍCH LOG ==========
def analyze(filename):
    import numpy as np
    print(f"\n=== PHÂN TÍCH: {filename.name} ===")
    
    with open(filename) as f:
        reader = csv.reader(f)
        header = next(reader)
        data = list(reader)
    
    if not data:
        print("  [!] File rỗng"); return
    
    arr = np.array([[float(x) if x else 0 for x in row] for row in data])
    
    # Tìm cột
    cols = {name: i for i, name in enumerate(header)}
    
    print(f"  Số mẫu: {len(arr)}")
    print(f"  Thời gian: {arr[-1,0] - arr[0,0]:.1f}s")
    
    # Gyro
    for axis in ['gx', 'gy', 'gz']:
        if axis in cols:
            v = arr[:, cols[axis]]
            print(f"  {axis}: mean={v.mean():+.2f} std={v.std():.2f} max={np.abs(v).max():.2f} °/s")
    
    # Attitude
    if 'roll' in cols:
        roll = arr[:, cols['roll']]
        pitch = arr[:, cols['pitch']]
        print(f"  roll: std={roll.std():.2f} max_abs={np.abs(roll).max():.2f} °")
        print(f"  pitch: std={pitch.std():.2f} max_abs={np.abs(pitch).max():.2f} °")
    
    # Altitude
    if 'z_state' in cols:
        z = arr[:, cols['z_state']]
        print(f"  z: std={z.std()*100:.1f}cm range={z.max()-z.min():.1f}m")

# ========== CLI ==========
if __name__ == "__main__":
    if len(sys.argv) < 2:
        print("Dùng: python3 drone_test.py <command>")
        print("  static      - Test IMU tĩnh (motor off)")
        print("  hover 50    - Hover 50cm")
        print("  althold 50  - Alt hold 50cm")
        print("  poshold 50  - Pos hold 50cm")
        print("  analyze <file.csv>")
        sys.exit(1)
    
    cmd = sys.argv[1]
    
    if cmd == "static":
        f = test_static(duration=10.0)
        analyze(f)
    elif cmd == "hover":
        z = float(sys.argv[2]) / 100 if len(sys.argv) > 2 else 0.5
        f = test_hover(target_z=z)
        analyze(f)
    elif cmd == "althold":
        z = float(sys.argv[2]) / 100 if len(sys.argv) > 2 else 0.5
        f = test_alt_hold(target_z=z)
        analyze(f)
    elif cmd == "poshold":
        z = float(sys.argv[2]) / 100 if len(sys.argv) > 2 else 0.5
        f = test_pos_hold(target_z=z)
        analyze(f)
    elif cmd == "analyze":
        from pathlib import Path
        analyze(Path(sys.argv[2]))
