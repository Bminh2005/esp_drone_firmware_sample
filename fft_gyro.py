#!/usr/bin/env python3
"""FFT phổ nhiễu gyro từ file rawlog.py — xác định tần số nhiễu motor/cánh quạt.

Dùng:
  python3 fft_gyro.py ~/drone_logs/raw_123456.csv
  python3 fft_gyro.py raw.csv --min-thr 0.1      # chỉ lấy đoạn motor chạy
  python3 fft_gyro.py raw.csv --outdir plots

Xuất: <outdir>/fft_<stem>.png (PSD 3 trục + spectrogram vs thời gian)
In: top peak mỗi trục (Hz), fs, Nyquist, cảnh báo alias.
"""
import argparse
import os
import sys

import numpy as np
import pandas as pd
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

FS_DEFAULT = 250.0
NYQUIST = FS_DEFAULT / 2.0


def welch(x, fs, nperseg=1024, overlap=0.5):
    x = np.asarray(x, dtype=float)
    step = max(1, int(nperseg * (1 - overlap)))
    if len(x) < nperseg:
        nperseg = len(x)
        step = nperseg
    win = np.hanning(nperseg)
    wsum = (win ** 2).sum()
    nseg = 1 + (len(x) - nperseg) // step
    acc = None
    for i in range(nseg):
        seg = x[i * step:i * step + nperseg]
        S = np.fft.rfft(seg * win)
        P = (np.abs(S) ** 2) / (wsum * fs)
        acc = P if acc is None else acc + P
    P = acc / max(1, nseg) * 2.0
    f = np.fft.rfftfreq(nperseg, 1.0 / fs)
    return f, P


def top_peaks(f, p, fmin=1.0, n=6):
    idx = np.where(f >= fmin)[0]
    if len(idx) < 3:
        return []
    peaks = []
    for i in idx[1:-1]:
        if p[i] > p[i - 1] and p[i] > p[i + 1]:
            peaks.append((float(f[i]), float(p[i])))
    peaks.sort(key=lambda t: -t[1])
    return peaks[:n]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("csv")
    ap.add_argument("--min-thr", type=float, default=0.0,
                    help="chỉ phân tích mẫu có throttle >= giá trị này")
    ap.add_argument("--max-thr", type=float, default=1.0)
    ap.add_argument("--outdir", default="plots")
    ap.add_argument("--nperseg", type=int, default=1024)
    args = ap.parse_args()

    df = pd.read_csv(args.csv)
    if "thr" not in df.columns:
        print("Lỗi: CSV thiếu cột 'thr'. Dùng file do rawlog.py tạo.")
        sys.exit(1)
    if len(df) == 0:
        print(f"LỖI: {args.csv} rỗng (chỉ có header) — chưa nhận được dữ liệu raw.")
        print("Kiểm tra lần lượt:")
        print("  1) Đã flash firmware CÓ raw stream (port 8891) chưa?")
        print("  2) DRONE_IP đúng chưa? STA=192.168.0.2 / AP=192.168.4.1")
        print("     AP: export DRONE_IP=192.168.4.1")
        print("  3) PC cùng mạng drone? thử: python3 debug.py")
        print("  4) Chạy rawlog.py, xem có in 'n=...' mỗi giây và dòng [OK] ... không")
        sys.exit(1)

    # Thời gian từ t_us của drone (µs) → fs thực
    t_us = df["t_us"].values.astype(np.int64)
    dt_us = np.median(np.diff(t_us))
    fs = 1e6 / dt_us if dt_us > 0 else FS_DEFAULT
    fs = float(np.clip(fs, 50.0, 2000.0))
    print(f"File: {args.csv}")
    print(f"Mẫu: {len(df)}  fs≈{fs:.1f}Hz  Nyquist={fs/2:.1f}Hz  "
          f"thời lượng={df['t'].iloc[-1]:.1f}s")

    mask = (df["thr"].values >= args.min_thr) & (df["thr"].values <= args.max_thr)
    if mask.sum() < 256:
        print(f"[!] Chỉ {mask.sum()} mẫu thỏa throttle — bỏ lọc throttle")
        mask = np.ones(len(df), dtype=bool)
    data = df[mask]
    print(f"Đoạn phân tích: {len(data)} mẫu, "
          f"thr mean={data['thr'].mean():.3f}")

    os.makedirs(args.outdir, exist_ok=True)
    stem = os.path.splitext(os.path.basename(args.csv))[0]
    out = os.path.join(args.outdir, f"fft_{stem}.png")

    fig, axes = plt.subplots(2, 2, figsize=(14, 9))
    colors = {"gx": "#1f77b4", "gy": "#d62728", "gz": "#2ca02c"}

    for ax, key in zip(axes[0], ["gx", "gy", "gz"]):
        x = data[key].values - np.mean(data[key].values)
        f, P = welch(x, fs, nperseg=args.nperseg)
        ax.semilogy(f, P, color=colors[key])
        ax.set_title(f"{key} PSD  (std={np.std(x):.1f} °/s)")
        ax.set_xlabel("Hz")
        ax.set_ylabel("°/s²/Hz")
        ax.grid(True, which="both", alpha=0.3)
        ax.set_xlim(0, min(fs / 2, 130))
        peaks = top_peaks(f, P, fmin=2.0)
        for fp, Pp in peaks[:4]:
            ax.axvline(fp, color="k", alpha=0.15, lw=0.8)
        print(f"\n{key}: std={np.std(x):.2f}°/s  peaks:")
        for fp, Pp in peaks:
            print(f"    {fp:7.2f} Hz   P={Pp:.2e}")

    # Spectrogram thô của gz/gy theo thời gian (nếu muốn xem alias/throttle)
    ax = axes[1][0]
    y = data["gy"].values - np.mean(data["gy"].values)
    if len(y) >= 512:
        nfft = 256
        hop = 64
        nseg = 1 + (len(y) - nfft) // hop
        S = np.zeros((nfft // 2 + 1, nseg))
        w = np.hanning(nfft)
        for i in range(nseg):
            seg = y[i * hop:i * hop + nfft] * w
            S[:, i] = np.abs(np.fft.rfft(seg))
        f2 = np.fft.rfftfreq(nfft, 1 / fs)
        tt = data["t"].values[:len(y)][:nseg]
        im = ax.pcolormesh(tt, f2, 20 * np.log10(S + 1e-12),
                           shading="auto", cmap="magma")
        ax.set_title("Spectrogram gy (dB)")
        ax.set_ylim(0, min(fs / 2, 125))
        fig.colorbar(im, ax=ax)
    else:
        ax.text(0.5, 0.5, "ít mẫu", ha="center", va="center")
    ax = axes[1][1]
    ax.plot(data["t"].values, data["thr"].values, color="gray", lw=0.8)
    ax.set_title("Throttle (trung bình 4 motor)")
    ax.set_xlabel("t (s)")
    ax.set_ylabel("0..1")
    ax.grid(True, alpha=0.3)

    fig.tight_layout()
    fig.savefig(out, dpi=120)
    print(f"\nĐã lưu: {out}")
    print(f"Nyquist = {fs/2:.1f} Hz → nhiễu trên {fs/2:.1f}Hz bị alias. "
          f"Nếu thấy peak lạ, kiểm tra lại tần số motor thực.")


if __name__ == "__main__":
    main()
