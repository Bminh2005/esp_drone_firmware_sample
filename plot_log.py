#!/usr/bin/env python3
"""
plot_log.py — Vẽ biểu đồ tuning từ file CSV telemetry của drone.

Cách dùng:
    python3 plot_log.py                      # tự lấy log mới nhất trong ~/drone_logs
    python3 plot_log.py path/to/log.csv      # chỉ định file
    python3 plot_log.py log.csv --outdir plots

Sinh ra (trong --outdir, mặc định ./plots):
    <stem>_rate.png       2x2: gx/tgt_rate_roll, gy/tgt_rate_pitch, gz, yaw
    <stem>_altitude.png   1x2: z_state vs z_tgt, u_z
    <stem>_attitude.png   1x2: roll vs tgt_roll, pitch vs tgt_pitch
    <stem>_errors.png     1x2: attitude error, rate error
    <stem>_motors.png     2x1: m1..m4, trung bình + đường clamp
    <stem>_sensors.png    1x2: dist_mm, squal
Và in bảng tóm tắt + chẩn đoán tự động.
"""

import argparse
import glob
import os
import sys
from pathlib import Path

# Matplotlib cache vào workspace (tránh cảnh báo ~/.config không ghi được)
os.environ.setdefault("MPLCONFIGDIR", str(Path(__file__).resolve().parent / ".mplcache"))

import numpy as np
import pandas as pd
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

LOG_DIR = Path.home() / "drone_logs"

# Ngưỡng cảnh báo (theo kinh nghiệm tuning drone này)
TH_Z_STD = 0.08
TH_ATT_STD = 3.0
TH_RATE_STD = 40.0
TH_YAW_DRIFT = 10.0
TH_MOTOR_SAT_PCT = 10.0
TH_SQUAL = 15.0
MOTOR_CLAMP_PCT = 90.0  # MAX_MOTOR_PWM trong flight_control.h

C_REAL = "#1f77b4"
C_TGT = "#d62728"


# ---------------------------------------------------------------- helpers
def latest_log() -> Path | None:
    files = sorted(glob.glob(str(LOG_DIR / "*.csv")), key=os.path.getmtime)
    return Path(files[-1]) if files else None


def load(path: Path) -> pd.DataFrame:
    df = pd.read_csv(path)
    for c in df.columns:
        df[c] = pd.to_numeric(df[c], errors="coerce")
    return df


def col(df, name):
    return df[name].to_numpy(dtype=float) if name in df.columns else None


def flight_mask(df):
    z = col(df, "z_state")
    if z is None:
        return np.ones(len(df), dtype=bool)
    return z > 0.08


def _save(fig, outdir: Path, stem: str, suffix: str) -> Path:
    p = outdir / f"{stem}_{suffix}.png"
    fig.tight_layout()
    fig.savefig(p, dpi=100)
    plt.close(fig)
    return p


def _lines(ax, df, ys, labels, colors, styles):
    for y, lab, c, s in zip(ys, labels, colors, styles):
        a = col(df, y)
        if a is not None:
            ax.plot(df["t"], a, color=c, linestyle=s, label=lab, linewidth=1.2)
    ax.grid(True, alpha=0.3)
    ax.set_xlabel("t [s]")
    if any(col(df, y) is not None for y in ys):
        ax.legend(loc="upper right", fontsize=8)


# ---------------------------------------------------------------- figures
def fig_rate(df, stem, outdir):
    t = col(df, "t")
    gx, gy, gz = col(df, "gx"), col(df, "gy"), col(df, "gz")
    if t is None or (gx is None and gy is None and gz is None):
        return None
    fig, axs = plt.subplots(2, 2, figsize=(16, 8.5))
    titles = [("gx", "tgt_rate_roll", "roll rate [°/s]"),
              ("gy", "tgt_rate_pitch", "pitch rate [°/s]")]
    for ax, (real, tgt, ylab) in zip(axs.ravel()[:2], titles):
        _lines(ax, df, [real, tgt], [real, tgt], [C_REAL, C_TGT], ["-", "--"])
        ax.set_ylabel(ylab)
        ax.set_title(f"{real} vs {tgt}")
    ax = axs[1, 0]
    _lines(ax, df, ["gz"], ["gz"], [C_REAL], ["-"])
    ax.set_ylabel("yaw rate [°/s]")
    ax.set_title("gz")
    ax = axs[1, 1]
    _lines(ax, df, ["yaw"], ["yaw"], [C_REAL], ["-"])
    ax.set_ylabel("yaw angle [deg]")
    ax.set_title("yaw")
    fig.suptitle(f"{stem} — RATE (vòng trong)  [fs≈{_fs(df):.0f} Hz]")
    return _save(fig, outdir, stem, "rate")


def fig_altitude(df, stem, outdir):
    if col(df, "z_state") is None and col(df, "u_z") is None and col(df, "vz") is None:
        return None
    panels = [("z_state", "Altitude [m]", "z_state vs z_tgt", [("z_state",C_REAL,"-"),("z_tgt",C_TGT,"--")]),
              ("u_z", "u_z", "Thrust command", [("u_z","#2ca02c","-")]),
              ("vz", "vz [m/s]", "vz (EKF)", [("vz","#e377c2","-")])]
    panels = [p for p in panels if col(df, p[0]) is not None or (p[0]=="z_state" and col(df,"z_tgt") is not None)]
    fig, axs = plt.subplots(1, len(panels), figsize=(16, 4.3), squeeze=False)
    for ax, (c0, ylab, title, series) in zip(axs[0], panels):
        _lines(ax, df, [s[0] for s in series], [s[0] for s in series], [s[1] for s in series], [s[2] for s in series])
        ax.set_ylabel(ylab)
        ax.set_title(title)
    fig.suptitle(f"{stem} — ALTITUDE")
    return _save(fig, outdir, stem, "altitude")


def fig_attitude(df, stem, outdir):
    if col(df, "roll") is None and col(df, "pitch") is None:
        return None
    fig, axs = plt.subplots(1, 2, figsize=(16, 4.3))
    for ax, (real, tgt, ylab) in zip(axs, [("roll", "tgt_roll", "roll [deg]"),
                                           ("pitch", "tgt_pitch", "pitch [deg]")]):
        _lines(ax, df, [real, tgt], ["actual", "target"], [C_REAL, C_TGT], ["-", "--"])
        ax.set_ylabel(ylab)
        ax.set_title(f"{real} actual vs target")
    fig.suptitle(f"{stem} — ATTITUDE (vòng ngoài)")
    return _save(fig, outdir, stem, "attitude")


def fig_errors(df, stem, outdir):
    roll, pitch = col(df, "roll"), col(df, "pitch")
    tgt_r, tgt_p = col(df, "tgt_roll"), col(df, "tgt_pitch")
    gx, gy = col(df, "gx"), col(df, "gy")
    trr, trp = col(df, "tgt_rate_roll"), col(df, "tgt_rate_pitch")
    if roll is None or tgt_r is None:
        return None
    fig, axs = plt.subplots(1, 2, figsize=(16, 4.3))
    ax = axs[0]
    if tgt_r is not None and roll is not None:
        ax.plot(df["t"], tgt_r - roll, color=C_TGT, label="roll err")
    if tgt_p is not None and pitch is not None:
        ax.plot(df["t"], tgt_p - pitch, color=C_REAL, label="pitch err")
    ax.set_ylabel("Attitude err [deg]")
    ax.set_title("Attitude error")
    ax.grid(True, alpha=0.3)
    ax.legend(loc="upper right", fontsize=8)
    ax = axs[1]
    if trr is not None and gx is not None:
        ax.plot(df["t"], trr - gx, color=C_TGT, label="roll-rate err")
    if trp is not None and gy is not None:
        ax.plot(df["t"], trp - gy, color=C_REAL, label="pitch-rate err")
    ax.set_ylabel("Rate err [°/s]")
    ax.set_title("Rate error")
    ax.grid(True, alpha=0.3)
    ax.legend(loc="upper right", fontsize=8)
    fig.suptitle(f"{stem} — TRACKING ERRORS")
    return _save(fig, outdir, stem, "errors")


def fig_motors(df, stem, outdir):
    ms = [col(df, n) for n in ("m1", "m2", "m3", "m4")]
    if all(m is None for m in ms):
        return None
    valid = [m for m in ms if m is not None]
    fig, axs = plt.subplots(2, 1, figsize=(16, 6))
    ax = axs[0]
    for m, lab in zip(valid, ["m1", "m2", "m3", "m4"]):
        ax.plot(df["t"], m, label=lab, linewidth=1.1)
    ax.axhline(MOTOR_CLAMP_PCT, color="k", linestyle=":", alpha=0.6, label=f"clamp {MOTOR_CLAMP_PCT:.0f}%")
    ax.set_ylabel("PWM [%]")
    ax.set_title("Motor outputs")
    ax.grid(True, alpha=0.3)
    ax.legend(loc="upper right", fontsize=8, ncol=3)
    ax = axs[1]
    if valid:
        avg = np.mean(np.vstack(valid), axis=0)
        ax.plot(df["t"], avg, color="k", label="avg")
    ax.set_ylabel("avg PWM [%]")
    ax.set_xlabel("t [s]")
    ax.set_title("Trung bình + mức bão hòa")
    ax.grid(True, alpha=0.3)
    ax.legend(loc="upper right", fontsize=8)
    fig.suptitle(f"{stem} — MOTORS")
    return _save(fig, outdir, stem, "motors")


def fig_sensors(df, stem, outdir):
    panels = [(c, y, col_, title)
              for c, y, col_, title in (
                  ("dist_mm", "ToF [mm]", "#ff7f0e", "dist_mm"),
                  ("squal", "squal", "#9467bd", "Optical flow quality"),
                  ("vbat", "Vbat [V]", "#8c564b", "Battery voltage"),
              ) if col(df, c) is not None]
    if not panels:
        return None
    fig, axs = plt.subplots(1, len(panels), figsize=(16, 4.3), squeeze=False)
    for ax, (c, ylab, color, title) in zip(axs[0], panels):
        _lines(ax, df, [c], [c], [color], ["-"])
        ax.set_ylabel(ylab)
        ax.set_title(title)
    fig.suptitle(f"{stem} — SENSORS")
    return _save(fig, outdir, stem, "sensors")


def _fs(df) -> float:
    t = col(df, "t")
    if t is None or len(t) < 3:
        return 0.0
    dt = np.median(np.diff(t))
    return 1.0 / dt if dt > 0 else 0.0


# ---------------------------------------------------------------- summary
def print_summary(df, path, outs):
    t = col(df, "t")
    z, roll, pitch = col(df, "z_state"), col(df, "roll"), col(df, "pitch")
    gx, gy, gz = col(df, "gx"), col(df, "gy"), col(df, "gz")
    yaw, uz, vx, vy = col(df, "yaw"), col(df, "u_z"), col(df, "vx"), col(df, "vy")
    sq = col(df, "squal")
    mot = [col(df, n) for n in ("m1", "m2", "m3", "m4")]
    m = flight_mask(df)
    dur = (t[-1] - t[0]) if t is not None and len(t) else 0.0

    print("=" * 72)
    print(f"LOG : {path.name}")
    print(f"     {len(df)} mẫu, {dur:.2f}s, fs≈{_fs(df):.0f}Hz, in-flight={int(m.sum())} mẫu")
    print("=" * 72)

    if z is not None:
        print(f"ALT  : z max={z.max():.2f}  min={z.min():.2f}  mean(z>0.08)={z[m].mean() if m.any() else 0:.2f}  std={z[m].std() if m.sum() > 1 else 0:.3f}")
    if roll is not None and m.any():
        print(f"ATT  : roll {roll[m].mean():+.2f}±{roll[m].std():.2f}   pitch {pitch[m].mean():+.2f}±{pitch[m].std():.2f}")
    if gx is not None and m.any():
        yaw_drift = ((yaw[-1] - yaw[0]) / dur) if yaw is not None and dur > 0 else 0.0
        print(f"RATE : gx std={gx[m].std():.0f}  gy std={gy[m].std():.0f}  gz mean={gz[m].mean():+.1f}  yaw drift={yaw_drift:+.1f}°/s")
    if vx is not None and m.any():
        print(f"DRIFT: vx={vx[m].mean():+.2f}  vy={vy[m].mean():+.2f} m/s")
    if uz is not None and m.any():
        print(f"THR  : u_z {uz[m].min():.2f}..{uz[m].max():.2f}  mean={uz[m].mean():.2f}")
    if mot[0] is not None and m.any():
        sat = np.mean([(np.any(np.vstack([mm[m] for mm in mot if mm is not None]) >= MOTOR_CLAMP_PCT - 0.5, axis=0))])
        print(f"MOTOR: avg={np.mean([mm[m].mean() for mm in mot if mm is not None]):.0f}%  bão hòa={sat*100:.0f}% mẫu  max={max(mm.max() for mm in mot if mm is not None):.0f}%")
    if sq is not None:
        print(f"FLOW : squal min={sq.min():.0f}  max={sq.max():.0f}  mẫu=0: {int(np.sum(sq == 0))}/{len(sq)}")
    vb = col(df, "vbat")
    if vb is not None:
        # Tách điện áp LÚC NGHỈ (pin thật) và LÚC BAY (sụt áp tải)
        mot_pw = [col(df, n) for n in ("m1", "m2", "m3", "m4")]
        if all(m is not None for m in mot_pw):
            avgpwm = np.mean(np.vstack(mot_pw), axis=0)
            idle = avgpwm < 10.0
            fly = avgpwm >= 40.0
        else:
            idle = np.zeros(len(df), bool)
            fly = np.ones(len(df), bool)
        if idle.any() and fly.any():
            sag = vb[idle].mean() - vb[fly].mean()
            print(f"PIN  : nghỉ={vb[idle].mean():.2f}V (pin thật)  |  bay={vb[fly].mean():.2f}V  |  sụt áp tải={sag:.2f}V")
        else:
            print(f"PIN  : {vb.min():.2f}..{vb.max():.2f} V  mean={vb.mean():.2f} V")

    # chẩn đoán
    diag = []
    if z is not None and m.sum() > 2 and z[m].std() > TH_Z_STD:
        diag.append(f"độ cao dao động mạnh (std={z[m].std():.2f} > {TH_Z_STD})")
    if roll is not None and m.sum() > 2 and max(roll[m].std(), pitch[m].std()) > TH_ATT_STD:
        diag.append(f"attitude dao động (std>{TH_ATT_STD}°)")
    if gx is not None and m.sum() > 2 and max(gx[m].std(), gy[m].std()) > TH_RATE_STD:
        diag.append(f"rate limit-cycle (gx/gy std>{TH_RATE_STD:.0f}°/s)")
    if yaw is not None and dur > 0 and abs((yaw[-1] - yaw[0]) / dur) > TH_YAW_DRIFT:
        diag.append("yaw imbalance (hardware)")
    if mot[0] is not None and m.any():
        sat = np.mean([np.any(np.vstack([mm[m] for mm in mot if mm is not None]) >= MOTOR_CLAMP_PCT - 0.5, axis=0)])
        if sat * 100 > TH_MOTOR_SAT_PCT:
            diag.append(f"motor chạm trần ({sat*100:.0f}% mẫu)")
    if sq is not None and sq.max() < TH_SQUAL:
        diag.append("flow kém (squal<15)")
    print("\nCHẨN ĐOÁN:")
    if diag:
        for d in diag:
            print(f"  [!] {d}")
    else:
        print("  [OK] không có dấu hiệu bất thường rõ rệt")
    print("\nẢNH:")
    for p in outs:
        print(f"  {p}")


# ---------------------------------------------------------------- main
def main():
    ap = argparse.ArgumentParser(description="Vẽ biểu đồ tuning từ CSV telemetry")
    ap.add_argument("csv", nargs="?", default=None, help="đường dẫn CSV (mặc định: log mới nhất)")
    ap.add_argument("--outdir", default=str(Path.cwd() / "plots"), help="thư mục ảnh đầu ra")
    ap.add_argument("--no-summary", action="store_true", help="không in tóm tắt")
    args = ap.parse_args()

    path = Path(args.csv) if args.csv else latest_log()
    if path is None or not path.exists():
        print(f"[ERR] Không tìm thấy CSV: {path}", file=sys.stderr)
        sys.exit(1)

    df = load(path)
    if len(df) < 5:
        print(f"[ERR] File quá ngắn ({len(df)} dòng): {path}", file=sys.stderr)
        sys.exit(1)

    outdir = Path(args.outdir)
    outdir.mkdir(parents=True, exist_ok=True)
    stem = path.stem

    outs = []
    for fn in (fig_rate, fig_altitude, fig_attitude, fig_errors, fig_motors, fig_sensors):
        try:
            p = fn(df, stem, outdir)
        except Exception as e:  # panel lỗi không làm hỏng cả script
            print(f"[WARN] {fn.__name__}: {e}", file=sys.stderr)
            p = None
        if p:
            outs.append(p)

    if not args.no_summary:
        print_summary(df, path, outs)
    print(f"\n[OK] {len(outs)} ảnh -> {outdir.resolve()}")


if __name__ == "__main__":
    main()
