#!/usr/bin/env python3
"""Compare angular-rate tracking of two controllers on the excitation maneuver.

Takes two ULogs flown with scripts/maneuvers/excite.py, aligns each axis on its first
3-2-1-1 input, overlays rate and setpoint, and prints per-axis RMS tracking error and
the torque noise in steady hover.

    python3 scripts/compare_tracking.py runs/excite_pid/excite_pid.ulg runs/excite_indi/excite_indi.ulg \
            --labels PID INDI -o figures/02_rate_tracking_pid_vs_indi.png
"""
import argparse
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from pyulog import ULog

AXES = ["roll", "pitch", "yaw"]
WINDOW = (-0.3, 2.0)       # s around the start of each 3-2-1-1


def get(u, name):
    return [d for d in u.data_list if d.name == name][0].data


def load(path):
    u = ULog(path)
    av, sp = get(u, "vehicle_angular_velocity"), get(u, "vehicle_rates_setpoint")
    ts, lp = get(u, "vehicle_torque_setpoint"), get(u, "vehicle_local_position")
    t = av["timestamp"] * 1e-6
    w = np.stack([av[f"xyz[{i}]"] for i in range(3)], 1)
    tsp = sp["timestamp"] * 1e-6
    wsp_raw = np.stack([sp[k] for k in AXES], 1)
    idx = np.clip(np.searchsorted(tsp, t, side="right") - 1, 0, None)
    wsp = wsp_raw[idx]
    tq = np.stack([ts[f"xyz[{i}]"] for i in range(3)], 1)
    alt_t = np.interp(ts["timestamp"] * 1e-6, lp["timestamp"] * 1e-6, -lp["z"])
    return t, w, wsp, tq, alt_t


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("logs", nargs=2)
    ap.add_argument("--labels", nargs=2, default=["A", "B"])
    ap.add_argument("-o", "--out", default="figures/rate_tracking.png")
    a = ap.parse_args()

    fig, ax = plt.subplots(1, 3, figsize=(14, 4.2))
    print(f"{'':8s}" + "".join(f"{lbl + ' ' + k:>16s}" for lbl in a.labels for k in AXES))
    rms_rows, noise_rows = [], []
    for path, lbl, col in zip(a.logs, a.labels, ["C0", "C1"]):
        t, w, wsp, tq, alt_t = load(path)
        rms, noise = [], []
        for k in range(3):
            start = t[np.argmax(np.abs(wsp[:, k]) > 0.3)]
            m = (t > start + WINDOW[0]) & (t < start + WINDOW[1])
            tt = t[m] - start
            ax[k].plot(tt, np.degrees(wsp[m, k]), color=col, ls=":", lw=1.2)
            ax[k].plot(tt, np.degrees(w[m, k]), color=col, lw=1.4, label=lbl)
            rms.append(np.degrees(np.sqrt(np.mean((w[m, k] - wsp[m, k]) ** 2))))
            # torque noise in steady hover before the maneuver (high-passed std)
            h = (alt_t > 4.5)
            seg = tq[h, k][:500]
            noise.append(np.std(seg - np.convolve(seg, np.ones(25) / 25, "same")))
        rms_rows.append(rms)
        noise_rows.append(noise)
    print("rate RMS error [deg/s] (first 3-2-1-1 per axis)")
    for lbl, r in zip(a.labels, rms_rows):
        print(f"  {lbl:6s} roll {r[0]:6.2f}  pitch {r[1]:6.2f}  yaw {r[2]:6.2f}")
    print("hover torque noise (std of high-passed normalized torque)")
    for lbl, n in zip(a.labels, noise_rows):
        print(f"  {lbl:6s} roll {n[0]:.4f}  pitch {n[1]:.4f}  yaw {n[2]:.4f}")

    for k in range(3):
        ax[k].set_title(f"{AXES[k]} rate  (dotted: setpoint)")
        ax[k].set_xlabel("time since input start [s]")
        ax[k].grid(alpha=0.3)
        txt = "\n".join(f"{lbl}: RMS {r[k]:.1f} deg/s" for lbl, r in zip(a.labels, rms_rows))
        ax[k].text(0.98, 0.04, txt, transform=ax[k].transAxes, ha="right", va="bottom", fontsize=8,
                   bbox=dict(fc="white", ec="0.8"))
    ax[0].set_ylabel("deg/s")
    ax[0].legend(loc="upper right", fontsize=8)
    fig.suptitle("PX4 SIH quadx: 3-2-1-1 rate inputs, stock PID vs INDI")
    fig.tight_layout()
    os.makedirs(os.path.dirname(a.out) or ".", exist_ok=True)
    fig.savefig(a.out, dpi=110)
    print(a.out)


if __name__ == "__main__":
    main()
