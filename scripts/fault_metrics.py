#!/usr/bin/env python3
"""Metrics of the partial rotor-fault sweep (scripts/sweep_eff.sh).

For each runs/eff<NNN>_<ctrl>/ log: the fault time is SIH's "motor N effectiveness" log
message; over the 10 s after it (before the landing command) it computes the peak tilt,
the altitude loss, the peak horizontal deviation from the pre-fault position, the peak
yaw rate, the peak sink rate, and whether the vehicle was lost (below 0.5 m or tilt above 70 deg).
Writes a CSV and a summary figure.

    python3 scripts/fault_metrics.py -o figures/04_partial_fault_sweep.png
"""
import argparse
import csv
import glob
import os
import re

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from pyulog import ULog

WINDOW_S = 10.0


def get(u, name):
    return [d for d in u.data_list if d.name == name][0].data


def metrics(path):
    u = ULog(path)
    t_fault = [m.timestamp for m in u.logged_messages if re.search(r"(^|\] )motor \d effectiveness", m.message)]
    if not t_fault:
        return None
    tf = t_fault[0] * 1e-6
    lp, att = get(u, "vehicle_local_position"), get(u, "vehicle_attitude")
    av = get(u, "vehicle_angular_velocity")
    t = lp["timestamp"] * 1e-6
    pre = (t > tf - 2.0) & (t < tf)
    win = (t >= tf) & (t < tf + WINDOW_S)
    x0, y0, z0 = lp["x"][pre].mean(), lp["y"][pre].mean(), lp["z"][pre].mean()
    alt = -lp["z"]
    alt_loss = (-z0) - alt[win].min()
    horiz = np.hypot(lp["x"][win] - x0, lp["y"][win] - y0).max()

    ta = att["timestamp"] * 1e-6
    q0, q1, q2, q3 = (att[f"q[{i}]"] for i in range(4))
    tilt = np.degrees(np.arccos(np.clip(1 - 2 * (q1**2 + q2**2), -1, 1)))
    wa = (ta >= tf) & (ta < tf + WINDOW_S)
    tv = av["timestamp"] * 1e-6
    wv = (tv >= tf) & (tv < tf + WINDOW_S)
    yaw_rate = np.degrees(np.abs(av["xyz[2]"][wv])).max()
    sink_max = lp["vz"][win].max()          # NED: positive down
    lost = bool(alt[win].min() < 0.5 or tilt[wa].max() > 70)
    return dict(tilt_max=tilt[wa].max(), alt_loss=alt_loss, horiz_max=horiz, yaw_rate_max=yaw_rate,
                sink_max=sink_max, lost=lost)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--runs", default="runs")
    ap.add_argument("-o", "--out", default="figures/04_partial_fault_sweep.png")
    ap.add_argument("--csv", default="results/partial_fault_sweep.csv")
    ap.add_argument("--configs", nargs="+", default=["pid", "indi"])
    ap.add_argument("--title", default="PX4 SIH quadx, hover at 5 m: undetected partial loss of one rotor")
    a = ap.parse_args()

    rows = []
    for d in sorted(glob.glob(os.path.join(a.runs, "eff*_*"))):
        m = re.match(r"eff(\d+)_(.+)$", os.path.basename(d))
        logs = glob.glob(os.path.join(d, os.path.basename(d) + ".ulg"))
        if not m or not logs or m.group(2) not in a.configs:
            continue
        r = metrics(logs[0])
        if r is None:
            continue
        r.update(eta=int(m.group(1)) / 100, ctrl=m.group(2))
        rows.append(r)
    rows.sort(key=lambda r: (a.configs.index(r["ctrl"]), -r["eta"]))

    os.makedirs(os.path.dirname(a.csv), exist_ok=True)
    keys = ["ctrl", "eta", "tilt_max", "alt_loss", "horiz_max", "yaw_rate_max", "sink_max", "lost"]
    with open(a.csv, "w", newline="") as f:
        w = csv.DictWriter(f, keys)
        w.writeheader()
        for r in rows:
            w.writerow({k: (round(r[k], 3) if isinstance(r[k], float) else r[k]) for k in keys})
    print(f"{'config':15s} {'eta':>5s} {'tilt_max':>9s} {'alt_loss':>9s} {'horiz_max':>10s} {'yaw_max':>8s} {'sink_max':>8s}  lost")
    for r in rows:
        print(f"{r['ctrl']:15s} {r['eta']:5.2f} {r['tilt_max']:9.1f} {r['alt_loss']:9.2f} "
              f"{r['horiz_max']:10.2f} {r['yaw_rate_max']:8.1f} {r['sink_max']:8.2f}  {r['lost']}")

    labels = {"pid": "stock PID", "indi": "INDI", "indi_fta_noest": "INDI + FT allocator, no estimate",
              "indi_fta": "INDI + FT allocator + estimate"}
    colors = {"pid": "C0", "indi": "C1", "indi_fta_noest": "C2", "indi_fta": "C3"}
    fig, ax = plt.subplots(1, 3, figsize=(14, 4))
    for ctrl in a.configs:
        col, lbl = colors.get(ctrl, "k"), labels.get(ctrl, ctrl)
        rs = [r for r in rows if r["ctrl"] == ctrl]
        if not rs:
            continue
        eta = np.array([r["eta"] for r in rs])
        for k, key in enumerate(["tilt_max", "alt_loss", "horiz_max"]):
            v = np.array([r[key] for r in rs])
            lost = np.array([r["lost"] for r in rs])
            ax[k].plot(1 - eta, v, "-o", color=col, label=lbl)
            ax[k].plot((1 - eta)[lost], v[lost], "x", color="k", ms=10, mew=2)
    for k, ttl in enumerate(["peak tilt [deg]", "altitude loss [m]", "peak horizontal deviation [m]"]):
        ax[k].set_title(ttl)
        ax[k].set_xlabel("lost effectiveness of rotor 1, 1 − η")
        ax[k].grid(alpha=0.3)
    ax[0].legend(title="x = could not stay airborne")
    fig.suptitle(a.title)
    fig.tight_layout()
    os.makedirs(os.path.dirname(a.out) or ".", exist_ok=True)
    fig.savefig(a.out, dpi=110)
    print(a.out)


if __name__ == "__main__":
    main()
