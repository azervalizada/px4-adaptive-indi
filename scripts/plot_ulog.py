#!/usr/bin/env python3
"""Quick comparison plots from PX4 ULogs: altitude, roll/pitch, roll-rate tracking,
motor commands and ESC RPM. Several logs are overlaid; fault injections are marked.

    python3 scripts/plot_ulog.py runs/a/a.ulg runs/b/b.ulg -o figures/compare.png
"""
import argparse
import os
import re

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from pyulog import ULog


def topic(ulog, name, inst=0):
    for d in ulog.data_list:
        if d.name == name and d.multi_id == inst:
            return d.data
    return None


def quat_to_rp(q0, q1, q2, q3):
    roll = np.arctan2(2 * (q0 * q1 + q2 * q3), 1 - 2 * (q1**2 + q2**2))
    pitch = np.arcsin(np.clip(2 * (q0 * q2 - q3 * q1), -1, 1))
    return np.degrees(roll), np.degrees(pitch)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("logs", nargs="+")
    ap.add_argument("-o", "--out", default="figures/ulog.png")
    a = ap.parse_args()

    fig, ax = plt.subplots(5, 1, figsize=(10, 13), sharex=True)
    for path in a.logs:
        u = ULog(path)
        lbl = os.path.splitext(os.path.basename(path))[0]
        t0 = float(u.start_timestamp)
        lp = topic(u, "vehicle_local_position")
        t = (lp["timestamp"].astype(float) - t0) * 1e-6
        line, = ax[0].plot(t, -lp["z"], label=lbl)
        c = line.get_color()

        att = topic(u, "vehicle_attitude")
        ta = (att["timestamp"].astype(float) - t0) * 1e-6
        r, p = quat_to_rp(att["q[0]"], att["q[1]"], att["q[2]"], att["q[3]"])
        ax[1].plot(ta, r, color=c, label=f"{lbl} roll")
        ax[1].plot(ta, p, color=c, ls="--", label=f"{lbl} pitch")

        av = topic(u, "vehicle_angular_velocity")
        sp = topic(u, "vehicle_rates_setpoint")
        tv = (av["timestamp"].astype(float) - t0) * 1e-6
        ax[2].plot(tv, np.degrees(av["xyz[0]"]), color=c, lw=0.8, label=f"{lbl} p")
        if sp is not None:
            ax[2].plot((sp["timestamp"].astype(float) - t0) * 1e-6, np.degrees(sp["roll"]), color=c, ls=":", lw=0.8,
                       label=f"{lbl} p_sp")

        m = topic(u, "actuator_motors")
        tm = (m["timestamp"].astype(float) - t0) * 1e-6
        for i in range(4):
            ax[3].plot(tm, m[f"control[{i}]"], color=c, alpha=0.4 + 0.15 * i, lw=0.8)

        esc = topic(u, "esc_status")
        if esc is not None:
            te = (esc["timestamp"].astype(float) - t0) * 1e-6
            for i in range(4):
                ax[4].plot(te, esc[f"esc[{i}].esc_rpm"], color=c, alpha=0.4 + 0.15 * i, lw=0.8)

        for msg in u.logged_messages:
            if "Injected" in msg.message or re.search(r"(^|\] )motor \d effectiveness", msg.message):
                for axx in ax:
                    axx.axvline((float(msg.timestamp) - t0) * 1e-6, color=c, ls="-.", lw=1)

    ax[0].set_ylabel("altitude [m]")
    ax[1].set_ylabel("roll/pitch [deg]")
    ax[2].set_ylabel("p, p_sp [deg/s]")
    ax[3].set_ylabel("motor command [-]")
    ax[4].set_ylabel("ESC RPM")
    ax[4].set_xlabel("time [s]")
    for axx in ax:
        axx.grid(alpha=0.3)
    ax[0].legend(fontsize=8)
    ax[1].legend(fontsize=7, ncol=2)
    fig.suptitle("PX4 SIH quadx")
    fig.tight_layout()
    os.makedirs(os.path.dirname(a.out) or ".", exist_ok=True)
    fig.savefig(a.out, dpi=110)
    print(a.out)


if __name__ == "__main__":
    main()
