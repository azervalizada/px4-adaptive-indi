#!/usr/bin/env python3
"""Reference implementation of the onboard rotor-effectiveness estimator, run on a ULog.

Same algorithm and parameters as src/modules/rotor_effectiveness_estimator (C++), used to
tune it offline and as a reference for its unit tests.

Measurement model (quad X, PX4 motor order), per sample, after synchronous filtering:

    alpha_k - D omega_k = sum_i  s_k,i * b_k * u_i * eta_i      k = roll, pitch, yaw
    a_z + c_d v_bz      = sum_i  -k_T * u_i * eta_i

(v_bz: velocity along body z; c_d v_bz is the vertical drag, about 30 % of the thrust in a
3 m/s descent, so leaving it out biases every eta during climbs and descents.)

Multi-output recursive least squares with exponential forgetting on eta (4 unknowns),
rows weighted by their noise level. A change detector on the normalized innovation
resets the covariance when the model stops fitting (a new fault), so that the estimate
moves quickly instead of averaging old and new behaviour.

    python3 scripts/rls_reference.py runs/eff050_indi/eff050_indi.ulg -o /tmp/rls.png
"""
import argparse
import os
import re
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(__file__))
from identify_effectiveness import actuator, lpf1, lpf2p, param  # noqa: E402
from identify_motor_effectiveness import get, zoh  # noqa: E402

# quad X, PX4 motor order (front-right, rear-left, front-left, rear-right)
SIGN = np.array([[-1, 1, 1, -1],     # roll
                 [1, -1, 1, -1],     # pitch
                 [1, 1, -1, -1]])    # yaw

DEFAULTS = dict(b_roll=41.6, b_pitch=42.2, b_yaw=3.4, k_thrust=5.0, drag_z=1.0, damping=-0.9,
                sig_alpha=0.5, sig_acc=0.2, forget=0.998, p0=0.05, p_max=0.5,
                nis_tau=0.1, nis_thr=20.0, reset_hold=0.05, reset_holdoff=1.0)


class RotorEffectivenessRls:
    def __init__(self, fs, **kw):
        self.c = dict(DEFAULTS, **kw)
        self.fs = fs
        c = self.c
        self.B = np.vstack([SIGN[0] * c["b_roll"], SIGN[1] * c["b_pitch"], SIGN[2] * c["b_yaw"],
                            -c["k_thrust"] * np.ones(4)])
        self.w = 1.0 / np.array([c["sig_alpha"]] * 3 + [c["sig_acc"]])
        self.a_nis = (1.0 / fs) / (c["nis_tau"] + 1.0 / fs)
        self.reset()

    def reset(self):
        self.eta = np.ones(4)
        self.P = self.c["p0"] * np.eye(4)
        self.nis_f = 4.0
        self.above = 0
        self.holdoff = 0
        self.resets = 0

    def update(self, u_rot, u_thr, alpha, omega, a_z, v_bz):
        c = self.c
        y = np.r_[alpha - c["damping"] * omega, a_z + c["drag_z"] * v_bz] * self.w
        U = np.vstack([np.tile(u_rot, (3, 1)), u_thr])
        H = self.B * U * self.w[:, None]
        e = y - H @ self.eta
        S = c["forget"] * np.eye(4) + H @ self.P @ H.T
        Si = np.linalg.inv(S)
        K = self.P @ H.T @ Si
        self.eta = np.clip(self.eta + K @ e, 0.0, 1.5)
        self.P = (self.P - K @ H @ self.P) / c["forget"]
        self.P = 0.5 * (self.P + self.P.T)
        d = np.diag(self.P).max()
        if d > c["p_max"]:
            self.P *= c["p_max"] / d
        # change detector on the normalized innovation squared
        nis = float(e @ Si @ e)
        self.nis_f += self.a_nis * (nis - self.nis_f)
        if self.holdoff > 0:
            self.holdoff -= 1
        elif self.nis_f > c["nis_thr"]:
            self.above += 1
            if self.above >= int(c["reset_hold"] * self.fs):
                self.P = c["p0"] * np.eye(4) * 10
                self.resets += 1
                self.above = 0
                self.holdoff = int(c["reset_holdoff"] * self.fs)
        else:
            self.above = 0
        return self.eta.copy(), np.diag(self.P).copy(), self.nis_f


def body_z_velocity(u, t):
    lp, att = get(u, "vehicle_local_position"), get(u, "vehicle_attitude")
    tl = lp["timestamp"] * 1e-6
    v = np.stack([np.interp(t, tl, lp[k]) for k in ["vx", "vy", "vz"]], 1)
    w, x, y, z = np.stack([zoh(att["timestamp"] * 1e-6, att[f"q[{i}]"], t) for i in range(4)], 1).T
    return 2 * (x * z + w * y) * v[:, 0] + 2 * (y * z - w * x) * v[:, 1] + (1 - 2 * (x * x + y * y)) * v[:, 2]


def run(path, tau_act=0.05, **kw):
    from pyulog import ULog
    u = ULog(path)
    av = get(u, "vehicle_angular_velocity")
    t = av["timestamp_sample"] * 1e-6
    fs = 1.0 / np.median(np.diff(t))
    alpha = np.stack([av[f"xyz_derivative[{i}]"] for i in range(3)], 1)
    omega = np.stack([av[f"xyz[{i}]"] for i in range(3)], 1)
    mo = get(u, "actuator_motors")
    um = np.nan_to_num(zoh(mo["timestamp_sample"] * 1e-6, np.stack([mo[f"control[{i}]"] for i in range(4)], 1), t))
    acc = get(u, "vehicle_acceleration")
    az = zoh(acc["timestamp_sample"] * 1e-6, acc["xyz[2]"], t)
    lp = get(u, "vehicle_local_position")
    alt = np.interp(t, lp["timestamp"] * 1e-6, -lp["z"])
    v_bz = body_z_velocity(u, t)
    fc_g, fc_d = param(u, "IMU_GYRO_CUTOFF", 40.0), param(u, "IMU_DGYRO_CUTOFF", 20.0)
    fc_a = param(u, "IMU_ACCEL_CUTOFF", 30.0)
    ua = np.stack([actuator(um[:, i], fs, tau_act) for i in range(4)], 1)
    u_rot = np.stack([lpf1(lpf2p(ua[:, i], fs, fc_g), fs, fc_d) for i in range(4)], 1)
    u_thr = np.stack([lpf2p(ua[:, i], fs, fc_a) for i in range(4)], 1)
    om_f = np.stack([lpf1(omega[:, k], fs, fc_d) for k in range(3)], 1)

    est = RotorEffectivenessRls(fs, **kw)
    air = alt > 1.0
    eta = np.full((len(t), 4), np.nan)
    var = np.full((len(t), 4), np.nan)
    nis = np.full(len(t), np.nan)
    reset_t = []
    for n in range(len(t)):
        if not air[n]:
            continue
        r0 = est.resets
        eta[n], var[n], nis[n] = est.update(u_rot[n], u_thr[n], alpha[n], om_f[n], az[n], v_bz[n])
        if est.resets > r0:
            reset_t.append(t[n])
    t_fault = [m.timestamp * 1e-6 for m in u.logged_messages if re.search(r"(^|\] )motor \d effectiveness", m.message)]
    return dict(t=t, eta=eta, var=var, nis=nis, resets=reset_t, t_fault=t_fault[0] if t_fault else None,
                alt=alt)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("log")
    ap.add_argument("-o", "--out")
    a = ap.parse_args()
    r = run(a.log)
    t, eta, tf = r["t"], r["eta"], r["t_fault"]
    if tf is not None:
        pre = (t > tf - 3) & (t < tf)
        post = (t > tf + 1) & (t < tf + 9) & (r["alt"] > 1.0)
        print("eta before fault (mean):", np.nanmean(eta[pre], 0).round(3), " std:", np.nanstd(eta[pre], 0).round(3))
        print("eta >1 s after fault    :", np.nanmean(eta[post], 0).round(3), " std:", np.nanstd(eta[post], 0).round(3))
        e1 = eta[:, 0]
        target = np.nanmean(e1[post])
        k = np.argmax((t > tf) & (np.abs(e1 - target) < 0.1 * (1 - target + 1e-6) + 0.02))
        print(f"time to within 10 % of the final drop on motor 1: {t[k] - tf:.2f} s")
    print("covariance resets at", [round(x - (tf or 0), 2) for x in r["resets"]], "s (relative to fault)")
    if a.out:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(2, 1, figsize=(10, 6), sharex=True)
        t0 = tf if tf is not None else t[0]
        for i in range(4):
            ax[0].plot(t - t0, eta[:, i], label=f"motor {i + 1}")
        ax[0].set_ylabel("estimated η"); ax[0].legend(ncol=4); ax[0].grid(alpha=.3)
        ax[1].semilogy(t - t0, r["nis"]); ax[1].axhline(DEFAULTS["nis_thr"], color="r", ls="--")
        ax[1].set_ylabel("filtered NIS"); ax[1].grid(alpha=.3); ax[1].set_xlabel("time since fault [s]")
        for x in r["resets"]:
            for axx in ax:
                axx.axvline(x - t0, color="k", ls=":")
        fig.tight_layout(); fig.savefig(a.out, dpi=100)


if __name__ == "__main__":
    main()
