#!/usr/bin/env python3
"""Identify the INDI control effectiveness G from a PX4 ULog.

INDI needs G in  delta(alpha) = G * delta(tau),  where tau is PX4's normalized torque
setpoint (vehicle_torque_setpoint, [-1, 1]) and alpha the angular acceleration
(vehicle_angular_velocity.xyz_derivative, rad/s^2). The logged alpha has gone through
PX4's gyro filters, so tau is passed through the same chain before fitting:

    tau -> actuator (1st order, time constant tau_act) -> IMU_GYRO_CUTOFF (2nd-order
    Butterworth) -> IMU_DGYRO_CUTOFF (1st order) -> tau_f

Per axis the fit is  alpha = G * tau_f + D * omega_f + c  (least squares, airborne
samples only). The D * omega term absorbs rate damping (propeller and airframe), which
INDI does not need to model because it is contained in the measured alpha. The actuator
time constant is scanned and the value with the best fit is reported. Fly an excitation
maneuver first (scripts/maneuvers/excite.py): hover alone does not excite enough.

    python3 scripts/identify_effectiveness.py runs/excite/excite.ulg
"""
import argparse

import numpy as np
from pyulog import ULog


def get(u, name, inst=0):
    for d in u.data_list:
        if d.name == name and d.multi_id == inst:
            return d.data
    raise KeyError(name)


def param(u, name, default):
    return u.initial_parameters.get(name, default)


def lpf1(x, fs, fc):
    if fc <= 0:
        return x.copy()
    dt = 1.0 / fs
    a = dt / (1.0 / (2 * np.pi * fc) + dt)  # same as PX4 AlphaFilter::setCutoffFreq
    y = np.empty_like(x)
    acc = x[0]
    for i, v in enumerate(x):
        acc += a * (v - acc)
        y[i] = acc
    return y


def lpf2p(x, fs, fc):
    """PX4 math::LowPassFilter2p (2nd-order Butterworth biquad, direct form II)."""
    if fc <= 0:
        return x.copy()
    fr = fs / fc
    ohm = np.tan(np.pi / fr)
    c = 1.0 + 2.0 * np.cos(np.pi / 4.0) * ohm + ohm * ohm
    b0 = ohm * ohm / c
    b1, b2 = 2.0 * b0, b0
    a1 = 2.0 * (ohm * ohm - 1.0) / c
    a2 = (1.0 - 2.0 * np.cos(np.pi / 4.0) * ohm + ohm * ohm) / c
    y = np.empty_like(x)
    d1 = d2 = x[0] / (1 + a1 + a2)
    for i, v in enumerate(x):
        d0 = v - d1 * a1 - d2 * a2
        y[i] = d0 * b0 + d1 * b1 + d2 * b2
        d2, d1 = d1, d0
    return y


def actuator(x, fs, tau):
    return lpf1(x, fs, 1.0 / (2 * np.pi * tau)) if tau > 0 else x.copy()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("log")
    ap.add_argument("--min-alt", type=float, default=1.0)
    a = ap.parse_args()
    u = ULog(a.log)

    av = get(u, "vehicle_angular_velocity")
    t = av["timestamp_sample"] * 1e-6
    alpha = np.stack([av[f"xyz_derivative[{i}]"] for i in range(3)], 1)
    omega = np.stack([av[f"xyz[{i}]"] for i in range(3)], 1)
    fs = 1.0 / np.median(np.diff(t))

    ts = get(u, "vehicle_torque_setpoint")
    idx = np.clip(np.searchsorted(ts["timestamp"] * 1e-6, t, side="right") - 1, 0, None)
    tau = np.stack([ts[f"xyz[{i}]"][idx] for i in range(3)], 1)

    lp = get(u, "vehicle_local_position")
    alt = np.interp(t, lp["timestamp"] * 1e-6, -lp["z"])
    air = alt > a.min_alt
    # stay away from the edges of airborne segments
    air &= np.convolve(air, np.ones(int(fs)), "same") >= int(fs) - 1

    fc_g = param(u, "IMU_GYRO_CUTOFF", 40.0)
    fc_d = param(u, "IMU_DGYRO_CUTOFF", 20.0)
    print(f"samples {air.sum()} airborne of {len(t)}, rate {fs:.0f} Hz, "
          f"IMU_GYRO_CUTOFF {fc_g} Hz, IMU_DGYRO_CUTOFF {fc_d} Hz")

    best = None
    for tau_act in np.arange(0.0, 0.101, 0.005):
        G, r2 = np.zeros(3), np.zeros(3)
        for k in range(3):
            tf = lpf1(lpf2p(actuator(tau[:, k], fs, tau_act), fs, fc_g), fs, fc_d)
            wf = lpf1(omega[:, k], fs, fc_d)
            X = np.column_stack([tf, wf, np.ones_like(tf)])[air]
            y = alpha[air, k]
            coef, *_ = np.linalg.lstsq(X, y, rcond=None)
            G[k] = coef[0]
            r2[k] = 1 - np.sum((y - X @ coef) ** 2) / np.sum((y - y.mean()) ** 2)
        if best is None or r2.mean() > best[2].mean():
            best = (tau_act, G, r2)
        print(f"tau_act {tau_act:.3f} s  G = [{G[0]:8.1f} {G[1]:8.1f} {G[2]:8.1f}]  "
              f"R2 = [{r2[0]:.3f} {r2[1]:.3f} {r2[2]:.3f}]")
    tau_act, G, r2 = best
    print(f"\nbest: INDI_ACT_TAU = {tau_act:.3f}  "
          f"INDI_G_ROLL = {G[0]:.1f}  INDI_G_PITCH = {G[1]:.1f}  INDI_G_YAW = {G[2]:.1f}  "
          f"(R2 {r2.round(3)})")


if __name__ == "__main__":
    main()
