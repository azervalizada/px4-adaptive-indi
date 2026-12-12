#!/usr/bin/env python3
"""Identify the per-motor effectiveness matrix B from a PX4 ULog.

Measurement model used by the onboard estimator (rotor_effectiveness_estimator):

    [alpha_x, alpha_y, alpha_z]  = B_rot  diag(u_f) eta + D omega_f
    a_z                          = B_thr  diag(u_f) eta

u are the motor commands (actuator_motors, [0, 1]), eta the per-motor effectiveness
(1 = healthy), alpha the angular acceleration (vehicle_angular_velocity.xyz_derivative),
a_z the body-z specific force (vehicle_acceleration), D a diagonal rate-damping term.
The motor commands go through the actuator model and the same filters as the measurement
they are compared with (gyro chain for alpha, IMU_ACCEL_CUTOFF for a_z).

Fit on a healthy excitation flight (eta = 1):

    python3 scripts/identify_motor_effectiveness.py runs/excite_pid/excite_pid.ulg
"""
import argparse
import sys

import numpy as np
from pyulog import ULog

sys.path.insert(0, __import__("os").path.dirname(__file__))
from identify_effectiveness import actuator, lpf1, lpf2p, param  # noqa: E402


def get(u, name):
    return [d for d in u.data_list if d.name == name][0].data


def zoh(t_src, x_src, t):
    idx = np.clip(np.searchsorted(t_src, t, side="right") - 1, 0, None)
    return x_src[idx]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("log")
    ap.add_argument("--tau-act", type=float, default=0.05)
    a = ap.parse_args()
    u = ULog(a.log)

    av = get(u, "vehicle_angular_velocity")
    t = av["timestamp_sample"] * 1e-6
    fs = 1.0 / np.median(np.diff(t))
    alpha = np.stack([av[f"xyz_derivative[{i}]"] for i in range(3)], 1)
    omega = np.stack([av[f"xyz[{i}]"] for i in range(3)], 1)

    mo = get(u, "actuator_motors")
    um = zoh(mo["timestamp_sample"] * 1e-6, np.stack([mo[f"control[{i}]"] for i in range(4)], 1), t)
    um = np.nan_to_num(um)
    acc = get(u, "vehicle_acceleration")
    az = zoh(acc["timestamp_sample"] * 1e-6, acc["xyz[2]"], t)

    lp = get(u, "vehicle_local_position")
    alt = np.interp(t, lp["timestamp"] * 1e-6, -lp["z"])
    air = alt > 1.0
    air &= np.convolve(air, np.ones(int(fs)), "same") >= int(fs) - 1

    fc_g, fc_d = param(u, "IMU_GYRO_CUTOFF", 40.0), param(u, "IMU_DGYRO_CUTOFF", 20.0)
    fc_a = param(u, "IMU_ACCEL_CUTOFF", 30.0)
    ua = np.stack([actuator(um[:, i], fs, a.tau_act) for i in range(4)], 1)
    u_rot = np.stack([lpf1(lpf2p(ua[:, i], fs, fc_g), fs, fc_d) for i in range(4)], 1)
    u_thr = np.stack([lpf2p(ua[:, i], fs, fc_a) for i in range(4)], 1)

    B = np.zeros((4, 4))
    D = np.zeros(3)
    r2 = np.zeros(4)
    for k in range(3):
        X = np.column_stack([u_rot, lpf1(omega[:, k], fs, fc_d)])[air]
        y = alpha[air, k]
        c, *_ = np.linalg.lstsq(X, y, rcond=None)
        B[k], D[k] = c[:4], c[4]
        r2[k] = 1 - np.sum((y - X @ c) ** 2) / np.sum((y - y.mean()) ** 2)
    X, y = u_thr[air], az[air]
    c, *_ = np.linalg.lstsq(X, y, rcond=None)
    B[3] = c
    r2[3] = 1 - np.sum((y - X @ c) ** 2) / np.sum((y - y.mean()) ** 2)

    np.set_printoptions(precision=2, suppress=True)
    print(f"rate {fs:.0f} Hz, {air.sum()} airborne samples, tau_act {a.tau_act}")
    print("B (rows: alpha_x, alpha_y, alpha_z [rad/s^2], a_z [m/s^2]; columns: motors 1-4, per unit command)")
    print(B)
    print("D (rate damping, 1/s):", D)
    print("R2:", r2.round(3))
    print("\nparameters:")
    for i in range(4):
        print(f"REE_B{i + 1}_R {B[0, i]:.1f}  REE_B{i + 1}_P {B[1, i]:.1f}  "
              f"REE_B{i + 1}_Y {B[2, i]:.2f}  REE_B{i + 1}_T {B[3, i]:.3f}")
    print(f"REE_D_R {D[0]:.2f}  REE_D_P {D[1]:.2f}  REE_D_Y {D[2]:.2f}")


if __name__ == "__main__":
    main()
