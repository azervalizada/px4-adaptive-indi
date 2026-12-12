#!/usr/bin/env python3
"""Body-rate excitation in offboard mode for system identification.

Runs 3-2-1-1 rate inputs on roll, pitch and yaw in turn, while a small altitude loop on
the collective thrust keeps the height. Connects to PX4 SITL's offboard MAVLink port.
Called by sih_flight.sh (MANEUVER=scripts/maneuvers/excite.py).
"""
import sys
import time

from pymavlink import mavutil

PORT = "udpin:0.0.0.0:14540"
RATE_HZ = 50
AMP = {0: 1.2, 1: 1.2, 2: 0.8}         # rad/s per axis
DT_STEP = 0.15                          # base pulse length of the 3-2-1-1 [s]
T_HOVER = 0.5                           # initial guess of hover thrust


def three_two_one_one(t, a):
    seq = [(3, 1), (2, -1), (1, 1), (1, -1)]
    for n, s in seq:
        if t < n * DT_STEP:
            return s * a
        t -= n * DT_STEP
    return 0.0


def main():
    m = mavutil.mavlink_connection(PORT, source_system=255)
    if m.wait_heartbeat(timeout=10) is None:
        print("excite: no heartbeat"); sys.exit(1)
    m.mav.request_data_stream_send(m.target_system, m.target_component,
                                   mavutil.mavlink.MAV_DATA_STREAM_ALL, 50, 1)
    z0 = vz = z = None
    t_hover = T_HOVER

    def send(p, q, r, thrust):
        m.mav.set_attitude_target_send(
            0, m.target_system, m.target_component, 0b10000000,  # ignore attitude
            [1, 0, 0, 0], p, q, r, thrust)

    def poll():
        nonlocal z, vz, z0
        while True:
            msg = m.recv_match(type="LOCAL_POSITION_NED", blocking=False)
            if msg is None:
                break
            z, vz = msg.z, msg.vz
            if z0 is None:
                z0 = z

    def thrust_cmd():
        if z is None:
            return t_hover
        return min(max(t_hover + 0.10 * (z - z0) + 0.06 * vz, 0.2), 0.8)

    # stream neutral setpoints, then switch to offboard
    t_end = time.time() + 1.5
    while time.time() < t_end:
        poll(); send(0, 0, 0, thrust_cmd()); time.sleep(1 / RATE_HZ)
    m.mav.command_long_send(m.target_system, m.target_component,
                            mavutil.mavlink.MAV_CMD_DO_SET_MODE, 0,
                            mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, 6, 0, 0, 0, 0, 0)

    # learn the hover thrust for a few seconds (integrator on vertical speed)
    t_end = time.time() + 3.0
    while time.time() < t_end:
        poll()
        if vz is not None:
            t_hover = min(max(t_hover + 0.02 * vz / RATE_HZ * 5, 0.3), 0.7)
        send(0, 0, 0, thrust_cmd()); time.sleep(1 / RATE_HZ)
    print(f"excite: hover thrust ~ {t_hover:.3f}")

    seg = 7 * DT_STEP + 1.5                # one 3-2-1-1 plus settling
    for rep in range(2):
        for axis in (0, 1, 2):
            t0 = time.time()
            while (t := time.time() - t0) < seg:
                poll()
                w = [0.0, 0.0, 0.0]
                w[axis] = three_two_one_one(t, AMP[axis] * (1 if rep == 0 else -1))
                send(*w, thrust_cmd()); time.sleep(1 / RATE_HZ)
    t_end = time.time() + 1.0
    while time.time() < t_end:
        poll(); send(0, 0, 0, thrust_cmd()); time.sleep(1 / RATE_HZ)
    print("excite: done")


if __name__ == "__main__":
    main()
