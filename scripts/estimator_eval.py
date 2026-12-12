#!/usr/bin/env python3
"""Evaluate the onboard rotor_effectiveness estimate in one or more fault flights.

For each ULog: the true fault (SIH's "motor N effectiveness eta" message), the estimate
before and after it, the time until the faulty motor's estimate is within 0.05 of the
truth, the change-detector resets, and the phase of flight each reset happened in.

    python3 scripts/estimator_eval.py runs/eff050_indi/eff050_indi.ulg [...] -o figures/06_estimator.png
"""
import argparse
import os
import re

import numpy as np
from pyulog import ULog


def get(u, name):
    return [d for d in u.data_list if d.name == name][0].data


def evaluate(path):
    u = ULog(path)
    r = get(u, "rotor_effectiveness")
    msg = [m for m in u.logged_messages if re.search(r"motor \d effectiveness", m.message)]
    tf = msg[0].timestamp * 1e-6 if msg else None
    motor, eta_true = (int(re.search(r"motor (\d)", msg[0].message).group(1)),
                       float(re.search(r"effectiveness ([\d.]+)", msg[0].message).group(1))) if msg else (None, 1.0)
    t = r["timestamp"].astype(np.float64) * 1e-6
    eta = np.stack([r[f"effectiveness[{i}]"] for i in range(4)], 1)
    act = r["active"].astype(bool)
    rc = r["reset_count"].astype(int)
    reset_t = t[1:][np.diff(rc) > 0]
    out = dict(path=path, t=t, eta=eta, act=act, nis=r["innovation_test_ratio"], tf=tf, motor=motor,
               eta_true=eta_true, resets=reset_t)
    if tf is not None:
        pre = act & (t > tf - 5) & (t < tf)
        post = act & (t > tf + 1) & (t < tf + 9)
        out["pre_mean"] = eta[pre].mean(0)
        out["pre_std"] = eta[pre].std(0)
        out["post_mean"] = eta[post].mean(0) if post.any() else np.full(4, np.nan)
        e = eta[:, motor - 1]
        ok = act & (t > tf) & (np.abs(e - eta_true) < 0.05)
        out["t_conv"] = (t[ok][0] - tf) if ok.any() else np.nan
        out["false_resets"] = int(np.sum((reset_t < tf) | (reset_t > tf + 1.0)))
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("logs", nargs="+")
    ap.add_argument("-o", "--out")
    a = ap.parse_args()
    res = [evaluate(p) for p in a.logs]
    print(f"{'run':16s} {'eta':>5s} {'est. faulty':>11s} {'est. healthy (min..max)':>24s} {'t_conv[s]':>9s} {'pre-fault std':>13s} resets (rel. to fault)")
    nofault = [r for r in res if r["tf"] is None]
    for r in res:
        if r["tf"] is None:
            continue
        m = r["motor"] - 1
        healthy = np.delete(r["post_mean"], m)
        print(f"{os.path.basename(r['path'])[:-4]:16s} {r['eta_true']:5.2f} {r['post_mean'][m]:11.3f} "
              f"{healthy.min():11.3f} .. {healthy.max():.3f} {r['t_conv']:9.2f} {r['pre_std'].max():13.4f} "
              f"{[round(x - r['tf'], 2) for x in r['resets']]}")
    if nofault:
        print("\nno-fault flights (false alarms = change-detector resets while airborne)")
        for r in nofault:
            e = r["eta"][r["act"]]
            print(f"  {os.path.basename(r['path'])[:-4]:16s} airborne {r['act'].sum() / 50:5.1f} s, resets {len(r['resets'])}, "
                  f"eta mean {e.mean(0).round(3)}, min {e.min(0).round(3)}, max {e.max(0).round(3)}")
    res = [r for r in res if r["tf"] is not None]
    if a.out and res:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        n = len(res)
        fig, ax = plt.subplots(2, n, figsize=(4.2 * n, 6), sharex=True, squeeze=False)
        for j, r in enumerate(res):
            t = r["t"] - r["tf"]
            m = r["act"]
            for i in range(4):
                ax[0, j].plot(t[m], r["eta"][m, i], ".", ms=1.5, label=f"motor {i + 1}")
            ax[0, j].axhline(r["eta_true"], color="k", ls="--", lw=0.8)
            ax[0, j].set_title(f"η true = {r['eta_true']:.2f} (motor {r['motor']})")
            ax[0, j].set_ylim(0, 1.3)
            ax[1, j].semilogy(t[m], r["nis"][m], lw=0.8)
            ax[1, j].axhline(20, color="r", ls="--", lw=0.8)
            for x in r["resets"]:
                for k in range(2):
                    ax[k, j].axvline(x - r["tf"], color="0.5", ls=":", lw=0.8)
            ax[1, j].set_xlabel("time since fault [s]")
            ax[0, j].set_xlim(-3, 8)
            for k in range(2):
                ax[k, j].grid(alpha=0.3)
        ax[0, 0].set_ylabel("estimated η")
        ax[1, 0].set_ylabel("innovation test ratio")
        ax[0, 0].legend(markerscale=6, fontsize=8)
        fig.suptitle("Onboard rotor-effectiveness estimate (PX4 SIH quadx, INDI), dotted: covariance resets")
        fig.tight_layout()
        os.makedirs(os.path.dirname(a.out) or ".", exist_ok=True)
        fig.savefig(a.out, dpi=110)
        print(a.out)


if __name__ == "__main__":
    main()
