#!/usr/bin/env python3
"""Acceptance check for the CI fault scenario: exits non-zero if a requirement fails.

Run on the log of a flight with an injected partial rotor fault (fault_type eff), flown with
INDI, the rotor-effectiveness estimator and the fault-tolerant allocator:

    python3 scripts/ci_check.py runs/ci_eff030/ci_eff030.ulg

Requirements (the numbers this repository reports, with margin):
  - the vehicle stays airborne and loses less than MAX_ALT_LOSS in the 10 s after the fault
  - the estimator detects the fault within MAX_DETECT_S and no reset happens before it
  - the faulty rotor's estimate is within MAX_ETA_ERR of the truth 1-9 s after the fault
  - the healthy rotors' estimates stay within MAX_HEALTHY_ERR of 1
"""
import os
import sys

sys.path.insert(0, os.path.dirname(__file__))
from estimator_eval import evaluate  # noqa: E402
from fault_metrics import metrics  # noqa: E402

MAX_ALT_LOSS = 0.30
MAX_DETECT_S = 0.30
MAX_ETA_ERR = 0.05
MAX_HEALTHY_ERR = 0.10


def main():
    path = sys.argv[1]
    m = metrics(path)
    e = evaluate(path)
    if m is None or e["tf"] is None:
        print("FAIL: no injected fault found in the log")
        return 1

    checks = []
    checks.append(("vehicle stayed airborne", not m["lost"], ""))
    checks.append(("altitude loss", m["alt_loss"] < MAX_ALT_LOSS, f"{m['alt_loss']:.3f} m < {MAX_ALT_LOSS} m"))
    resets_after = [t - e["tf"] for t in e["resets"] if t >= e["tf"]]
    resets_before = [t - e["tf"] for t in e["resets"] if t < e["tf"]]
    checks.append(("no estimator reset before the fault", not resets_before, f"{resets_before}"))
    first = resets_after[0] if resets_after else float("inf")
    checks.append(("fault detected", first < MAX_DETECT_S, f"{first:.3f} s < {MAX_DETECT_S} s"))
    k = e["motor"] - 1
    err = abs(e["post_mean"][k] - e["eta_true"])
    checks.append(("faulty rotor estimate", err < MAX_ETA_ERR,
                   f"{e['post_mean'][k]:.3f} vs true {e['eta_true']:.2f} (|err| < {MAX_ETA_ERR})"))
    healthy = [abs(v - 1.0) for i, v in enumerate(e["post_mean"]) if i != k]
    checks.append(("healthy rotor estimates", max(healthy) < MAX_HEALTHY_ERR,
                   f"max |eta - 1| = {max(healthy):.3f} < {MAX_HEALTHY_ERR}"))

    failed = 0
    for name, ok, detail in checks:
        print(f"{'PASS' if ok else 'FAIL'}  {name:38s} {detail}")
        failed += not ok
    print(f"\npeak tilt {m['tilt_max']:.1f} deg, peak yaw rate {m['yaw_rate_max']:.0f} deg/s, "
          f"peak horizontal deviation {m['horiz_max']:.2f} m")
    print("RESULT:", "FAIL" if failed else "PASS")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
