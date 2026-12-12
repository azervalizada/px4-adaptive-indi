#!/usr/bin/env bash
# Partial rotor-fault sweep: rotor 1 loses effectiveness in hover, stock PID vs INDI.
#   scripts/sweep_eff.sh [eta ...]      default: 0.7 0.5 0.4 0.3 0.25 0.2
# Runs go to runs/eff<eta*100>_<ctrl>/; evaluate with scripts/fault_metrics.py.
set -u
ROOT=$(cd "$(dirname "$0")/.." && pwd)
ETAS=${*:-0.7 0.5 0.4 0.3 0.25 0.2}
for eta in $ETAS; do
  tag=$(printf "eff%03d" "$(python3 -c "print(round($eta*100))")")
  for ctrl in pid indi; do
    RATE_CTRL=$ctrl FAULT_EFF=$eta "$ROOT/scripts/sih_flight.sh" "${tag}_${ctrl}" eff 1 15 | tail -1
  done
done
