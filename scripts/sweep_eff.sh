#!/usr/bin/env bash
# Partial rotor-fault sweep: rotor 1 loses effectiveness in hover.
#   scripts/sweep_eff.sh [eta ...]           default: 0.7 0.5 0.4 0.3 0.25 0.2
#   CONFIGS="pid indi" (default)             configurations to fly, any of:
#     pid              stock PID rate control, PX4 control_allocator
#     indi             INDI rate control, PX4 control_allocator
#     indi_fta_noest   INDI, fault_tolerant_allocator assuming healthy rotors
#     indi_fta         INDI, fault_tolerant_allocator with the online estimate
# Runs go to runs/eff<eta*100>_<config>/; evaluate with scripts/fault_metrics.py.
set -u
ROOT=$(cd "$(dirname "$0")/.." && pwd)
ETAS=${*:-0.7 0.5 0.4 0.3 0.25 0.2}
CONFIGS=${CONFIGS:-pid indi}
for eta in $ETAS; do
  tag=$(printf "eff%03d" "$(python3 -c "print(round($eta*100))")")
  for cfg in $CONFIGS; do
    case $cfg in
      pid)            env=(RATE_CTRL=pid) ;;
      indi)           env=(RATE_CTRL=indi) ;;
      indi_fta_noest) env=(RATE_CTRL=indi ALLOC=fta PX4_PARAM_FTA_USE_EST=0) ;;
      indi_fta)       env=(RATE_CTRL=indi ALLOC=fta) ;;
      *) echo "unknown config $cfg"; exit 1 ;;
    esac
    env "${env[@]}" FAULT_EFF="$eta" "$ROOT/scripts/sih_flight.sh" "${tag}_${cfg}" eff 1 15 | tail -1
  done
done
