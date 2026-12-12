#!/usr/bin/env bash
# Headless PX4 SIH test flight: takeoff, hover, optional rotor fault, landing.
# Usage:
#   scripts/sih_flight.sh <run_name> [fault_type] [motor] [fault_delay_s]
#   fault_type: none | wrong | off | stuck   (default: none; only 'stuck' takes effect in SIH)
#   PX4 build is expected in ./PX4-Autopilot/build/px4_sitl_default (override with PX4_BUILD)
# Examples:
#   scripts/sih_flight.sh hover_baseline
#   scripts/sih_flight.sh motor1_wrong wrong 1 15
set -u
NAME=${1:-flight}
FAIL=${2:-none}
MOTOR=${3:-1}
T_FAIL=${4:-15}
AIRFRAME=${AIRFRAME:-10040}          # 10040 sihsim_quadx, 10043 sihsim_standard_vtol

ROOT=$(cd "$(dirname "$0")/.." && pwd)
BUILD=${PX4_BUILD:-$ROOT/PX4-Autopilot/build/px4_sitl_default}
RUN=$ROOT/runs/$NAME
rm -rf "$RUN"; mkdir -p "$RUN"
cd "$RUN"
BIN=$BUILD/bin

PX4_SYS_AUTOSTART=$AIRFRAME PX4_SIMULATOR=sihsim \
  "$BIN/px4" -d -s "$BUILD/etc/init.d-posix/rcS" "$BUILD/etc" > px4_console.txt 2>&1 &
PX4_PID=$!
trap 'kill $PX4_PID 2>/dev/null; wait $PX4_PID 2>/dev/null' EXIT

c() { "$BIN/px4-$1" "${@:2}" >> commands.txt 2>&1; }
sleep 12                                   # let the EKF converge

c param set COM_RC_IN_MODE 4               # no RC
c param set NAV_DLL_ACT 0
c param set COM_DL_LOSS_T 300
c param set SYS_FAILURE_EN 1
c param set MIS_TAKEOFF_ALT 5

c commander takeoff
sleep "$T_FAIL"
if [ "$FAIL" != "none" ]; then
  echo "t=$(date +%s.%N) failure motor $FAIL -i $MOTOR" >> commands.txt
  c failure motor "$FAIL" -i "$MOTOR"
  sleep 10
fi
c commander land
sleep 12
c commander disarm -f
sleep 2
kill $PX4_PID; wait $PX4_PID 2>/dev/null; trap - EXIT

LOG=$(find "$RUN" -name '*.ulg' | sort | tail -1)
if [ -n "$LOG" ]; then cp "$LOG" "$RUN/$NAME.ulg"; echo "ULOG: $RUN/$NAME.ulg"; else echo "no ULog found"; fi
