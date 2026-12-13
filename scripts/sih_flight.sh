#!/usr/bin/env bash
# Headless PX4 SIH test flight: takeoff, hover, optional maneuver, optional rotor fault, landing.
# Usage:
#   scripts/sih_flight.sh <run_name> [fault_type] [motor] [fault_delay_s]
#   fault_type: none | stuck | wrong | off | eff   (default: none)
#     stuck  rotor commanded but no thrust (SIH)
#     wrong  output stopped by the allocator without telling it (needs PX4_PARAM_CA_FAILURE_MODE>=1)
#     off    detected failure, allocator reconfigures (needs PX4_PARAM_CA_FAILURE_MODE>=1)
#     eff    partial loss: the motor delivers FAULT_EFF of its command, undetected
#            (needs patches/0001-simulator_sih-partial-motor-effectiveness.patch)
# Environment:
#   AIRFRAME   10040 sihsim_quadx (default), 10043 sihsim_standard_vtol
#   MANEUVER   python script run after the hover has settled (e.g. scripts/maneuvers/excite.py)
#   RATE_CTRL  pid (default) | indi     which multicopter rate controller runs
#   FAULT_EFF  remaining effectiveness for fault_type eff (default 0.5)
#   ALLOC      px4 (default, control_allocator) | fta (fault_tolerant_allocator; with
#              PX4_PARAM_FTA_USE_EST=0 it assumes healthy rotors)
#   PX4_BUILD  PX4 build dir (default ./PX4-Autopilot/build/px4_sitl_default)
#   PX4_PARAM_<NAME>=<value>   extra parameter overrides, applied at boot
# Examples:
#   scripts/sih_flight.sh hover_baseline
#   scripts/sih_flight.sh motor1_stuck_pid stuck 1 15
#   MANEUVER=scripts/maneuvers/excite.py scripts/sih_flight.sh excite_pid
set -u
NAME=${1:-flight}
FAIL=${2:-none}
MOTOR=${3:-1}
T_FAIL=${4:-15}
AIRFRAME=${AIRFRAME:-10040}
RATE_CTRL=${RATE_CTRL:-pid}

ROOT=$(cd "$(dirname "$0")/.." && pwd)
BUILD=${PX4_BUILD:-$ROOT/PX4-Autopilot/build/px4_sitl_default}
RUN=$ROOT/runs/$NAME
rm -rf "$RUN"; mkdir -p "$RUN"
cd "$RUN"
BIN=$BUILD/bin

# parameters applied at boot (before the logger starts)
export PX4_PARAM_COM_RC_IN_MODE=4          # no RC
export PX4_PARAM_NAV_DLL_ACT=0
export PX4_PARAM_COM_DL_LOSS_T=300
export PX4_PARAM_COM_OF_LOSS_T=5
export PX4_PARAM_SYS_FAILURE_EN=1
export PX4_PARAM_MIS_TAKEOFF_ALT=5
export PX4_PARAM_SDLOG_PROFILE=${PX4_PARAM_SDLOG_PROFILE:-9}   # default + system identification (full-rate IMU, torque, motors)

# log the project's own topics (PX4 adds this file's topics to the logger profile)
if [ -x "$BIN/px4-rotor_effectiveness_estimator" ]; then
  mkdir -p "$RUN/fs/etc/logging"                       # PX4_STORAGEDIR in SITL is ./fs
  echo "rotor_effectiveness 0" > "$RUN/fs/etc/logging/logger_topics.txt"
fi

PX4_SYS_AUTOSTART=$AIRFRAME PX4_SIMULATOR=sihsim \
  "$BIN/px4" -d -s "$BUILD/etc/init.d-posix/rcS" "$BUILD/etc" > px4_console.txt 2>&1 &
PX4_PID=$!
trap 'kill $PX4_PID 2>/dev/null; wait $PX4_PID 2>/dev/null' EXIT

c() { echo "+ $*" >> commands.txt; "$BIN/px4-$1" "${@:2}" >> commands.txt 2>&1; }
sleep 12                                   # let the EKF converge
[ -x "$BIN/px4-rotor_effectiveness_estimator" ] && c rotor_effectiveness_estimator start   # read-only, always on
if [ "$RATE_CTRL" = indi ]; then           # swap the rate controller (needs the external module build)
  c mc_indi_rate_control start             # start first: in lockstep the sim stalls without a running rate controller
  sleep 1
  c mc_rate_control stop
  sleep 2
  c mc_indi_rate_control status
fi
if [ "${ALLOC:-px4}" = fta ]; then           # same lockstep rule: start the new one first
  c fault_tolerant_allocator start
  sleep 1
  c control_allocator stop
  sleep 2
fi

c commander takeoff
sleep 12                                   # climb to MIS_TAKEOFF_ALT and settle
if [ -n "${MANEUVER:-}" ]; then
  echo "+ maneuver $MANEUVER" >> commands.txt
  python3 "$ROOT/$MANEUVER" >> commands.txt 2>&1
  c commander mode auto:loiter
  sleep 3
fi
if [ "$FAIL" != "none" ]; then
  sleep "$((T_FAIL > 12 ? T_FAIL - 12 : 0))"
  if [ "$FAIL" = eff ]; then
    c param set SIH_MOT_FAIL_EFF "${FAULT_EFF:-0.5}"
    c param set SIH_MOT_FAIL_ID "$MOTOR"
  else
    c failure motor "$FAIL" -i "$MOTOR"
  fi
  sleep 10
fi
c commander land
sleep 16
c commander disarm -f
sleep 2
kill $PX4_PID; wait $PX4_PID 2>/dev/null; trap - EXIT

LOG=$(find "$RUN" -name '*.ulg' | sort | tail -1)
if [ -n "$LOG" ]; then cp "$LOG" "$RUN/$NAME.ulg"; echo "ULOG: $RUN/$NAME.ulg"; else echo "no ULog found"; fi
