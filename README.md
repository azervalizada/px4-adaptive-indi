# px4-adaptive-indi

Adaptive Incremental Nonlinear Dynamic Inversion (INDI) with online rotor-fault
identification, implemented as PX4 flight-control modules in C++ and tested in PX4
software-in-the-loop (SIH) on a quadrotor and a standard VTOL (quadplane).

> **Scope.** This is an independent engineering project: a PX4 implementation of the
> ideas, not the code behind any publication. Results here are from PX4 SITL and are
> not reported in, or taken from, the author's research paper on the same topic.

**Status:** step 1 of 7 done (environment, test harness, stock-PX4 fault baseline).
The INDI module is next.

## Why

PX4's multicopter rate loop is a PID controller and its control allocator assumes
nominal actuator effectiveness unless a failure is reported to it. When a rotor loses
thrust *without* that being detected, the stock stack has no way to learn it. This
project adds:

1. an INDI angular-rate controller as a drop-in replacement for `mc_rate_control`;
2. online identification of per-rotor effectiveness (recursive least squares with a
   change-triggered covariance reset), published on its own uORB topic;
3. scripted, reproducible SITL fault scenarios with ULog-based evaluation.

## First result: stock PX4 under an undetected rotor failure

![Stock PX4 PID, hover at 5 m, rotor 1 stuck at t≈26 s](figures/01_pid_hover_vs_motor1_stuck.png)

PX4 `sihsim_quadx`, stock PID rate controller, 5 m hover. At t≈26 s rotor 1 is failed
with `failure motor stuck -i 1` (commanded, but produces no thrust). The vehicle rolls
to about 125° within roughly one second and falls from 5 m. The allocator is unaware
of the failure and saturates rotor 1's command at 1.0. This is the baseline the INDI and
RLS modules are compared against.

## Repository layout

```
scripts/
  sih_flight.sh   headless SIH flight: takeoff → hover → (fault) → land, saves the ULog
  plot_ulog.py    comparison plots from one or more ULogs
runs/             console output and command transcript of each flight (ULogs not committed)
figures/          plots
```

## Setup

Tested on Ubuntu 24.04, gcc 13.3, CMake 3.28, against PX4 `main` at
[`1b9faa6b`](https://github.com/PX4/PX4-Autopilot/commit/1b9faa6b) (11 Dec 2026).

```bash
git clone https://github.com/azervalizada/px4-adaptive-indi.git
cd px4-adaptive-indi
git clone --recurse-submodules https://github.com/PX4/PX4-Autopilot.git
(cd PX4-Autopilot && git checkout 1b9faa6b && git submodule update --init --recursive)
pip install -r PX4-Autopilot/Tools/setup/requirements.txt pyulog
sudo apt install ccache
(cd PX4-Autopilot && DONT_RUN=1 make px4_sitl_default)
```

If some submodules cannot be fetched (e.g. the ModalAI VOXL2 ones hosted on GitLab),
they are not needed for SITL; build with `GIT_SUBMODULES_ARE_EVIL=1`.

The simulator is **SIH**, PX4's built-in simulator, so no Gazebo is needed and it runs
headless. Airframes: `10040 sihsim_quadx`, `10043 sihsim_standard_vtol`.

## Running a flight

```bash
scripts/sih_flight.sh hover_baseline                    # no fault
scripts/sih_flight.sh motor1_stuck_pid stuck 1 15       # rotor 1 stuck 15 s after takeoff command
AIRFRAME=10043 scripts/sih_flight.sh vtol_hover         # standard VTOL
python3 scripts/plot_ulog.py runs/hover_baseline/hover_baseline.ulg \
        runs/motor1_stuck_pid/motor1_stuck_pid.ulg -o figures/compare.png
```

## Fault injection in SIH: what actually takes effect

| command | effect in SIH |
|---|---|
| `failure motor stuck -i N` | **applied**: rotor is commanded but gives zero thrust, ESC reports 0 RPM (`simulator_sih/sih.cpp`, `read_motors()`) |
| `failure motor wrong -i N` | accepted, but **no effect** in SIH (motor command and RPM unchanged in the log) |
| `failure motor off -i N` | detected failure: reported to the allocator, handled per `CA_FAILURE_MODE` |

Partial loss of effectiveness (a rotor producing only a fraction η of its nominal thrust)
is not available in PX4. It would go into `read_motors()` in `simulator_sih/sih.cpp`,
next to the stuck-motor mask, as a per-motor scale on `_u[i]`. That is a small change and
a candidate for an upstream PR.

## Where the INDI module plugs in

Multicopter data flow:

```
mc_att_control ──vehicle_rates_setpoint──▶ mc_rate_control (PID) ──vehicle_torque_setpoint──▶
control_allocator ──actuator_motors──▶ output driver / SIH        vehicle_thrust_setpoint
```

- `mc_rate_control` runs on every new `vehicle_angular_velocity` sample. That message
  carries both `xyz` (gyro) and `xyz_derivative` (angular acceleration, filtered with
  `IMU_DGYRO_CUTOFF`), so the signal INDI needs is already there.
- Output is normalized torque in [-1, 1] on `vehicle_torque_setpoint`
  (`vehicle_torque_setpoint_virtual_mc` for VTOL).
- Saturation feedback comes from `control_allocator_status.unallocated_torque`.
- Started from `ROMFS/px4fmu_common/init.d/rc.mc_apps`.

**Plan.** A module `mc_indi_rate_control` with the same input and output topics as
`mc_rate_control`, doing INDI at torque level:

    τ_cmd = τ_f + G⁻¹ (α_ref − α_f),    α_ref = K (ω_sp − ω)

where τ_f is the previously applied torque passed through the **same** filter as the
measured angular acceleration α_f. Under saturation τ_f should be the torque the
allocator actually achieved (setpoint minus `unallocated_torque`). A parameter switches
back to the PID.

The module lives in this repository and is built with PX4's external-module support,
so the PX4 source stays untouched:

```bash
make px4_sitl_default EXTERNAL_MODULES_LOCATION=$(pwd)/../modules
```

## Roadmap

1. ✅ Environment, SIH test harness, logging, stock-PID fault baseline
2. ⬜ `mc_indi_rate_control`: baseline INDI, compared with PID in hover and step tests
3. ⬜ Fault scenarios (`stuck`, plus a SIH patch for partial effectiveness η)
4. ⬜ RLS rotor-effectiveness identification with change-triggered covariance reset, new uORB topic
5. ⬜ `standard_vtol`: faults in hover and during the forward transition
6. ⬜ Unit tests (gtest), scripted scenarios, GitHub Actions running SITL
7. ⬜ Write-up and upstream contributions

## License

BSD 3-Clause, the same as PX4.
