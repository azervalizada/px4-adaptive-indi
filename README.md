# px4-adaptive-indi

[![CI](https://github.com/azervalizada/px4-adaptive-indi/actions/workflows/ci.yml/badge.svg)](https://github.com/azervalizada/px4-adaptive-indi/actions/workflows/ci.yml)

Adaptive Incremental Nonlinear Dynamic Inversion (INDI) with online rotor-fault
identification, implemented as PX4 flight-control modules in C++ and tested in PX4
software-in-the-loop (SIH) on a quadrotor and a standard VTOL (quadplane).

> **Scope.** This is an independent engineering project: a PX4 implementation of the
> ideas, not the code behind any publication. Results here are from PX4 SITL and are
> not reported in, or taken from, the author's research paper on the same topic.

**Status:** steps 1-5 done. INDI rate control, an onboard estimator that finds which rotor
lost how much thrust within about 0.1 s, and a fault-tolerant allocator that uses it. Together
they keep a quadrotor at altitude with one rotor down to **20 % of its thrust** (stock PX4:
50 %), losing at most 0.12 m. Complete loss of a rotor is not handled yet.

## Why

PX4's multicopter rate loop is a PID controller and its control allocator assumes
nominal actuator effectiveness unless a failure is reported to it. When a rotor loses
thrust *without* that being detected, the stock stack has no way to learn it. This
project adds:

1. an INDI angular-rate controller as a drop-in replacement for `mc_rate_control`;
2. online identification of per-rotor effectiveness (recursive least squares with a
   change-triggered covariance reset), published on its own uORB topic;
3. a fault-tolerant control allocator that uses that estimate and gives up yaw before
   thrust, so a weakened rotor makes the vehicle spin instead of fall;
4. scripted, reproducible SITL fault scenarios with ULog-based evaluation, and a small PX4
   patch that makes partial rotor faults simulable at all.

## Headline result

![Allocator sweep: stock PX4 allocation vs fault-tolerant allocation](figures/07_allocator_sweep.png)

*A narrative write-up of the whole project: [docs/writeup.md](docs/writeup.md).*

Rotor 1 of a PX4 SIH quadrotor silently drops to a fraction η of its thrust while hovering at
5 m. With PX4's own control allocation the vehicle cannot stay airborne below η ≈ 0.5. With the
fault-tolerant allocator from this repository, fed by the onboard effectiveness estimate, it
**holds altitude down to η = 0.2 and loses at most 0.12 m**, spinning about its vertical axis
instead. Below that the spin gets too fast for PX4's attitude control (next step).

| η | INDI + PX4 allocator | INDI + FT allocator, no estimate | **INDI + FT allocator + estimate** |
|---|---|---|---|
| 0.5 | 0.33 m | 0.32 m | **0.02 m** |
| 0.4 | lost | 0.39 m | **0.03 m** |
| 0.3 | lost | 0.45 m | **0.05 m** |
| 0.2 | lost | 0.52 m | **0.12 m** |
| 0.1, 0 | lost | lost | lost |

(altitude loss in the 10 s after the fault; "lost" = reached the ground)

## Repository layout

```
src/modules/mc_indi_rate_control/          the INDI rate controller (PX4 external module)
src/modules/rotor_effectiveness_estimator/ online per-rotor effectiveness (RLS), publishes rotor_effectiveness
src/modules/fault_tolerant_allocator/      quad X allocation with the estimate, roll/pitch > thrust > yaw
msg/RotorEffectiveness.msg                 the new uORB message
tests/                                     host unit tests (no PX4 runtime needed)
patches/                            small PX4 patch: partial rotor effectiveness in SIH
results/                            metrics tables (CSV)
scripts/
  sih_flight.sh               headless SIH flight: takeoff → hover → (maneuver) → (fault) → land
  maneuvers/excite.py         3-2-1-1 body-rate excitation in offboard mode
  identify_effectiveness.py   G and actuator time constant from a ULog
  compare_tracking.py         rate-tracking comparison of two controllers
  sweep_eff.sh                partial-fault sweep, PID and INDI
  fault_metrics.py            metrics and summary figure of the sweep
  identify_motor_effectiveness.py   per-motor effectiveness matrix for the estimator
  rls_reference.py            Python reference of the onboard estimator, runs on a ULog
  estimator_eval.py           onboard estimate vs the injected fault
  plot_ulog.py                overview plots from one or more ULogs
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
git -C PX4-Autopilot apply ../patches/0001-simulator_sih-partial-motor-effectiveness.patch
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

## Fault injection in SIH

| fault | how | effect |
|---|---|---|
| rotor stuck | `failure motor stuck -i N` | rotor commanded but gives zero thrust, ESC reports 0 RPM; not reported to the allocator |
| rotor stopped, undetected | `failure motor wrong -i N` with `CA_FAILURE_MODE` ≥ 1 | the allocator stops that output without removing it from the allocation |
| rotor failed, detected | `failure motor off -i N` with `CA_FAILURE_MODE` ≥ 1 | reported as failed; the allocator reconfigures |
| **partial loss, undetected** | `param set SIH_MOT_FAIL_EFF η` then `param set SIH_MOT_FAIL_ID N` | rotor delivers a fraction η of its command; **added by this project** |

The last row is
[`patches/0001-simulator_sih-partial-motor-effectiveness.patch`](patches/0001-simulator_sih-partial-motor-effectiveness.patch)
(45 lines in `simulator_sih`). PX4 has no way to simulate a partially effective rotor, which is
the realistic case for a damaged propeller or a degraded motor or ESC, and the case adaptive
control is for. SIH logs `motor N effectiveness η` when it takes effect, which marks the fault
time in the ULog. Submitted upstream as a PX4 pull request.

## The INDI rate controller (`src/modules/mc_indi_rate_control`)

A drop-in replacement for PX4's `mc_rate_control`: same inputs (`vehicle_rates_setpoint`,
`vehicle_angular_velocity`) and outputs (`vehicle_torque_setpoint`, `vehicle_thrust_setpoint`),
built as an out-of-tree module so the PX4 source stays untouched.

```
mc_att_control ──vehicle_rates_setpoint──▶ mc_indi_rate_control ──vehicle_torque_setpoint──▶
control_allocator ──actuator_motors──▶ output driver / SIH
```

Torque-level INDI, per axis:

    tau_cmd = tau_f + G⁻¹ (alpha_ref − alpha_f),    alpha_ref = K (omega_sp − omega)

- **alpha_f** is PX4's own angular acceleration (`vehicle_angular_velocity.xyz_derivative`):
  the gyro after the `IMU_GYRO_CUTOFF` 2nd-order low-pass, differentiated, then the
  `IMU_DGYRO_CUTOFF` 1st-order low-pass.
- **tau_f** is the torque actually applied (last command minus the allocator's
  `unallocated_torque`), passed through a first-order actuator model and through the
  *same* two filters, so both sides of the increment carry the same delay.
- **Yaw**: PX4's normalized yaw torque has small effectiveness, so G⁻¹ turns acceleration
  noise into motor chatter. An extra low-pass (`INDI_YAW_CUTOFF`, 3 Hz) is applied to both
  alpha_f and tau_f on yaw only. It cut yaw torque noise from 0.033 to 0.006.
- No integrator: steady offsets are absorbed by the increment itself.
- The math is in a header-only class, [`IndiRateCore.hpp`](src/modules/mc_indi_rate_control/IndiRateCore.hpp),
  with no PX4 dependency beyond `matrix` and the filters, so it can be unit tested on the host.

| parameter | default | meaning |
|---|---|---|
| `INDI_K_ROLL/PITCH/YAW` | 15 / 15 / 5 1/s | rate-error to reference-acceleration gain |
| `INDI_G_ROLL/PITCH/YAW` | 118 / 120 / 13.5 rad/s² | control effectiveness (identified, see below) |
| `INDI_ACT_TAU` | 0.05 s | actuator time constant (identified) |
| `INDI_YAW_CUTOFF` | 3 Hz | extra yaw low-pass on both sides of the increment |

With a first-order actuator the closed rate loop has damping ratio
ζ = 1 / (2√(K·τ_act)). K = 15 gives ζ ≈ 0.58; K = 25 was tried and overshot by about 25 %,
as that formula predicts (ζ ≈ 0.45).

### Identifying G and the actuator time constant

`scripts/identify_effectiveness.py` fits, per axis, alpha = G·tau_f + D·omega_f + c on an
excitation flight (`scripts/maneuvers/excite.py`: 3-2-1-1 body-rate inputs in offboard mode,
logged at full rate with `SDLOG_PROFILE` system-identification bit). tau_f goes through the
same filter chain as the module uses; the actuator time constant is scanned.

| | roll | pitch | yaw |
|---|---|---|---|
| G [rad/s² per unit torque] | 117.6 | 119.5 | 13.5 |
| R² | 0.97 | 0.97 | 0.41 |

The best actuator time constant was **0.050 s, equal to SIH's true `SIH_T_TAU`**, which checks
both the method and the filter replication. Hover alone was not enough (R² ≈ 0.15): it has
too little excitation. Yaw stays poorly identified because its torque is small next to the
noise; INDI tolerates moderate G errors, which step 3 will test.

### Results

**Rate tracking** (3-2-1-1 inputs, 70 deg/s roll/pitch, 46 deg/s yaw):

![Rate tracking, stock PID vs INDI](figures/02_rate_tracking_pid_vs_indi.png)

| RMS rate error [deg/s] | roll | pitch | yaw |
|---|---|---|---|
| stock PID | 43.3 | 43.1 | 33.8 |
| INDI | 45.7 | 45.4 | 31.3 |

INDI matches the tuned stock PID with a single physically meaningful gain per axis and no
integrator; it is better on yaw. Most of the remaining error on these step inputs is the
actuator lag that no rate controller can remove. Hover torque noise is about twice the
PID's on roll/pitch (0.0045 vs 0.0022 normalized), the usual price of feeding back
measured acceleration.

**Complete loss of one rotor** (rotor 1 `stuck` in hover at 5 m):

![Rotor loss, stock PID vs INDI](figures/03_rotor_loss_pid_vs_indi.png)

Both controllers lose the vehicle: it hits the ground 1.34 s (PID) and 1.32 s (INDI) after
the fault. This is expected. With one of four rotors gone, roll, pitch and yaw can no longer
be controlled at the same time; surviving requires giving up yaw (spinning flight). The
benefit of INDI and of online identification is for *partial* faults and model errors,
which are steps 3-4.

### Partial rotor faults (step 3)

Hover at 5 m, then rotor 1 silently drops to a fraction η of its command
(`scripts/sweep_eff.sh`). Nothing tells PX4 about it. Metrics over the next 10 s
(`scripts/fault_metrics.py`, table in [`results/partial_fault_sweep.csv`](results/partial_fault_sweep.csv)):

![Partial rotor-fault sweep, stock PID vs INDI](figures/04_partial_fault_sweep.png)

| η | | peak tilt [deg] | altitude loss [m] | peak horizontal dev. [m] | outcome |
|---|---|---|---|---|---|
| 0.7 | PID | 5.6 | 0.12 | 0.29 | holds |
| | **INDI** | **2.5** | 0.14 | **0.06** | holds |
| 0.5 | PID | 11.7 | 0.70 | 0.61 | holds |
| | **INDI** | **5.4** | **0.33** | **0.09** | holds |
| 0.4 | PID | 16.2 | to ground | 0.76 | descends, 1.8 m/s |
| | INDI | 6.7 | to ground | 0.11 | descends level, 1.8 m/s |
| 0.2 | PID | 23.6 | to ground | 0.94 | descends spinning, 4.1 m/s |
| | INDI | 10.3 | to ground | 0.11 | descends spinning, 4.1 m/s |

![η = 0.5, stock PID vs INDI](figures/05_eta050_pid_vs_indi.png)

- **While the vehicle can hold altitude (η ≥ 0.5), INDI halves the peak tilt and keeps the
  position excursion 5-7x smaller**, with no knowledge of the fault and no gain changes. The PID
  needs its integrator to wind up before it cancels the new torque imbalance; INDI sees the
  imbalance at once as a difference between commanded and measured angular acceleration.
- **Below η ≈ 0.5 neither controller can stay airborne, and that is physics, not tuning.** In
  this quad model, holding roll, pitch *and* yaw torque at zero forces all four rotors to give
  the same thrust. Each is then capped by the weak rotor's η, so the vehicle can only hover while
  η exceeds the hover throttle (0.50 here). The measured boundary falls exactly there. Below it
  the allocator gives up yaw first (spinning at about 200 deg/s for η ≤ 0.3) and the vehicle
  descends. INDI still keeps it level (7-10° against 16-24°) and on the spot.
- What would extend the boundary is **deliberately giving up yaw**: let the vehicle spin and
  use the freed thrust to hold altitude. That needs to know *which* rotor is weak and *how weak*,
  which is what the online identification in step 4 provides.

## Online rotor-effectiveness estimation (`src/modules/rotor_effectiveness_estimator`)

A read-only module that runs next to whichever rate controller is active and publishes, on
a new uORB topic `rotor_effectiveness`, how much thrust each rotor still delivers (η, 1 =
healthy), the estimate's variance, an innovation test ratio and a reset counter.

**Measurement model.** Per gyro sample, with the motor commands u passed through the actuator
model and the same filters as each measurement:

    alpha_k − D·omega_k = Σ_i s_k,i b_k u_i η_i     (k = roll, pitch, yaw)
    a_z + c_d·v_bz      = Σ_i −k_T u_i η_i          (body-z specific force, vertical drag)

In hover these four equations fix the four η, so no extra excitation is needed. b, k_T, D and c_d
come from `scripts/identify_motor_effectiveness.py` on a healthy excitation flight: b = 41.6 /
42.2 / 3.4 rad/s² per unit command (R² 0.97 on roll and pitch), k_T = 5.00 m/s², c_d = 1.00 1/s.
The last two equal SIH's true values (four rotors' thrust over mass, and `SIH_KDV`/mass). The
vertical-drag term is not optional: without it every η came out about 30 % too high in a 3 m/s
descent.

**Estimator.** Multi-output recursive least squares on η with exponential forgetting (2 s), rows
weighted by their noise. A **change detector** low-passes the normalized innovation squared;
when it stays above 20 (about 4 when the model fits), the covariance is reset so the estimate
jumps to the new fault instead of averaging old and new behaviour. The detector is held off
on the ground: PX4's land detector reports "not landed" while the rotors spin up, and the
ground reaction would look like a fault, so the estimator also requires 0.5 m of height and
one second of free flight.

The algorithm was tuned first in Python ([`scripts/rls_reference.py`](scripts/rls_reference.py),
same equations) on recorded logs, then ported; [`tests/test_rotor_effectiveness_rls.cpp`](tests/test_rotor_effectiveness_rls.cpp)
checks the C++ class on synthetic data on the host.

### Results

![Onboard estimate after faults of different severity](figures/06_rotor_effectiveness_estimate.png)

All 12 flights of the fault sweep (6 severities × 2 controllers), estimate 1-9 s after the fault:

| true η | estimated η, faulty rotor | healthy rotors | detected after | within 0.05 after |
|---|---|---|---|---|
| 0.70 | 0.700 / 0.700 | 0.999 - 1.001 | 0.10 s | 0.12-0.14 s |
| 0.50 | 0.498 / 0.499 | 0.996 - 1.005 | 0.08 s | 0.12-0.14 s |
| 0.40 | 0.389 / 0.393 | 0.970 - 1.019 | 0.08 s | 0.12-0.14 s |
| 0.30 | 0.282 / 0.287 | 0.934 - 1.039 | 0.08 s | 0.10-0.14 s |
| 0.20 | 0.181 / 0.184 | 0.887 - 1.051 | 0.07 s | 0.11-0.13 s |

(faulty-rotor column: PID / INDI flight)

- **No false alarms**: zero covariance resets in 88 s of airborne time without a fault,
  including the 3-2-1-1 excitation maneuvers at 70 deg/s with both controllers; estimates stayed
  within 0.90-1.10.
- Just after the fault, rotor 2 (diagonally opposite) dips for about a second: rotors 1 and 2
  push yaw the same way, and the data separate them only as the vehicle rebalances.
- For η ≤ 0.3 the vehicle spins at about 200 deg/s while it descends. The simple rate-damping
  term then fits less well, and the healthy rotors' estimates spread by up to ±10 %. The
  faulty rotor is still identified within 0.02.

The next section uses the estimate in the control allocation.

## Fault-tolerant allocation (`src/modules/fault_tolerant_allocator`)

**Why the vehicle sank.** With rotor 1 at η = 0.3, PX4's sequential-desaturation allocator
first mixes roll and pitch, finds the weak rotor saturated and **lowers the collective thrust**
to make room, then adds whatever yaw still fits. It also believes rotor 1 is healthy. Yet the
physics leave room: if yaw is let go, rotor 1 and its diagonal partner (rotor 2) can run at 0.3
of full thrust while rotors 3 and 4 run at 0.69, which balances roll and pitch and still adds
up to hover thrust. The price is a yaw torque, so the vehicle spins. It settles at about
190 deg/s, where rotor drag balances that torque.

**What the allocator does.** It works in effective thrusts T_i = η_i·u_i, bounded by
0 ≤ T_i ≤ η_i, with η from `rotor_effectiveness`. Roll, pitch, yaw and collective are four
linear combinations of the four T_i, so with fixed roll, pitch and collective each rotor's
bound gives an interval for yaw. The allocator applies the priorities **roll/pitch >
thrust > yaw**:

- it clips the requested yaw to the intersection of those intervals;
- if the intersection is empty, it lowers the collective to the largest value that leaves a
  feasible yaw (the infeasibility is convex in the collective: a ternary search, then a bisection);
- only if no collective works does it scale roll and pitch.

It publishes `actuator_motors` and the saturation feedback (`control_allocator_status`) that
INDI uses to know which torque was really applied. It replaces `control_allocator` at runtime
(`ALLOC=fta`). The core is header-only
([`QuadFaultTolerantAllocation.hpp`](src/modules/fault_tolerant_allocator/QuadFaultTolerantAllocation.hpp))
and has its own host test.

### Results

![η = 0.3: PX4 allocator vs fault-tolerant allocator](figures/08_eta030_px4_allocator_vs_fta.png)

At η = 0.3 (figure above) the PX4 allocator lets the vehicle drop 5 m in about 2 s; it then
hops along the ground. The fault-tolerant allocator keeps it at 5 m (−0.05 m), within 0.06 m
horizontally and 5° of tilt, spinning at about 190 deg/s, and lands it on command. Over the
sweep (headline figure, `results/allocator_sweep.csv`):

- **The priorities alone do most of the work.** Even without the estimate (assuming η = 1)
  the vehicle stays up to η = 0.2, losing about 0.4-0.5 m: INDI absorbs the model error.
- **The estimate removes the remaining sag.** Altitude loss drops 4-16x (0.32 → 0.02 m at
  η = 0.5, 0.52 → 0.12 m at η = 0.2), because the allocator puts the right command on the
  weak rotor from the start instead of waiting for INDI's correction. In closed loop the
  estimator still finds η within 0.012 (0.291 for 0.30, 0.188 for 0.20).
- **Limit: η ≤ 0.1, including complete loss.** The spin reaches 350-450 deg/s and the vehicle
  flips. The allocation is still feasible; what fails is PX4's cascaded attitude control,
  which assumes yaw is controlled. Flying a spinning vehicle needs reduced-attitude
  ("primary axis") control, as in Mueller and D'Andrea (ICRA 2014). That is the next step.

## Running the experiments

```bash
(cd PX4-Autopilot && make px4_sitl_default EXTERNAL_MODULES_LOCATION=$(pwd)/..)
RATE_CTRL=indi scripts/sih_flight.sh hover_indi
RATE_CTRL=indi MANEUVER=scripts/maneuvers/excite.py scripts/sih_flight.sh excite_indi
python3 scripts/compare_tracking.py runs/excite_pid/excite_pid.ulg runs/excite_indi/excite_indi.ulg --labels PID INDI
python3 scripts/identify_effectiveness.py runs/excite_pid/excite_pid.ulg
scripts/sweep_eff.sh                                   # 12 flights, about 13 min
CONFIGS="indi indi_fta_noest indi_fta" scripts/sweep_eff.sh 0.5 0.4 0.3 0.25 0.2 0.1 0.0
python3 scripts/fault_metrics.py --configs indi indi_fta_noest indi_fta --csv results/allocator_sweep.csv -o figures/07_allocator_sweep.png
RATE_CTRL=indi ALLOC=fta FAULT_EFF=0.3 scripts/sih_flight.sh eff030_indi_fta eff 1 15
python3 scripts/fault_metrics.py
python3 scripts/estimator_eval.py runs/eff0*/*.ulg runs/excite_*/*.ulg
```

Host unit tests of the estimator and the allocator (the first needs PX4's matrix headers, the
second nothing):

```bash
g++ -std=c++17 -O2 -I PX4-Autopilot/src/lib -I PX4-Autopilot/platforms/common/include \
    -I tests/stubs -I src/modules/rotor_effectiveness_estimator \
    tests/test_rotor_effectiveness_rls.cpp -o /tmp/test_rls && /tmp/test_rls
g++ -std=c++17 -O2 -I src/modules/fault_tolerant_allocator \
    tests/test_quad_fault_tolerant_allocation.cpp -o /tmp/test_fta && /tmp/test_fta
```

`sih_flight.sh` also starts `rotor_effectiveness_estimator` in every flight and adds
`rotor_effectiveness` to the log (through `fs/etc/logging/logger_topics.txt` in the run folder).
`RATE_CTRL=indi` starts `mc_indi_rate_control` and then stops `mc_rate_control`. The order
matters: in SITL lockstep the simulator only advances once the control chain has produced
actuator outputs, so stopping the PID first freezes simulated time.

## Continuous integration

Every push runs [`.github/workflows/ci.yml`](.github/workflows/ci.yml) on GitHub Actions:

1. **Unit tests (host):** the estimator and allocation cores are compiled against PX4's matrix
   library alone (a sparse checkout of PX4 at the pinned commit) and run.
2. **SITL rotor-fault scenario:** PX4 is built at the pinned commit with the SIH patch and this
   repository's modules. Then a full flight runs: rotor 1 silently drops to 30 % in hover, with
   INDI, the estimator and the fault-tolerant allocator. [`scripts/ci_check.py`](scripts/ci_check.py)
   fails the build unless all of these hold:
   - the vehicle stays airborne, losing less than 0.3 m;
   - the estimator detects the fault within 0.3 s, with no reset before it;
   - the faulty rotor's η is estimated within 0.05;
   - the healthy rotors' η stay within 0.1 of 1.

   The log, console output and a plot are kept as build artifacts. The check is also a quick
   way to verify a change locally:

```bash
RATE_CTRL=indi ALLOC=fta FAULT_EFF=0.3 scripts/sih_flight.sh ci_eff030 eff 1 15
python3 scripts/ci_check.py runs/ci_eff030/ci_eff030.ulg
```

## Roadmap

1. ✅ Environment, SIH test harness, logging, stock-PID fault baseline
2. ✅ `mc_indi_rate_control`: baseline INDI, identified G, compared with PID
3. ✅ Partial-fault SIH patch and severity sweep, PID vs INDI
4. ✅ Onboard RLS rotor-effectiveness estimation with change detection, new uORB topic
5. ✅ Fault-tolerant allocation with the estimate: yaw given up before thrust, η down to 0.2
6. ⬜ Spinning flight (reduced-attitude control) for η ≤ 0.1 and complete rotor loss
7. ⬜ `standard_vtol`: faults in hover and during the forward transition
8. ✅ CI: unit tests and a SITL fault scenario with acceptance checks on GitHub Actions
9. ✅ Write-up ([docs/writeup.md](docs/writeup.md)); SIH patch submitted to PX4 as a pull request
   (branch [`azervalizada/sih-partial-motor-effectiveness`](https://github.com/azervalizada/PX4-Autopilot/tree/azervalizada/sih-partial-motor-effectiveness))

## License

BSD 3-Clause, the same as PX4.
