# Keeping a quadrotor in the air when a rotor quietly loses thrust

*A PX4 project: INDI rate control, online rotor-effectiveness estimation and fault-tolerant
allocation, tested in PX4's SIH simulator. Code, scripts and CI:
[github.com/azervalizada/px4-adaptive-indi](https://github.com/azervalizada/px4-adaptive-indi).*

## The problem

A propeller gets a crack, a motor overheats, an ESC degrades. The rotor keeps turning but gives
less thrust than it is commanded to, and nothing tells the autopilot. I wanted to know what
PX4 does in that case, and how far it can be pushed.

PX4 had no way to simulate it. Its failure injection can stop a motor, not weaken one. So the
first step was a 45-line patch to SIH, PX4's built-in simulator: one parameter picks a motor,
another sets the fraction η of its command it still delivers. With it, a sweep over η runs
from a script, headless, one minute per flight.

The answer for stock PX4: the vehicle copes with mild faults, and falls once η drops below
about 0.5.

## Why 0.5 is a wall

In an X quadrotor, roll, pitch and yaw torque and the total thrust are four linear
combinations of the four rotor thrusts. Holding roll, pitch and yaw at zero together forces
all four thrusts to be equal. With one rotor capped at η of full thrust, every rotor is then
capped at η, so the vehicle can only hover while η exceeds the hover throttle, here 0.50. The
measured boundary sat exactly there.

That boundary is physics, not tuning. To get past it, one of the three axes has to go. Yaw is
the obvious candidate: position and altitude do not need it. If the vehicle may spin, the weak
rotor and its diagonal partner can run at the weak rotor's thrust and the other pair higher,
which balances roll and pitch and still adds up to hover thrust.

## Three modules

All three are PX4 out-of-tree modules: they build with PX4 without changing its source.

**1. INDI rate control.** Incremental Nonlinear Dynamic Inversion replaces the PID rate loop.
Instead of integrating an error, it compares the angular acceleration it asked for with the
one it measures and corrects the torque by the difference. The applied torque goes through the
same filters as the measured acceleration ("synchronous filtering"), otherwise the two sides of
the comparison are out of step. I identified the control effectiveness and the motor time
constant from an excitation flight (3-2-1-1 rate inputs); the time constant came out as
0.050 s, SIH's true value. INDI tracks rates as well as the tuned PID. Under a partial fault,
before any estimate is used, it halves the peak tilt and cuts the position excursion 5-7x,
because it sees the missing acceleration at once instead of waiting for an integrator.

**2. Rotor-effectiveness estimator.** Angular acceleration about three axes plus the vertical
specific force give four equations per sample in the four unknown η, so they can be estimated
in plain hover. A multi-output recursive least squares estimator with exponential forgetting
does it, and a change detector on the normalized innovation resets its covariance when a new
fault appears. Result over 12 faulted flights: the fault is detected in about 0.08 s, the
faulty rotor's η is within 0.02 after about 0.1 s, and there were no false alarms in 88 s of
fault-free flight including aggressive maneuvers.

**3. Fault-tolerant allocator.** It replaces PX4's control allocator. It works in effective
thrusts η·u with the estimated η and allocates with the priorities roll/pitch, then thrust,
then yaw. For fixed roll, pitch and thrust, each rotor's limits give an interval for the yaw
torque, so the feasible yaw is an intersection of intervals and the whole allocation is closed
form.

## Result

| η | INDI + PX4 allocator | + FT allocator, no estimate | + FT allocator + estimate |
|---|---|---|---|
| 0.5 | 0.33 m | 0.32 m | **0.02 m** |
| 0.4 | lost | 0.39 m | **0.03 m** |
| 0.3 | lost | 0.45 m | **0.05 m** |
| 0.2 | lost | 0.52 m | **0.12 m** |

(altitude lost in the 10 s after the fault)

With the estimate the vehicle holds altitude down to 20 % thrust on one rotor, spinning at
about 190-270 deg/s. The allocation priorities alone already move the boundary; the estimate
removes most of the remaining sag, because the allocator commands the weak rotor correctly from
the start instead of relying on INDI to correct it.

## What failed, and what is next

Below η = 0.2, including complete rotor loss, the vehicle still flips. The allocation is still
feasible; PX4's cascaded attitude control is not. It assumes yaw is controlled, and at
350-450 deg/s of spin it loses roll and pitch too. A spinning vehicle needs reduced-attitude
("primary axis") control, as in Mueller and D'Andrea (ICRA 2014). That is the next step.

Everything here is simulation. SIH's rotors are linear in command and there is no wind. On a
real vehicle the same identification flights would give different numbers, but the method
carries over.

## Engineering notes

Some lessons that cost time:

- **Lockstep.** In PX4 SITL the simulator only advances once the control chain has produced
  actuator outputs. Stopping the old controller before starting the new one froze simulated
  time.
- **Missing drag term.** Leaving vertical drag out of the estimator's model made every η about
  30 % too high in a descent.
- **Ground contact.** PX4's land detector reports "airborne" while the rotors spin up on the
  ground, and the ground reaction looks exactly like a fault, so the estimator needs its own
  height gate.
- **Gyro samples.** An estimator on a low-priority work queue misses gyro samples, which
  silently breaks any filter that assumes a fixed rate.

Every number in this text comes from a scripted flight in the repository, and CI rebuilds PX4
with the modules and re-flies a 30 % fault on every push.
