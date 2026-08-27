# Joint-Space Control of a 7-DOF Manipulator in MuJoCo

A simulation study of joint-space PD control and point-to-point trajectory
generation for the Franka Emika Panda, built with [MuJoCo](https://mujoco.org/).
The project implements a computed-torque-style controller and measures how gain
selection, control rate, and time-scaling affect tracking accuracy and stability.

![Panda arm executing a minimum-jerk point-to-point move](media/demo.gif)

## Motivation

I first encountered manipulator kinematics in an undergraduate robotics course
(Denavit–Hartenberg convention, forward and inverse kinematics). This project
moves from paper derivations to a working simulation: modelling a real 7-DOF
arm, commanding its actuators, and measuring the closed-loop behaviour that
results.

## Scope

**Implemented:**

- Simulation of the Franka Emika Panda (MuJoCo Menagerie model)
- Joint-space PD controller with gravity/Coriolis compensation
- Per-joint gain tuning, scaled to each joint's effective inertia
- Minimum-jerk and linear time-scaling for point-to-point joint moves
- Trajectory logging and comparison of commanded vs. actual joint positions

**Next steps:**

- Damped least-squares inverse kinematics (stubbed in `src/kinematics.py`)
- Cartesian-space trajectory tracking
- Full computed-torque control with online inertia-matrix evaluation —
  motivated by Finding 5, which indicates the residual oscillation is not
  damping-limited

## Controller

The control law is a joint-space PD with feedforward compensation:

```
tau = Kp * (q_target - q) - Kd * q_dot + h(q, q_dot)
```

where `h(q, q_dot)` is the vector of gravity, Coriolis and centrifugal terms,
read from MuJoCo's `qfrc_bias`. Feeding these forward cancels the arm's own
dynamics so that the PD law acts on an approximately gravity-free system.

Gains are per-joint rather than scalar, because the effective inertia at each
joint differs substantially — joint 1 swings the entire arm, while joint 7
rotates only the hand:

```python
Kp = [600, 600, 600, 600, 250, 150, 50]
Kd = [140, 140, 140, 140,  55,  40, 12]
```

Simulation runs at 1 kHz (`model.opt.timestep = 0.001`).

## Trajectory generation

Point-to-point moves interpolate between two joint configurations using a
time-scaling `s(t) ∈ [0, 1]`:

```
q_target(t) = q_A + s(t) * (q_B - q_A)
```

Two scalings are compared. **Linear**, `s = t/T`, moves the target at constant
velocity. **Minimum-jerk**, `s = 10(t/T)³ − 15(t/T)⁴ + 6(t/T)⁵`, has zero first
and second derivatives at both endpoints, so the target starts and ends at rest.

![min-jerk vs linear time-scaling](media/smooth_comparison.png)

## Method

All results below are for **joint 1** (the base joint, index 0), which travels
furthest between the two test configurations. Tracking error is defined as
`q − q_target`. Reported final error is the **mean over the last 0.5 s** of a
run, with the quoted tolerance being one standard deviation over the same
window; a single end-of-run sample is not used, because the arm exhibits a
persistent low-amplitude oscillation (see Finding 5) that makes any instantaneous
reading unrepresentative.

Test move: `q_A = [0.0, −0.5, 0.0, −2.0, 0.0, 1.5, 0.8]` to
`q_B = [0.8, −0.3, 0.2, −1.5, 0.0, 1.2, 0.5]` rad, over `T = 3.0` s.

## Findings

### 1. Gravity compensation eliminates steady-state error

With the `qfrc_bias` feedforward term disabled, the arm settles visibly below its
commanded pose. The offset is small rather than dramatic, which is itself
informative: steady-state error scales inversely with `Kp`, so the stiff
proportional gains used here need only a small deflection to generate enough
restoring torque to balance gravity. This also shows why raising `Kp` is not a
substitute for feedforward compensation — driving the error to zero that way
would require unbounded stiffness, which becomes unstable long before it becomes
accurate.

### 2. Minimum-jerk trades tracking lag for velocity smoothness

Minimum-jerk produces the expected bell-shaped velocity profile, while linear
scaling steps to constant velocity and drops abruptly to zero at `t = T`.

The cost is visible in the position plot. Because minimum-jerk must reach a
higher mid-motion velocity to compensate for its gentle endpoints, it demands
more of the controller during the middle of the move, and the arm lags
noticeably behind the commanded target between roughly 0.5 s and 2 s. Linear
scaling, with its lower and constant target velocity, is tracked more closely
throughout. Peak joint speeds were 0.736 rad/s for minimum-jerk against
0.570 rad/s for linear over the same 3 s move.

### 3. The two scalings are indistinguishable in final accuracy

| scaling  | mean final error | residual oscillation (1σ) | peak speed  |
| -------- | ---------------- | ------------------------- | ----------- |
| min-jerk | −0.00432 rad     | ±0.00162 rad              | 0.736 rad/s |
| linear   | −0.00356 rad     | ±0.00148 rad              | 0.570 rad/s |

The 0.0008 rad difference in mean final error is smaller than the ±0.0016 rad
residual oscillation, so no accuracy advantage can be claimed for either
scaling. This is expected: once the trajectory has completed, both cases reduce
to the same PD regulation problem. The benefit of minimum-jerk lies in the
velocity profile during the move, not in where the arm ends up.

### 4. Control rate materially affects tracking error

Halving the integration timestep from 2 ms (500 Hz) to 1 ms (1 kHz) reduced
tracking error for both scalings and visibly reduced the amplitude of the
residual velocity oscillation. Under otherwise identical gains, linear scaling's
final error improved from approximately −0.0080 rad at 500 Hz to −0.0036 rad at
1 kHz.

This is consistent with the interaction between gain magnitude and timestep: the
damping torque is computed from the joint velocity at the start of each step and
held constant across it, so a shorter step reduces the over-correction that
produces step-to-step oscillation. It is the practical reason production
manipulator controllers run their torque loops at 1 kHz or higher. Note that
this mechanism is inferred from the observed dependence on timestep rather than
measured directly.

### 5. Additional damping does not remove the residual oscillation

Raising `Kd` from `[140, 140, 140, 140, 55, 40, 12]` to
`[200, 200, 200, 200, 80, 55, 18]` at 1 kHz degraded tracking on both scalings,
increasing final error and peak overshoot rather than reducing them. The
residual oscillation of roughly ±0.0016 rad therefore appears not to be
damping-limited, and cannot be removed by increasing `Kd` — consistent with the
earlier observation that excessive derivative gain reintroduces oscillation.

The likely explanation is the configuration-dependence of the manipulator's
dynamics: the inertia seen at each joint changes as the arm moves, and the joints
are dynamically coupled, so a fixed-gain PD law is necessarily a compromise
across the workspace rather than optimal at any single configuration. Addressing
this properly requires the full computed-torque law with the inertia matrix
evaluated online; the gravity compensation used here is its simplest component.

## Reproducibility

Runs are currently terminated by closing the viewer window, so simulated
durations vary between runs (typically 4.9–5.7 s). Because reported errors are
averaged over the final 0.5 s rather than sampled at a single instant, this does
not affect the comparisons above, but exact replication of individual figures
requires fixing the run duration. Adding a `--duration` flag and a
`--scaling {minjerk,linear}` flag, so that scalings are selected at the command
line rather than by editing the source, is a planned improvement.

## Environment

- MuJoCo (Python bindings), `pip install mujoco`
- Model: `franka_emika_panda` from
  [mujoco_menagerie](https://github.com/google-deepmind/mujoco_menagerie)
- Python 3.12, Windows 11
- NumPy, Matplotlib

## Setup

```bash
python -m venv .venv
.venv\Scripts\activate          # Windows;  source .venv/bin/activate on Linux/macOS
pip install -r requirements.txt
git clone https://github.com/google-deepmind/mujoco_menagerie
```

## Run

```bash
python scripts/run_demo.py --mode hold      # hold a pose against gravity
python scripts/run_demo.py --mode smooth    # point-to-point move
python scripts/plot_smooth.py               # generate the comparison figure
```

To compare time-scalings, run `--mode smooth` once with each scaling selected in
`run_demo.py`, saving to `media/smooth_minjerk.csv` and `media/smooth_linear.csv`
respectively, then run `plot_smooth.py`.

## Project structure

```
src/
  controllers.py    joint-space PD with gravity compensation
  kinematics.py     forward kinematics; IK stub (not yet implemented)
  trajectories.py   min-jerk time-scaling; circle/figure-8 (unused so far)
scripts/
  run_demo.py       simulation entry point
  plot_smooth.py    min-jerk vs linear comparison figure and statistics
  plot_error.py     Cartesian tracking-error plotting (for future work)
```

## References

- K. M. Lynch and F. C. Park, _Modern Robotics: Mechanics, Planning, and
  Control_, Cambridge University Press, 2017.
- MuJoCo documentation and the DeepMind `mujoco_menagerie` model zoo.

## License

MIT — see [LICENSE](LICENSE).
