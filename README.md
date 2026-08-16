# Joint-Space Control of a 7-DOF Manipulator in MuJoCo

A simulation study of joint-space PD control with gravity compensation on the
Franka Emika Panda, built with [MuJoCo](https://mujoco.org/). The project
implements a computed-torque-style controller and investigates how gain
selection affects steady-state error and stability.

## Motivation

I first encountered manipulator kinematics in an undergraduate robotics course
(Denavit–Hartenberg convention, forward and inverse kinematics). This project
moves from paper derivations to a working simulation: modelling a real 7-DOF
arm, commanding its actuators, and reasoning about the closed-loop behaviour
that results.

## Current status

**Implemented and working:**

- Loading and simulating the Franka Emika Panda (MuJoCo Menagerie model)
- Joint-space PD controller with gravity/Coriolis compensation
  (`src/controllers.py`)
- Per-joint gain tuning, scaled to each joint's effective inertia
- Forward kinematics read from the simulator (`src/kinematics.py`)

**In progress / planned:**

- Minimum-jerk trajectory generation for smooth point-to-point motion
  (scaffolded in `src/trajectories.py`, not yet validated)
- Damped least-squares inverse kinematics (stubbed, not yet implemented)
- Cartesian trajectory tracking with quantitative error analysis

## Controller

The control law is a joint-space PD with feedforward compensation:

```
tau = Kp * (q_target - q) - Kd * q_dot + h(q, q_dot)
```

where `h(q, q_dot)` is the vector of gravity, Coriolis and centrifugal terms,
obtained from MuJoCo's `qfrc_bias`. Feeding these forward cancels the arm's own
dynamics so the PD law acts on an approximately gravity-free system.

Gains are per-joint rather than scalar, because the effective inertia at each
joint differs substantially — joint 1 swings the entire arm, while joint 7
rotates only the hand:

```python
Kp = [600, 600, 600, 600, 250, 150, 50]
Kd = [140, 140, 140, 140,  55,  40, 12]
```

## Findings

**1. Gravity compensation eliminates steady-state error.**
With the `qfrc_bias` feedforward term disabled, the arm settles visibly below
its commanded pose. The offset is small rather than dramatic, which is itself
informative: the steady-state error scales inversely with `Kp`, so the stiff
proportional gains used here only need a small deflection to generate enough
restoring torque to balance gravity. This also illustrates why raising `Kp` is
not a substitute for feedforward compensation — driving the error to zero that
way would require unbounded stiffness, which becomes unstable long before it
becomes accurate.

**2. Excessive derivative gain destabilises the controller.**
Increasing `Kd` from the initial values reduced oscillation as expected.
Continuing to increase it, however, caused oscillation to _return_. In
continuous time, added damping should not induce oscillation; the behaviour
arises because the simulation advances in discrete steps, with the damping
torque computed from the velocity at the start of each step and held constant
across it. At high `Kd`, the torque applied over a full timestep overshoots the
velocity correction and reverses the joint, producing step-to-step oscillation.
Achievable gains are therefore bounded above by the integration timestep — the
practical reason real manipulator controllers run at 1 kHz or higher.

**3. Fixed gains cannot be optimal across the workspace.**
No single gain pair fully settles the arm. The manipulator's dynamics are
configuration-dependent — the inertia seen at each joint changes as the arm
moves, and the joints are dynamically coupled — so a fixed-gain PD law is
necessarily a compromise, tuned for acceptable behaviour across poses rather
than optimal behaviour at any one. Addressing this properly requires the full
computed-torque law with the inertia matrix evaluated online; the gravity
compensation used here is its simplest component.

## Setup

```bash
python -m venv .venv
.venv\Scripts\activate          # Windows;  source .venv/bin/activate on Linux/macOS
pip install -r requirements.txt
git clone https://github.com/google-deepmind/mujoco_menagerie
```

## Run

```bash
python scripts/run_demo.py --mode hold
```

The arm moves to a target configuration and holds it against gravity.

## Project structure

```
src/
  controllers.py    joint-space PD with gravity compensation
  kinematics.py     forward kinematics; IK stub (not yet implemented)
  trajectories.py   circle, figure-8, minimum-jerk time-scaling (untested)
scripts/
  run_demo.py       simulation entry point
  plot_error.py     tracking-error plotting (for future tracking work)
```

## References

- K. M. Lynch and F. C. Park, _Modern Robotics: Mechanics, Planning, and
  Control_, Cambridge University Press.
- MuJoCo documentation and the DeepMind `mujoco_menagerie` model zoo.

## License

MIT — see [LICENSE](LICENSE).
