# Manipulator Control in MuJoCo: Classical and Modern Kinematics on a 7-DOF Arm

A simulation study of forward/inverse kinematics and joint-space control for the
Franka Emika Panda, implemented in [MuJoCo](https://mujoco.org/). The project
implements inverse kinematics from scratch (damped least squares) and a
gravity-compensated PD controller, then evaluates end-effector tracking on
parametric trajectories.

> **Question this project explores:** How accurately can a numerically-solved
> (damped least-squares) IK plus joint-space PD controller track a Cartesian
> trajectory on a 7-DOF arm, and how does damping trade off tracking accuracy
> against stability near kinematic singularities?

## Motivation

I first met manipulator kinematics in an undergraduate robotics course
(Denavit–Hartenberg convention, forward/inverse kinematics). This project
extends that foundation two ways: (1) it re-derives the kinematics using the
**product-of-exponentials** formulation from Lynch & Park's *Modern Robotics*,
and (2) it moves from paper derivations to a working simulation with closed-loop
control and quantitative tracking evaluation.

## What's implemented

- **Forward kinematics** — read from MuJoCo and cross-checked against a
  hand-derived DH forward-kinematics chain (they agree to numerical precision).
- **Inverse kinematics** — damped least-squares (Levenberg–Marquardt) solver
  built on the analytic Jacobian, `src/kinematics.py`.
- **Joint-space PD control** with gravity/Coriolis compensation
  (computed-torque style), `src/controllers.py`.
- **Trajectory tracking** — circle and figure-eight reference paths, with
  end-effector error logged and plotted, `src/trajectories.py`.

## Results

*(fill in after your runs — e.g. mean/max tracking error, and the
damping-vs-singularity finding)*

![tracking error](media/tracking_error.png)

| Trajectory | Mean error (mm) | Max error (mm) |
|------------|-----------------|----------------|
| Circle     | —               | —              |
| Figure-8   | —               | —              |

**Damping study:** with `damping = 0`, joint velocities spike sharply as the
arm approaches a stretched-out (near-singular) configuration; adding damping
bounds the step at the cost of a small steady tracking error. *(Add your plot.)*

## Setup

```bash
python -m venv .venv && source .venv/bin/activate
pip install -r requirements.txt
git clone https://github.com/google-deepmind/mujoco_menagerie
```

## Run

```bash
# Week 1: hold a target against gravity (works out of the box)
python scripts/run_demo.py --mode hold

# Week 3: track a trajectory (needs your IK implementation first)
python scripts/run_demo.py --mode track --shape circle
python scripts/plot_error.py
```

## Project structure

```
src/
  kinematics.py     FK (read from sim) + damped-least-squares IK
  controllers.py    joint-space PD (+ optional Cartesian/operational-space)
  trajectories.py   circle, figure-8, minimum-jerk time-scaling
scripts/
  run_demo.py       main loop: hold / track
  plot_error.py     tracking-error figure for this README
```

## References

- K. M. Lynch and F. C. Park, *Modern Robotics: Mechanics, Planning, and
  Control*, Cambridge University Press. (Free PDF from the authors.)
- MuJoCo documentation and the DeepMind `mujoco_menagerie` model zoo.

## License

MIT — see [LICENSE](LICENSE).
