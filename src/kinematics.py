"""
Kinematics for the Franka Panda arm in MuJoCo.

This module deliberately splits into two halves:
  - forward_kinematics: MuJoCo computes this for us; we just read it.
  - damped_least_squares_ik: LEFT FOR YOU TO IMPLEMENT (see TODO).

Implementing the IK yourself is the point of this file — it's the part
that turns "I ran a robotics sim" into "I understand manipulator kinematics."
"""

import numpy as np
import mujoco

N_ARM = 7  # Panda has 7 arm joints (+2 gripper joints we ignore for control)


def get_ee_id(model, body_name="hand"):
    """Body id of the end-effector (the Panda 'hand' body)."""
    return mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, body_name)


def forward_kinematics(model, data, ee_id):
    """
    Return end-effector position (3,) and rotation matrix (3,3).

    MuJoCo has already computed body poses after mj_forward / mj_step,
    so FK here is just reading the state. Compare this against your own
    DH-based FK (from your college course) as a sanity check — they
    should agree. That comparison is a great line for your writeup.
    """
    pos = data.xpos[ee_id].copy()
    rot = data.xmat[ee_id].reshape(3, 3).copy()
    return pos, rot


def jacobian(model, data, ee_id):
    """
    Return the 3x7 positional Jacobian Jp and 3x7 rotational Jacobian Jr
    for the end-effector, restricted to the 7 arm joints.

    mj_jacBody fills full (3 x nv) Jacobians; we slice the first 7 columns
    because the arm joints are the first 7 DOFs in this model.
    """
    jacp = np.zeros((3, model.nv))
    jacr = np.zeros((3, model.nv))
    mujoco.mj_jacBody(model, data, jacp, jacr, ee_id)
    return jacp[:, :N_ARM], jacr[:, :N_ARM]


def damped_least_squares_ik(model, data, ee_id, target_pos,
                            damping=0.05, max_iters=100, tol=1e-4,
                            step_scale=1.0):
    """
    TODO (Week 2 — IMPLEMENT THIS YOURSELF):

    Solve position-only IK using damped least squares (Levenberg-Marquardt).

    Algorithm:
      1. Copy current joint config: q = data.qpos[:N_ARM].copy()
      2. Loop up to max_iters:
         a. Write q into data.qpos[:N_ARM], call mujoco.mj_forward(model, data)
            (this updates FK so the Jacobian and EE pos are consistent with q)
         b. err = target_pos - forward_kinematics(...)[0]
         c. if norm(err) < tol: break
         d. Jp, _ = jacobian(model, data, ee_id)
         e. Damped LS step:
              dq = Jp.T @ inv(Jp @ Jp.T + damping**2 * I3) @ err
            (I3 is the 3x3 identity)
         f. q += step_scale * dq
      3. return q

    LEARNING EXERCISE: first try it with damping = 0 (pure pseudo-inverse)
    and drive the target near a singularity (e.g. arm fully stretched out).
    Watch dq blow up. Then add damping back and see it stay stable. That
    failure->fix is the intuition worth writing about.

    Reference: Modern Robotics (Lynch & Park), Ch. 6 (Inverse Kinematics)
    and Ch. 5 (Velocity Kinematics / Jacobian).
    """
    raise NotImplementedError(
        "Implement damped_least_squares_ik — see the docstring. "
        "This is the core learning exercise; don't skip it."
    )
