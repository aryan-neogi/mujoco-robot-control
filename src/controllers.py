"""
Controllers for the Panda arm.

joint_space_pd is implemented (with gravity/Coriolis compensation) so you
have a working baseline. cartesian_pd is left as a guided extension once
your IK works — or you can drive Cartesian targets by IK -> joint PD, which
is often the cleaner path for a first project.
"""

import numpy as np

N_ARM = 7

# Default joint-space PD gains. These are a reasonable starting point for the
# Panda; expect to tune them. Higher KP = stiffer/faster but risks overshoot
# and instability; KD damps oscillation.
DEFAULT_KP = np.array([600, 600, 600, 600, 250, 150, 50], dtype=float)
DEFAULT_KD = np.array([140, 140, 140, 140, 70, 50, 18], dtype=float)


def joint_space_pd(data, q_target, kp=DEFAULT_KP, kd=DEFAULT_KD):
    """
    Computed-torque-style joint-space PD control.

    tau = KP*(q_target - q) - KD*qdot + qfrc_bias

    The qfrc_bias term is MuJoCo's precomputed gravity + Coriolis/centrifugal
    forces. Adding it back cancels those effects so the PD law sees an
    (approximately) gravity-free double integrator. WITHOUT it, the arm sags
    under gravity and the PD term alone can never hold a target — try deleting
    that line once to see the sag. Being able to explain this is exactly the
    kind of thing a robotics interviewer asks about.
    """
    q = data.qpos[:N_ARM]
    dq = data.qvel[:N_ARM]
    tau = kp * (q_target - q) - kd * dq
    tau += data.qfrc_bias[:N_ARM]
    return tau


def cartesian_pd(model, data, ee_id, target_pos, kp=200.0, kd=25.0):
    """
    OPTIONAL (Week 3 extension): operational-space / Cartesian PD.

    Idea:
      1. Get EE pos and positional Jacobian Jp (from kinematics.py).
      2. Cartesian force: F = kp*(target_pos - ee_pos) - kd*(Jp @ qdot_arm)
      3. Map to joint torques: tau = Jp.T @ F
      4. Add data.qfrc_bias[:N_ARM] for gravity compensation.

    For a first portfolio project, the simpler and very defensible approach is:
    IK(target) -> q_target -> joint_space_pd. Use that first, then come back
    to true operational-space control as a stretch goal if you want to show
    depth. Reference: Modern Robotics Ch. 11 (Robot Control).
    """
    raise NotImplementedError(
        "Optional extension — implement operational-space PD, or drive "
        "Cartesian targets via IK + joint_space_pd instead."
    )
