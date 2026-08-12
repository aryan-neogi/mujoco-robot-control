"""
Main entry point: load the Panda, hold a target with joint-space PD,
and (once IK is implemented) track a Cartesian trajectory.

Usage:
    python scripts/run_demo.py --mode hold
    python scripts/run_demo.py --mode track --shape circle

The --mode track path calls your IK — it will raise NotImplementedError
until you implement damped_least_squares_ik in src/kinematics.py. That's
intended: get 'hold' working first (Week 1), then implement IK (Week 2),
then 'track' works (Week 3).
"""

import argparse
import os
import sys

import numpy as np
import mujoco
import mujoco.viewer

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "src"))

from kinematics import get_ee_id, forward_kinematics, damped_least_squares_ik  # noqa: E402
from controllers import joint_space_pd, N_ARM  # noqa: E402
import trajectories as traj  # noqa: E402

# Point this at your local clone of mujoco_menagerie.
PANDA_XML = os.environ.get(
    "PANDA_XML",
    "mujoco_menagerie/franka_emika_panda/scene.xml",
)

HOME_Q = np.array([0.0, -0.5, 0.0, -2.0, 0.0, 1.5, 0.8])


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--mode", choices=["hold", "track"], default="hold")
    parser.add_argument("--shape", choices=["circle", "figure8"], default="circle")
    args = parser.parse_args()

    if not os.path.exists(PANDA_XML):
        sys.exit(
            f"Could not find Panda model at:\n  {PANDA_XML}\n"
            "Clone the models first:\n"
            "  git clone https://github.com/google-deepmind/mujoco_menagerie\n"
            "or set PANDA_XML to your scene.xml path."
        )

    model = mujoco.MjModel.from_xml_path(PANDA_XML)
    data = mujoco.MjData(model)
    ee_id = get_ee_id(model)

    # Start near home.
    data.qpos[:N_ARM] = HOME_Q
    mujoco.mj_forward(model, data)
    ee_home, _ = forward_kinematics(model, data, ee_id)
    print(f"EE home position: {ee_home}")

    q_target = HOME_Q.copy()
    log_t, log_err = [], []

    with mujoco.viewer.launch_passive(model, data) as viewer:
        while viewer.is_running():
            t = data.time

            if args.mode == "track":
                # Reference point on the chosen path, orbiting the home pose.
                if args.shape == "circle":
                    tgt = traj.circle(t, ee_home)
                else:
                    tgt = traj.figure_eight(t, ee_home)
                # IK to get the joint target for this Cartesian point.
                q_target = damped_least_squares_ik(model, data, ee_id, tgt)

                ee_now, _ = forward_kinematics(model, data, ee_id)
                log_t.append(t)
                log_err.append(np.linalg.norm(tgt - ee_now))

            data.ctrl[:N_ARM] = joint_space_pd(data, q_target)
            mujoco.mj_step(model, data)
            viewer.sync()

    # Save tracking error for plotting (Week 3 deliverable).
    if log_t:
        out = os.path.join(os.path.dirname(__file__), "..", "media", "tracking_error.csv")
        np.savetxt(out, np.column_stack([log_t, log_err]),
                   delimiter=",", header="t,error_m", comments="")
        print(f"Wrote tracking error log to {out}")


if __name__ == "__main__":
    main()
