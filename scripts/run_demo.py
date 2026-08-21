"""
Main entry point: load the Panda and run one of three modes.

Usage:
    python scripts/run_demo.py --mode hold     # hold a pose against gravity
    python scripts/run_demo.py --mode smooth   # min-jerk point-to-point move
    python scripts/run_demo.py --mode track    # Cartesian tracking (needs IK, not yet implemented)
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
POSE_A = np.array([0.0, -0.5, 0.0, -2.0, 0.0, 1.5, 0.8])
POSE_B = np.array([0.8, -0.3, 0.2, -1.5, 0.0, 1.2, 0.5])
DURATION = 3.0   # seconds for the move

def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--mode", choices=["hold", "track", "smooth"], default="hold")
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
    model.opt.timestep = 0.001    
    # Start near home.
    data.qpos[:N_ARM] = POSE_A
    mujoco.mj_forward(model, data)
    ee_home, _ = forward_kinematics(model, data, ee_id)
    print(f"EE home position: {ee_home}")

    q_target = POSE_A.copy()
    log_t, log_err, log_q, log_qt = [], [], [], []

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
            elif args.mode == "smooth":
                s = traj.min_jerk_scaling(t, DURATION)
                #s = min(t / DURATION, 1.0)     # linear instead of min-jerk
                q_target = POSE_A + s * (POSE_B - POSE_A)
                log_t.append(t)
                log_q.append(data.qpos[:N_ARM].copy())
                log_qt.append(q_target.copy())


            data.ctrl[:N_ARM] = joint_space_pd(data, q_target)
            mujoco.mj_step(model, data)
            viewer.sync()

    # Save tracking error for plotting (Week 3 deliverable).
    if args.mode == "track" and log_t:
        out = os.path.join(os.path.dirname(__file__), "..", "media", "tracking_error.csv")
        np.savetxt(out, np.column_stack([log_t, log_err]),
                delimiter=",", header="t,error_m", comments="")
        print(f"Wrote tracking error log to {out}")
    if args.mode == "smooth" and log_t:
        name = "smooth_minjerk.csv"  
        #name = "smooth_linear.csv"   # change to smooth_linear.csv for the linear run
        out = os.path.join(os.path.dirname(__file__), "..", "media", name)
        arr = np.column_stack([log_t, np.array(log_q), np.array(log_qt)])
        hdr = "t," + ",".join(f"q{i}" for i in range(7)) + "," + ",".join(f"qt{i}" for i in range(7))
        np.savetxt(out, arr, delimiter=",", header=hdr, comments="")
        print(f"Wrote {out}")


if __name__ == "__main__":
    main()
