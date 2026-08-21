"""
Compare min-jerk vs linear time-scaling for a point-to-point joint move.

Run the simulation twice first:
    python scripts/run_demo.py --mode smooth     (with min-jerk  -> media/smooth_minjerk.csv)
    python scripts/run_demo.py --mode smooth     (with linear    -> media/smooth_linear.csv)

Then:
    python scripts/plot_smooth.py

Produces media/smooth_comparison.png showing, for one representative joint:
  - commanded target vs actual position
  - joint velocity (numerically differentiated)
so the overshoot and settling behaviour of each scaling is visible.
"""

import os
import numpy as np
import matplotlib.pyplot as plt

HERE = os.path.dirname(__file__)
MEDIA = os.path.join(HERE, "..", "media")

JOINT = 0  # which joint to plot; joint 0 moves most between POSE_A and POSE_B


def load(name):
    path = os.path.join(MEDIA, name)
    if not os.path.exists(path):
        return None
    d = np.loadtxt(path, delimiter=",", skiprows=1)
    t = d[:, 0]
    q = d[:, 1:8]
    qt = d[:, 8:15]
    dt = np.diff(t)
    print("n samples:", len(t), " duration:", t[-1])
    print("dt  min/mean/max:", dt.min(), dt.mean(), dt.max())
    return t, q, qt


def velocity(t, x):
    """Numerical derivative, same length as input."""
    return np.gradient(x, t)


def main():
    mj = load("smooth_minjerk.csv")
    lin = load("smooth_linear.csv")

    if mj is None and lin is None:
        raise SystemExit(
            "No CSVs found in media/. Run run_demo.py --mode smooth for each "
            "scaling first (see this file's docstring)."
        )

    fig, axes = plt.subplots(2, 1, figsize=(9, 7), sharex=True)

    # --- Top: target vs actual position ---
    ax = axes[0]
    for label, dat, color in (("min-jerk", mj, "tab:blue"), ("linear", lin, "tab:orange")):
        if dat is None:
            continue
        t, q, qt = dat
        ax.plot(t, qt[:, JOINT], color=color, ls="--", lw=1.0, alpha=0.7,
                label=f"{label} target")
        ax.plot(t, q[:, JOINT], color=color, lw=1.6, label=f"{label} actual")
    ax.set_ylabel(f"joint {JOINT} position (rad)")
    ax.set_title(f"Point-to-point move, joint {JOINT}: min-jerk vs linear time-scaling")
    ax.grid(True, alpha=0.3)
    ax.legend(fontsize=8)

    # --- Bottom: velocity ---
    ax = axes[1]
    for label, dat, color in (("min-jerk", mj, "tab:blue"), ("linear", lin, "tab:orange")):
        if dat is None:
            continue
        t, q, _ = dat
        ax.plot(t, velocity(t, q[:, JOINT]), color=color, lw=1.4, label=label)
    ax.axhline(0.0, color="k", lw=0.6, alpha=0.4)
    ax.set_xlabel("time (s)")
    ax.set_ylabel(f"joint {JOINT} velocity (rad/s)")
    ax.grid(True, alpha=0.3)
    ax.legend(fontsize=8)

    plt.tight_layout()
    out = os.path.join(MEDIA, "smooth_comparison.png")
    plt.savefig(out, dpi=150)
    print(f"Saved {out}")

    # --- Numbers for the README ---
    for label, dat in (("min-jerk", mj), ("linear", lin)):
        if dat is None:
            continue
        t, q, qt = dat
        err = q[:, JOINT] - qt[:, JOINT]
        settled = q[-1, JOINT] - qt[-1, JOINT]
        tail = q[t > t[-1] - 0.5, JOINT]
        print(f"{label}: mean final {tail.mean() - qt[-1, JOINT]:+.5f} ± {tail.std():.5f} rad")
        print(f"{label:9s} | peak overshoot: {np.abs(err).max():.4f} rad "
              f"| final error: {settled:+.5f} rad "
              f"| peak speed: {np.abs(velocity(t, q[:, JOINT])).max():.3f} rad/s")


if __name__ == "__main__":
    main()