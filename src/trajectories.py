"""
Reference trajectories for the end-effector to track.

Provides simple parametric paths (circle, figure-8) and a minimum-jerk
time-scaling. Tracking one of these and plotting the error is what turns
"the arm moves" into "the arm tracks, and here's how well" — the second
version is what belongs in a portfolio.
"""

import numpy as np


def circle(t, center, radius=0.15, period=6.0, plane="xz"):
    """
    Point on a circle at time t, in the given plane, centered at `center`.
    Returns a (3,) target position.
    """
    theta = 2.0 * np.pi * (t / period)
    offset = np.zeros(3)
    a, b = plane
    idx = {"x": 0, "y": 1, "z": 2}
    offset[idx[a]] = radius * np.cos(theta)
    offset[idx[b]] = radius * np.sin(theta)
    return np.asarray(center, dtype=float) + offset


def figure_eight(t, center, scale=0.15, period=8.0, plane="xz"):
    """
    Lissajous figure-eight. Nice because it forces the arm through a wider
    range of configurations than a circle, so tracking error is more telling.
    """
    w = 2.0 * np.pi * (t / period)
    offset = np.zeros(3)
    a, b = plane
    idx = {"x": 0, "y": 1, "z": 2}
    offset[idx[a]] = scale * np.sin(w)
    offset[idx[b]] = scale * np.sin(2.0 * w)
    return np.asarray(center, dtype=float) + offset


def min_jerk_scaling(t, T):
    """
    Minimum-jerk time-scaling s(t) in [0,1], with zero velocity and
    acceleration at both ends. Use it to interpolate between two configs:
        q(t) = q0 + min_jerk_scaling(t, T) * (q1 - q0)

    s(t) = 10(t/T)^3 - 15(t/T)^4 + 6(t/T)^5

    STRETCH GOAL: compare min-jerk point-to-point motion against naive linear
    interpolation — plot joint velocity/acceleration profiles for both and
    show min-jerk is smooth at the endpoints. Reference: Modern Robotics Ch. 9
    (Trajectory Generation).
    """
    tau = np.clip(t / T, 0.0, 1.0)
    return 10 * tau**3 - 15 * tau**4 + 6 * tau**5
