"""
Plot the end-effector tracking error logged by run_demo.py --mode track.
Produces media/tracking_error.png for the README.
"""

import os
import numpy as np
import matplotlib.pyplot as plt

HERE = os.path.dirname(__file__)
CSV = os.path.join(HERE, "..", "media", "tracking_error.csv")
PNG = os.path.join(HERE, "..", "media", "tracking_error.png")


def main():
    if not os.path.exists(CSV):
        raise SystemExit("No tracking_error.csv found — run run_demo.py --mode track first.")
    data = np.loadtxt(CSV, delimiter=",", skiprows=1)
    t, err = data[:, 0], data[:, 1]

    plt.figure(figsize=(8, 4))
    plt.plot(t, err * 1000.0, lw=1.2)
    plt.xlabel("time (s)")
    plt.ylabel("EE tracking error (mm)")
    plt.title("End-effector tracking error")
    plt.grid(True, alpha=0.3)
    plt.tight_layout()
    plt.savefig(PNG, dpi=150)
    print(f"Saved {PNG}")
    print(f"mean error: {err.mean()*1000:.2f} mm | max: {err.max()*1000:.2f} mm")


if __name__ == "__main__":
    main()
