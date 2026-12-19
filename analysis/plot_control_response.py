"""Plot the closed-loop control response from a follower run log.

Usage:
    python plot_control_response.py [run_log.csv]

Reads the CSV written by vision/parallel_follower.py (t, error, speed)
and produces control_response.png: error vs time and speed command vs
time, with the deadband shaded.
"""

import csv
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

DEADBAND = 0.05


def main() -> None:
    path = sys.argv[1] if len(sys.argv) > 1 else "run_log.csv"

    t, err, spd = [], [], []
    with open(path, newline="") as f:
        for row in csv.DictReader(f):
            t.append(float(row["t"]))
            err.append(float(row["error"]))
            spd.append(int(row["speed"]))

    if not t:
        raise SystemExit(f"No data in {path}")

    fig, (ax1, ax2) = plt.subplots(2, 1, sharex=True, figsize=(10, 6))

    ax1.plot(t, err, lw=1.2, color="tab:blue")
    ax1.axhspan(-DEADBAND, DEADBAND, color="tab:green", alpha=0.15,
                label=f"deadband ±{DEADBAND}")
    ax1.axhline(0, color="k", lw=0.5)
    ax1.set_ylabel("normalized error e_x")
    ax1.set_title("Closed-loop visual servoing response")
    ax1.legend(loc="upper right")
    ax1.grid(alpha=0.3)

    ax2.step(t, spd, lw=1.0, color="tab:red", where="post")
    ax2.axhline(0, color="k", lw=0.5)
    ax2.set_ylabel("speed command (PWM)")
    ax2.set_xlabel("time (s)")
    ax2.grid(alpha=0.3)

    out = "control_response.png"
    fig.tight_layout()
    fig.savefig(out, dpi=150)
    print(f"Saved {out}")


if __name__ == "__main__":
    main()
