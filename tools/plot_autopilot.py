import argparse
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

from plot import read_columns

TRACKED = [
    ("altitude_m", "altitude_target_m", "Altitude", "m"),
    ("course_deg", "course_target_deg", "Course", "deg"),
    ("airspeed_mps", "airspeed_target_mps", "Airspeed", "m/s"),
]
FREE = [
    (["roll_deg"], "Roll angle", "deg"),
    (["pitch_deg"], "Pitch angle", "deg"),
    (["elevator_deg", "aileron_deg"], "Elevator and aileron", "deg"),
]
MEASURED = "#1f5f9e"
TARGET = "#c0392b"
SECOND = "#9a6400"


def style(axis, label, unit):
    axis.set_title(label, fontsize=11, loc="left")
    axis.set_ylabel(unit)
    axis.grid(True, color="#e3e6ea", linewidth=0.8)
    axis.spines[["top", "right"]].set_visible(False)


def plot(columns, title):
    figure, axes = plt.subplots(3, 2, figsize=(11, 8.5), sharex=True, constrained_layout=True)
    time = columns["time_s"]
    for axis, (measured, target, label, unit) in zip(axes[:, 0], TRACKED):
        axis.plot(time, columns[target], color=TARGET, linewidth=1.2, linestyle="--", label="target")
        axis.plot(time, columns[measured], color=MEASURED, linewidth=1.4, label="aircraft")
        style(axis, label, unit)
    axes[0, 0].legend(frameon=False, loc="lower right")
    for axis, (names, label, unit) in zip(axes[:, 1], FREE):
        for name, color in zip(names, (MEASURED, SECOND)):
            axis.plot(time, columns[name], color=color, linewidth=1.4, label=name.replace("_deg", ""))
        style(axis, label, unit)
    axes[2, 1].legend(frameon=False, loc="lower right")
    for axis in axes[-1]:
        axis.set_xlabel("time (s)")
    figure.suptitle(title, fontsize=13)
    return figure


def main():
    parser = argparse.ArgumentParser(description="Plot a fsim_cli autopilot run.")
    parser.add_argument("csv", type=Path)
    parser.add_argument("png", type=Path)
    parser.add_argument("--title", default="Aerosonde autopilot: +20 m at 5 s, +90 deg course at 30 s, +5 m/s at 55 s")
    args = parser.parse_args()

    figure = plot(read_columns(args.csv), args.title)
    args.png.parent.mkdir(parents=True, exist_ok=True)
    figure.savefig(args.png, dpi=150)
    print(f"wrote {args.png}")


if __name__ == "__main__":
    main()
