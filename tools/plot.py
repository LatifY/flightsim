import argparse
import csv
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

PANELS = [
    ("altitude_m", "Altitude", "m"),
    ("airspeed_mps", "Airspeed", "m/s"),
    ("elevator_deg", "Elevator", "deg"),
    ("alpha_deg", "Angle of attack", "deg"),
    ("pitch_deg", "Pitch angle", "deg"),
    ("roll_deg", "Roll angle", "deg"),
]


def read_columns(path):
    with open(path, newline="") as handle:
        rows = list(csv.DictReader(handle))
    if not rows:
        raise SystemExit(f"{path}: no data rows")
    return {name: [float(row[name]) for row in rows] for name in rows[0]}


def plot(columns, title):
    figure, axes = plt.subplots(3, 2, figsize=(11, 8.5), sharex=True, constrained_layout=True)
    time = columns["time_s"]
    for axis, (column, label, unit) in zip(axes.flat, PANELS):
        axis.plot(time, columns[column], color="#1f5f9e", linewidth=1.4)
        axis.set_title(label, fontsize=11, loc="left")
        axis.set_ylabel(unit)
        axis.grid(True, color="#e3e6ea", linewidth=0.8)
        axis.spines[["top", "right"]].set_visible(False)
    for axis in axes[-1]:
        axis.set_xlabel("time (s)")
    figure.suptitle(title, fontsize=13)
    return figure


def main():
    parser = argparse.ArgumentParser(description="Plot a fsim_cli CSV run.")
    parser.add_argument("csv", type=Path)
    parser.add_argument("png", type=Path)
    parser.add_argument("--title", default="Aerosonde, 25 m/s trim, 2 deg elevator doublet at t = 5 s")
    args = parser.parse_args()

    figure = plot(read_columns(args.csv), args.title)
    args.png.parent.mkdir(parents=True, exist_ok=True)
    figure.savefig(args.png, dpi=150)
    print(f"wrote {args.png}")


if __name__ == "__main__":
    main()
