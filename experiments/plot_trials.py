"""Plot measured trajectories for a chosen set of trial IDs."""

import argparse
import csv
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, Rectangle

from run_world_a import Box, CRATE, WORLD_SOURCE, read_boxes


TITLES = {
    "A": "Static detour", "B": "East lane", "C": "Inserted crate", "C2": "Crate detour",
    "D_CORNER": "Corner to corner", "D_REPLAN": "Corner route with a new obstacle",
    "D_MOVING": "Moving crate crossing",
}


def read_rows(path):
    with path.open(newline="", encoding="utf-8") as stream:
        return list(csv.DictReader(stream))


def plot(axes, evidence, trial):
    manifest = json.loads((evidence / "manifests" / f"{trial}.json").read_text())
    scenario = manifest["scenario_id"]
    root = Path(__file__).resolve().parents[1]
    world = manifest.get("world", {}).get("path", WORLD_SOURCE)
    boxes = list(read_boxes(root / world).values())
    telemetry = evidence / manifest["telemetry"]
    events = read_rows(telemetry / "events.csv")
    crate = None
    if manifest.get("crate_motion") is not None:
        motion = read_rows(telemetry / "moving_crate.csv")
        axes.plot([float(row["crate_x_m"]) for row in motion],
                  [float(row["crate_y_m"]) for row in motion],
                  color="#c65720", linestyle="--", linewidth=2, label="Measured crate motion")
    elif any(row["event"] == "crate_inserted" for row in events):
        geometry = manifest.get("crate_box")
        crate = Box(**geometry) if geometry is not None else CRATE
        boxes.append(crate)
    for box in boxes:
        patch = Rectangle(
            (box.x - box.half_x, box.y - box.half_y), 2 * box.half_x, 2 * box.half_y,
            facecolor="#c65720" if box == crate else "#aeb7c0", edgecolor="#65717d",
            linewidth=0.8, alpha=0.9, zorder=2,
        )
        axes.add_patch(patch)

    rows = read_rows(telemetry / "trajectory.csv")
    x = [float(row["x_m"]) for row in rows]
    y = [float(row["y_m"]) for row in rows]
    goal = manifest["goal"][:2]
    axes.add_patch(Circle(goal, manifest["goal_tolerance_m"], color="#358655", alpha=0.16, zorder=2))
    axes.plot(x, y, color="#1c5d99", linewidth=2, zorder=4, label="Measured trajectory")
    axes.scatter(*manifest["measured_start_xy"], color="#1c5d99", s=28, zorder=5, label="Start")
    axes.scatter(*goal, marker="*", color="#1c613b", s=80, zorder=5, label="Goal")
    axes.set(title=f"{trial}  {TITLES.get(scenario, scenario)}", xlabel="x (m)", aspect="equal")
    axes.autoscale_view()
    axes.margins(0.025)
    axes.grid(color="#e4e8ec", linewidth=0.6)
    result = manifest["termination_reason"].replace("_", " ")
    axes.text(
        0.5, -0.24,
        f"{result.capitalize()}  •  {manifest['min_center_clearance_m']:.3f} m minimum center clearance",
        transform=axes.transAxes, fontsize=8.3, ha="center",
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("evidence", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("trials", nargs="+")
    args = parser.parse_args()
    figure, all_axes = plt.subplots(1, len(args.trials), figsize=(4.4 * len(args.trials), 4.1), squeeze=False)
    axes = all_axes[0]
    for axis, trial in zip(axes, args.trials):
        plot(axis, args.evidence, trial)
    axes[0].set_ylabel("y (m)")
    figure.suptitle("Measured navigation trajectories", fontsize=15, fontweight="bold", y=0.97)
    handles, labels = axes[0].get_legend_handles_labels()
    figure.legend(handles, labels, loc="lower center", ncol=3, frameon=False, bbox_to_anchor=(0.5, 0.01))
    figure.subplots_adjust(left=0.07, right=0.98, bottom=0.24, top=0.85, wspace=0.25)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    figure.savefig(args.output, dpi=180, facecolor="white")
    plt.close(figure)


if __name__ == "__main__":
    main()
