#!/usr/bin/env python3
"""Reproduce the point-one figures and tables from planner_benchmark exports."""

import argparse
import csv
import math
import statistics
from collections import defaultdict
from pathlib import Path

import matplotlib

matplotlib.use("Agg")

import matplotlib.pyplot as plt
from matplotlib.collections import LineCollection, PatchCollection
from matplotlib.lines import Line2D
from matplotlib.patches import Rectangle


VOXNAV, SMAC, GUIDE = "#176480", "#b45427", "#586a43"
WALL, SUPPORT, ROOF = "#303842", "#cda564", "#826a8b"
NAMES = {
    "unimpended": "VoxNav · shortened guide",
    "raw_a_star": "VoxNav · grid guide",
    "none": "VoxNav · goal distance",
    "smac": "Smac Hybrid A*",
}


def read_csv(path):
    with path.open(newline="") as stream:
        return list(csv.DictReader(stream))


def mode(row):
    return "smac" if row["planner"].startswith("nav2") else row["reference_mode"]


class Experiment:
    def __init__(self, path):
        self.trials = defaultdict(list)
        self.geometry = defaultdict(list)
        for row in read_csv(path):
            self.trials[row["scene"], mode(row)].append(row)
        for row in read_csv(path.with_name(path.name + ".geometry.csv")):
            position = (float(row[key]) for key in ("x_m", "y_m", "z_m", "value"))
            self.geometry[row["scene"], mode(row), row["kind"]].append(
                (*position, int(row["flag"]))
            )

    def scene(self, name, kind):
        return self.geometry[name, "", kind]

    def first(self, name, method):
        return next(r for r in self.trials[name, method] if r["sample"] in ("", "1"))

    def write_summary(self, filename):
        metrics = (
            "plan_ms", "expanded_states", "reference_waypoints", "length_m",
            "reverse_length_m", "gear_changes", "min_clearance_m",
        )
        with filename.open("w", newline="") as stream:
            writer = csv.writer(stream)
            writer.writerow([
                "group", "scene", "planner", "reference_mode", "requests", "valid_paths",
                "invalid_paths", "expansion_limits", "other_outcomes",
                *[key + "_median" for key in metrics], "plan_ms_q1", "plan_ms_q3",
            ])
            for rows in self.trials.values():
                valid = [r for r in rows if r["status"] == "valid_path"]
                invalid = sum(r["status"] == "invalid_path" for r in rows)
                limits = sum(r["status"] == "expansion_limit" for r in rows)
                times = [float(r["plan_ms"]) for r in rows]
                quartiles = (
                    statistics.quantiles(times, n=4, method="inclusive")
                    if len(times) > 1 else [times[0]] * 3
                )
                medians = []
                for index, key in enumerate(metrics):
                    source = rows if index < 3 else valid
                    values = [float(r[key]) for r in source if r[key] != ""]
                    medians.append(f"{statistics.median(values):.6f}" if values else "")
                first = rows[0]
                writer.writerow([
                    first["group"], first["scene"], first["planner"], first["reference_mode"],
                    len(rows), len(valid), invalid, limits,
                    len(rows) - len(valid) - invalid - limits,
                    *medians, f"{quartiles[0]:.6f}", f"{quartiles[2]:.6f}",
                ])


def draw_route(axes, route, color):
    segments = {False: [], True: []}
    previous_direction = None
    for first, second in zip(route, route[1:]):
        reverse = second[4] < 0
        if reverse != previous_direction:
            segments[reverse].append([(first[0], first[2])])
        segments[reverse][-1].append((second[0], second[2]))
        previous_direction = reverse
    for reverse, paths in segments.items():
        axes.add_collection(LineCollection(
            paths, colors=color, linestyles="--" if reverse else "-",
            linewidths=1.45, zorder=5,
        ))


def draw_plan(axes, experiment, name, method, draw_guide):
    cell = experiment.scene(name, "dimensions")[0][3]
    blocks, colors = [], []
    for x, y, z, _, support in experiment.scene(name, "span"):
        blocks.append(Rectangle((x, z), cell, cell))
        colors.append(SUPPORT if support else ROOF if y > 0 else WALL)
    if blocks:
        axes.add_collection(PatchCollection(blocks, facecolors=colors, edgecolor="none", alpha=.55))
    for kind, color in (("start", "#208059"), ("goal", "#984751")):
        x, _, z, yaw, _ = experiment.scene(name, kind)[0]
        axes.scatter([x], [z], s=17, color=color, zorder=6)
        axes.annotate(
            "", (x + 1.8 * math.cos(yaw), z + 1.8 * math.sin(yaw)), (x, z),
            arrowprops={"arrowstyle": "->", "color": color, "lw": 1.3}, zorder=6,
        )
    guide = experiment.geometry[name, method, "guide"]
    if draw_guide and guide:
        axes.plot(
            [p[0] for p in guide], [p[2] for p in guide],
            color=GUIDE, linestyle=":", linewidth=1.0, marker="o", markersize=2, zorder=4,
        )
    draw_route(axes, experiment.geometry[name, method, "route"], SMAC if method == "smac" else VOXNAV)
    axes.set(aspect="equal", xlabel="X [m]", ylabel="Z [m]")
    axes.grid(linewidth=.35, alpha=.3)


def save(fig, output, stem):
    for extension in ("png", "svg"):
        fig.savefig(output / f"{stem}.{extension}", dpi=190, bbox_inches="tight", facecolor="white")
    plt.close(fig)


def draw_comparison(experiment, names, methods, output, stem, show_guide=False):
    fig, grid = plt.subplots(
        len(names), len(methods), squeeze=False,
        figsize=(4.0 * len(methods), 2.8 * len(names)), constrained_layout=True,
    )
    for name, row in zip(names, grid):
        points = (
            experiment.scene(name, "start") + experiment.scene(name, "goal")
            + experiment.scene(name, "span")
        )
        for method in methods:
            points += (
                experiment.geometry[name, method, "route"]
                + experiment.geometry[name, method, "guide"]
            )
        for axes, method in zip(row, methods):
            draw_plan(axes, experiment, name, method, show_guide)
            axes.set(
                xlim=(min(p[0] for p in points) - 2, max(p[0] for p in points) + 2.5),
                ylim=(min(p[2] for p in points) - 2, max(p[2] for p in points) + 2.5),
            )
            status = experiment.first(name, method)["status"].replace("_", " ")
            label = "VoxNav-GPU" if method == "unimpended" and not show_guide else NAMES[method]
            if experiment.first(name, method)["planner"] == "voxnav_gpu_vehicle_bounds":
                label = "VoxNav · rectangular body"
            axes.set_title(f"{name}\n{label} · {status}", fontsize=9)
    handles = [
        Line2D([], [], color=VOXNAV, label="VoxNav"),
        Line2D([], [], color=GUIDE if show_guide else SMAC, label="Guide" if show_guide else "Smac"),
        Line2D([], [], color="#4b5565", linestyle="--", label="Reverse"),
        Line2D([], [], color="#208059", marker="o", linestyle="None", label="Start"),
        Line2D([], [], color="#984751", marker="o", linestyle="None", label="Goal"),
    ]
    fig.legend(handles=handles, loc="lower center", bbox_to_anchor=(.5, -.035), ncol=5, frameon=False)
    save(fig, output, stem)


def draw_sections(experiment, names, output, stem, overhang=False):
    rows = (len(names) + 1) // 2
    fig, grid = plt.subplots(rows, 2, figsize=(9, 2.5 * rows), constrained_layout=True)
    for axes, name in zip(grid.flat, names):
        _, body_height, length, cell, _ = experiment.scene(name, "dimensions")[0]
        z_section = experiment.scene(name, "start")[0][2]
        support_height = 0.0
        support_end = 0.0
        roof_base = None
        roof_end = 0.0
        for x, y, z, top, support in experiment.scene(name, "span"):
            if z <= z_section < z + cell:
                axes.add_patch(Rectangle(
                    (x, y), cell, top - y, facecolor=SUPPORT if support else ROOF, edgecolor="none",
                ))
                if support:
                    support_height = max(support_height, top)
                    support_end = max(support_end, x + cell)
                elif y > 0:
                    roof_base = y if roof_base is None else min(roof_base, y)
                    roof_end = max(roof_end, x + cell)
        axes.axhline(0, color=WALL, linewidth=.9)
        rear_offset = experiment.scene(name, "rear_axle")[0][0]
        rear_axle_x = support_end - 2 * cell if overhang else 0.0
        body_left = rear_axle_x - rear_offset
        axes.add_patch(Rectangle(
            (body_left, support_height), length, body_height, facecolor="#e8f0f3",
            edgecolor=VOXNAV, linestyle="--", linewidth=1.3, alpha=.8, zorder=3,
        ))
        if overhang:
            axes.plot(rear_axle_x, support_height, "o", color=VOXNAV, markersize=3, zorder=4)
        if roof_base is not None:
            arrow_x = roof_end + .5
            arrow_base = 0.0 if overhang else support_height
            axes.annotate(
                "", (arrow_x, roof_base), (arrow_x, arrow_base),
                arrowprops={"arrowstyle": "<->", "color": "#394757", "lw": .9},
            )
            axes.text(arrow_x + .3, (roof_base + arrow_base) / 2, f"{roof_base - arrow_base:.2f} m")
        xlim = (1, 21) if overhang else (-15, 15)
        axes.text(xlim[0] + 1, 3.65, f"Dashed profile: body height {body_height:.2f} m", fontsize=8)
        axes.set(xlim=xlim, ylim=(-.15, 4.1), xlabel="X [m]", ylabel="Y [m]")
        axes.set_title(f"{name} · section at Z={z_section:g} m", fontsize=9)
    save(fig, output, stem)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--flat", type=Path, required=True)
    parser.add_argument("--guide", type=Path, required=True)
    parser.add_argument("--volume", type=Path, required=True)
    parser.add_argument("--rectangular-volume", type=Path)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)

    flat = Experiment(args.flat)
    flat.write_summary(args.output / "flat-summary.csv")
    draw_comparison(
        flat, ("Around the other end", "Opposite sides", "Offset approach"),
        ("unimpended", "smac"), args.output, "flat-comparison",
    )

    guide = Experiment(args.guide)
    guide.write_summary(args.output / "guide-summary.csv")
    modes = [
        kind for kind in ("raw_a_star", "unimpended", "none")
        if any(method == kind for _, method in guide.trials)
    ]
    draw_comparison(
        guide, ("Guide comparison corner", "Short approach", "Narrow corner pocket"), modes,
        args.output, "guide-ablation", show_guide=True,
    )

    volume = Experiment(args.volume)
    volume.write_summary(args.output / "vertical-summary.csv")
    names = list(dict.fromkeys(name for name, _ in volume.trials))
    base = [name for name in names if not name.startswith("Roof ")]
    overhang = [name for name in names if name.startswith("Roof ")]
    draw_sections(volume, base, args.output, "vertical-sections")
    draw_comparison(volume, base, ("unimpended", "smac"), args.output, "vertical-routes")
    if overhang:
        draw_sections(volume, overhang, args.output, "overhang-sections", overhang=True)
    if args.rectangular_volume:
        rectangular = Experiment(args.rectangular_volume)
        rectangular.write_summary(args.output / "vertical-rectangular-summary.csv")
        draw_comparison(
            rectangular, base, ("unimpended", "smac"), args.output, "vertical-rectangular-routes"
        )
        if overhang:
            draw_comparison(
                rectangular, overhang, ("unimpended", "smac"), args.output, "overhang-routes"
            )


if __name__ == "__main__":
    main()
