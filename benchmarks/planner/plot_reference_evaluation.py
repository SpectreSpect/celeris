#!/usr/bin/env python3
"""Reproduce the point-one figures and tables from planner_benchmark exports."""

import argparse
import csv
import math
import statistics
from collections import defaultdict
from itertools import combinations
from pathlib import Path

import matplotlib

matplotlib.use("Agg")

import matplotlib.pyplot as plt
from matplotlib.collections import LineCollection, PatchCollection
from matplotlib.lines import Line2D
from matplotlib.patches import Rectangle


VOXNAV, VOXNAV_2D, SMAC, GUIDE = "#176480", "#7655a6", "#b45427", "#586a43"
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
    if row["planner"].startswith("nav2"):
        return "smac"
    if row["planner"].startswith("voxnav_2d"):
        return "voxnav_2d:" + row["reference_mode"]
    return row["reference_mode"]


def planner_color(method):
    if method == "smac":
        return SMAC
    if method.startswith("voxnav_2d:"):
        return VOXNAV_2D
    return VOXNAV


def planner_label(row, show_guide):
    method = mode(row)
    if method == "smac":
        return NAMES[method]
    if method.startswith("voxnav_2d:"):
        name = "VoxNav2D"
    elif row["planner"] == "voxnav_gpu_vehicle_bounds":
        name = "VoxNav-GPU · rectangular body"
    else:
        name = "VoxNav-GPU"
    if show_guide:
        name += " · " + NAMES[row["reference_mode"]].split(" · ", 1)[1]
    return name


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

    def contains_voxnav_2d(self):
        return any(method.startswith("voxnav_2d:") for _, method in self.trials)

    def write_summary(self, filename):
        all_outcome_metrics = ("plan_ms", "expanded_states", "reference_waypoints")
        route_metrics = ("length_m", "reverse_length_m", "gear_changes", "min_clearance_m")
        extra_metrics = ()
        if self.contains_voxnav_2d():
            extra_metrics = (
                "grid_expanded_states", "plain_astar_ms", "unimpended_path_ms",
                "nonholonomic_astar_ms", "scene_load_ms", "planar_projection_ms", "voxel_preload_ms",
            )
        metrics = (*all_outcome_metrics, *route_metrics, *extra_metrics)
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
                for key in metrics:
                    source = valid if key in route_metrics else rows
                    values = [float(r[key]) for r in source if r.get(key)]
                    medians.append(f"{statistics.median(values):.6f}" if values else "")
                first = rows[0]
                writer.writerow([
                    first["group"], first["scene"], first["planner"], first["reference_mode"],
                    len(rows), len(valid), invalid, limits,
                    len(rows) - len(valid) - invalid - limits,
                    *medians, f"{quartiles[0]:.6f}", f"{quartiles[2]:.6f}",
                ])

    def write_paired_summary(self, filename, methods):
        paired = []
        for scene in dict.fromkeys(scene for scene, _ in self.trials):
            trials_by_method = {}
            for method in methods:
                rows = self.trials[scene, method]
                trial_index = {row["sample"]: row for row in rows}
                if not rows or len(trial_index) != len(rows):
                    raise ValueError(f"{scene}: missing or duplicate samples for {method}")
                trials_by_method[method] = trial_index
            for first_method, second_method in combinations(methods, 2):
                first = trials_by_method[first_method]
                second = trials_by_method[second_method]
                if first.keys() != second.keys():
                    raise ValueError(f"{scene}: sample numbers do not match")
                pairs = [(first[sample], second[sample]) for sample in first]
                outcomes = [(a["status"] == "valid_path", b["status"] == "valid_path") for a, b in pairs]
                valid = [pair for pair, outcome in zip(pairs, outcomes) if all(outcome)]
                time_ratios = ratios(valid, "plan_ms")
                length_ratios = ratios(valid, "length_m")
                numerator, denominator = pairs[0]
                paired.append({
                    "group": numerator["group"],
                    "scene": scene,
                    "expected_path": numerator["expected_path"],
                    "numerator_planner": numerator["planner"],
                    "numerator_reference_mode": numerator["reference_mode"],
                    "denominator_planner": denominator["planner"],
                    "denominator_reference_mode": denominator["reference_mode"],
                    "samples": len(first),
                    "both_valid": outcomes.count((True, True)),
                    "only_numerator_valid": outcomes.count((True, False)),
                    "only_denominator_valid": outcomes.count((False, True)),
                    "neither_valid": outcomes.count((False, False)),
                    "valid_timing_pairs": len(time_ratios),
                    "paired_plan_ms_ratio_median": statistics.median(time_ratios) if time_ratios else "",
                    "valid_length_pairs": len(length_ratios),
                    "paired_length_m_ratio_median": (
                        statistics.median(length_ratios) if length_ratios else ""
                    ),
                })
        with filename.open("w", newline="") as stream:
            writer = csv.DictWriter(stream, fieldnames=paired[0].keys())
            writer.writeheader()
            writer.writerows(paired)


def ratios(pairs, metric):
    return [float(a[metric]) / float(b[metric]) for a, b in pairs if float(b[metric]) > 0]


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
    draw_route(axes, experiment.geometry[name, method, "route"], planner_color(method))
    axes.set(aspect="equal", xlabel="X [m]", ylabel="Z [m]")
    axes.grid(linewidth=.35, alpha=.3)


def save(fig, output, stem):
    for extension in ("png", "svg"):
        fig.savefig(output / f"{stem}.{extension}", dpi=190, bbox_inches="tight", facecolor="white")
    plt.close(fig)


def draw_comparison(experiment, names, methods, output, stem, show_guide=False, bounds_methods=None):
    fig, grid = plt.subplots(
        len(names), len(methods), squeeze=False,
        figsize=(4.0 * len(methods), 2.8 * len(names)), constrained_layout=True,
    )
    for name, row in zip(names, grid):
        points = (
            experiment.scene(name, "start") + experiment.scene(name, "goal")
            + experiment.scene(name, "span")
        )
        for method in bounds_methods or methods:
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
            example = experiment.first(name, method)
            status = example["status"].replace("_", " ")
            label = planner_label(example, show_guide)
            axes.set_title(f"{name}\n{label} · {status}", fontsize=9)
    handles = []
    if any(not name.startswith("voxnav_2d:") and name != "smac" for name in methods):
        handles.append(Line2D([], [], color=VOXNAV, label="VoxNav-GPU"))
    if any(name.startswith("voxnav_2d:") for name in methods):
        handles.append(Line2D([], [], color=VOXNAV_2D, label="VoxNav2D"))
    if "smac" in methods:
        handles.append(Line2D([], [], color=SMAC, label="Smac"))
    if show_guide:
        handles.append(Line2D([], [], color=GUIDE, linestyle=":", label="Guide"))
    handles.extend([
        Line2D([], [], color="#4b5565", linestyle="--", label="Reverse"),
        Line2D([], [], color="#208059", marker="o", linestyle="None", label="Start"),
        Line2D([], [], color="#984751", marker="o", linestyle="None", label="Goal"),
    ])
    fig.legend(handles=handles, loc="lower center", bbox_to_anchor=(.5, -.035),
               ncol=len(handles), frameon=False)
    save(fig, output, stem)


def comparison_methods(experiment):
    methods = ["unimpended"]
    if experiment.contains_voxnav_2d():
        methods.append("voxnav_2d:unimpended")
    methods.append("smac")
    return methods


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
    flat_methods = comparison_methods(flat)
    if flat.contains_voxnav_2d():
        flat.write_paired_summary(args.output / "flat-paired.csv", flat_methods)
    draw_comparison(
        flat, ("Around the other end", "Opposite sides", "Offset approach"),
        flat_methods, args.output, "flat-comparison",
    )

    guide = Experiment(args.guide)
    guide.write_summary(args.output / "guide-summary.csv")
    modes = [
        kind for kind in ("raw_a_star", "unimpended", "none")
        if any(method == kind for _, method in guide.trials)
    ]
    guide_names = ("Guide comparison corner", "Short approach", "Narrow corner pocket")
    modes_2d = ["voxnav_2d:" + mode for mode in modes] if guide.contains_voxnav_2d() else []
    draw_comparison(guide, guide_names, modes, args.output, "guide-ablation", show_guide=True,
                    bounds_methods=modes + modes_2d)
    if modes_2d:
        draw_comparison(guide, guide_names, modes_2d, args.output, "guide-ablation-2d",
                        show_guide=True, bounds_methods=modes + modes_2d)

    volume = Experiment(args.volume)
    volume.write_summary(args.output / "vertical-summary.csv")
    volume_methods = comparison_methods(volume)
    if volume.contains_voxnav_2d():
        volume.write_paired_summary(args.output / "vertical-paired.csv", volume_methods)
    names = list(dict.fromkeys(name for name, _ in volume.trials))
    base = [name for name in names if not name.startswith("Roof ")]
    overhang = [name for name in names if name.startswith("Roof ")]
    draw_sections(volume, base, args.output, "vertical-sections")
    draw_comparison(volume, base, volume_methods, args.output, "vertical-routes")
    if overhang:
        draw_sections(volume, overhang, args.output, "overhang-sections", overhang=True)
    if args.rectangular_volume:
        rectangular = Experiment(args.rectangular_volume)
        rectangular.write_summary(args.output / "vertical-rectangular-summary.csv")
        rectangular_methods = comparison_methods(rectangular)
        draw_comparison(
            rectangular, base, rectangular_methods, args.output, "vertical-rectangular-routes"
        )
        if overhang:
            draw_comparison(
                rectangular, overhang, rectangular_methods, args.output, "overhang-routes"
            )


if __name__ == "__main__":
    main()
