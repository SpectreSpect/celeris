#!/usr/bin/env python3
"""Summarize the four state-key variants from paired planner_benchmark trials."""

import argparse
import csv
import math
import statistics
from collections import Counter
from dataclasses import dataclass
from pathlib import Path

import matplotlib

matplotlib.use("Agg")

import matplotlib.pyplot as plt
import numpy as np
from matplotlib.colors import SymLogNorm


POSE = "pose"
DIRECTION = "pose_direction"
GUIDE_INDEX = "pose_guide_index"
BOTH = "pose_direction_guide_index"
MODES = (POSE, DIRECTION, GUIDE_INDEX, BOTH)
BASELINE_COMPARISONS = ((POSE, DIRECTION), (POSE, GUIDE_INDEX), (POSE, BOTH))
COMPARISONS = (*BASELINE_COMPARISONS, (DIRECTION, BOTH), (GUIDE_INDEX, BOTH))
FIXED_FIELDS = (
    "planner", "reference_mode", "goal_connection_mode", "motion_direction_policy",
    "goal_position_tolerance_m", "goal_heading_tolerance_rad", "preferred_reference_clearance_m",
    "batch_chunk_reads", "expected_path",
)


@dataclass(frozen=True)
class Trial:
    status: str
    expansions: int
    plan_ms: float
    search_ms: float | None
    length_m: float | None
    reverse_length_m: float | None

    @property
    def valid(self):
        return self.status == "valid_path"


def nonnegative_number(value):
    number = float(value)
    if not math.isfinite(number) or number < 0:
        raise ValueError(f"invalid nonnegative number {value!r}")
    return number


def read_trial(row):
    status = row["status"]
    if not status or status in ("runner_error", "error", "not_finished", "cancelled"):
        raise ValueError(f"incomplete trial with status {status!r}")
    expansions = int(row["expanded_states"])
    if expansions < 0:
        raise ValueError("negative expansion count")
    search = row.get("nonholonomic_astar_ms", "")
    valid = status == "valid_path"
    return Trial(
        status, expansions, nonnegative_number(row["plan_ms"]),
        nonnegative_number(search) if search else None,
        nonnegative_number(row["length_m"]) if valid else None,
        nonnegative_number(row["reverse_length_m"]) if valid else None,
    )


def read_experiments(path):
    settings = {}
    experiments = {}
    with path.open(newline="") as stream:
        reader = csv.DictReader(stream)
        required = {
            "group", "scene", "state_key_mode", "sample", "status",
            "expanded_states", "plan_ms", "length_m", "reverse_length_m",
        }
        missing = required.difference(reader.fieldnames or ())
        if missing:
            raise ValueError(f"missing CSV fields: {', '.join(sorted(missing))}")
        for line, row in enumerate(reader, 2):
            try:
                planner = row.get("planner", "")
                scenes = experiments.setdefault(planner, {})
                scene = (row["group"], row["scene"])
                sample = int(row["sample"])
                mode = row["state_key_mode"]
                if sample < 1:
                    raise ValueError("expected a measured sample with a positive number")
                if mode not in MODES:
                    raise ValueError(f"unknown key mode {mode!r}")
                if row.get("reference_mode", "unimpended") != "unimpended":
                    raise ValueError("expected the shortened guide for all variants")
                configuration = tuple(row.get(field) for field in FIXED_FIELDS)
                if settings.setdefault((planner, scene), configuration) != configuration:
                    raise ValueError(f"planner configuration changed within {scene[1]}")
                variants = scenes.setdefault(scene, {}).setdefault(sample, {})
                if mode in variants:
                    raise ValueError(f"duplicate trial for {scene[1]}, sample {sample}, {mode}")
                variants[mode] = read_trial(row)
            except (TypeError, ValueError) as error:
                raise ValueError(f"{path}:{line}: {error}") from error
    if not experiments:
        raise ValueError(f"{path}: no measured trials")
    for planner, scenes in experiments.items():
        for (_, scene), samples in scenes.items():
            for sample, variants in samples.items():
                missing = set(MODES).difference(variants)
                if missing:
                    modes = ", ".join(sorted(missing))
                    raise ValueError(f"{path}: {planner}, {scene}, sample {sample} missing {modes}")
    return experiments


def median_or_none(values):
    values = list(values)
    return statistics.median(values) if values else None


def scene_summary(scenes):
    for (group, scene), samples in scenes.items():
        for mode in MODES:
            trials = [variants[mode] for variants in samples.values()]
            statuses = Counter(trial.status for trial in trials)
            valid = [trial for trial in trials if trial.valid]
            yield {
                "group": group,
                "scene": scene,
                "state_key_mode": mode,
                "requests": len(trials),
                "valid_paths": len(valid),
                "invalid_paths": statuses["invalid_path"],
                "expansion_limits": statuses["expansion_limit"],
                "other_outcomes": (
                    len(trials) - len(valid) - statuses["invalid_path"] - statuses["expansion_limit"]
                ),
                "plan_ms_median_all_outcomes": statistics.median(t.plan_ms for t in trials),
                "expanded_states_median_all_outcomes": statistics.median(t.expansions for t in trials),
                "path_length_m_median_valid": median_or_none(t.length_m for t in valid),
                "reverse_length_m_median_valid": median_or_none(t.reverse_length_m for t in valid),
            }


def paired_summary(scenes):
    for (group, scene), samples in scenes.items():
        for reference, variant in COMPARISONS:
            pairs = [(modes[reference], modes[variant]) for modes in samples.values()]
            valid = [(a, b) for a, b in pairs if a.valid and b.valid]
            trials = Counter((a.valid, b.valid) for a, b in pairs)
            plan_ratios = [b.plan_ms / a.plan_ms for a, b in valid if a.plan_ms > 0]
            expanded_plan_ratios = [
                b.plan_ms / a.plan_ms for a, b in valid if a.plan_ms > 0 and a.expansions > 0
            ]
            search_ratios = [
                b.search_ms / a.search_ms for a, b in valid
                if a.search_ms is not None and a.search_ms > 0 and b.search_ms is not None
            ]
            yield {
                "group": group,
                "scene": scene,
                "reference_key_mode": reference,
                "variant_key_mode": variant,
                "pairs": len(pairs),
                "both_valid": trials[True, True],
                "only_reference_valid": trials[True, False],
                "only_variant_valid": trials[False, True],
                "neither_valid": trials[False, False],
                "same_status": sum(a.status == b.status for a, b in pairs),
                "same_expanded_states": sum(a.expansions == b.expansions for a, b in pairs),
                "expanded_states_delta_median_all_pairs": median_or_none(
                    b.expansions - a.expansions for a, b in pairs
                ),
                "expanded_states_delta_median_valid_pairs": median_or_none(
                    b.expansions - a.expansions for a, b in valid
                ),
                "plan_ms_ratio_pairs": len(plan_ratios),
                "plan_ms_ratio_median_valid_pairs": median_or_none(plan_ratios),
                "plan_ms_ratio_median_valid_pairs_with_reference_expansions": median_or_none(
                    expanded_plan_ratios
                ),
                "search_ms_ratio_pairs": len(search_ratios),
                "search_ms_ratio_median_valid_pairs": median_or_none(search_ratios),
                "plan_ms_delta_median_valid_pairs": median_or_none(
                    b.plan_ms - a.plan_ms for a, b in valid
                ),
                "path_length_delta_m_median_valid_pairs": median_or_none(
                    b.length_m - a.length_m for a, b in valid
                ),
                "reverse_length_delta_m_median_valid_pairs": median_or_none(
                    b.reverse_length_m - a.reverse_length_m for a, b in valid
                ),
            }


def scene_median(rows, metric):
    values = [row[metric] for row in rows if row[metric] is not None]
    return len(values), median_or_none(values)


def overall_summary(paired):
    for reference, variant in COMPARISONS:
        rows = [
            row for row in paired
            if (row["reference_key_mode"], row["variant_key_mode"]) == (reference, variant)
        ]
        plan_scene_count, plan_ratio = scene_median(rows, "plan_ms_ratio_median_valid_pairs")
        expanded_scene_count, expanded_plan_ratio = scene_median(
            rows, "plan_ms_ratio_median_valid_pairs_with_reference_expansions"
        )
        search_scene_count, search_ratio = scene_median(rows, "search_ms_ratio_median_valid_pairs")
        _, expansions = scene_median(rows, "expanded_states_delta_median_all_pairs")
        yield {
            "reference_key_mode": reference,
            "variant_key_mode": variant,
            "scenes": len(rows),
            "scenes_with_valid_path_gain": sum(r["only_variant_valid"] > 0 for r in rows),
            "scenes_with_valid_path_loss": sum(r["only_reference_valid"] > 0 for r in rows),
            "scenes_with_changed_status_or_expansions": sum(
                min(r["same_status"], r["same_expanded_states"]) < r["pairs"] for r in rows
            ),
            **{
                key: sum(r[key] for r in rows)
                for key in ("pairs", "both_valid", "only_reference_valid", "only_variant_valid", "neither_valid")
            },
            "expanded_states_delta_median_of_scene_medians_all_pairs": expansions,
            "scenes_with_paired_valid_plan_time": plan_scene_count,
            "plan_ms_ratio_median_of_scene_medians_valid_pairs": plan_ratio,
            "scenes_with_valid_plan_time_and_reference_expansions": expanded_scene_count,
            "plan_ms_ratio_median_of_scene_medians_valid_pairs_with_reference_expansions": (
                expanded_plan_ratio
            ),
            "scenes_with_paired_valid_search_time": search_scene_count,
            "search_ms_ratio_median_of_scene_medians_valid_pairs": search_ratio,
        }


def write_csv(path, rows):
    with path.open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=rows[0].keys())
        writer.writeheader()
        writer.writerows(rows)


def plot_results(scenes, paired, output, label=""):
    by_case = {
        (r["group"], r["scene"], r["variant_key_mode"]): r
        for r in paired if r["reference_key_mode"] == POSE
    }
    labels = [scene for _, scene in scenes]
    if len(set(labels)) != len(labels):
        labels = [f"{group} / {scene}" for group, scene in scenes]
    samples = [[by_case[(*case, mode)] for _, mode in BASELINE_COMPARISONS] for case in scenes]
    outcomes = np.array([
        [r["only_variant_valid"] - r["only_reference_valid"] for r in row] for row in samples
    ])
    outcome_text = [
        [
            f"+{r['only_variant_valid']} / −{r['only_reference_valid']}"
            if r["only_variant_valid"] or r["only_reference_valid"] else "0"
            for r in row
        ] for row in samples
    ]
    expansions = np.array([
        [r["expanded_states_delta_median_all_pairs"] for r in row] for row in samples
    ])
    ratios = np.array([
        [r["plan_ms_ratio_median_valid_pairs"] for r in row] for row in samples
    ], dtype=float)
    expansion_text = [[f"{x:+g}" if x else "0" for x in row] for row in expansions]
    ratio_text = [[f"{x:.2f}×" if math.isfinite(x) else "—" for x in row] for row in ratios]
    panels = (
        ("Valid-path gain / loss", outcomes, outcome_text, True),
        ("Median expansion change", expansions, expansion_text, False),
        ("Median planning time ratio", (ratios - 1) * 100, ratio_text, False),
    )
    height = max(3.2, 0.30 * len(labels) + 2.0)
    fig, axes = plt.subplots(1, 3, figsize=(11.4, height), layout="constrained", sharey=True)
    title = "Closed-set key ablation against the pose key"
    if label:
        title = f"{label} · {title}"
    fig.suptitle(title, fontsize=13)
    fig.supxlabel(
        "Time ratios use paired valid paths. A dash means no valid time pair. "
        "Expansion changes use all pairs.\nBlue marks more valid paths, fewer expansions, or less time.",
        fontsize=9,
    )
    axes[0].set_yticks(range(len(labels)), labels, fontsize=9)
    for ax, (title, values, annotations, higher_is_better) in zip(axes, panels):
        data = np.ma.masked_invalid(values)
        limit = max(1.0, float(np.max(np.abs(data.compressed()), initial=0)))
        palette = plt.get_cmap("RdBu" if higher_is_better else "RdBu_r").copy()
        palette.set_bad("#e6e9eb")
        norm = SymLogNorm(linthresh=1, vmin=-limit, vmax=limit)
        ax.imshow(data, aspect="auto", interpolation="nearest", cmap=palette, norm=norm)
        ax.set_title(title, fontsize=10)
        ax.set_xticks(range(3), ("Direction", "Guide index", "Direction\n+ guide index"), fontsize=9)
        ax.tick_params(length=0)
        ax.set_xticks(np.arange(-0.5, 3, 1), minor=True)
        ax.set_yticks(np.arange(-0.5, len(labels), 1), minor=True)
        ax.grid(which="minor", color="white", linewidth=1)
        ax.tick_params(which="minor", length=0)
        for y, row in enumerate(annotations):
            for x, label in enumerate(row):
                value = data[y, x]
                mapped = norm(float(value)) if not np.ma.is_masked(value) else 0.5
                dark = mapped < 0.24 or mapped > 0.76
                ax.text(x, y, label, ha="center", va="center", fontsize=8,
                        color="white" if dark else "#213040")
    for extension in ("png", "svg", "pdf"):
        fig.savefig(output / f"state-key-effects.{extension}", dpi=190, facecolor="white")
    plt.close(fig)


def compare_planners(experiments):
    first_planner, second_planner = experiments
    first = experiments[first_planner]
    second = experiments[second_planner]
    if first.keys() != second.keys():
        raise ValueError("state-key experiments cover different scenes")
    for (group, scene), first_samples in first.items():
        second_samples = second[group, scene]
        if first_samples.keys() != second_samples.keys():
            raise ValueError(f"{scene}: sample numbers do not match")
        for mode in MODES:
            pairs = [
                (variants[mode], second_samples[sample][mode])
                for sample, variants in first_samples.items()
            ]
            valid = [(a, b) for a, b in pairs if a.valid and b.valid]
            outcomes = Counter((a.valid, b.valid) for a, b in pairs)
            ratios = [a.plan_ms / b.plan_ms for a, b in valid if b.plan_ms > 0]
            yield {
                "group": group,
                "scene": scene,
                "state_key_mode": mode,
                "numerator_planner": first_planner,
                "denominator_planner": second_planner,
                "pairs": len(pairs),
                "both_valid": outcomes[True, True],
                "only_numerator_valid": outcomes[True, False],
                "only_denominator_valid": outcomes[False, True],
                "neither_valid": outcomes[False, False],
                "valid_timing_pairs": len(ratios),
                "paired_plan_ms_ratio_median": median_or_none(ratios),
            }


def write_experiment(scenes, output, label=""):
    output.mkdir(parents=True, exist_ok=True)
    paired = list(paired_summary(scenes))
    summary = list(scene_summary(scenes))
    overall = list(overall_summary(paired))
    write_csv(output / "state-key-summary.csv", summary)
    write_csv(output / "state-key-paired.csv", paired)
    write_csv(output / "state-key-overall.csv", overall)
    plot_results(scenes, paired, output, label)
    return summary, overall


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    try:
        experiments = read_experiments(args.input)
        if len(experiments) == 1:
            write_experiment(next(iter(experiments.values())), args.output)
            return
        ordered = dict(sorted(experiments.items(), key=lambda pair: pair[0].startswith("voxnav_2d")))
        if (len(ordered) != 2 or not next(iter(ordered)).startswith("voxnav_gpu")
                or not next(reversed(ordered)).startswith("voxnav_2d")):
            raise ValueError("expected VoxNav-GPU and VoxNav2D in the combined key ablation")
        cross = list(compare_planners(ordered))
        combined_summary, combined_overall = [], []
        for planner, scenes in ordered.items():
            is_2d = planner.startswith("voxnav_2d")
            directory = "voxnav-2d" if is_2d else "voxnav-gpu"
            label = "VoxNav2D" if is_2d else "VoxNav-GPU"
            summary, overall = write_experiment(scenes, args.output / directory, label)
            combined_summary.extend({"planner": planner, **row} for row in summary)
            combined_overall.extend({"planner": planner, **row} for row in overall)
        write_csv(args.output / "state-key-summary.csv", combined_summary)
        write_csv(args.output / "state-key-overall.csv", combined_overall)
        write_csv(args.output / "state-key-cross-planner.csv", cross)
    except ValueError as error:
        parser.error(str(error))


if __name__ == "__main__":
    main()
