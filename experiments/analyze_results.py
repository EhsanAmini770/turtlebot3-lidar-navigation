"""Validate trial results and summarize measured outcomes."""

import argparse
from collections import Counter, defaultdict
import csv
import json
import math
from pathlib import Path
import re
from statistics import mean


FIELDS = (
    "scenario_id", "trial_id", "world", "map_file", "start_x", "start_y", "goal_x", "goal_y",
    "success", "termination_reason", "duration_s", "path_length_m", "collision_count",
    "min_clearance_m", "replans", "commit_sha",
)
REASONS = {
    "goal_reached", "timeout", "plan_failed", "collision", "localization_lost",
    "safety_stop_not_recovered", "manual_intervention", "software_error",
}
NEGATIVE_SCENARIOS = {"C_NEG", "C_OUT"}
SCENARIO_IDS = {"A", "B", "C", "C2", "D_CORNER", "D_REPLAN", "D_MOVING"} | NEGATIVE_SCENARIOS


def finite_number(value, name, *, nonnegative=False):
    number = float(value)
    if not math.isfinite(number) or (nonnegative and number < 0):
        raise ValueError(f"Invalid {name}: {value!r}")
    return number


def read_results(stream):
    reader = csv.reader(stream, strict=True)
    if tuple(next(reader, ())) != FIELDS:
        raise ValueError("Invalid results header or field order")
    rows = {}
    for values in reader:
        if len(values) != len(FIELDS) or any("\r" in value or "\n" in value for value in values):
            raise ValueError(f"Line {reader.line_num} requires exactly 16 single-line fields")
        row = dict(zip(FIELDS, values))
        key = row["scenario_id"], row["trial_id"]
        if key[0] not in SCENARIO_IDS or not re.fullmatch(r"[0-9]+", key[1]) or key in rows:
            raise ValueError(f"Invalid or duplicate trial identity {key}")
        if not all(row[name].strip() for name in ("world", "map_file")):
            raise ValueError(f"Missing world or map in {key}")
        if not re.fullmatch(r"[0-9a-f]{40}", row["commit_sha"]):
            raise ValueError(f"Invalid commit SHA in {key}")
        reason, flag = row["termination_reason"], row["success"]
        if reason not in REASONS or flag not in {"true", "false"} or (flag == "true") != (reason == "goal_reached"):
            raise ValueError(f"Invalid terminal result in {key}")
        if key[0] in NEGATIVE_SCENARIOS and flag == "true":
            raise ValueError("An unreachable negative control cannot succeed")
        for name in ("start_x", "start_y", "goal_x", "goal_y"):
            finite_number(row[name], name)
        for name in ("duration_s", "path_length_m", "min_clearance_m"):
            if row[name]:
                finite_number(row[name], name, nonnegative=True)
        for name in ("collision_count", "replans"):
            if row[name] and not re.fullmatch(r"[0-9]+", row[name]):
                raise ValueError(f"Invalid {name} in {key}")
        rows[key] = row
    return rows


def summarize(path):
    with path.open(newline="", encoding="utf-8") as stream:
        rows = read_results(stream)
    if not rows:
        raise ValueError("No completed trials")
    groups, invalid = defaultdict(list), Counter()
    negative_pass = Counter()
    for (scenario, trial), row in rows.items():
        manifest = json.loads((path.parent / "manifests" / f"{scenario}_{trial}.json").read_text())
        if (
            manifest.get("scenario_id") != scenario or manifest.get("trial_id") != trial
            or manifest.get("commit_sha") != row["commit_sha"]
            or manifest.get("termination_reason") != row["termination_reason"]
            or type(manifest.get("measurement_valid")) is not bool
        ):
            raise ValueError(f"Manifest mismatch for {scenario}_{trial}")
        if not manifest["measurement_valid"]:
            if row["success"] == "true" or not manifest.get("measurement_issue"):
                raise ValueError(f"Invalid measurement policy for {scenario}_{trial}")
            invalid[scenario] += 1
            continue
        if not all(row[name] for name in (
            "duration_s", "path_length_m", "collision_count", "min_clearance_m", "replans",
        )):
            raise ValueError(f"Missing measured metrics for {scenario}_{trial}")
        groups[scenario].append(row)
        if scenario in NEGATIVE_SCENARIOS:
            negative_pass[scenario] += int(manifest.get("expected_behavior_pass") is True)
    summary = {}
    for scenario in sorted(groups.keys() | invalid.keys()):
        measured = groups[scenario]
        successes = [row for row in measured if row["success"] == "true"]
        summary[scenario] = {
            "measured": len(measured), "successful": len(successes),
            "failed": len(measured) - len(successes), "invalid_measurements": invalid[scenario],
            "failures": Counter(row["termination_reason"] for row in measured if row["success"] == "false"),
        }
        if scenario in NEGATIVE_SCENARIOS:
            summary[scenario]["expected_behavior_pass"] = negative_pass[scenario]
        else:
            summary[scenario].update(
                success_rate=len(successes) / len(measured) if measured else None,
                successful_mean_duration_s=mean(float(row["duration_s"]) for row in successes) if successes else None,
                successful_mean_path_m=mean(float(row["path_length_m"]) for row in successes) if successes else None,
            )
    return summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("results", nargs="?", type=Path, default=Path(__file__).with_name("results.csv"))
    args = parser.parse_args()
    try:
        summary = summarize(args.results)
    except (OSError, ValueError, csv.Error) as error:
        parser.exit(1, f"Invalid experiment evidence. {error}\n")
    print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    main()
