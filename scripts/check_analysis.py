#!/usr/bin/env python3
"""Check CLI artifacts against decoded frames and the expected scenario outcome."""

import argparse
import csv
import hashlib
import math
from pathlib import Path

from fieldfleet_analysis import load_bag
from PIL import Image


def rows(path):
    with path.open(encoding="utf-8", newline="") as handle:
        return list(csv.DictReader(handle))


def require(condition, message):
    if not condition:
        raise ValueError(message)


def check(bag, output, scenario, seed):
    run = load_bag(bag)
    first, final = run.frames[0], run.frames[-1]
    require((first.scenario, first.seed) == (scenario, seed), "Unexpected bag identity")
    require(final.completed_tasks == final.total_tasks == 9, "Expected full survey coverage")
    expected = []
    for frame in run.frames:
        expected.extend((frame.tick, frame.time_s, frame.bag_stamp_ns, event.kind,
                         event.drone_id, event.detail) for event in frame.events)
    events = rows(output / "events.csv")
    require(all((row["scenario"], int(row["seed"])) == (scenario, seed) for row in events), "Event identity")
    actual = [(int(row["tick"]), float(row["time_s"]), int(row["bag_stamp_ns"]), row["kind"],
               int(row["drone_id"]) if row["drone_id"] else None, row["detail"]) for row in events]
    require(actual == expected, "CSV event order or content differs from the bag")
    crash = [row for row in actual if row[3] == "crash"]
    assignments = [row for row in actual if row[3] == "reassignment"]
    alerts = [row for row in actual if row[3] == "separation"]
    require(bool(alerts) == (scenario == "proximity"), "Unexpected separation event result")
    if scenario == "crash":
        require(len(crash) == 1 and crash[0][:3] == (20, 10.0, 11_000_000_000) and crash[0][4] == 1,
                "Expected one drone-1 crash at tick 20 (10 s sim time)")
        require(bool(assignments) and all(row[:3] == crash[0][:3] for row in assignments), "Unfinished tasks were not reassigned on the crash tick")
    else:
        require(not crash and not assignments, "Non-crash run has crash or reassignment events")
    if scenario == "blocked":
        require(sum(row[0] == 3 and "mission_route_lost" in row[5] for row in actual) == 3,
                "Expected all drones to hold on closure")
        require(sum(row[0] == 11 and "conditions_restored" in row[5] for row in actual) == 3,
                "Expected all drones to resume after reopening")

    summary, *drones = rows(output / "summary.csv")
    require(summary["scope"] == "run" and (summary["scenario"], int(summary["seed"])) == (scenario, seed),
            "Unexpected summary identity")
    for key, value in {"samples": len(run.frames), "completed_tasks": 9, "total_tasks": 9,
                       "failed_drones": len(crash), "reassignments": len(assignments)}.items():
        require(int(summary[key]) == value, f"Incorrect {key} in summary")
    minimum = min(frame.min_separation_m for frame in run.frames if frame.min_separation_m is not None)
    require(math.isclose(float(summary["min_separation_m"]), minimum), "Incorrect separation in summary")
    require(float(summary["elapsed_s"]) == final.time_s - first.time_s, "Incorrect elapsed time in summary")
    require(float(summary["completion_pct"]) == 100.0 and float(summary["path_length_m"]) > 0,
            "Incorrect coverage or path length in summary")
    require([(row["scope"], row["drone_id"]) for row in drones] == [("drone", str(i)) for i in range(3)],
            "Expected one row per drone")

    with Image.open(output / "trajectories.png") as plot:
        require(plot.format == "PNG" and min(plot.size) >= 300, "Missing or undersized trajectory PNG")
        plot.load()
        require(len(plot.convert("RGB").getcolors(1_000_000) or []) > 16, "Trajectory plot appears blank")
    report = (output / "report.md").read_text(encoding="utf-8")
    for marker in (f"**Scenario** {scenario}", f"**Seed** `{seed}`", "9 / 9", "trajectories.png",
                   "Event timeline", run.stream_sha256):
        require(marker in report, f"Report is missing {marker}")

    # Hash physical inputs separately from the bag digest, which also contains the seed label.
    positions = [[drone.position_m for drone in frame.drones] for frame in run.frames]
    signature = hashlib.sha256(repr(positions).encode()).hexdigest()
    print(f"{scenario} seed={seed} frames={len(run.frames)} elapsed_s={final.time_s:.1f} tasks=9/9 "
          f"failures={len(crash)} reassignments={len(assignments)} alert_entries={len(alerts)} "
          f"min_separation_m={minimum:.2f} pose_sha256={signature}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bag", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("scenario")
    parser.add_argument("seed", type=int)
    args = parser.parse_args()
    check(args.bag, args.output, args.scenario, args.seed)
