#!/usr/bin/env python3
"""Run the minimal reproducible ArUco dynamic-following validation suite."""

import argparse
import hashlib
import json
import subprocess
from dataclasses import asdict
from pathlib import Path

from docs.following.execution import execute
from docs.following.report import write
from docs.following.scenarios import (
    LIMITS,
    collision_return,
    corner,
    expansion,
    home_return,
    scenarios,
    target_origin,
)


def main() -> int:
    """Run selected scenarios, print their verdicts and save one report."""
    parser = argparse.ArgumentParser()
    parser.add_argument("--seed", type=int, default=174)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--domain", type=int, default=74)
    parser.add_argument(
        "--scenario",
        choices=[scenario.name for scenario in scenarios()]
        + [expansion().name, home_return().name, collision_return().name, corner().name],
    )
    parser.add_argument("--show", action="store_true")
    parser.add_argument(
        "--slam",
        action="store_true",
        help="Map with D415 depth while following",
    )
    parser.add_argument(
        "--landmarks",
        action="store_true",
        help="Add visual and geometric localization landmarks",
    )
    parser.add_argument(
        "--depth-cloud",
        action=argparse.BooleanOptionalAction,
        help="Use RGB-D and 3D cloud registration for continuous mapping",
    )
    parser.add_argument(
        "--database",
        type=Path,
        help="Reuse an explicit RTAB-Map database instead of a fresh one",
    )
    parser.add_argument(
        "--no-recovery",
        dest="recovery",
        action="store_false",
        help="Validate continuous mapping without a recovery signal or mode switch",
    )
    parser.add_argument(
        "--visual-fusion",
        action="store_true",
        help="Fuse validated RGB-D forward velocity in depth SLAM scenarios",
    )
    arguments = parser.parse_args()
    selected = [
        scenario
        for scenario in scenarios() + (expansion(), home_return(), collision_return(), corner())
        if arguments.scenario == scenario.name
        or (arguments.scenario is None and scenario.name not in {expansion().name, corner().name})
    ]
    if not 0 <= arguments.domain <= 101 - len(selected):
        parser.error("The base ROS domain must leave room for every scenario")
    arguments.output.mkdir(parents=True, exist_ok=False)
    changes = subprocess.check_output(["git", "diff", "HEAD"])
    (arguments.output / "source.diff").write_bytes(changes)
    profile: dict[str, object] = {
        "seed": arguments.seed,
        "revision": subprocess.check_output(
            ["git", "rev-parse", "HEAD"], text=True
        ).strip(),
        "changes_sha256": hashlib.sha256(changes).hexdigest(),
        "limits": asdict(LIMITS),
        "control": "ros",
        "robot_spawn": [-2.1, -2.5, 0.0],
        "target_spawn": [*target_origin(selected[0])[:2], 0.2, 0.0],
        "show": arguments.show,
        "landmarks": arguments.landmarks,
        "recovery": arguments.recovery,
        "depth_cloud": arguments.depth_cloud,
        "visual_fusion": arguments.visual_fusion,
        "database": (
            str(arguments.database) if arguments.database is not None else None
        ),
        "slam": arguments.slam
        or arguments.scenario
        in {expansion().name, home_return().name, collision_return().name, corner().name},
    }
    (arguments.output / "scenarios.json").write_text(
        json.dumps([asdict(scenario) for scenario in selected], indent=2) + "\n"
    )
    records = []
    for index, scenario in enumerate(selected):
        print(
            f"RUN {scenario.name} for {scenario.duration:.1f} simulated seconds",
            flush=True,
        )
        record = execute(
            scenario,
            arguments.output / scenario.name,
            arguments.seed,
            arguments.domain + index,
            arguments.show,
            landmarks=arguments.landmarks,
            recovery=arguments.recovery,
            database=arguments.database,
            depth_cloud=arguments.depth_cloud,
            visual_fusion=arguments.visual_fusion,
            slam=arguments.slam
            or scenario.name
            in {expansion().name, home_return().name, collision_return().name, corner().name},
        )
        records.append(record)
        failures = record.outcome["failures"]
        print(
            f"{'PASS' if not failures else 'FAIL'} {scenario.name}: "
            + ("; ".join(failures) if failures else "all acceptance limits met"),
            flush=True,
        )
    write(arguments.output, profile, records)
    print(f"Report: {arguments.output / 'report.md'}")
    return int(any(record.outcome["failures"] for record in records))


if __name__ == "__main__":
    raise SystemExit(main())
