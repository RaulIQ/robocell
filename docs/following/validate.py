#!/usr/bin/env python3
"""Run the minimal reproducible ArUco dynamic-following validation suite."""

import argparse
import hashlib
import json
import subprocess
from dataclasses import asdict
from pathlib import Path

from docs.following.execution import execute, workshop_camera
from docs.following.report import write
from docs.following.scenarios import (
    LIMITS,
    CAPTURE_OUTAGES,
    blocked_search,
    collision_return,
    corner,
    corner_cancel,
    corner_timeout,
    corridor,
    double_bend_outage,
    expansion,
    home_return,
    late_partition,
    middle_partition,
    pacing,
    scenarios,
    robot_origin,
    rotations,
    short_partition,
    single_bend,
    single_bend_outage,
    target_origin,
    trials,
)


def main() -> int:
    """Run selected scenarios, print their verdicts and save one report."""
    optional = (
        expansion(), corner(), corner_timeout(), corner_cancel(), blocked_search(),
        pacing(), corridor(), corridor(occlusion=True),
        *trials(), *rotations(), short_partition(), middle_partition(), late_partition(), single_bend(), single_bend_outage(), double_bend_outage(),
    )
    mapped = (home_return(), collision_return(), *optional)
    available = scenarios() + mapped
    parser = argparse.ArgumentParser()
    parser.add_argument("--seed", type=int, default=174)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--domain", type=int, default=74)
    parser.add_argument(
        "--scenario",
        choices=[scenario.name for scenario in available],
    )
    parser.add_argument(
        "--no-rviz", action="store_true",
        help="Keep the MuJoCo viewer open without RViz when using --show",
    )
    parser.add_argument("--show", action="store_true")
    parser.add_argument(
        "--interactive-rgbd", action="store_true",
        help="Use the interactive camera cadence even in headless mode",
    )
    parser.add_argument(
        "--profile", action="store_true",
        help="Record per-process CPU and the RGB-to-command path",
    )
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
    parser.add_argument("--predictive", action="store_true")
    maps = parser.add_mutually_exclusive_group()
    maps.add_argument(
        "--full-map", action="store_true",
        help="Use the complete static fixture map before starting Predictive",
    )
    maps.add_argument(
        "--partial-map", action="store_true",
        help="Reveal static fixture geometry from the depth camera",
    )
    parser.add_argument(
        "--initial-scan", action="store_true",
        help="Observe a 0.65 m circle at spawn before partial camera mapping",
    )
    arguments = parser.parse_args()
    if arguments.initial_scan and not arguments.partial_map:
        parser.error("The initial scan requires --partial-map")
    selected = [
        scenario
        for scenario in available
        if arguments.scenario == scenario.name
        or (arguments.scenario is None and scenario not in optional)
    ]
    if not 0 <= arguments.domain <= 101 - len(selected):
        parser.error("The base ROS domain must leave room for every scenario")
    slam = arguments.slam or arguments.scenario in {scenario.name for scenario in mapped}
    if arguments.predictive and not selected[0].fixture:
        parser.error("Predictive comparison requires an occlusion trial")
    if selected[0].route:
        arguments.visual_fusion = True
    if arguments.full_map or arguments.partial_map:
        if not arguments.predictive or not selected[0].fixture:
            parser.error("An ideal map requires a Predictive occlusion scenario")
        arguments.visual_fusion = False
    elif selected[0].name in CAPTURE_OUTAGES and not arguments.predictive:
        parser.error("The controlled loss requires Predictive")
    if selected[0].fixture and arguments.database is not None:
        parser.error("Occlusion trials require a fresh SLAM database")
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
        "profile": arguments.profile,
        "interactive_rgbd": arguments.interactive_rgbd or all(map(workshop_camera, selected)),
        "robot_spawn": list(robot_origin(selected[0])),
        "target_spawn": [*target_origin(selected[0])[:2], 0.05 if selected[0].route else 0.2, 0.0],
        "show": arguments.show,
        "rviz": arguments.show and not arguments.no_rviz,
        "landmarks": arguments.landmarks,
        "recovery": arguments.recovery,
        "predictive": arguments.predictive,
        "full_map": arguments.full_map,
        "partial_map": arguments.partial_map,
        "initial_scan": arguments.initial_scan,
        "depth_cloud": arguments.depth_cloud,
        "visual_fusion": arguments.visual_fusion,
        "database": (
            str(arguments.database) if arguments.database is not None else None
        ),
        "slam": slam,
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
            rviz=not arguments.no_rviz,
            landmarks=arguments.landmarks,
            recovery=arguments.recovery,
            predictive=arguments.predictive,
            full_map=arguments.full_map,
            partial_map=arguments.partial_map,
            initial_scan=arguments.initial_scan,
            database=arguments.database,
            depth_cloud=arguments.depth_cloud,
            visual_fusion=arguments.visual_fusion,
            profile=arguments.profile,
            interactive=arguments.interactive_rgbd,
            slam=arguments.slam or scenario in mapped,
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
