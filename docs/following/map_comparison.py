"""Plot recorded outage events and a separate camera visibility check."""

import base64
import csv
import json
import math
import sys
import zlib
from pathlib import Path

import numpy as np
from matplotlib import pyplot as plt
from matplotlib.colors import BoundaryNorm, ListedColormap
from matplotlib.transforms import Affine2D

from docs.following.comparison import metrics, register
from docs.following.full_map import occupancy
from docs.following.metrics import Pose
from docs.following.partial_map import camera, reveal, unknown
from docs.following.scenarios import Scenario, double_bend_outage, single_bend_outage


def events(
    start: float, outcome: dict, reports: list[dict], bends: list[dict], expired: list[float]
) -> list[tuple[float, str]]:
    """Select the first occurrence of each decision during the controlled loss."""
    last = outcome["capture_s"]
    stop = min(last + 16, outcome.get("fresh_s", math.inf))
    times = {"Before loss": last - 0.1, "Last capture": last, "Freshness limit": last + 0.5}
    for report in reports:
        moment = (report["stamp_ns"] - round(start * 1e9)) / 1e9
        if not last + 0.5 <= moment < stop:
            continue
        if report.get("path"):
            times.setdefault("Validated path", moment)
        label = {
            "observation": "Viewpoint", "shared": "Viewpoint",
            "unsafe": "Unsafe path", "failed": "Planner failure", "unknown": "Hold",
        }.get(report["reason"])
        if label:
            times.setdefault(label, moment)
    for bend in bends:
        if bend["mapped"] != "" and bend["mapped"] > last:
            times[f"Bend {bend['bend']} known"] = bend["mapped"]
    if "fresh_s" in outcome:
        times["Fresh ID 0"] = outcome["fresh_s"]
    if expired:
        times["Deadline"] = last + 16
    return sorted((t, label) for label, t in times.items())


def background(axis, cells, origin, spacing, transform) -> None:
    """Place an observed map in workshop coordinates."""
    x, y = origin[:2]
    height, width = cells.shape
    axis.set_facecolor("#c4ced7")
    axis.imshow(
        cells, origin="lower", interpolation="nearest",
        cmap=ListedColormap(["#c4ced7", "#ffffff", "#28394b"]),
        norm=BoundaryNorm([-2, 0, 65, 101], 3),
        extent=(x, x + width * spacing, y, y + height * spacing),
        transform=transform + axis.transData,
    )
    axis.set(xlim=(-2.45, 1.95), ylim=(-3, -0.65), xticks=[], yticks=[])


def plot(folder: Path, scenario: Scenario, output: Path) -> None:
    """Overlay decision history and independent truth up to each event."""
    result, bends = metrics(scenario, folder)
    outcome = json.loads((folder / "outcome.json").read_text())
    expired = json.loads((folder / "events.json").read_text())["expired"]
    with (folder / "samples.csv").open() as stream:
        samples = list(csv.DictReader(stream))
    with (folder / "navigation.jsonl").open() as stream:
        trace = [json.loads(line) for line in stream]
    start = next(p["time"] for p in trace if p["event"] == "start")
    capture = round((start + outcome["capture_s"]) * 1e9)
    stop = min(capture + 16_000_000_000, round((start + outcome.get("fresh_s", scenario.duration)) * 1e9))
    reports = [
        p["data"] for p in trace if p["event"] == "prediction"
        and p["data"]["capture_ns"] == capture and p["data"]["stamp_ns"] < stop
    ]
    snapshots = events(start, outcome, reports, bends, expired)
    snapshots.append((float(samples[-1]["time"]), "End"))
    columns = math.ceil(len(snapshots) / 2)
    figure, axes = plt.subplots(2, columns, figsize=(4 * columns, 5.5))
    for axis, (time, title) in zip(axes.flat, snapshots):
        stamp = round((start + time) * 1e9)
        entry = next(p for p in reversed(trace) if p["event"] == "map" and p["receipt_ns"] <= stamp)
        grid = entry["data"]
        pose = next(
            p for p in reversed(trace) if p["event"] == "pose"
            and 0 <= entry["receipt_ns"] / 1e9 - p["time"] <= 0.15
            and abs(p["time"] - p["truth_time"]) <= 0.15
        )
        origin = register((0, 0), pose["map_to_odom"], pose["odom_from_base"], pose["truth"])
        transform = Affine2D().rotate(pose["truth"][2] - pose["map"][2]).translate(*origin)
        cells = np.frombuffer(zlib.decompress(base64.b64decode(grid["cells"])), dtype=np.int8)
        background(axis, cells.reshape(-1, grid["width"]), grid["origin"], grid["resolution"], transform)
        axis.set_title(f"{time:.3f} s  ·  {title}", fontsize=11)
        for name, color in (("robot", "#0059ad"), ("target", "#c33900")):
            points = [(float(s[name + "_x"]), float(s[name + "_y"])) for s in samples
                      if float(s["time"]) <= time]
            axis.plot(*zip(*points), color=color, linewidth=2.4, marker="o", markevery=[-1])
        for plan in trace:
            if plan["event"] == "plan" and plan["time"] <= time and plan["data"]["frame"] == "map":
                path = transform.transform(plan["data"]["points"])
                axis.plot(*path[-1], "D", color="#6e23a4", markersize=5)
        history = [r for r in reports if r["stamp_ns"] <= stamp]
        for report in history:
            if not report.get("goal"):
                continue
            view = report["reason"] in {"observation", "shared"}
            axis.plot(*transform.transform(report["goal"][:2]), "^" if view else ".",
                      color="#087e45" if view else "#007480", markersize=8 if view else 3)
        path = next((r["path"] for r in reversed(history) if r.get("path")), [])
        if path:
            axis.plot(*zip(*transform.transform(path)), "--", color="#6e23a4", linewidth=2)
        targets = [r["target"] for r in history if "target" in r]
        if targets:
            axis.plot(*zip(*transform.transform(targets)), ".", color="#b42684", markersize=3)
    for axis in list(axes.flat)[len(snapshots):]:
        axis.set_visible(False)
    figure.tight_layout()
    figure.savefig(output, dpi=120, bbox_inches="tight")
    plt.close(figure)
    print(folder, result, bends)


def views(output: Path) -> None:
    """Probe the L corridor from three independent fixture poses."""
    scenario = single_bend_outage()
    source = occupancy(scenario)
    grid = unknown(source)
    lens = camera(scenario)
    figure, axes = plt.subplots(1, 3, figsize=(12, 2.8))
    for axis, robot in zip(axes, (Pose(-2.1, -2.5, 0), Pose(-0.65, -2.2, 0.45),
                                 Pose(0.1, -2.2, math.pi / 2))):
        pose, angle = lens(robot)
        reveal(source, grid, pose, angle, 3.0)
        cells = np.asarray(grid.data).reshape(-1, grid.info.width)
        origin = grid.info.origin.position
        background(axis, cells, (origin.x, origin.y), grid.info.resolution,
                   Affine2D().translate(-2.1, -2.5))
        axis.arrow(robot.x, robot.y, 0.32 * math.cos(robot.yaw), 0.32 * math.sin(robot.yaw),
                   width=0.035, color="#0059ad")
        axis.set_title(f"{np.count_nonzero(cells >= 0)} known cells", fontsize=11)
    figure.tight_layout()
    figure.savefig(output, dpi=120, bbox_inches="tight")
    plt.close(figure)


if __name__ == "__main__":
    root = Path(sys.argv[1])
    views(root / "views.png")
    for mode in ("full", "partial", "live"):
        for trial in (single_bend_outage(), double_bend_outage()):
            plot(root / mode / trial.name / trial.name, trial, root / f"{mode}-{trial.name}.png")
