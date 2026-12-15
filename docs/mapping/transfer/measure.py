"""Join ROS 2 trace events and renderer timing by simulation stamp."""

import argparse
import csv
import json
from bisect import bisect_left
from collections import defaultdict
from pathlib import Path

import numpy as np


def intervals(start: dict[int, int], end: dict[int, int]) -> list[float]:
    """Return milliseconds for pairs with the same acquisition timestamp."""
    values = []
    for stamp in start.keys() & end.keys():
        if end[stamp] < start[stamp]:
            raise ValueError(f"Negative delay for stamp {stamp}")
        values.append((end[stamp] - start[stamp]) / 1e6)
    return values


def summary(values: list[float]) -> dict[str, float]:
    """Leave unavailable percentiles out of the report."""
    if not values:
        return {"count": 0}
    median, tail = np.percentile(values, [50, 95])
    return {"count": len(values), "median": round(float(median), 4), "p95": round(float(tail), 4)}


def first(sent: dict[int, int], callbacks: list[int]) -> dict[int, int]:
    """Bound unstamped intra-process matches to half a 68 ms camera period."""
    times = sorted(callbacks)
    ordered = sorted(sent.items(), key=lambda item: item[1])
    matches = {}
    for index, (stamp, start) in enumerate(ordered):
        limit = start + 34_000_000
        if index + 1 < len(ordered):
            limit = min(limit, ordered[index + 1][1])
        position = bisect_left(times, start)
        if position < len(times) and times[position] < limit:
            matches[stamp] = times[position]
    return matches


def traces(path: Path) -> dict[str, dict[int, int]]:
    """Collect first camera callbacks and publication boundaries per stream."""
    events: dict[str, dict[int, int]] = defaultdict(dict)
    local: dict[str, list[int]] = defaultdict(list)
    for line in (path / "render.log").read_text().splitlines():
        stamp, *times = map(int, line.split())
        for label, time in zip(
            ("render", "start", "copied", "built", "sent", "converted", "packed", "ready", "end"),
            times, strict=True,
        ):
            events[label][stamp] = time
    for name in ("sim", "publisher", "component", "laser", "bridge"):
        file = path / f"{name}.log"
        if not file.exists():
            continue
        for line in file.read_text().splitlines():
            label, *values = line.split()
            stamp, time, source, taken = map(int, values)
            if name == "bridge":
                events[label + "_start"][stamp] = time
                events[label + "_owned"][stamp] = source
                events[label + "_end"][stamp] = taken
            elif label.endswith("_local"):
                local[label.split("_")[0]].append(time)
            elif label.endswith("_callback"):
                stream = label.split("_")[0]
                key = "laser" if name == "laser" else stream
                if stamp not in events[key] or time < events[key][stamp]:
                    events[key][stamp] = time
                    events[key + "_take"][stamp] = taken
                    events[key + "_dds"][stamp] = source
            else:
                events[label][stamp] = time
    for stream in ("rgb", "depth"):
        if events[stream + "_intra"]:
            if not local[stream]:
                raise ValueError(f"Missing local callbacks for {stream}")
            if events[stream]:
                events[stream + "_input"] = events[stream]
            events[stream] = first(events[stream + "_intra"], local[stream])
        events[stream + "_pub"] = events[stream + "_dds"] or events[stream + "_intra"]
    if (path / "shm").exists():
        events["rgb_pub"] = events["built"]
        events["depth_pub"] = events["ready"]
    return events


def measure(path: Path) -> dict:
    """Compare the same cohort of rendered pairs across all pipeline stages."""
    events = traces(path)
    if (path / "window.json").exists():
        window = json.loads((path / "window.json").read_text())
        lower, upper = window.pop("lower"), window.pop("upper")
        frames = {s for s, t in events["render"].items() if lower <= t < upper}
        begin, finish = min(frames), max(frames)
        factor = (finish - begin) / (events["render"][finish] - events["render"][begin])
    else:
        directory = path / "result/frame_pacing"
        outcome = json.loads((directory / "outcome.json").read_text())
        factor = outcome["real_time_factor"]
        window = {"total": outcome["container_cpu_pct"] / 100}
        with (directory / "cpu.csv").open() as stream:
            for row in csv.DictReader(stream):
                if row["process"] in ("main.py", "component_conta", "transfer"):
                    window[row["process"]] = float(row["cpu_pct"]) / 100
        with (directory / "control.csv").open() as stream:
            frames = {int(row["stamp_ns"]) for row in csv.DictReader(stream) if row["event"] == "frame"}
        if not frames <= events["render"].keys():
            raise ValueError("Calibration did not match the recorded camera stamps")
    result = {
        "cores": {key: round(value, 4) for key, value in window.items()},
        "rtf": round(factor, 4),
        "frames": len(frames),
        "gaps": (max(frames) - min(frames)) // 68_000_000 + 1 - len(frames),
    }
    for key in events:
        events[key] = {s: t for s, t in events[key].items() if s in frames}
    stages = [
        ("start", "copied"), ("copied", "built"), ("built", "sent"),
        ("sent", "converted"), ("converted", "packed"), ("packed", "ready"),
        ("ready", "end"), ("render", "end"),
        ("built", "rgb_start"), ("ready", "depth_start"),
        ("rgb_start", "rgb_owned"), ("depth_start", "depth_owned"),
        ("rgb_owned", "rgb_end"), ("depth_owned", "depth_end"),
        ("render", "rgb_pub"), ("render", "depth_pub"), ("render", "rgb"),
        ("render", "depth"), ("render", "laser"), ("render", "scan_rcl"),
        ("render", "odom_rcl"), ("render", "pose_rcl"),
        ("rgb_pub", "rgb"), ("depth_pub", "depth"), ("rgb_pub", "odom_rcl"),
        ("rgb_pub", "pose_rcl"), ("rgb_take", "rgb"), ("depth_take", "depth"),
    ]
    for stream in ("rgb", "depth"):
        if events[stream + "_intra"]:
            stages.append((stream + "_intra", stream))
        if events[stream + "_input"]:
            stages.extend([
                ("render", stream + "_input"),
                (stream + "_pub", stream + "_input"),
                (stream + "_input", stream + "_intra"),
            ])
        elif (path / "shm").exists():
            stages.append((stream + "_pub", stream + "_intra"))
    if not events["rgb_start"]:
        stages.extend([
            ("built", "rgb_rcl"), ("ready", "depth_rcl"),
            ("rgb_rcl", "sent"), ("depth_rcl", "end"),
        ])
    for start, end in stages:
        if events[start] and events[end]:
            result[start + "-" + end] = summary(intervals(events[start], events[end]))
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trial", type=Path)
    print(json.dumps(measure(parser.parse_args().trial), indent=2))
