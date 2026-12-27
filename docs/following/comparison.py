"""Replay paired trial evidence without any connection to robot control."""

import csv
import json
import math
import statistics
import sys
from bisect import bisect_left
from collections.abc import Iterator
from itertools import pairwise
from pathlib import Path

from docs.following.metrics import Pose, Sample, State, stationary
from docs.following.occlusion import Coverage, Occlusion
from docs.following.scenarios import Scenario, target_origin, trials

Point = tuple[float, float]


def between(series: dict[float, tuple], time: float) -> tuple:
    """Interpolate ordered positions and wrapped headings without extrapolating."""
    if time in series:
        return series[time]
    times = sorted(series)
    index = bisect_left(times, time)
    if not 0 < index < len(times):
        return ()
    start, end = times[index - 1 : index + 1]
    if end - start > 0.25:
        return ()
    return tuple(
        a + (time - start) / (end - start) * (math.remainder(b - a, math.tau) if i == 2 else b - a)
        for i, (a, b) in enumerate(zip(series[start], series[end]))
    )


def register(point: Point, frame: tuple, odom: tuple, robot: tuple) -> Point:
    """Invert the forecast's map correction and align odometry with robot truth."""
    x, y, yaw = frame
    u, v = point[0] - x, point[1] - y
    east = math.cos(yaw) * u + math.sin(yaw) * v - odom[0]
    north = math.cos(yaw) * v - math.sin(yaw) * u - odom[1]
    angle = robot[2] - odom[2]
    return (
        robot[0] + math.cos(angle) * east - math.sin(angle) * north,
        robot[1] + math.sin(angle) * east + math.cos(angle) * north,
    )


def progress(route: tuple[Point, ...], point: Point) -> float:
    """Locate a point by distance along the closest directed route segment."""
    candidates = []
    offset = 0.0
    for (x, y), (u, v) in pairwise(route):
        dx, dy = u - x, v - y
        length = math.hypot(dx, dy)
        along = ((point[0] - x) * dx + (point[1] - y) * dy) / length
        distance = min(length, along) if offset == 0 else min(length, max(0, along))
        foot = (x + dx * distance / length, y + dy * distance / length)
        candidates.append((math.dist(foot, point), offset + distance))
        offset += length
    return min(candidates)[1]


def active(stamp: int, beginning: int, last: float, stop: float) -> bool:
    """Compare message stamps in nanoseconds at both window boundaries."""
    return round(last * 1e9) + 500_000_000 <= stamp - beginning < round(stop * 1e9)


def bins(last: int, stop: int, stamps: list[int]) -> Iterator[int]:
    """Take at most one estimate per complete hidden 100 ms interval."""
    for end in range(last + 600_000_000, stop + 1, 100_000_000):
        yield max((t for t in stamps if end - 100_000_000 <= t < end), default=0)


def departure(
    start: Point, end: Point, path: list[tuple[float, Point]], limit: float
) -> float | str:
    """Timestamp an outgoing-leg crossing within the local bend window."""
    x, y = start
    dx, dy = end[0] - x, end[1] - y
    length = math.hypot(dx, dy)
    for time, (u, v) in path:
        if (
            time < limit
            and 0.1 <= ((u - x) * dx + (v - y) * dy) / length <= 0.5
            and abs((u - x) * dy - (v - y) * dx) / length <= 0.35
        ):
            return round(time, 3)
    return ""


def turns(before: Point, vertex: Point, after: Point, path: list[Point]) -> bool:
    """Require two distinct segments in the same plan, directed into and out of a bend."""

    def follows(origin: Point, point: Point, end: Point) -> bool:
        dx, dy = point[0] - origin[0], point[1] - origin[1]
        x, y = end[0] - vertex[0], end[1] - vertex[1]
        return (x * dx + y * dy) / math.hypot(x, y) >= 0.1 and abs(
            x * dy - y * dx
        ) < x * dx + y * dy

    return any(
        math.dist(vertex, middle) <= 0.35
        and any(follows(middle, p, before) for p in path[:index])
        and any(follows(middle, p, after) for p in path[index + 1 :])
        for index, middle in enumerate(path)
    )


def aligned(trace: list[dict], samples: list[Sample], start: float, truth: dict) -> Iterator[tuple]:
    """Report only predictions issued for an active loss with a common clock."""
    robot = {
        round(s.moment + start, 9): (s.state.robot.x, s.state.robot.y, s.state.robot.yaw)
        for s in samples
    }
    odom = {p["time"]: p["odom_from_base"] for p in trace if p["event"] == "pose"}
    for report in trace:
        if report["event"] != "prediction":
            continue
        data = report["data"]
        if data.get("frame") != "map" or not data.get("map_from_odom"):
            continue
        time = data["stamp_ns"] / 1e9
        base, local, cube = between(robot, time), between(odom, time), between(truth, time)
        if base and local and cube:
            transform = data["map_from_odom"], local, base
            yield data, transform, cube


def bends(
    route: tuple[Point, ...],
    crossings: tuple[float, ...],
    trace: list[dict],
    gaps: list[tuple[float, float]],
    robot: list[tuple[float, Point]],
    paths: list[tuple[float, list[Point]]],
) -> list[dict]:
    """Separate prospective turns from paths first issued after passage."""
    rows = []
    maps = Coverage(trace)
    for index, (point, end) in enumerate(pairwise(route[1:])):
        mapped = next(
            (
                p["time"]
                for p in trace
                if p["event"] == "map" and maps.known(p["time"], point) == (True,)
            ),
            "",
        )
        turn = crossings[index] if index < len(crossings) else math.inf
        gap = next(((a, b) for a, b in gaps if a < turn < b), ())
        entered = min(
            (t for t, path in paths if turns(route[index], point, end, path)), default=math.inf
        )
        episode = next((i for i, (a, b) in enumerate(gaps, 1) if a < entered < b), 0)
        rows.append(
            {
                "path_loss": episode or "",
                "path_return_s": gaps[episode - 1][1]
                if episode and math.isfinite(gaps[episode - 1][1])
                else "",
                "bend": index + 1,
                "mapped": mapped,
                "path": entered if math.isfinite(entered) else "",
                "prospective": entered if entered < turn < math.inf else "",
                "target": turn if math.isfinite(turn) else "",
                "robot": departure(point, end, robot, math.inf),
                "return_s": gap[1] if gap and math.isfinite(gap[1]) else "",
            }
        )
    return rows


def metrics(scenario: Scenario, folder: Path) -> tuple[dict, list[dict]]:
    """Replay the original fixture gates and compute paired diagnostics."""
    with (folder / "samples.csv").open() as stream:
        samples = [
            Sample(
                t, State(Pose(x, y, a), Pose(u, v, b), Pose(*obstacle)), speed, (linear, angular)
            )
            for t, x, y, a, u, v, b, *obstacle, speed, linear, angular, _, _ in (
                map(float, row.values()) for row in csv.DictReader(stream)
            )
        ]
    events = json.loads((folder / "events.json").read_text())
    result = json.loads((folder / "outcome.json").read_text())
    with (folder / "navigation.jsonl").open() as stream:
        trace = [json.loads(line) for line in stream]
    starts = [p["time"] for p in trace if p["event"] == "start"]
    if len(starts) != 1 or not samples:
        raise ValueError("Missing or ambiguous scenario start or robot samples")
    start = starts[0]
    beginning = round(start * 1e9)
    trial = Occlusion.workshop(scenario)
    gaps = trial.gaps(trial.captures(events, trace), samples, trace)
    route = (target_origin(scenario)[:2], *(point[:2] for point in scenario.route))
    robot = [(s.moment, (s.state.robot.x, s.state.robot.y)) for s in samples]
    truth = {
        p["data"]["stamp_ns"] / 1e9: p["data"]["world"] for p in trace if p["event"] == "truth"
    }
    crossings = trial.crossings(
        ((round(t * 1e9) - beginning) / 1e9, x, y) for t, (x, y) in sorted(truth.items())
    )
    estimates = list(aligned(trace, samples, start, truth))
    paths, errors, distances, clearances = [], [], [], []
    missing = wrong = 0
    episodes = []
    for index, (last, seen) in enumerate(gaps):
        stop = min(seen, last + 16, samples[-1].moment, *events["cancel"])
        stamp = round((last + start) * 1e9)
        forecasts = {}
        for data, transform, cube in estimates:
            if data["capture_ns"] != stamp or not active(data["stamp_ns"], beginning, last, stop):
                continue
            path = [register(point, *transform) for point in data["path"]]
            if path:
                paths.append(((data["stamp_ns"] - beginning) / 1e9, path))
            for x, y in path:
                clearances.append(
                    min(
                        math.hypot(max(w - x, 0, x - e), max(s - y, 0, y - n))
                        for w, e, s, n in trial._walls
                    )
                )
            if "target" in data:
                forecasts[data["stamp_ns"]] = math.dist(register(data["target"], *transform), cube)
        for t in bins(stamp, round((stop + start) * 1e9), list(forecasts)):
            if t:
                errors.append(forecasts[t])
            else:
                missing += 1
        for time, point in robot:
            if last + 0.5 <= time < stop and (cube := between(truth, time + start)):
                distances.append(abs(progress(route, cube) - progress(route, point) - 1))
        if scenario.fixture in {"junction", "screened", "recessed", "offset"}:
            wrong += any(
                last + 0.5 <= t < stop
                and x >= -0.25
                and abs(y + 2.5) > 0.60
                and not scenario.name.endswith("_left" if y > -2.5 else "_right")
                for t, (x, y) in robot
            )
        limit = min(last + 16, gaps[index + 1][0] + 0.5) if index + 1 < len(gaps) else last + 16
        resume = next((t for t in events.get("following", ()) if seen <= t < limit), math.inf)
        episodes.append(
            "/".join(f"{t:.3f}" if math.isfinite(t) else "-" for t in (last, seen, resume))
        )
    return {
        "verdict": "invalid"
        if not result["valid"]
        else "failed"
        if result["failures"]
        else "passed",
        "episodes": " ".join(episodes),
        "recovered": int(result["recovered"]),
        "stand_off": statistics.median(distances) if distances else "",
        "forecast": statistics.median(errors) if errors else "",
        "maximum": max(errors, default=""),
        "covered": len(errors),
        "missing": missing,
        "clearance": min(clearances, default=""),
        "wrong": wrong,
    } | actions(trace, samples, events, scenario.name, result), bends(
        route, crossings, trace, gaps, robot, paths
    )


def actions(
    trace: list[dict], samples: list[Sample], events: dict, name: str, result: dict
) -> dict:
    """Distinguish a stop request from the terminal action evidence."""
    reports = [p for p in trace if p["event"] == "prediction"]
    plans = {
        (d["request"], d["capture_ns"], d["plan"]) for p in reports if (d := p["data"]).get("plan")
    }
    spins = {uid: status for p in trace if p["event"] == "spin" for uid, status in p["data"]}
    passive = [p["time"] for p in reports if p["data"]["reason"] == "passive"]
    allowed = name.endswith("_hidden") or name.startswith("scan_")
    navigation = {
        uid: status for p in trace if p["event"] == "navigation" for uid, status in p["data"]
    }
    reasons = [p["data"]["reason"] for p in reports]
    settled = [t for t in passive if samples and samples[-1].moment >= t + 1]
    restarted = any(t >= p for t in events.get("following", ()) for p in passive)
    return {
        "contacts": len(events["contact"]),
        "scans": len(spins),
        "extra": max(0, len(spins) - int(allowed)),
        "expired": len(events["expired"]),
        "passive": int(result.get("passive", 0)),
        "restart": int(restarted or any(not stationary(samples, t + 1) for t in settled))
        if restarted or settled
        else "",
        "plans": len(plans),
        "cancel": " ".join(map(str, events["cancel"])),
        "spin_status": " ".join(map(str, spins.values())),
        "spin_cancel": reasons.count("spin_cancel"),
        "lease_cancel": reasons.count("cancel") if reports else "",
        "refused": reasons.count("refused") + reasons.count("spin_refused"),
        "nav_canceled": sum(status == 5 for status in navigation.values()),
    }


def replay(root: Path) -> None:
    """Export every paired verdict, including invalid fixtures."""
    rows, turns = [], []
    for scenario in trials():
        for mode in ("search", "predictive"):
            try:
                data, crossings = metrics(scenario, root / scenario.name / mode / scenario.name)
            except (FileNotFoundError, ValueError, KeyError) as error:
                data, crossings = {"verdict": "incomplete", "error": str(error)}, []
            key = {"scenario": scenario.name, "mode": mode}
            rows.append(key | data)
            turns.extend(key | bend for bend in crossings)
    for name, table in (("pairs", rows), ("bends", turns)):
        with (root / f"{name}.csv").open("w") as stream:
            columns = dict.fromkeys(k for row in table for k in row)
            writer = csv.DictWriter(stream, fieldnames=columns, lineterminator="\n")
            writer.writeheader()
            for row in table:
                writer.writerow(
                    {k: round(v, 3) if isinstance(v, float) else v for k, v in row.items()}
                )


if __name__ == "__main__":
    replay(Path(sys.argv[1]))
