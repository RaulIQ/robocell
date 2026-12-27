"""Offline, loss-by-loss measures for the growing-map experiment."""

import base64
import csv
import json
import math
import statistics
import sys
import zlib
from collections.abc import Iterator
from itertools import pairwise
from pathlib import Path

import numpy as np

from docs.following.comparison import (
    Point,
    active,
    aligned,
    bins,
    metrics,
    progress,
    register,
    turns,
)
from docs.following.metrics import Pose, Sample, State
from docs.following.occlusion import Coverage, Occlusion
from docs.following.scenarios import (
    double_bend_outage,
    late_partition,
    single_bend,
    single_bend_outage,
    target_origin,
    trials,
)


def supported(data: dict) -> bool:
    """Exclude any distance that could not be located on the path."""
    return "target" in data and data["outstanding"] == 0


def along(vertex: Point, end: Point, point: Point) -> tuple[float, float]:
    """Project onto and across the outgoing leg."""
    x, y = point[0] - vertex[0], point[1] - vertex[1]
    dx, dy = end[0] - vertex[0], end[1] - vertex[1]
    length = math.hypot(dx, dy)
    return (x * dx + y * dy) / length, abs(x * dy - y * dx) / length


def probe(vertex: Point, end: Point) -> Point:
    """Locate a point thirty centimetres along the outgoing leg."""
    fraction = 0.30 / math.dist(vertex, end)
    return (
        vertex[0] + fraction * (end[0] - vertex[0]),
        vertex[1] + fraction * (end[1] - vertex[1]),
    )


def entered(vertex: Point, end: Point, point: Point) -> bool:
    """Require substantial outgoing progress within a local corridor."""
    distance, side = along(vertex, end, point)
    return 0.30 <= distance <= 0.60 and side <= 0.30


def extends(triple: tuple, path: list[Point]) -> bool:
    """Require the path to enter the outgoing leg after an actual turn."""
    before, vertex, end = triple
    return any(
        entered(vertex, end, p) and turns(before, vertex, end, path[: i + 1])
        for i, p in enumerate(path)
    )


def interval(states: list[tuple[float, bool]], stop: float) -> Iterator[tuple]:
    """Bound each report by the next one and a quarter second."""
    spans = []
    for (time, valid), (next_time, _) in pairwise([*states, (stop, False)]):
        if valid and next_time > time:
            start = spans.pop()[0] if spans and spans[-1][1] == time else time
            spans.append((start, min(next_time, time + 0.25)))
    yield from spans


def measured(folder: Path) -> list[Sample]:
    """Read the recorded poses without filling gaps."""
    with (folder / "samples.csv").open() as stream:
        return [
            Sample(
                t, State(Pose(x, y, a), Pose(u, v, b), Pose(*obstacle)), speed, (linear, angular)
            )
            for t, x, y, a, u, v, b, *obstacle, speed, linear, angular, _, _ in (
                map(float, row.values()) for row in csv.DictReader(stream)
            )
        ]


def floor(trace: list, moment: float, route: tuple) -> set:
    """Count registered free centres within 40 cm of a route segment."""
    grid = next((p for p in reversed(trace) if p["event"] == "map" and p["time"] <= moment), {})
    if not grid:
        return set()
    pose = next(
        (
            p
            for p in reversed(trace)
            if p["event"] == "pose"
            and 0 <= grid["receipt_ns"] / 1e9 - p["time"] <= 0.15
            and abs(p["time"] - p["truth_time"]) <= 0.15
        ),
        {},
    )
    if not pose:
        return set()
    data = grid["data"]
    cells = np.frombuffer(zlib.decompress(base64.b64decode(data["cells"])), np.int8)
    points = (np.argwhere(cells.reshape(-1, data["width"]) == 0)[:, ::-1] + 0.5) * data[
        "resolution"
    ]
    points += data["origin"][:2]
    shift = register((0, 0), pose["map_to_odom"], pose["odom_from_base"], pose["truth"])
    angle = pose["truth"][2] - pose["map"][2]
    c, s = math.cos(angle), math.sin(angle)
    points = points @ np.array([[c, s], [-s, c]]) + shift
    near = np.zeros(len(points), bool)
    for first, last in pairwise(route):
        axis = np.subtract(last, first)
        offset = points - first
        u = np.clip(offset @ axis / (axis @ axis), 0, 1)
        near |= np.linalg.norm(offset - u[:, None] * axis, axis=1) <= 0.40
    return set(map(tuple, np.floor(points[near] / 0.05).astype(int)))


def travel(samples: list, spans: list) -> float:
    """Sum actual displacements between consecutive logged positions."""
    return sum(
        math.dist(p, q) for (t, p), (_, q) in pairwise(samples) if any(a <= t < b for a, b in spans)
    )


def classify(resume: str, records: list, distance: float, paths: dict) -> str:
    """Keep accepted Follow separate from evidence of how it returned."""
    if resume == "-":
        return "failed"
    if not records:
        return "unmatched"
    if distance >= 0.20:
        return "predictive"
    return "limited" if paths else "observation"


def score(folder: Path) -> Iterator[dict]:
    """Retain every loss, with separate trial and episode verdicts."""
    cases = (*trials(), single_bend(), late_partition(), single_bend_outage(), double_bend_outage())
    case = next(s for s in cases if s.name == folder.name)
    baseline, bends = metrics(case, folder)
    profile = json.loads((folder.parent / "summary.json").read_text())["profile"]
    events = json.loads((folder / "events.json").read_text())
    trace = [json.loads(line) for line in (folder / "navigation.jsonl").read_text().splitlines()]
    samples = measured(folder)
    robot = [(s.moment, (s.state.robot.x, s.state.robot.y)) for s in samples]
    start = next(p["time"] for p in trace if p["event"] == "start")
    beginning = round(start * 1e9)
    truth = {
        p["data"]["stamp_ns"] / 1e9: p["data"]["world"] for p in trace if p["event"] == "truth"
    }
    estimates = list(aligned(trace, samples, start, truth))
    route = (target_origin(case)[:2], *(p[:2] for p in case.route))
    walls = Occlusion.workshop(case)._walls
    costs = [
        p["data"]["cpu_ns"] / 1e6
        for p in trace
        if p["event"] == "prediction" and p["data"].get("cpu_ns", 0) > 0
    ]
    key = dict(
        trial=str(folder.parent),
        seed=profile["seed"],
        revision=profile["revision"],
        diff=profile["changes_sha256"],
        verdict=baseline["verdict"],
        recovered=baseline["recovered"],
        trial_cpu_ms=statistics.median(costs) if costs else "",
        trial_peak_ms=max(costs, default=""),
        contacts=baseline["contacts"],
        wrong=baseline["wrong"],
        scans=baseline["scans"],
        passive=baseline["passive"],
        clearance=baseline["clearance"],
        stand_off=baseline["stand_off"],
    )
    if not baseline["episodes"]:
        yield key | dict(episode=0)
    for index, episode in enumerate(baseline["episodes"].split(), 1):
        last, fresh, resume = episode.split("/")
        last = float(last)
        stop = min(
            float(fresh) if fresh != "-" else math.inf,
            last + 16,
            samples[-1].moment,
            *events["cancel"],
        )
        stamp = beginning + round(last * 1e9)

        def eligible(d):
            return d["capture_ns"] == stamp and active(d["stamp_ns"], beginning, last, stop)

        records = [
            p["data"]
            for p in trace
            if p["event"] == "prediction" and "revision" in p["data"] and eligible(p["data"])
        ]
        reports = [((d["stamp_ns"] - beginning) / 1e9, d) for d in records]

        def spans(test):
            return list(interval([(t, test(d)) for t, d in reports], stop))

        def duration(test):
            return sum(b - a for a, b in spans(test))

        def moving(d):
            return d["action"] == "travel" and d["reason"] in ("passage", "frontier")

        views = {"observation", "shared", "survey"}
        prior = [p["data"] for p in trace if p["event"] == "prediction" and eligible(p["data"])]
        historic = [
            (a["stamp_ns"] / 1e9 - start, b["stamp_ns"] / 1e9 - start)
            for a, b in pairwise(prior)
            if a.get("target")
            and a.get("action") == "travel"
            and b["stamp_ns"] - a["stamp_ns"] <= 250_000_000
        ]
        clearance = [
            min(math.hypot(max(w - x, 0, x - e), max(s - y, 0, y - n)) for w, e, s, n in walls)
            for t, (x, y) in robot
            if last <= t < stop
        ]
        predicted = travel(robot, spans(moving))
        moving_distance = travel(robot, spans(lambda d: moving(d) and supported(d)))
        observed = travel(robot, spans(lambda d: d["reason"] in views and d["action"] == "travel"))
        frames = {
            d["stamp_ns"]: (
                d,
                [register(p, *tf) for p in d["path"]],
                register(d["target"], *tf) if "target" in d else (),
                cube,
            )
            for d, tf, cube in estimates
            if eligible(d)
        }
        errors = {t: math.dist(p, cube) for t, (_, _, p, cube) in frames.items() if p}
        stamps = list(bins(stamp, beginning + round(stop * 1e9), list(errors)))
        all_errors = [errors[t] for t in stamps if t]
        valid = [errors[t] for t in stamps if t and supported(frames[t][0])]
        requests = {d["plan"] for d in records if d.get("plan")}
        paths = {d["plan"]: path for d, path, _, _ in frames.values() if path}
        changes = sum(
            math.dist(a[-1], b[-1]) >= 0.20 or abs(length(a) - length(b)) >= 0.20
            for a, b in pairwise(paths.values())
        )
        retreat = sum(
            progress(route, a) - progress(route, b) >= 0.20
            for a, b in pairwise([p for _, _, p, _ in frames.values() if p])
        )
        cpu = [d["cpu_ns"] / 1e6 for d in records if "cpu_ns" in d]
        result = key | dict(
            legacy_travel=travel(robot, historic),
            wall_min=min(clearance, default=""),
            within_19cm=sum(x < 0.19 for x in clearance),
            episode=index,
            last=last,
            fresh=fresh,
            follow=resume,
            reacquisition=float(fresh) - last if fresh != "-" else "",
            latency=float(resume) - last if resume != "-" else "",
            kind=classify(resume, records, moving_distance, paths),
            matched=len(records),
            travel=travel(robot, [(last, stop)]),
            predicted=predicted,
            moving=moving_distance,
            observation=observed,
            views=len(
                {tuple(d["goal"]) for d in records if d["reason"] in views and d.get("goal")}
            ),
            surveys=sum(d["reason"] == "survey" for d in records),
            hold=duration(lambda d: d["action"] == "hold"),
            exhausted=duration(lambda d: d.get("outstanding", 0) > 0),
            median=statistics.median(all_errors) if all_errors else "",
            maximum=max(all_errors, default=""),
            moving_median=statistics.median(valid) if valid else "",
            moving_max=max(valid, default=""),
            bins=len(stamps),
            covered=len(all_errors),
            moving_bins=len(valid),
            plans=len(requests),
            replans=max(0, len(requests) - 1),
            validated=len(paths),
            changes=changes,
            regressions=retreat,
            new_free=len(floor(trace, stop, route) - floor(trace, last, route)),
            cpu_ms=statistics.median(cpu) if cpu else "",
            peak_ms=max(cpu, default=""),
            clearance_flags=sum(1 for d in records if d["reason"] == "braking"),
            unsafe=len({d["plan"] for d in records if d.get("result") == "unsafe"}),
        )
        for i, b in enumerate(bends):
            triple = route[i : i + 3]
            check = probe(*triple[1:])
            coverage = Coverage(trace)
            exposed = next(
                (
                    p["time"]
                    for p in trace
                    if p["event"] == "map" and coverage.known(p["time"], check) == (True,)
                ),
                "",
            )
            support = list(
                interval(
                    [
                        ((t - beginning) / 1e9, extends(triple, path))
                        for t, (_, path, _, _) in frames.items()
                    ],
                    stop,
                )
            )
            entry = next(
                (
                    (t - beginning) / 1e9
                    for t, (d, _, p, _) in frames.items()
                    if supported(d) and entered(*triple[1:], p)
                ),
                "",
            )
            clamped = next(
                (
                    (t - beginning) / 1e9
                    for t, (d, _, p, _) in frames.items()
                    if p and entered(*triple[1:], p)
                ),
                "",
            )
            legacy = next(
                (
                    (t - beginning) / 1e9
                    for t, (_, path, _, _) in frames.items()
                    if turns(*triple, path)
                ),
                "",
            )
            result.update(
                {
                    f"bend{i + 1}_{k}": v
                    for k, v in dict(
                        known=b["mapped"],
                        at_loss=str(coverage.known(last, triple[1])),
                        outgoing_known=exposed,
                        outgoing_at_loss=str(coverage.known(last, check)),
                        legacy=legacy,
                        including_endpoint=clamped,
                        path=support[0][0] if support else "",
                        estimate=entry,
                        target=b["target"],
                        robot=b["robot"],
                        support=sum(v - u for u, v in support),
                        withdrawn=sum(v < stop - 0.001 for _, v in support),
                        robot_hidden=int(b["robot"] != "" and last < b["robot"] < stop),
                        target_hidden=int(b["target"] != "" and last < b["target"] < stop),
                    ).items()
                }
            )
        result.update(
            predicted_bends=sum(result[f"bend{i + 1}_path"] != "" for i in range(len(bends))),
            traversed_bends=sum(result[f"bend{i + 1}_robot_hidden"] for i in range(len(bends))),
        )
        yield result


def length(path: list) -> float:
    """Use metric arc length along a path."""
    return sum(math.dist(a, b) for a, b in pairwise(path))


if __name__ == "__main__":
    rows = [
        row
        for name in sys.argv[1:]
        for f in sorted(Path(name).rglob("outcome.json"))
        for row in score(f.parent)
    ]
    writer = csv.DictWriter(
        sys.stdout, fieldnames=dict.fromkeys(k for r in rows for k in r), lineterminator="\n"
    )
    writer.writeheader()
    for row in rows:
        writer.writerow({k: round(v, 4) if isinstance(v, float) else v for k, v in row.items()})
