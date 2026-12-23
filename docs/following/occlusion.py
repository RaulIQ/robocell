"""Evaluate hidden targets using the actual workshop wall extents."""

import base64
import math
import zlib
from collections.abc import Iterable
from dataclasses import dataclass
from itertools import pairwise
from pathlib import Path
from typing import final

import mujoco
from ament_index_python.packages import get_package_share_directory

from docs.following.metrics import Sample, State, stationary
from docs.following.rotation import Rotation
from docs.following.scenarios import CAPTURE_OUTAGES, Scenario

Box = tuple[float, float, float, float]


def fixture(scenario: Scenario) -> mujoco.MjModel:
    directory = (
        Path(get_package_share_directory("robocell_sim")) / "models/waffle_pi"
    )
    return mujoco.MjModel.from_xml_path(str(directory / f"{scenario.fixture}.xml"))


def walls(model: mujoco.MjModel) -> tuple[Box, ...]:
    return tuple(
        (x - w, x + w, y - h, y + h)
        for i, (x, y, z) in enumerate(model.geom_pos)
        for w, h, depth in (model.geom_size[i],)
        if model.geom_bodyid[i] == 0
        and model.geom_type[i] == mujoco.mjtGeom.mjGEOM_BOX
        and z - depth <= 0.05
        and z + depth >= 0.11
    )


@final
@dataclass(frozen=True)
class Occlusion:
    """Separate evidence of a valid loss from the robot response."""

    _scenario: Scenario
    _walls: tuple[Box, ...]

    def hidden(self, state: State) -> bool:
        """Clip the camera ray against vertical walls in the MuJoCo model."""
        robot, target = state.robot, state.target
        x = robot.x + 0.076 * math.cos(robot.yaw)
        y = robot.y + 0.076 * math.sin(robot.yaw)
        for west, east, south, north in self._walls:
            first, last = 0.0, 1.0
            for start, end, lower, upper in (
                (x, target.x, west, east),
                (y, target.y, south, north),
            ):
                delta = end - start
                if abs(delta) < 1e-9:
                    if not lower <= start <= upper:
                        break
                    continue
                near, far = sorted(((lower - start) / delta, (upper - start) / delta))
                first, last = max(first, near), min(last, far)
            else:
                if first < last:
                    return True
        return False

    def turns(self, samples: list[Sample]) -> tuple[float, ...]:
        """Require an ordered approach and departure along each outgoing leg."""
        return self.crossings((s.moment, s.state.target.x, s.state.target.y) for s in samples)

    def crossings(self, positions: Iterable[tuple[float, float, float]]) -> tuple[float, ...]:
        """Apply the same bend geometry to any ordered world trajectory."""
        crossings = []
        pending = iter(positions)
        for (x, y, _), (east, north, _) in pairwise(self._scenario.route):
            if not any(
                math.hypot(a - x, b - y) < 0.08 for _, a, b in pending
            ):
                break
            dx, dy = east - x, north - y
            length = math.hypot(dx, dy)
            for moment, a, b in pending:
                u, v = a - x, b - y
                if (u * dx + v * dy) / length >= 0.1 and abs(
                    u * dy - v * dx
                ) / length <= 0.1:
                    crossings.append(moment)
                    break
        return tuple(crossings)

    def entered(self, trace: list[dict[str, object]], capture: float) -> bool:
        """Bound the signed distance into the chosen arm at RGB exposure."""
        starts = [item["time"] for item in trace if item["event"] == "start"]
        if len(starts) != 1:
            return False
        stamp = round((starts[0] + capture) * 1e9)
        truth = [item["data"] for item in trace if item["event"] == "truth"]
        sign = 1 if self._scenario.name.endswith("_left") else -1
        for before, after in pairwise(truth):
            if before["stamp_ns"] <= stamp <= after["stamp_ns"]:
                span = after["stamp_ns"] - before["stamp_ns"]
                return (
                    0 < span <= 250000000
                    and math.dist(before["world"], after["world"]) <= 0.26 * span * 1e-9
                    and any(
                        sign * (item["world"][1] + 2.5)
                        > 0.60 + 0.26 * abs(item["stamp_ns"] - stamp) * 1e-9
                        for item in (before, after)
                    )
                )
        return False

    def captures(
        self,
        events: dict[str, list[float]],
        trace: list[dict[str, object]],
    ) -> list[float]:
        """Keep fresh RGB capture times regardless of callback delivery order."""
        detections = sorted(set(events.get("detection", ())))
        for entry in trace:
            if entry["event"] == "start":
                beginning = round(entry["time"] * 1e9)
                detections = sorted(
                    {
                        (item["data"]["stamp_ns"] - beginning) / 1e9
                        for item in trace
                        if item["event"] == "capture"
                        and item["data"]["stamp_ns"] >= beginning
                        and -10000000
                        <= item["receipt_ns"] - item["data"]["stamp_ns"]
                        <= 500000000
                    }
                )
                break
        return detections

    def gaps(
        self, detections: list[float], samples: list[Sample],
        trace: Iterable[dict[str, object]] = (),
    ) -> list[tuple[float, float]]:
        """Identify every sustained loss with a wall across the sightline."""
        return [
            (start, end)
            for start, end in zip(detections, [*detections[1:], math.inf])
            if end - start > 0.5
            and (
                any(
                    start + 0.5 <= s.moment < end and self.hidden(s.state)
                    for s in samples
                )
                or (
                    self._scenario.name in CAPTURE_OUTAGES
                    and any(
                        entry["event"] == "capture_suppressed"
                        and start + 0.5 <= entry["time"] < end
                        for entry in trace
                    )
                )
            )
        ]

    def score(
        self,
        samples: list[Sample],
        events: dict[str, list[float]],
        trace: list[dict[str, object]],
        *,
        full_map: bool = False,
    ) -> dict[str, float]:
        """Match physical wall crossings to gaps between fresh RGB captures."""
        detections = self.captures(events, trace)
        gaps = self.gaps(detections, samples, trace)
        result = {"valid": 0.0, "recovered": 0.0, "wall_losses": float(len(gaps))}
        turns = self.turns(samples)
        result["turns"] = float(len(turns))
        result["detections"] = float(len(detections))
        result["occluded"] = float(any(self.hidden(s.state) for s in samples))
        if not gaps or len(turns) != len(self._scenario.route) - 1:
            return result
        following = events.get("following", ())
        successes = []
        for index, (last, seen) in enumerate(gaps, 1):
            prefix = f"episode_{index}_"
            limit = last + 16.0
            if index < len(gaps):
                limit = min(limit, gaps[index][0] + 0.5)
            resumed = next((t for t in following if seen <= t < limit), math.inf)
            result[prefix + "capture_s"] = last
            result[prefix + "bends"] = float(sum(last < t < seen for t in turns))
            result[prefix + "recovered"] = float(math.isfinite(resumed))
            if math.isfinite(seen):
                result[prefix + "fresh_s"] = seen
            if math.isfinite(resumed):
                result[prefix + "resumed_s"] = resumed
                successes.append(seen - last)
        result["continuous_bends"] = max(
            result[f"episode_{i + 1}_bends"] for i in range(len(gaps))
        )
        capture, fresh = gaps[0]
        name = self._scenario.name
        first = self._scenario.route[0]
        previous = [s for s in samples if s.moment <= capture]
        if name.endswith(("_left", "_right")):
            if not self.entered(trace, capture):
                return result
        elif previous and previous[-1].state.target.x >= first[0] - 0.035:
            return result
        if name.endswith("_hidden") and result["episode_1_bends"] != 1:
            return result
        if name in CAPTURE_OUTAGES and result["episode_1_bends"] != len(self._scenario.route) - 1:
            return result
        coverage = Coverage(trace)
        if name == "partial":
            if coverage.known(capture, (0.15, -3.4)) != (False,):
                return result
        if name in {"continuous", "partitioned"} and result["episode_1_bends"] != 2:
            return result
        if name in {"short_partition", "middle_partition", "late_partition"} and not result["episode_1_bends"]:
            return result
        if not full_map and (name in {"continuous", "partitioned"} or (
            name.startswith("bends_") and len(self._scenario.route) > 2
        )):
            later = [
                coverage.known(capture, (x, y))
                for x, y, _ in self._scenario.route[1:-1]
            ]
            result["unmapped_bends"] = float(later.count((False,)))
            if not result["unmapped_bends"]:
                return result
        deadline = capture + 16.0
        result.update(valid=1.0, capture_s=capture, deadline_s=deadline)
        if len(successes) == len(gaps):
            result.update(recovered=1.0, recovery_s=max(successes))
        if math.isfinite(fresh):
            result["fresh_s"] = fresh
        cancellations = events.get("cancel", [])
        if cancellations:
            result["canceled"] = float(stationary(samples, cancellations[0] + 1))
        result["stopped"] = float(stationary(samples, deadline + 1))
        self.scan(result, samples, events, trace)
        return result

    def scan(
        self,
        result: dict[str, float],
        samples: list[Sample],
        events: dict[str, list[float]],
        trace: list[dict[str, object]],
    ) -> None:
        """Check release, passive termination and any later attempt to move."""
        name = self._scenario.name.replace("spin_", "scan_")
        capture, deadline = result["capture_s"], result["deadline_s"]
        fresh = result.get("fresh_s", math.inf)
        origin = next((entry["time"] for entry in trace if entry["event"] == "start"), 0.0)

        def received(entry: dict[str, object]) -> float:
            if self._scenario.fixture == "forked":
                return (entry["receipt_ns"] - round(origin * 1e9)) / 1e9
            return entry["time"]

        spins = [
            (received(entry), identity, status)
            for entry in trace
            if entry["event"] == "spin"
            for identity, status in entry["data"]
        ]
        reasons = [
            (received(entry), entry["data"]["reason"])
            for entry in trace
            if entry["event"] == "prediction"
        ]
        passive = next((t for t, reason in reasons if reason == "passive"), math.inf)
        started = next((t for t, reason in reasons if reason == "scan"), math.inf)
        active = next((t for t, _, status in spins if status == 2), math.inf)
        finished = next(
            ((t, status) for t, _, status in spins if status >= 4), (math.inf, 0)
        )
        result["scans"] = float(len({identity for _, identity, _ in spins}))
        result["passive"] = float(
            result["scans"] == 1
            and capture < started <= active < finished[0] <= passive <= deadline
            and finished[1] == 4
            and stationary(samples, passive + 1)
            and samples[-1].moment >= max(deadline, fresh if name == "scan_late" else 0)
            and not any(t >= passive for t in events.get("following", ()))
            and (
                math.isfinite(fresh) and fresh > passive
                if name == "scan_late"
                else not math.isfinite(fresh)
            )
        )
        result["scan_recovery"] = float(
            result["scans"] == 1
            and result["recovered"]
            and capture < started <= active < fresh <= finished[0] < deadline
            and finished[1] == 5
        )
        if self._scenario.fixture == "forked":
            result.update(Rotation(trace).evaluate(
                self._scenario.name, result, samples, events, (active, *finished),
            ))

    @classmethod
    def workshop(cls, scenario: Scenario) -> "Occlusion":
        """Read only fixed wall boxes at marker height from the selected MJCF."""
        return cls(scenario, walls(fixture(scenario)))

    def failures(self, metrics: dict[str, float]) -> list[str]:
        """Apply the declared outcome independently of fixture validity."""
        if not metrics["valid"]:
            return ["invalid fixture: the intended wall loss did not occur"]
        if metrics["scans"] > 1:
            return ["the robot attempted more than one scan"]
        if self._scenario.fixture == "forked":
            if metrics.get("branch_entry"):
                return ["the robot entered a fork arm without evidence"]
            if not metrics.get("applicable", 1):
                return ["operator cancellation not exercised: Search did not start Spin"]
            return [] if metrics.get("rotation") else ["missing outcome: rotation"]
        if metrics["scans"] and self._scenario.name not in {
            "tee_hidden",
            "screen_hidden",
            "recessed_hidden",
            "offset_hidden",
            "scan_return",
            "scan_absent",
            "scan_late",
        }:
            return ["a scan started without unresolved alternatives"]
        expected = {
            "operator_cancel": "canceled",
            "narrow": "stopped",
            "scan_return": "scan_recovery",
            "scan_absent": "passive",
            "scan_late": "passive",
            "tee_hidden": "passive",
            "screen_hidden": "passive",
            "recessed_hidden": "passive",
            "offset_hidden": "passive",
        }.get(self._scenario.name, "recovered")
        return [] if metrics.get(expected) else [f"missing outcome: {expected}"]


@final
@dataclass(frozen=True)
class Coverage:
    """Locate a workshop point on the grid available before an event."""

    _trace: list[dict[str, object]]

    def known(self, moment: float, point: tuple[float, float]) -> tuple[bool, ...]:
        """Distinguish unavailable registration from a genuinely unknown cell."""
        snapshots = [
            entry
            for entry in self._trace
            if entry["event"] == "map" and entry["time"] <= moment
        ]
        if not snapshots:
            return ()
        latest = snapshots[-1]
        grid = latest["data"]
        poses = [
            entry
            for entry in self._trace
            if entry["event"] == "pose"
            and 0 <= latest["receipt_ns"] * 1e-9 - entry["time"] <= 0.15
            and abs(entry["time"] - entry["truth_time"]) <= 0.15
        ]
        if not poses or grid["frame"] != "map":
            return ()
        x, y, angle = poses[-1]["truth"]
        u, v, heading = poses[-1]["map"]
        dx, dy = point[0] - x, point[1] - y
        cosine, sine = math.cos(heading - angle), math.sin(heading - angle)
        west, south, yaw = grid["origin"]
        origin = poses[-1].get("spawn", (-2.1, -2.5, 0.0))
        east = u - origin[0] + cosine * dx - sine * dy - west
        north = v - origin[1] + sine * dx + cosine * dy - south
        column = math.floor(
            (math.cos(yaw) * east + math.sin(yaw) * north) / grid["resolution"]
        )
        row = math.floor(
            (math.cos(yaw) * north - math.sin(yaw) * east) / grid["resolution"]
        )
        if not (0 <= column < grid["width"] and 0 <= row < grid["height"]):
            return (False,)
        cells = zlib.decompress(base64.b64decode(grid["cells"]))
        return (cells[row * grid["width"] + column] != 255,)
