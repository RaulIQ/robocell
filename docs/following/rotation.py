"""Physical evidence for the supplemental fork trials."""

import math
from dataclasses import dataclass
from itertools import pairwise
from typing import final

from docs.following.metrics import Sample


def nanos(seconds: float) -> int | float:
    """Compare simulation events at their original nanosecond precision."""
    return round(seconds * 1e9) if math.isfinite(seconds) else seconds


@final
@dataclass(frozen=True)
class Rotation:
    """Distinguish a real in-place rotation from an action status."""

    _trace: list[dict[str, object]]

    def interrupt(self) -> bool:
        """Trigger operator cancellation using filtered odometry alone."""
        spins = [entry for entry in self._trace if entry["event"] == "spin"]
        if not spins or not any(status == 2 for _, status in spins[-1]["data"]):
            return False
        start = next(
            entry["receipt_ns"] for entry in spins
            if any(status == 2 for _, status in entry["data"])
        )
        angles = [
            entry["odom_from_base"][2] for entry in self._trace
            if entry["event"] == "pose" and nanos(entry["time"]) >= start
        ]
        return bool(angles) and math.remainder(angles[-1] - angles[0], math.tau) > 0.04

    def measure(self, samples: list[Sample], start: float, end: float) -> dict[str, float]:
        """Accumulate signed yaw and measure displacement from the starting point."""
        first, last = nanos(start), nanos(end)
        turn = [s for s in samples if first <= nanos(s.moment) <= last]
        if len(turn) < 2:
            return {"full_turn": 0.0, "in_place": 0.0}
        poses = [s.state.robot for s in turn]
        angle = sum(math.remainder(b.yaw - a.yaw, math.tau) for a, b in pairwise(poses))
        drift = max(math.hypot(p.x - poses[0].x, p.y - poses[0].y) for p in poses)
        fixed = (
            drift <= 0.02
            and nanos(turn[0].moment) - first <= 150000000
            and last - nanos(turn[-1].moment) <= 150000000
            and all(0 < nanos(b.moment) - nanos(a.moment) <= 150000000 for a, b in pairwise(turn))
            and all(s.speed <= 0.02 and abs(s.command[0]) <= 0.02 for s in turn)
        )
        return {
            "angle_rad": angle,
            "displacement_m": drift,
            "in_place": float(fixed),
            "full_turn": float(fixed and math.tau <= angle < math.tau + 0.12),
        }

    def released(self, start: float, end: float) -> bool:
        """Reject overlap with any outstanding navigation action."""
        goals = {}
        for entry in self._trace:
            if entry["event"] == "navigation" and nanos(entry["time"]) <= nanos(end):
                if nanos(entry["time"]) > nanos(start) and any(code < 4 for code in goals.values()):
                    return False
                goals.update(entry["data"])
                if nanos(entry["time"]) >= nanos(start) and any(code < 4 for code in goals.values()):
                    return False
        return all(code >= 4 for code in goals.values())

    def evaluate(
        self,
        name: str,
        result: dict[str, float],
        samples: list[Sample],
        events: dict[str, list[float]],
        action: tuple[float, float, int],
    ) -> dict[str, float]:
        """Match one measured turn to one unresolved route and one action."""
        active, finished, status = nanos(action[0]), nanos(action[1]), action[2]
        origins = [entry for entry in self._trace if entry["event"] == "start"]
        if len(origins) != 1:
            return {"rotation": 0.0, "applicable": 1.0}
        start = origins[0]
        origin = nanos(start["time"])
        capture = nanos(result["capture_s"])
        deadline = nanos(result["deadline_s"])
        fresh = nanos(result.get("fresh_s", math.inf))
        records = [
            entry["data"] for entry in self._trace
            if entry["event"] == "prediction"
            and entry["data"]["capture_ns"] == origin + capture
            and entry["data"]["deadline_ns"] == origin + deadline
        ]
        issued = [record for record in records if record["reason"] == "scan"]
        applicable = not (
            name == "spin_cancel" and start.get("mode") == "search"
            and not result["scans"] and not issued and not events.get("cancel")
        )
        report = {
            "rotation": 0.0,
            "applicable": float(applicable),
            "branch_entry": float(any(
                capture + 500000000 <= nanos(s.moment) < min(fresh, deadline)
                and s.state.robot.x >= -0.3 and abs(s.state.robot.y + 2.5) > 0.06
                for s in samples
            )),
        }
        if len(issued) != 1 or result["scans"] != 1:
            return report
        moments = {}
        for record in records:
            if record["request"] == issued[0]["request"]:
                moments.setdefault(record["reason"], record["stamp_ns"] - origin)
        scan = moments["scan"]
        terminal = moments.get("spin_canceled" if status == 5 else "spin_succeeded", math.inf)
        if not (
            capture < moments.get("ambiguous", math.inf) <= scan
            and scan + math.ceil((math.tau + 1) * 1e9) <= deadline
            and scan <= moments.get("spin_accepted", math.inf) < terminal <= deadline
            and scan <= active < finished <= deadline
            and self.released(scan / 1e9, terminal / 1e9)
        ):
            return report
        report.update(self.measure(samples, scan / 1e9, terminal / 1e9))
        report.update(scan_s=scan / 1e9, terminal_s=terminal / 1e9)
        if name in {"spin_absent", "spin_late"}:
            report["rotation"] = float(
                status == 4 and result["passive"] and report["full_turn"]
            )
        elif status == 5 and report["in_place"] and 0.04 < report["angle_rad"] < math.tau:
            cancel = moments.get("spin_cancel", math.inf)
            if name == "spin_cancel":
                requests = [nanos(t) for t in events.get("cancel", [])]
                report["rotation"] = float(
                    len(requests) == 1
                    and active <= requests[0] <= cancel <= terminal
                    and requests[0] < fresh
                    and result.get("canceled", 0)
                    and not any(nanos(t) >= requests[0] for t in events.get("following", ()))
                )
            else:
                report["rotation"] = float(
                    result["scan_recovery"]
                    and active < fresh <= cancel <= terminal
                    and terminal <= nanos(result["episode_1_resumed_s"]) < deadline
                )
        return report
