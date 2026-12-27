"""Metrics computed from simulation truth without supplying it to control."""

import math
import statistics
from dataclasses import dataclass
from itertools import pairwise
from typing import final

from docs.following.scenarios import (
    PALLET_TURN_END,
    RETREAT_END,
    RETREAT_START,
    Limits,
    Scenario,
)

_CABINET_SOUTH = -2.15
_CABINET_WEST = -0.9
_CABINET_EAST = 0.4
_PARALLEL = 1e-9
_REST_SPEED = 0.02
_REST_RATE = 0.02
_REST_YAW = 0.04
_CORNER_START = 8.0
_BRAKING_SPEED = 0.08
_STEERING_CHANGE = 0.1
_CROSSINGS = 4
_IDLE_GOALS = 2
_RESUMED_TRAVEL = 0.5
_TRACKING_PERCENT = 90
_MAX_GAP_MS = 250
_VIEWPOINT_TRAVEL = 0.12
_HOME_RADIUS = 0.25
_IMPACT_DRIFT = 0.3


@final
@dataclass(frozen=True)
class Pose:
    """Place a body in the common MuJoCo world frame."""

    x: float
    y: float
    yaw: float


@final
@dataclass(frozen=True)
class State:
    """Hold simultaneous ground-truth poses for metric evaluation."""

    robot: Pose
    target: Pose
    obstacle: Pose


@final
@dataclass(frozen=True)
class Sample:
    """Record robot response alongside one ground-truth state."""

    moment: float
    state: State
    speed: float
    command: tuple[float, float]
    map_error: float = math.nan
    odom_error: float = math.nan


def occluded(state: State) -> bool:
    """Check whether the robot-to-cube ray crosses the cabinet's south face."""
    robot, target = state.robot, state.target
    if robot.y < _CABINET_SOUTH < target.y:
        fraction = (_CABINET_SOUTH - robot.y) / (target.y - robot.y)
        return (
            _CABINET_WEST
            <= robot.x + fraction * (target.x - robot.x)
            <= _CABINET_EAST
        )
    return False


def hidden(state: State) -> bool:
    """Intersect the RGB camera-to-cube segment with the solid inner wall."""
    first, last = 0.0, 1.0
    for start, end, lower, upper in (
        (
            state.robot.x + 0.076 * math.cos(state.robot.yaw),
            state.target.x,
            -1.85,
            1.85,
        ),
        (
            state.robot.y + 0.076 * math.sin(state.robot.yaw),
            state.target.y,
            2.95,
            5.1,
        ),
    ):
        delta = end - start
        parallel = abs(delta) < _PARALLEL
        if parallel and not lower <= start <= upper:
            return False
        if parallel:
            continue
        near, far = sorted(((lower - start) / delta, (upper - start) / delta))
        first, last = max(first, near), min(last, far)
    return first < last


def passage(poses: list[Pose]) -> int:
    """Count ordered crossings of the east entrance, north leg and west exit."""
    sections = (
        (1.85, 2.95, 3.2, 5.1),
        (-0.4, 0.4, 5.1, 6.35),
        (-2.95, -1.85, 3.2, 5.1),
        (-2.95, -1.85, -math.inf, 2.75),
    )
    count = 0
    for pose in poses:
        west, east, south, north = sections[count]
        if west < pose.x < east and south < pose.y < north:
            count += 1
        if count == len(sections):
            break
    return count


def stationary(samples: list[Sample], deadline: float) -> bool:
    """Require the robot to remain at rest after the stop allowance."""
    remaining = [sample for sample in samples if sample.moment >= deadline]
    return bool(remaining) and all(
        sample.speed <= _REST_SPEED
        and abs(sample.command[1]) <= _REST_RATE
        and abs(
            math.remainder(
                sample.state.robot.yaw - remaining[0].state.robot.yaw, math.tau
            )
        )
        <= _REST_YAW
        for sample in remaining
    )


def stopping(
    samples: list[Sample], detections: list[float], losses: list[float]
) -> float:
    """Measure from the last valid observation to a physical stop."""
    if not losses:
        return math.inf
    loss = losses[0]
    previous = [moment for moment in detections if moment <= loss]
    stopped = [
        sample.moment
        for sample in samples
        if sample.moment >= loss and sample.speed <= _REST_SPEED
    ]
    return stopped[0] - previous[-1] if previous and stopped else math.inf


def tracking(
    reports: dict[float, tuple[bool, int, int]],
    velocities: set[float],
    start: float,
    finish: float,
    *,
    origin: float = 0.0,
) -> dict[str, float]:
    """Score a capture interval and the reports between accepted velocities."""
    frames = {t: report for t, report in reports.items() if start <= t < finish}
    valid = sorted(
        t for t in velocities.intersection(frames) if not frames[t][0]
    )
    left, right = max(
        pairwise([start, *valid, finish]), key=lambda pair: pair[1] - pair[0]
    )
    features = [
        count
        for t, (lost, _, count) in frames.items()
        if left <= t < right and (lost or t not in velocities)
    ]
    return {
        "visual_reports": len(frames),
        "visual_lost": sum(lost for lost, _, _ in frames.values()),
        "visual_coverage": len(valid) / len(frames) if frames else 0.0,
        "visual_gap_s": right - left,
        "visual_gap_start_s": left - origin,
        "visual_gap_end_s": right - origin,
        "visual_gap_reports": len(features),
        "visual_gap_zero_features": features.count(0),
        "visual_median_inliers": (
            statistics.median(count for _, count, _ in frames.values())
            if frames
            else 0.0
        ),
    }


def odometry(
    reports: dict[float, tuple[bool, int, int]],
    velocities: set[float],
    beginning: float,
    events: dict[str, list[float]],
) -> dict[str, float]:
    """Score the initial maneuver, retreat and completed Home separately."""
    windows = {
        "": (beginning, beginning + PALLET_TURN_END),
        "retreat_": (beginning + RETREAT_START, beginning + RETREAT_END),
    }
    if events.get("home_goal") and events.get("home_result"):
        windows["home_"] = (events["home_goal"][-1], events["home_result"][-1])
    return {
        prefix + name: value
        for prefix, (start, finish) in windows.items()
        for name, value in tracking(
            reports, velocities, start, finish, origin=beginning
        ).items()
    }


def measure(
    scenario: Scenario, samples: list[Sample], events: dict[str, list[float]]
) -> dict[str, float]:
    """Calculate only the metrics applicable to a scenario."""
    result = {"contacts": float(len(events.get("contact", [])))}
    if scenario.steady is not None:
        distances = [
            math.hypot(
                sample.state.target.x - sample.state.robot.x,
                sample.state.target.y - sample.state.robot.y,
            )
            for sample in samples
            if scenario.steady[0] <= sample.moment <= scenario.steady[1]
        ]
        if distances:
            result["distance_m"] = statistics.median(distances)
    detections = events.get("detection", [])
    losses = events.get("loss", [])
    if scenario.name == "loss_recovery":
        result["stop_s"] = stopping(samples, detections, losses)
    if scenario.route and not scenario.fixture:
        delays = []
        occlusions: set[float] = set()
        for loss in losses:
            previous = max((t for t in detections if t <= loss), default=loss)
            fresh = next((t for t in detections if t > loss), math.inf)
            if fresh not in occlusions and any(
                previous < s.moment < fresh and hidden(s.state) for s in samples
            ):
                occlusions.add(fresh)
                if any(t >= fresh for t in events.get("observed_goal", [])):
                    delays.append(fresh - loss)
        result["wall_losses"] = float(len(occlusions))
        result["wall_reacquisitions"] = float(len(delays))
        if delays:
            result["reacquisition_s"] = max(delays)
        result["tracking_at_exit"] = float(
            any(t >= scenario.duration - 1.0 for t in detections)
        )
        result["robot_crossings"] = float(
            passage([s.state.robot for s in samples])
        )
        result["cube_crossings"] = float(
            passage([s.state.target for s in samples])
        )
    if scenario.name == "unreachable":
        result["stopped"] = float(
            bool(samples) and samples[-1].speed <= _REST_SPEED
        )
    if scenario.name == "loss_recovery":
        result["recovery_s"] = recovery(samples, detections, losses)
    if scenario.name == "blocked_search":
        retries = events.get("retry", [])
        blocked = events.get("blocked", [])
        searches = events.get("search", [])
        aborts = events.get("controller_abort", [])
        last = max(
            (t for t in detections if searches and t <= searches[0]),
            default=-math.inf,
        )
        if (
            aborts
            and retries
            and blocked
            and last <= aborts[0] <= blocked[0]
            and blocked[0] <= retries[0] < last + 16.0
        ):
            result["retry_delay_s"] = retries[0] - blocked[0]
    if scenario.name == "corner_cancel":
        cancellations = events.get("cancel", [])
        if cancellations:
            deadline = cancellations[0] + 1.0
            result["stopped_after_cancel"] = float(
                stationary(samples, deadline)
                and not any(
                    stamp >= deadline for stamp in events.get("search", [])
                )
            )
    if scenario.name == "corner_timeout":
        for loss in losses:
            deadline = loss + 2.0
            fresh = next((t for t in detections if t > loss), math.inf)
            expiry = next(
                (t for t in events.get("expired", []) if t > loss), math.inf
            )
            if fresh <= deadline and fresh < expiry:
                continue
            if loss >= _CORNER_START and any(
                loss <= sample.moment <= deadline and occluded(sample.state)
                for sample in samples
            ):
                result["search_updates"] = float(len(events.get("search", [])))
                result["stopped_by_deadline"] = float(
                    stationary(samples, deadline)
                    and expiry <= deadline
                    and not any(
                        stamp > deadline for stamp in events.get("search", [])
                    )
                )
                break
    if scenario.name == "corner_reacquisition":
        for loss in losses:
            if loss < _CORNER_START:
                continue
            fresh = next(
                (stamp for stamp in detections if stamp > loss), math.inf
            )
            path = [
                sample.state.robot
                for sample in samples
                if loss <= sample.moment <= fresh
            ]
            if (
                math.isfinite(fresh)
                and path
                and any(
                    loss <= sample.moment <= fresh and occluded(sample.state)
                    for sample in samples
                )
                and any(
                    stamp >= scenario.duration - 1.0 for stamp in detections
                )
                and any(
                    loss <= stamp <= fresh for stamp in events.get("search", [])
                )
                and any(
                    stamp >= fresh for stamp in events.get("observed_goal", [])
                )
            ):
                result["viewpoint_travel_m"] = math.hypot(
                    path[-1].x - path[0].x, path[-1].y - path[0].y
                )
                result["reacquisition_s"] = fresh - loss
                break
    if scenario.name == "crossing_obstacle":
        result["reaction_s"] = reaction(samples, events.get("visible", []))
    if scenario.name in {"map_expansion", "home_return", "collision_home"}:
        cells = events.get("free_cells", [])
        result["map_growth_cells"] = (
            cells[-1] - cells[0] if len(cells) > 1 else 0.0
        )
    if scenario.name == "map_expansion":
        result["frontier_goals"] = float(len(events.get("frontier_goal", [])))
        result["direct_goals"] = float(len(events.get("direct_goal", [])))
    if scenario.name in {"home_return", "collision_home"} and samples:
        errors = [s.map_error for s in samples if math.isfinite(s.map_error)]
        if errors:
            result["peak_map_error_m"] = max(errors)
        result["home_error_m"] = math.hypot(
            samples[-1].state.robot.x + 2.1,
            samples[-1].state.robot.y + 2.5,
        )
    if scenario.name == "collision_home":
        baselines = events.get("recovery_cells", [])
        result["recovery_map_growth_cells"] = (
            cells[-1] - baselines[-1] if cells and baselines else 0.0
        )
        hits = events.get("pallet", [])
        triggers = events.get("recovering", [])
        result["pallet_contacts"] = float(len(hits))
        if hits and triggers:
            result["trigger_delay_s"] = triggers[0] - hits[0]
        impact = [
            sample.odom_error
            for sample in samples
            if hits
            and hits[0] <= sample.moment < RETREAT_END
            and math.isfinite(sample.odom_error)
        ]
        goals = events.get("home_goal", [])
        result["recovery_events"] = float(len(triggers))
        result["mapping_matches"] = float(
            sum(
                bool(hits and goals and hits[0] <= moment <= goals[0])
                for moment in events.get("match", [])
            )
        )
        baselines = events.get("home_cells", [])
        result["mapping_growth_cells"] = (
            cells[-1] - baselines[-1] if cells and baselines else 0.0
        )
        if goals:
            ready = events.get("recovered", [])
            result["release_error_m"] = max(
                (
                    sample.map_error
                    if math.isfinite(sample.map_error)
                    else math.inf
                    for sample in samples
                    if ready and ready[-1] <= sample.moment <= goals[0]
                ),
                default=math.inf,
            )
            start = next(
                (
                    sample.state.robot
                    for sample in reversed(samples)
                    if sample.moment <= goals[0]
                ),
                None,
            )
            if start is not None:
                result["home_start_m"] = math.hypot(
                    start.x + 2.1, start.y + 2.5
                )
        if impact:
            result["impact_error_m"] = max(impact)
        result["recovered_error_m"] = next(
            (
                sample.map_error
                for sample in reversed(samples)
                if goals and RETREAT_END <= sample.moment <= goals[0]
            ),
            math.inf,
        )
    return result


def recovery(
    samples: list[Sample], detections: list[float], losses: list[float]
) -> float:
    """Measure from a fresh observation to renewed physical motion."""
    fresh = (
        [moment for moment in detections if moment > losses[0]]
        if losses
        else []
    )
    if not fresh:
        return math.inf
    moving = [
        sample.moment
        for sample in samples
        if sample.moment >= fresh[0] and sample.speed > _REST_SPEED
    ]
    return moving[0] - fresh[0] if moving else math.inf


def reaction(samples: list[Sample], visible: list[float]) -> float:
    """Measure the first velocity response after an obstacle becomes visible."""
    previous = (
        [sample for sample in samples if sample.moment <= visible[0]]
        if visible
        else []
    )
    if not previous:
        return math.inf
    moment, baseline = visible[0], previous[-1].command
    delay = math.inf
    for sample in samples:
        if sample.moment < moment - 2.0:
            continue
        if (
            sample.speed <= _BRAKING_SPEED
            or abs(sample.command[1] - baseline[1]) >= _STEERING_CHANGE
        ):
            delay = max(0.0, sample.moment - moment)
            break
    return delay


def gates(
    scenario: Scenario,
    metrics: dict[str, float],
    limits: Limits,
    *,
    recovery: bool = True,
) -> list[str]:
    """Return every unmet predeclared acceptance condition."""
    failures = []
    if (
        scenario.name != "collision_home"
        and metrics.get("contacts", math.inf) != 0
    ):
        failures.append(
            f"robot contacts: {int(metrics['contacts'])}, expected 0"
        )
    if scenario.name == "collision_home" and not metrics.get("pallet_contacts"):
        failures.append("collision scenario did not hit the pallet")
    if scenario.route and not scenario.fixture:
        if not metrics.get("tracking_at_exit"):
            failures.append("Follow did not observe the cube at the exit")
        if scenario.name == "corridor_occlusion" and not metrics.get(
            "wall_losses"
        ):
            failures.append("the inner wall did not hide the tracked cube")
        if metrics.get("wall_losses") != metrics.get("wall_reacquisitions"):
            failures.append(
                "a wall occlusion did not lead to renewed observed following"
            )
        failures.extend(
            f"{body} did not cross the complete U-shaped corridor"
            for body in ("robot", "cube")
            if metrics.get(f"{body}_crossings") != _CROSSINGS
        )
    if scenario.name == "frame_pacing":
        if tuple(
            metrics.get(name)
            for name in (
                "rgb_width",
                "rgb_height",
                "depth_width",
                "depth_height",
            )
        ) != (1920, 1080, 1280, 720):
            failures.append("camera streams did not deliver native resolution")
        if metrics.get("idle_goals", math.inf) > _IDLE_GOALS:
            failures.append("controller repeatedly restarted at stand-off")
        if metrics.get("resumed_travel_m", 0) < _RESUMED_TRAVEL:
            failures.append("robot failed to resume after target motion")
        if metrics.get("moving_goals", 0) < 1:
            failures.append(
                "controller did not accept a goal after target motion"
            )
        for phase in ("run", "idle", "moving", "settled"):
            if metrics.get(f"{phase}_tracking_pct", 0) < _TRACKING_PERCENT:
                failures.append(
                    f"{phase} visual odometry tracked fewer than 90% of frames"
                )
            for event, limit in (("clock", 100), ("frame", 200)):
                key = f"{phase}_{event}_p99_ms"
                if metrics.get(key, math.inf) > limit:
                    failures.append(f"{key} missing or above {limit} ms")
                if (
                    metrics.get(f"{phase}_{event}_max_ms", math.inf)
                    > _MAX_GAP_MS
                ):
                    failures.append(
                        f"{phase} {event} gap missing or above 250 ms"
                    )
    if scenario.name == "blocked_search" and "retry_delay_s" not in metrics:
        failures.append(
            "Nav2 did not accept a replacement search goal before the deadline"
        )
    if scenario.name == "corner_cancel" and not metrics.get(
        "stopped_after_cancel"
    ):
        failures.append("operator cancellation did not stop the search")
    if scenario.name == "corner_timeout" and not metrics.get(
        "stopped_by_deadline"
    ):
        failures.append("search did not stop by the deadline")
    if (
        scenario.name == "corner_reacquisition"
        and metrics.get("viewpoint_travel_m", 0.0) < _VIEWPOINT_TRAVEL
    ):
        failures.append(
            "the robot did not reacquire the target from a new viewpoint"
        )
    if scenario.name in {
        "moving_stop",
        "map_expansion",
        "corner_reacquisition",
        "frame_pacing",
        "corridor",
        "corridor_occlusion",
    }:
        distance = metrics.get("distance_m", math.inf)
        if not limits.distance[0] <= distance <= limits.distance[1]:
            failures.append(
                f"following distance: {distance:.3f} m, expected "
                f"{limits.distance[0]}-{limits.distance[1]} m"
            )
    expected = (
        {"reaction_s": limits.reaction}
        if scenario.name == "crossing_obstacle"
        else {}
    )
    if scenario.name == "loss_recovery":
        expected["stop_s"] = limits.stopping
        expected["recovery_s"] = limits.recovery
    if scenario.name == "unreachable" and not metrics.get("stopped"):
        failures.append("robot did not stop at the unreachable target")
    for name, deadline in expected.items():
        value = metrics.get(name, math.inf)
        if not math.isfinite(value) or value > deadline:
            failures.append(
                f"{name}: {value:.3f} s, expected at most {deadline:.3f} s"
            )
    if scenario.name in {
        "map_expansion",
        "home_return",
        "collision_home",
    } and not metrics.get("map_growth_cells"):
        failures.append("map_growth_cells: missing expansion evidence")
    if scenario.name == "map_expansion":
        if not metrics.get("frontier_goals"):
            failures.append(
                "map expansion did not use a reachable frontier goal"
            )
        if not metrics.get("direct_goals"):
            failures.append("map expansion did not restore ordinary following")
    if (
        scenario.name in {"home_return", "collision_home"}
        and metrics.get("home_error_m", math.inf) > _HOME_RADIUS
    ):
        failures.append("robot did not return within 0.25 m of home")
    if scenario.name == "collision_home":
        if recovery and metrics.get("release_error_m", 0.0) > _HOME_RADIUS:
            failures.append("Home permission preceded stable localization")
        if metrics.get("home_start_m", math.inf) <= _HOME_RADIUS:
            failures.append("Home started inside the arrival radius")
        if recovery and metrics.get("pallet_contacts"):
            if "trigger_delay_s" not in metrics:
                failures.append("collision did not trigger recovery")
            elif metrics["trigger_delay_s"] < 0:
                failures.append("recovery started before pallet contact")
        if (
            metrics.get(
                "wheel_impact_error_m", metrics.get("impact_error_m", 0.0)
            )
            < _IMPACT_DRIFT
        ):
            failures.append(
                "collision did not produce at least 0.30 m of drift"
            )
        if not metrics.get("recovered_error_m", math.inf) <= _HOME_RADIUS:
            failures.append("RTAB-Map did not recover the pose within 0.25 m")
        if recovery and metrics.get("recovery_map_growth_cells", 0.0) <= 0:
            failures.append("map did not grow after localization recovery")
        if not recovery:
            if metrics.get("recovery_events"):
                failures.append(
                    "continuous mapping received a recovery notification"
                )
            if metrics.get("mapping_matches", 0.0) <= 0:
                failures.append(
                    "mapping did not accept a match after impact "
                    "and before Home"
                )
            if metrics.get("mapping_growth_cells", 0.0) <= 0:
                failures.append(
                    "map did not grow after the corrected Home pose"
                )
    return failures
