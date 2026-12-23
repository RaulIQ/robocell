"""Deterministic commands and acceptance limits for following validation."""

import math
from collections import deque
from dataclasses import dataclass, replace
from typing import final

Velocity = tuple[float, float]


@final
@dataclass(frozen=True)
class Phase:
    """Command both movable props over a half-open simulation interval."""

    start: float
    end: float
    target: Velocity
    obstacle: Velocity


@final
@dataclass(frozen=True)
class Scenario:
    """Describe one bounded run and its steady-distance measurement window."""

    name: str
    duration: float
    phases: tuple[Phase, ...]
    steady: tuple[float, float] | None
    route: tuple[tuple[float, float, float], ...] = ()
    fixture: str = ""


@final
@dataclass(frozen=True)
class Limits:
    """Define acceptance thresholds before any official scenario run."""

    distance: tuple[float, float]
    reaction: float
    stopping: float
    recovery: float


LIMITS = Limits((0.7, 1.3), 1.0, 1.5, 3.0)
RETREAT_START = 12.118
RETREAT_END = 15.118
CAPTURE_OUTAGES = {
    "single_bend_outage": (2.4, 10.4),
    "double_bend_outage": (2.4, 14.4),
}
PALLET_TURN_END = 17.736


def scenarios() -> tuple[Scenario, ...]:
    """Return the four minimal scenarios with a common camera acquisition."""
    return (
        Scenario(
            "moving_stop",
            24.0,
            (Phase(0.0, 6.6, (0.1, 0.0), (0.0, 0.0)),),
            (18.0, 23.0),
        ),
        Scenario(
            "crossing_obstacle",
            26.0,
            (
                Phase(0.0, 4.0, (0.06, 0.0), (0.0, 0.0)),
                Phase(4.0, 12.0, (0.06, 0.0), (0.26, 0.0)),
            ),
            None,
        ),
        Scenario(
            "loss_recovery",
            30.0,
            (
                Phase(1.0, 7.0, (0.08, 0.0), (0.0, 0.0)),
                Phase(7.0, 10.0, (0.06, 0.0), (0.26, 0.0)),
                Phase(14.0, 17.0, (0.06, 0.0), (-0.26, 0.0)),
                Phase(17.0, 24.0, (0.08, 0.0), (0.0, 0.0)),
            ),
            None,
        ),
        Scenario(
            "unreachable",
            32.0,
            (Phase(0.0, 16.0, (0.18, 0.0), (0.0, 0.0)),),
            None,
        ),
    )


def robot_origin(scenario: Scenario) -> tuple[float, float, float]:
    """Locate odometry in the physical workshop."""
    return (-2.1, -2.66 if scenario.fixture == "offset" else -2.5, 0.0)


def target_origin(scenario: Scenario) -> tuple[float, float, float]:
    """Start map expansion beyond the initial range of the occupancy grid."""
    if scenario.fixture:
        return (-1.1, -2.57 if scenario.name.endswith(("_left", "_right")) else -2.2, 0.0)
    return (1.5 if scenario.name == "map_expansion" else -1.1, -2.5, 0.0)


def corridor(*, occlusion: bool = False) -> Scenario:
    """Drive the floor-level cube through the east opening and out the west."""
    north = (
        ((2.4, 5.31, 0.16), (1.0, 5.36, 0.26), (0.55, 5.55, 0.16))
        if occlusion else ((2.4, 5.55, 0.16),)
    )
    return Scenario(
        "corridor_occlusion" if occlusion else "corridor", 170.0, (), (161.0, 169.0),
        ((2.4, -2.5, 0.16), *north, (-2.43, 5.55, 0.16), (-2.43, 1.35, 0.16)),
    )


def corridor_command(
    route: deque[tuple[float, float, float]], x: float, y: float, yaw: float,
) -> Velocity:
    """Drive only the cube using its own pose through fixed world waypoints."""
    if route and math.hypot(route[0][0] - x, route[0][1] - y) < 0.035:
        route.popleft()
    if not route:
        return (0.0, 0.0)
    east, north, speed = route[0]
    dx, dy = east - x, north - y
    angle = math.remainder(math.atan2(dy, dx) - yaw, math.tau)
    return (
        min(speed, math.hypot(dx, dy)) if abs(angle) < 0.15 else 0.0,
        max(-1.5, min(1.5, 4.0 * angle)),
    )


def corner() -> Scenario:
    """Drive the tagged cube around a stationary cabinet and hold it there."""
    return Scenario(
        "corner_reacquisition", 45.0,
        (
            Phase(0.0, 7.0, (0.22, 0.0), (0.0, 0.0)),
            Phase(7.0, 8.0, (0.0, 1.57), (0.0, 0.0)),
            Phase(8.0, 15.0, (0.19, 0.0), (0.0, 0.0)),
        ),
        (39.0, 44.0),
    )


def corner_timeout() -> Scenario:
    """Leave the cube hidden beyond the short search deadline."""
    return Scenario("corner_timeout", 24.0, corner().phases, None)


def blocked_search() -> Scenario:
    """Reject the first search route beside the mapped cabinet."""
    return Scenario("blocked_search", 45.0, corner().phases, None)


def corner_cancel() -> Scenario:
    """Cancel Follow while Nav2 is driving toward the viewpoint."""
    return Scenario("corner_cancel", 24.0, corner().phases, None)


def pacing() -> Scenario:
    """Hold the cube at stand-off, move it away, then wait for the robot."""
    return Scenario(
        "frame_pacing", 26.0,
        (Phase(8.0, 16.0, (0.12, 0.0), (0.0, 0.0)),), (21.0, 25.0),
    )


def expansion() -> Scenario:
    """Move the target through space discovered during continued following."""
    return Scenario(
        "map_expansion",
        40.0,
        (Phase(1.0, 13.0, (-0.12, 0.0), (0.0, 0.0)),),
        (30.0, 38.0),
    )


def home_return() -> Scenario:
    """Leave the initial area and return home through the current map."""
    return Scenario(
        "home_return",
        45.0,
        (Phase(0.0, 12.0, (0.18, 0.0), (0.0, 0.0)),),
        None,
    )


def collision_return() -> Scenario:
    """Hit the pallet, relocalize on known features and return home."""
    return Scenario("collision_home", 75.0, (), None)


def manual(scenario: Scenario, moment: float) -> Velocity:
    """Drive the collision fixture without using pose feedback."""
    if scenario.name != "collision_home":
        return (0.0, 0.0)
    if 0.0 < moment < 1.8:
        return (0.16, 0.0)
    if 2.0 <= moment < 3.8:
        return (-0.16, 0.0)
    if 4.0 <= moment < 6.618:
        return (0.0, 0.6)
    if 6.618 <= moment < RETREAT_START:
        return (0.26, 0.0)
    if RETREAT_START <= moment < RETREAT_END:
        return (-0.18, 0.0)
    if RETREAT_END <= moment < PALLET_TURN_END:
        return (0.0, -0.6)
    if 21.0 <= moment < 26.0:
        return (0.0, 0.22)
    if 26.0 <= moment < 31.0:
        return (0.0, -0.22)
    if 31.0 <= moment < 35.0:
        return (0.13, 0.0)
    return (0.0, 0.0)


def command(scenario: Scenario, moment: float) -> tuple[Velocity, Velocity]:
    """Select the deterministic prop commands at a simulation timestamp."""
    for phase in scenario.phases:
        if phase.start <= moment < phase.end:
            return phase.target, phase.obstacle
    return (0.0, 0.0), (0.0, 0.0)


def trials() -> tuple[Scenario, ...]:
    """Exercise different routes on one switchback and one T junction."""
    bends = (
        (0.10, -2.20, 0.26),
        (0.10, -1.37, 0.26),
        (1.30, -1.37, 0.26),
        (1.30, 0.40, 0.26),
        (0.02, 0.40, 0.26),
    )
    arms = (
        Scenario("tee_left", 36.0, (), None, ((0.48, -2.57, 0.20), (0.48, -0.75, 0.22)), "junction"),
        Scenario("tee_right", 36.0, (), None, ((0.48, -2.57, 0.20), (0.48, -4.25, 0.22)), "junction"),
        Scenario("tee_hidden", 32.0, (), None, bends[:1] + ((0.1, -0.75, 0.24),), "junction"),
    )
    return (
        *(Scenario(f"bends_{n}", 25.0 + n * 8, (), None, bends[:n+1], "bends")
          for n in range(1, 5)),
        Scenario("continuous", 41.0, (), None, bends[:3], "continuous"),
        Scenario("partitioned", 41.0, (), None, bends[:3], "partitioned"),
        *arms,
        *(replace(arm, name=arm.name.replace("tee_", prefix), fixture=layout)
          for prefix, layout in (("screen_", "screened"), ("recessed_", "recessed"))
          for arm in arms),
        replace(arms[2], name="offset_hidden", fixture="offset"),
        Scenario("partial", 32.0, (), None, bends[:2], "junction"),
        Scenario("scan_return", 29.0, (Phase(7.0, 10.0, (-0.26, 0.0), (0.0, 0.0)),), None, bends[:1], "junction"),
        Scenario("scan_absent", 29.0, (), None, bends[:1], "junction"),
        Scenario("scan_late", 34.0, (Phase(23.0, 26.0, (-0.26, 0.0), (0.0, 0.0)),), None, bends[:1], "junction"),
        Scenario("covered_stop", 26.0, (), None, bends[:1], "bends"),
        Scenario("narrow", 31.0, (), None, bends[:2], "blocked"),
        Scenario("operator_cancel", 26.0, (), None, bends[:2], "bends"),
    )


def single_bend() -> Scenario:
    """Keep the original first turn in an enclosed single passage."""
    original = next(s for s in trials() if s.name == "bends_1")
    return replace(original, name="single_bend", fixture="single_bend")


def single_bend_outage() -> Scenario:
    """Keep the one-turn route with a controlled interruption of captures."""
    return replace(single_bend(), name="single_bend_outage", fixture="single_bend_clear")


def double_bend_outage() -> Scenario:
    """Keep the original two turns in a single enclosed passage."""
    original = next(s for s in trials() if s.name == "bends_2")
    return replace(original, name="double_bend_outage", fixture="double_bend_clear")


def short_partition() -> Scenario:
    """Reduce the distance to the opening while retaining the two-bend route."""
    original = next(s for s in trials() if s.name == "partitioned")
    return replace(original, name="short_partition", fixture="short_partition")


def middle_partition() -> Scenario:
    """Keep the first turn occluded with an intermediate divider length."""
    return replace(short_partition(), name="middle_partition", fixture="middle_partition")


def late_partition() -> Scenario:
    """Delay wall loss while retaining the original divider's east end."""
    return replace(short_partition(), name="late_partition", fixture="late_partition")


def rotations() -> tuple[Scenario, ...]:
    """Reuse the scan commands on a separate fork with both arms ahead."""
    scans = {s.name: s for s in trials() if s.name.startswith("scan_")}
    return tuple(
        replace(scans[f"scan_{source}"], name=f"spin_{name}", fixture="forked")
        for name, source in (
            ("absent", "absent"), ("return", "return"), ("late", "late"), ("cancel", "absent")
        )
    )
