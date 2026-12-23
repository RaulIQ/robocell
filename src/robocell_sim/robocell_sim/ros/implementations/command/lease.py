"""Validate versioned planner commands before granting Nav2 ownership."""

import json
from collections.abc import Callable
from dataclasses import dataclass
from math import cos, isfinite, sin
from typing import Protocol, final, override
from uuid import UUID

from rclpy.time import Time

from robocell_sim.robot.implementations.following.reservation import Reservation
from robocell_sim.robot.interfaces.clock import Clock
from robocell_sim.robot.interfaces.expiry import Expiry
from robocell_sim.robot.interfaces.forecasting import Goal
from robocell_sim.robot.interfaces.predicting import Directive, Episode
from robocell_sim.ros.implementations.command.current import Current
from robocell_sim.ros.interfaces.topic import Topic
from robocell_sim.ros.messages import GoalInfo, PoseStamped, String


@final
@dataclass(frozen=True)
class _Message:
    """Require a map pose only for travel and exact integer nanoseconds."""

    _data: str

    def __call__(self) -> Directive | tuple[()]:
        try:
            values = json.loads(self._data)
            owner, capture, deadline, stamp, action, pose = values
            episode = UUID(hex=str(owner)).bytes, int(capture), int(deadline)
            candidate: Directive = (
                episode,
                int(stamp),
                str(action),
                _Pose(action)(pose),
            )
            return candidate if _Valid(candidate)(values) else ()
        except (ValueError, TypeError, OverflowError, RecursionError):
            return ()


@final
@dataclass(frozen=True)
class _Pose:
    """Parse only finite numeric map positions and headings."""

    _action: str

    def __call__(self, pose: list[float]) -> Goal:
        if self._action == "travel":
            x, y, yaw = pose
            if all(map(isfinite, pose)) and all(
                str(value) not in {"True", "False"} for value in pose
            ):
                return (x, y), yaw
        return ()


@final
@dataclass(frozen=True)
class _Valid:
    """Reject coerced timestamps, malformed UUIDs and extra pose values."""

    _candidate: Directive

    def __call__(self, values: object) -> bool:
        (owner, capture, deadline), stamp, action, goal = self._candidate
        pose = (*goal[0], goal[1]) if goal else ()
        canonical = [owner.hex(), capture, deadline, stamp, action, pose]
        allowed = action in {
            "claim",
            "release",
            "hold",
            "scan",
            "travel",
        } and bool(goal) == (action == "travel")
        return (
            allowed
            and any(owner)
            and 0 <= capture < min(stamp, deadline)
            and json.dumps(canonical) == json.dumps(values)
        )


class _Leasing(Protocol):
    """Bind the planner to a single client and capture."""

    def __call__(
        self, message: String
    ) -> tuple[str, tuple[PoseStamped, ...]]: ...
    def status(self) -> tuple[Episode | tuple[()], str]: ...
    def observe(self, stamp: int) -> None: ...
    def trace(self, reason: str, owner: Episode | tuple[()] = ()) -> None: ...
    def scan(self) -> tuple[Episode, ...]: ...


@final
@dataclass(frozen=True)
class Lease(_Leasing):
    """Publish permission only after reserving the shared motion slot."""

    _context: tuple[Clock, Callable[[], bool]]
    _deadline: Current[Expiry]
    _outputs: tuple[Topic, Topic]
    _state: Current[Reservation]

    @override
    def __call__(self, message: String) -> tuple[str, tuple[PoseStamped, ...]]:
        if directive := _Message(message.data)():
            current = self._state.read()
            selected = current.accept(
                directive,
                self._deadline.read().signal()[0],
                self._context[0].now(),
            )
            if selected is not current:
                self._state.record(selected)
                return _Reply(self._outputs[0])(directive)
        return "", ()

    @override
    def observe(self, stamp: int) -> None:
        self._state.record(self._state.read().observe(stamp))
        self._deadline.record(self._deadline.read().remember(stamp))

    @override
    def status(self) -> tuple[Episode | tuple[()], str]:
        clock, ready = self._context
        episode, action = self._state.read().status(
            clock.now(), localized=ready()
        )
        if episode and episode[0] != self._deadline.read().signal()[0]:
            return episode, "withdrawn"
        return episode, action

    @override
    def trace(self, reason: str, owner: Episode | tuple[()] = ()) -> None:
        if episode := owner or self.status()[0]:
            request, capture, deadline = episode
            self._outputs[1].publish(
                String(
                    data=json.dumps(
                        {
                            "request": request.hex(),
                            "capture_ns": capture,
                            "deadline_ns": deadline,
                            "stamp_ns": self._context[0].now(),
                            "frame": "map",
                            "reason": reason,
                        }
                    )
                )
            )

    @override
    def scan(self) -> tuple[Episode, ...]:
        episode = self.status()[0]
        if episode and self.status()[1] == "scan":
            self._state.record(
                Reservation(
                    episode, self._context[0].now(), "waiting", episode[1]
                )
            )
            return (episode,)
        return ()


@final
@dataclass(frozen=True)
class _Reply:
    """Acknowledge the reservation or translate a verified map goal."""

    _permit: Topic

    def __call__(
        self, directive: Directive
    ) -> tuple[str, tuple[PoseStamped, ...]]:
        episode, stamp, action, goal = directive
        if action == "claim":
            self._permit.publish(_Grant(episode)())
        if goal:
            point, yaw = goal
            pose = PoseStamped()
            pose.header.frame_id = "map"
            pose.header.stamp = Time(nanoseconds=stamp).to_msg()
            pose.pose.position.x, pose.pose.position.y = map(float, point)
            pose.pose.orientation.z, pose.pose.orientation.w = (
                sin(yaw / 2),
                cos(yaw / 2),
            )
            return action, (pose,)
        return action, ()


@final
@dataclass(frozen=True)
class _Grant:
    """Transmit the exact owner and camera timestamp of the reservation."""

    _episode: Episode

    def __call__(self) -> GoalInfo:
        grant = GoalInfo(stamp=Time(nanoseconds=self._episode[1]).to_msg())
        grant.goal_id.uuid = list(self._episode[0])
        return grant
