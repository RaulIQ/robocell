"""One measured in-place inspection through Nav2's local collision checks."""

from collections.abc import Callable
from dataclasses import dataclass, field
from math import tau
from typing import Protocol, final, override

from nav2_msgs.action import Spin
from rclpy.duration import Duration

from robocell_sim.robot.implementations.detection.recent import Recent
from robocell_sim.robot.interfaces.clock import Clock
from robocell_sim.robot.interfaces.predicting import Episode
from robocell_sim.ros.implementations.command.bearing import Bearing
from robocell_sim.ros.implementations.command.current import Current
from robocell_sim.ros.implementations.command.lease import Lease
from robocell_sim.ros.implementations.command.transport import Transport
from robocell_sim.ros.interfaces.replies import Replies
from robocell_sim.ros.interfaces.rotation import Rotation
from robocell_sim.ros.interfaces.topic import Topic
from robocell_sim.ros.messages import Bool, GoalStatus

_State = tuple[Episode | tuple[()], str, str]


class _Control(Protocol):
    """Own motion through delayed acknowledgements and cancellation."""

    def __call__(self, episode: Episode) -> None: ...
    def status(self) -> tuple[bool, str]: ...
    def stop(self, outcome: str) -> None: ...
    def update(self) -> str: ...
    def visible(self, stamp: int) -> bool: ...


@final
@dataclass(frozen=True)
class Scan(_Control):
    """Keep the original deadline and one exclusive Nav2 action slot."""

    _context: tuple[Clock, Lease, Callable[[], bool]]
    _hardware: tuple[Rotation, Transport, Topic, Callable[[], None]]
    _bearing: Bearing
    _state: Current[_State] = field(
        default_factory=lambda: Current[_State](((), "", ""))
    )

    @override
    def __call__(self, episode: Episode) -> None:
        """Submit a single positive turn only if its ramp and cruise fit."""
        clock, lease, ready = self._context
        endpoint, transport, lock, _ = self._hardware
        now = clock.now()
        self._bearing.begin()
        if not (
            self._bearing.progress().possible(now, episode[2])
            and self._bearing.clear(now)
            and ready()
            and endpoint.server_is_ready()
        ):
            self._state.record((episode, "", "passive"))
            return
        self._state.record((episode, "pending", "scanning"))
        lease.trace("scan", episode)
        transport.submit(
            endpoint.send_goal_async(
                Spin.Goal(
                    target_yaw=tau,
                    time_allowance=Duration(
                        nanoseconds=episode[2] - now
                    ).to_msg(),
                )
            ),
            "spin",
            _Response(self, (clock, lease, self._bearing), self._state, lock),
        )

    @override
    def status(self) -> tuple[bool, str]:
        """Report ownership independently of a request to stop."""
        _, stage, outcome = self._state.read()
        scanning = outcome == "scanning"
        waiting = (
            scanning and not stage and not self._bearing.progress().complete()
        )
        return bool(stage) or scanning, "settling" if waiting else outcome

    @override
    def stop(self, outcome: str) -> None:
        """Block navigation immediately without masking manual commands."""
        owner, stage, previous = self._state.read()
        if stage and previous == "scanning":
            self._hardware[2].publish(Bool(data=True))
            if outcome != "manual":
                self._hardware[3]()
        self._state.record(
            (owner, "canceling" if stage == "active" else stage, outcome)
        )
        if stage == "active":
            self._context[1].trace("spin_cancel", owner)
            self._hardware[1].cancel()

    @override
    def visible(self, stamp: int) -> bool:
        """Admit only a fresh configured sighting acquired during the turn."""
        owner, _, outcome = self._state.read()
        clock, lease, _ = self._context
        if owner and outcome == "scanning":
            return self._bearing.progress().visible(stamp, clock.now(), owner)
        pending, action = lease.status()
        return bool(
            pending
            and action in {"claim", "hold", "travel", "scan", "suspended"}
            and pending[1] < stamp < pending[2]
            and Recent(clock)(stamp)
        )

    @override
    def update(self) -> str:
        """Retire the episode only after action release and frame delivery."""
        owner, stage, outcome = self._state.read()
        clock, lease, _ = self._context
        if (
            owner
            and outcome == "scanning"
            and self._bearing.progress().expired(clock.now(), owner[2])
        ):
            self.stop("passive")
            outcome = "passive"
        if not stage and outcome and outcome != "scanning":
            lease.trace(outcome, owner)
            self._state.record(((), "", ""))
        return outcome


@final
@dataclass(frozen=True)
class _Response(Replies):
    """Keep delayed Spin results separate from NavigateToPose results."""

    _scan: _Control
    _context: tuple[Clock, Lease, Bearing]
    _state: Current[_State]
    _lock: Topic

    @override
    def accepted(self, watch: Callable[[], None]) -> None:
        owner, _, outcome = self._state.read()
        self._context[1].trace("spin_accepted", owner)
        self._state.record((owner, "active", outcome))
        watch()
        if outcome != "scanning":
            self._scan.stop(outcome)

    @override
    def rejected(self) -> None:
        self._context[1].trace("spin_rejected", self._state.read()[0])
        self.completed(GoalStatus.STATUS_ABORTED)

    @override
    def fault(self) -> None:
        self._context[1].trace("spin_fault", self._state.read()[0])
        self._scan.stop("passive")

    @override
    def refused(self, *, failed: bool) -> None:
        self._context[1].trace("spin_refused", self._state.read()[0])

    @override
    def completed(self, status: int) -> None:
        owner, _, outcome = self._state.read()
        reason = {
            GoalStatus.STATUS_SUCCEEDED: "spin_succeeded",
            GoalStatus.STATUS_CANCELED: "spin_canceled",
        }.get(status, "spin_aborted")
        self._context[1].trace(reason, owner)
        self._context[2].finish(self._context[0].now())
        if outcome == "scanning" and status != GoalStatus.STATUS_SUCCEEDED:
            outcome = "passive"
        self._state.record((owner, "", outcome))
        self._lock.publish(Bool(data=False))
