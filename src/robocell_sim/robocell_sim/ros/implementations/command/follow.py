"""Connect operator intent, target observations and Nav2 for one client."""

from collections.abc import Callable
from dataclasses import dataclass, replace
from functools import partial
from typing import Protocol, final, override
from uuid import uuid4

from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time

from robocell_sim.robot.implementations.detection.recent import (
    GOAL_LIMIT,
    OBSERVATION,
    Recent,
)
from robocell_sim.robot.implementations.following.deadline import Deadline
from robocell_sim.robot.implementations.following.pursuit import Pursuit
from robocell_sim.robot.implementations.following.reservation import Reservation
from robocell_sim.robot.interfaces.clock import Clock
from robocell_sim.robot.interfaces.expiry import Expiry
from robocell_sim.robot.interfaces.predicting import Episode
from robocell_sim.robot.interfaces.pursuing import Progress
from robocell_sim.ros.implementations.clock.timed import Timed
from robocell_sim.ros.implementations.command.current import Current
from robocell_sim.ros.implementations.command.lease import Lease
from robocell_sim.ros.implementations.command.pursuit_goal import (
    PursuitGoal,
    Reply,
)
from robocell_sim.ros.implementations.command.requested import Requested
from robocell_sim.ros.interfaces.action import Action
from robocell_sim.ros.interfaces.follow_request import (
    Dispatch,
    FollowRequest,
    String,
)
from robocell_sim.ros.interfaces.topic import Topic
from robocell_sim.ros.messages import GoalInfo, PoseStamped


class _Search(Protocol):
    """Report the current request and its observations to the planner."""

    def __call__(self) -> Lease: ...

    def recent(self, stamp: int, limit: int = GOAL_LIMIT) -> bool: ...

    def toggle(self, state: Requested) -> None: ...

    def expire(self, message: GoalInfo, stop: Callable[[], None]) -> None: ...

    def publish(self, deadline: Expiry) -> None: ...


@final
@dataclass(frozen=True)
class _Signals(_Search):
    """Keep the request published to Search tied to its direct sighting."""

    _clock: Clock
    _deadline: Current[Expiry]
    _enabled: Topic
    _connection: tuple[tuple[Topic, Topic], Current[Reservation]]

    @override
    def __call__(self) -> Lease:
        return Lease(self._clock, self._deadline, *self._connection)

    @override
    def recent(self, stamp: int, limit: int = GOAL_LIMIT) -> bool:
        return Recent(self._clock, limit)(stamp)

    @override
    def toggle(self, state: Requested) -> None:
        pursuit, _, target, stamp = state.snapshot()
        self.publish(
            self._deadline.read().toggle(
                uuid4().bytes if pursuit.status().requested() else bytes(16),
                max(0, self._clock.now() - GOAL_LIMIT),
                cached=bool(target) and self.recent(stamp),
            )
        )

    @override
    def expire(self, message: GoalInfo, stop: Callable[[], None]) -> None:
        deadline = self._deadline.read().expire(
            bytes(message.goal_id.uuid),
            Time.from_msg(message.stamp).nanoseconds,
        )
        if deadline is not self._deadline.read():
            request, _ = deadline.signal()
            if any(request):
                self.publish(deadline)
            else:
                stop()

    @override
    def publish(self, deadline: Expiry) -> None:
        self._deadline.record(deadline)
        request, cutoff = deadline.signal()
        message = GoalInfo(stamp=Time(nanoseconds=cutoff).to_msg())
        message.goal_id.uuid = list(request)
        self._enabled.publish(message)


class _Motion(Protocol):
    """Translate pursuit decisions into motion and goal commands."""

    def status(self) -> Requested: ...

    def apply(self, state: Requested) -> None: ...

    def start(self, state: Requested) -> None: ...

    def reply(
        self, owner: Episode | tuple[()], pose: PoseStamped, event: Reply
    ) -> None: ...

    def record(self, state: Requested) -> None: ...


@final
@dataclass(frozen=True)
class _Drive(_Motion):
    """Record each pursuit transition before dispatching its action."""

    _state: Current[Requested]
    _goal: Action
    _signals: _Search
    _outputs: tuple[Callable[[], None], Callable[[PoseStamped], None]]

    @override
    def status(self) -> Requested:
        return self._state.read()

    @override
    def reply(
        self, owner: Episode | tuple[()], pose: PoseStamped, event: Reply
    ) -> None:
        self._signals().trace(event, owner)
        if event == "fault":
            _Follow(self, self._signals).stop()
            return
        pursuit, _, target, _ = self.status().snapshot()
        outcome = pursuit.response().event(
            event,
            changed=(
                changed := bool(target)
                and (
                    target[0].pose.position != pose.pose.position
                    or (
                        bool(owner)
                        and target[0].pose.orientation != pose.pose.orientation
                    )
                )
            ),
        )
        self.record(self.status().goal(outcome))
        if outcome[2] and not (owner and changed):
            self._outputs[1](pose)
        if event != "refused":
            self.apply(self.status())

    @override
    def record(self, state: Requested) -> None:
        self._state.record(state)

    @override
    def apply(self, state: Requested) -> None:
        self.record(_Fresh(self._signals)(state))
        pursuit, _, target, _ = self.status().snapshot()
        if pursuit.status().stopping():
            self._outputs[0]()
        if (decision := pursuit.status().decision()) == "cancel":
            self.record(self.status().goal(pursuit.response().event("cancel")))
            self._signals().trace("cancel")
            self._goal.cancel()
        elif decision == "start" and target:
            self.start(self.status())

    @override
    def start(self, state: Requested) -> None:
        pursuit, _, target, _ = state.snapshot()
        if not self._goal.ready():
            self.record(replace(state, _event="unavailable"))
            return
        self._outputs[0]()
        self.record(state.goal(pursuit.response().event("sent")))
        self._goal.send(
            target[0],
            "search" if pursuit.status().searching() else "follow",
            PursuitGoal(
                target[0], partial(self.reply, self._signals().status()[0])
            ),
        )


@final
@dataclass(frozen=True)
class _Fresh:
    """Apply the shorter of the command lifetime and episode deadline."""

    _signals: _Search

    def __call__(self, state: Requested) -> Requested:
        _, _, target, stamp = state.snapshot()
        return (
            state.lose("stale")
            if target
            and (
                not self._signals.recent(stamp)
                or self._signals().status()[1] == "expired"
            )
            else state
        )


@final
@dataclass(frozen=True)
class _Follow(FollowRequest):
    """Synchronize operator intent and Search with pursuit updates."""

    _drive: _Motion
    _signals: _Search

    @override
    def status(self) -> tuple[Progress, str]:
        pursuit, event, _, _ = self._drive.status().snapshot()
        return pursuit.status(), event

    @override
    def released(self) -> bool:
        pursuit, _ = self.status()
        return pursuit.released() and not self._signals().status()[0]

    @override
    def toggle(self) -> None:
        state = self._drive.status().toggle()
        self._signals.toggle(state)
        self._drive.apply(state)

    @override
    def stop(self) -> None:
        pursuit, _ = self.status()
        if pursuit.requested():
            self.toggle()

    @override
    def update(self) -> None:
        state = self._drive.status()
        pursuit, _, target, stamp = state.snapshot()
        if (
            (
                target
                and (
                    not self._signals.recent(stamp)
                    or self._signals().status()[1] == "expired"
                )
            )
            or pursuit.status().stopping()
            or pursuit.status().decision() == "cancel"
        ):
            self._drive.apply(state)
        if (
            pursuit.status().released(motion=True)
            and pursuit.status().requested()
        ):
            for episode in self._signals().scan():
                _Inspection(self._signals())(episode)


@final
@dataclass(frozen=True)
class _Inspection:
    """Hold position when no inspection action is available."""

    _lease: Lease

    def __call__(self, episode: Episode) -> None:
        if self._lease.status()[0] == episode:
            self._lease.trace("scan_requested")


class _Observations(Protocol):
    """Accept target poses and changes in visibility."""

    def offer(self, message: PoseStamped, *, search: bool) -> None: ...

    def apply(self, candidate: Requested, *, search: bool) -> None: ...

    def expire(self) -> None: ...

    def detect(self) -> None: ...

    def receive(self, message: String) -> None: ...


@final
@dataclass(frozen=True)
class _Sight(_Observations):
    """Keep camera sightings distinct from planned Search positions."""

    _drive: _Motion
    _signals: _Search
    _client: FollowRequest

    @override
    def offer(self, message: PoseStamped, *, search: bool) -> None:
        state = self._drive.status()
        stamp = Time.from_msg(message.header.stamp).nanoseconds
        if episode := self._signals().status()[0]:
            if (
                search
                or stamp <= episode[1]
                or (
                    stamp >= episode[2]
                    and self._signals().status()[1] == "expired"
                )
                or not self._signals.recent(stamp, OBSERVATION[-1])
            ):
                return
            if state.snapshot()[0].status().searching():
                state = state.lose("reacquired")
        if not self._signals.recent(stamp):
            return
        pursuit, _, target, previous = state.snapshot()
        visible = (
            bool(target)
            and not pursuit.status().searching()
            and self._signals.recent(previous, OBSERVATION[-1])
        )
        self.apply(
            state.offer(message, search=search, visible=visible), search=search
        )

    @override
    def apply(self, candidate: Requested, *, search: bool) -> None:
        if candidate is self._drive.status():
            return
        pursuit, _, target, stamp = candidate.snapshot()
        if pursuit.status().searching() != search:
            self._drive.record(candidate)
        else:
            if target and not search and self._signals.recent(stamp):
                self._signals().observe(stamp)
            self._drive.apply(candidate)

    @override
    def expire(self) -> None:
        state = self._drive.status().lose("expired").toggle()
        self._signals.toggle(state)
        self._drive.apply(state)
        self._drive.record(replace(self._drive.status(), _event="expired"))

    @override
    def detect(self) -> None:
        state = self._drive.status()
        pursuit, _, target, _ = state.snapshot()
        if pursuit.status().searching() or (
            pursuit.status().requested() and not target
        ):
            self.apply(state.lose("reacquired"), search=False)
        elif not pursuit.status().requested():
            self._drive.record(replace(state, _event="detected"))

    @override
    def receive(self, message: String) -> None:
        if self._signals().status()[0]:
            return
        if message.data == "detected":
            self.detect()
        elif message.data == "stale":
            self._client.update()
        elif not self._drive.status().snapshot()[0].status().searching():
            self._drive.apply(self._drive.status().lose(message.data))


@final
@dataclass(frozen=True)
class _Travel:
    """Apply current poses to the existing action client."""

    _drive: _Motion
    _lease: Lease
    _client: FollowRequest

    def __call__(self, message: String) -> None:
        active = self._lease.status()[1]
        action, poses = self._lease(message)
        state = self._drive.status()
        if poses:
            self._drive.apply(
                state.offer(poses[0], search=True, supersede=True)
            )
        elif action == "release" and active == "expired":
            self._client.stop()
        elif action in {"claim", "hold", "scan"} or (
            action == "release"
            and active not in {"", "reacquired", "withdrawn"}
        ):
            self._drive.apply(state.lose(action))


@final
@dataclass(frozen=True)
class Follow:
    """Serialize observations and Nav2 results on one event loop."""

    _node: Node
    _navigation: Action

    def __call__(
        self, halt: Callable[[], None], dispatch: Dispatch
    ) -> FollowRequest:
        """Connect the planner to its ROS observations and outputs."""
        signals = _Endpoints(self._node)()
        drive = _Drive(
            Current(
                Requested(
                    Pursuit(_intent="stop", _stage="idle", _visible=False)
                )
            ),
            self._navigation,
            signals,
            (
                halt,
                self._node.create_publisher(
                    PoseStamped, "/follow/failed_viewpoint", 1
                ).publish,
            ),
        )
        client = _Follow(drive, signals)
        target = _Sight(drive, signals, client)
        self._node.create_subscription(
            PoseStamped,
            "/goal_update",
            dispatch(partial(target.offer, search=False)),
            1,
        )
        self._node.create_subscription(
            PoseStamped,
            "/follow/search_goal",
            dispatch(partial(target.offer, search=True)),
            1,
        )
        self._node.create_subscription(
            String, "/target/status", dispatch(target.receive), 1
        )
        self._node.create_subscription(
            GoalInfo,
            "/follow/expired",
            dispatch(partial(signals.expire, stop=target.expire)),
            1,
        )
        self._node.create_subscription(
            String,
            "/follow/directive",
            dispatch(_Travel(drive, signals(), client)),
            10,
        )
        return client


@final
@dataclass(frozen=True)
class _Endpoints:
    """Connect all reports to a single client reservation."""

    _node: Node

    def __call__(self) -> _Signals:
        return _Signals(
            Timed(self._node),
            Current[Expiry](Deadline()),
            self._node.create_publisher(
                GoalInfo,
                "/follow/enabled",
                QoSProfile(
                    depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL
                ),
            ),
            (
                (
                    self._node.create_publisher(GoalInfo, "/follow/permit", 10),
                    self._node.create_publisher(
                        String, "/follow/prediction", 10
                    ),
                ),
                Current(Reservation()),
            ),
        )
