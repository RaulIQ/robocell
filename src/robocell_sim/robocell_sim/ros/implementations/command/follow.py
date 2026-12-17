"""Connect operator intent, target observations and Nav2 for one client."""

from collections import deque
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
    Recent,
)
from robocell_sim.robot.implementations.following.deadline import Deadline
from robocell_sim.robot.implementations.following.pursuit import Pursuit
from robocell_sim.robot.interfaces.clock import Clock
from robocell_sim.robot.interfaces.expiry import Expiry
from robocell_sim.robot.interfaces.pursuing import Event
from robocell_sim.ros.implementations.clock.timed import Timed
from robocell_sim.ros.implementations.command.pursuit_goal import PursuitGoal
from robocell_sim.ros.implementations.command.requested import Requested
from robocell_sim.ros.interfaces.follow_request import (
    Dispatch,
    FollowRequest,
    String,
)
from robocell_sim.ros.interfaces.navigation import Endpoint
from robocell_sim.ros.interfaces.topic import Topic
from robocell_sim.ros.messages import GoalInfo, PoseStamped


class _Search(Protocol):
    """Report the current request and its observations to the planner."""

    def recent(self, stamp: int) -> bool: ...

    def remember(self, stamp: int) -> None: ...

    def toggle(self, state: Requested) -> None: ...

    def expire(self, message: GoalInfo, stop: Callable[[], None]) -> None: ...

    def publish(self, deadline: Expiry) -> None: ...


@final
@dataclass(frozen=True)
class _Signals(_Search):
    """Keep the request published to Search tied to its direct sighting."""

    _clock: Clock
    _deadline: deque[Expiry]
    _enabled: Topic

    @override
    def recent(self, stamp: int) -> bool:
        return Recent(self._clock, GOAL_LIMIT)(stamp)

    @override
    def remember(self, stamp: int) -> None:
        self._deadline.append(self._deadline[0].remember(stamp))

    @override
    def toggle(self, state: Requested) -> None:
        self.publish(
            self._deadline[0].toggle(
                uuid4().bytes if state.pursuit.requested() else bytes(16),
                max(0, self._clock.now() - GOAL_LIMIT),
                cached=bool(state.target) and self.recent(state.stamp),
            )
        )

    @override
    def expire(self, message: GoalInfo, stop: Callable[[], None]) -> None:
        deadline = self._deadline[0].expire(
            bytes(message.goal_id.uuid),
            Time.from_msg(message.stamp).nanoseconds,
        )
        if deadline is not self._deadline[0]:
            request, _ = deadline.signal()
            if any(request):
                self.publish(deadline)
            else:
                stop()

    @override
    def publish(self, deadline: Expiry) -> None:
        self._deadline.append(deadline)
        request, cutoff = deadline.signal()
        message = GoalInfo(stamp=Time(nanoseconds=cutoff).to_msg())
        message.goal_id.uuid = list(request)
        self._enabled.publish(message)


class _Motion(Protocol):
    """Translate pursuit decisions into motion and goal commands."""

    def status(self) -> Requested: ...

    def apply(self, state: Requested) -> None: ...

    def start(self, state: Requested) -> None: ...

    def reply(self, pose: PoseStamped, event: Event) -> None: ...

    def record(self, state: Requested) -> None: ...


@final
@dataclass(frozen=True)
class _Drive(_Motion):
    """Record each pursuit transition before dispatching its action."""

    _state: deque[Requested]
    _goal: PursuitGoal
    _signals: _Search
    _outputs: tuple[Callable[[], None], Callable[[PoseStamped], None]]

    @override
    def status(self) -> Requested:
        return self._state[0]

    @override
    def reply(self, pose: PoseStamped, event: Event) -> None:
        state = self.status()
        outcome = state.pursuit.event(
            event,
            changed=bool(state.target)
            and state.target[0].pose.position != pose.pose.position,
        )
        self.record(state.goal(outcome))
        if outcome.report:
            self._outputs[1](pose)
        if event != "refused":
            self.apply(self.status())

    @override
    def record(self, state: Requested) -> None:
        self._state.append(state)

    @override
    def apply(self, state: Requested) -> None:
        state = (
            state.lose("stale")
            if state.target and not self._signals.recent(state.stamp)
            else state
        )
        self.record(state)
        if state.pursuit.stopping():
            self._outputs[0]()
        decision = state.pursuit.decision()
        if decision == "cancel":
            self._state.append(state.goal(state.pursuit.event("cancel")))
            self._goal.cancel()
        elif decision == "start" and state.target:
            self.start(state)

    @override
    def start(self, state: Requested) -> None:
        if not self._goal.ready():
            self._state.append(replace(state, event="unavailable"))
            return
        self._outputs[0]()
        self._state.append(state.goal(state.pursuit.event("sent")))
        self._goal.send(
            state.target[0], self.reply, search=state.pursuit.searching()
        )


class _Client(FollowRequest, Protocol):
    """End the request when its own observation expires."""

    def expire(self) -> None: ...


@final
@dataclass(frozen=True)
class _Follow(_Client):
    """Synchronize operator intent and Search with pursuit updates."""

    _drive: _Motion
    _signals: _Search

    @override
    def status(self) -> Requested:
        return self._drive.status()

    @override
    def toggle(self) -> None:
        state = self.status().toggle()
        self._signals.toggle(state)
        self._drive.apply(state)

    @override
    def stop(self) -> None:
        if self.status().pursuit.requested():
            self.toggle()

    @override
    def expire(self) -> None:
        state = self.status().lose("expired").toggle()
        self._signals.toggle(state)
        self._drive.apply(state)
        self._drive.record(replace(self.status(), event="expired"))

    @override
    def update(self) -> None:
        state = self.status()
        if (
            (state.target and not self._signals.recent(state.stamp))
            or state.pursuit.stopping()
            or state.pursuit.decision() == "cancel"
        ):
            self._drive.apply(state)


class _Observations(Protocol):
    """Accept target poses and changes in visibility."""

    def offer(self, message: PoseStamped, *, search: bool) -> None: ...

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
        candidate = state.offer(message, search=search)
        if candidate is not state and self._signals.recent(candidate.stamp):
            if not search:
                self._signals.remember(candidate.stamp)
            self._drive.apply(candidate)

    @override
    def detect(self) -> None:
        state = self._drive.status()
        if state.pursuit.searching():
            self._drive.apply(state.lose("reacquired"))
        elif not state.pursuit.requested():
            self._drive.record(replace(state, event="detected"))

    @override
    def receive(self, message: String) -> None:
        if message.data == "detected":
            self.detect()
        elif message.data == "stale":
            self._client.update()
        elif not self._drive.status().pursuit.searching():
            self._drive.apply(self._drive.status().lose(message.data))


def follow(
    node: Node,
    navigation: Endpoint,
    halt: Callable[[], None],
    dispatch: Dispatch,
) -> FollowRequest:
    """Serialize observations and Nav2 results on the client's event loop."""
    state = Requested(Pursuit(_intent="stop", _stage="idle", _visible=False))
    signals = _Signals(
        Timed(node),
        deque([Deadline()], maxlen=1),
        node.create_publisher(
            GoalInfo,
            "/follow/enabled",
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        ),
    )
    drive = _Drive(
        deque([state], maxlen=1),
        PursuitGoal(navigation, dispatch, deque(maxlen=1), deque(maxlen=1)),
        signals,
        (
            halt,
            node.create_publisher(
                PoseStamped, "/follow/failed_viewpoint", 1
            ).publish,
        ),
    )
    client = _Follow(drive, signals)
    target = _Sight(drive, signals, client)
    node.create_subscription(
        PoseStamped,
        "/goal_update",
        dispatch(partial(target.offer, search=False)),
        1,
    )
    node.create_subscription(
        PoseStamped,
        "/follow/search_goal",
        dispatch(partial(target.offer, search=True)),
        1,
    )
    node.create_subscription(
        String, "/target/status", dispatch(target.receive), 1
    )
    node.create_subscription(
        GoalInfo,
        "/follow/expired",
        dispatch(partial(signals.expire, stop=client.expire)),
        1,
    )
    return client
