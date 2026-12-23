"""Isolated navigation sessions with controlled Nav2 replies and ROS time."""

import secrets
from collections.abc import Callable
from dataclasses import dataclass, field
from functools import partial
from queue import SimpleQueue
from types import SimpleNamespace
from typing import Protocol, final, override

from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from rclpy.context import Context
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.task import Future
from rclpy.time import Time
from rclpy.wait_for_message import wait_for_message
from robocell_sim.display.implementations.control.deferred import Deferred
from robocell_sim.ros.implementations.command.navigation import (
    Controls,
    Nav2,
    Trace,
)
from robocell_sim.ros.interfaces.navigation import Endpoint, Navigation
from robocell_sim.ros.messages import Buffer, Clock, GoalInfo, PoseStamped

from test.mapping import mapped
from test.spin_stub import SpinStub


class _Acceptance(Protocol):
    """Complete an outstanding goal request."""

    def reply(self, reply: object) -> None: ...


class _Controlled(Endpoint, Protocol):
    """Expose manual goal replies to a navigation fixture."""

    def goals(self) -> list[str]: ...
    def reply(self, reply: object) -> None: ...
    def fail(self, *, canceled: bool = False) -> None: ...


@final
@dataclass(frozen=True)
class Nav2Stub(_Controlled):
    """Keep goal acceptance independent of result and cancellation timing."""

    _record: Callable[[str], None]
    _history: Callable[[], list[str]]
    _position: Callable[[float], None]
    _pending: SimpleQueue[Future] = field(default_factory=SimpleQueue)

    @override
    def goals(self) -> list[str]:
        """Capture the behavior trees submitted so far."""
        return self._history()

    @override
    def reply(self, reply: object) -> None:
        """Resolve the oldest pending action request."""
        self._pending.get_nowait().set_result(reply)

    @override
    def fail(self, *, canceled: bool = False) -> None:
        """Lose the acceptance response after submitting the goal."""
        future = self._pending.get_nowait()
        if canceled:
            future.cancel()
        else:
            future.set_exception(RuntimeError("Nav2 failed"))

    @override
    def server_is_ready(self) -> bool:
        """Advertise availability without accepting overlapping goals."""
        return self._pending.empty()

    @override
    def send_goal_async(self, goal: NavigateToPose.Goal) -> Future:
        """Record the selected behavior tree."""
        self._record(goal.behavior_tree.split("/")[-1])
        self._position(goal.pose.pose.position.x)
        future = Future()
        self._pending.put(future)
        return future


Goal = tuple[Future, list[Future]]
Callbacks = dict[str, Callable[..., None]]
Session = tuple[Navigation, Nav2Stub, Callbacks, Deferred, Buffer]


@final
@dataclass(frozen=True)
class _Node:
    """Create isolated ROS contexts with a private Follow topic."""

    _remap: str

    def __call__(self) -> Node:
        """Create an isolated navigation node."""
        context = Context()
        context.init(domain_id=secrets.SystemRandom().randint(0, 101))
        return Node(
            f"navigation{secrets.token_hex(4)}",
            context=context,
            cli_args=["--ros-args", "-r", self._remap],
        )


class _Requests(Protocol):
    """Observe and echo the current Follow request."""

    def session(self, node: Node) -> GoalInfo: ...
    def expiry(self, node: Node, observation: PoseStamped) -> GoalInfo: ...


@final
@dataclass(frozen=True)
class _Published(_Requests):
    """Read the actual request ID from the enabled topic."""

    _topic: str

    @override
    def session(self, node: Node) -> GoalInfo:
        """Read the session actually published by the client."""
        topic = node.resolve_topic_name(self._topic)
        wait: Callable[..., tuple[bool, GoalInfo]] = wait_for_message
        received, session = wait(
            GoalInfo,
            node,
            topic,
            qos_profile=next(
                p.qos_profile for p in node.publishers if p.topic_name == topic
            ),
            time_to_wait=2.0,
        )
        if not received:
            error = "Follow did not publish its session"
            raise TimeoutError(error)
        return session

    @override
    def expiry(self, node: Node, observation: PoseStamped) -> GoalInfo:
        """Echo the original request and the planner's sighting."""
        return GoalInfo(
            goal_id=self.session(node).goal_id,
            stamp=observation.header.stamp,
        )


@final
@dataclass(frozen=True)
class _Cancel:
    """Keep each cancellation attempt independently resolvable."""

    _record: Callable[[Future], None]

    def __call__(self) -> Future:
        future = Future()
        self._record(future)
        return future


@final
@dataclass(frozen=True)
class _Capture:
    """Create camera poses on a fixed grid of capture times."""

    _start: int
    _period: int

    def __call__(self, tick: int) -> PoseStamped:
        """Stamp a pose at the given simulation tick."""
        pose = PoseStamped()
        pose.header.stamp = Time(
            seconds=self._start, nanoseconds=(tick + 1) * self._period
        ).to_msg()
        return pose


class _Replay(Protocol):
    """Deliver action replies and observations on a simulated timeline."""

    def advance(self, run: Session) -> None: ...
    def begin(self, run: Session, tick: int = 0) -> None: ...
    def accept(self, run: Session) -> Goal: ...
    def acknowledge(self, endpoint: _Acceptance, *results: Future) -> Goal: ...
    def finish(
        self,
        goal: Goal,
        status: int = GoalStatus.STATUS_CANCELED,
    ) -> None: ...


@final
@dataclass(frozen=True)
class _Timeline(_Replay):
    """Order clock ticks, observations and action replies."""

    _stamp: Callable[[int], PoseStamped]

    @override
    def advance(self, run: Session) -> None:
        """Advance clock."""
        commands, _, _, events, _ = run
        events.dispatch()
        commands.update()

    @override
    def begin(self, run: Session, tick: int = 0) -> None:
        """Begin follow."""
        commands, _, callbacks, _, _ = run
        commands.toggle("follow")
        callbacks["/goal_update"](self._stamp(tick))
        self.advance(run)

    @override
    def accept(self, run: Session) -> Goal:
        """Accept goal."""
        _, endpoint, _, _, _ = run
        goal = self.acknowledge(endpoint)
        self.advance(run)
        return goal

    @override
    def acknowledge(self, endpoint: _Acceptance, *results: Future) -> Goal:
        """Accept the pending goal and record cancellation requests."""
        goal: Goal = Future(), []
        endpoint.reply(
            SimpleNamespace(
                accepted=True,
                get_result_async=partial(next, iter((goal[0], *results))),
                cancel_goal_async=_Cancel(goal[1].append),
            )
        )
        return goal

    @override
    def finish(
        self,
        goal: Goal,
        status: int = GoalStatus.STATUS_CANCELED,
    ) -> None:
        """Finish goal."""
        goal[0].set_result(
            NavigateToPose.Impl.GetResultService.Response(status=status),
        )


class _Setup(Protocol):
    """Connect a navigation session to its clock, event queue and map."""

    def callbacks(self, node: Node) -> Callbacks: ...
    def simulated(self, node: Node, seconds: float) -> None: ...
    def mapped(self, node: Node) -> Buffer: ...
    def connected(
        self,
        context: tuple[Node, Deferred],
        positions: list[float],
        controls: Controls,
        *,
        trace: Trace,
    ) -> Session: ...


@final
@dataclass(frozen=True)
class _Simulation(_Setup):
    """Start navigation with direct or deferred delivery."""

    _start: int
    _clock: str
    _rotations: tuple[SpinStub, ...] = ()

    @override
    def callbacks(self, node: Node) -> Callbacks:
        """Capture subscriptions at the current stage of node setup."""
        return {item.topic_name: item.callback for item in node.subscriptions}

    @override
    def simulated(self, node: Node, seconds: float) -> None:
        """Deliver a clock tick to the simulation time source."""
        self.callbacks(node)[self._clock](
            Clock(clock=Time(seconds=seconds).to_msg()),
        )

    @override
    def mapped(self, node: Node) -> Buffer:
        """Map the current simulation time."""
        buffer = Buffer()
        buffer.set_transform(mapped(node.get_clock().now().nanoseconds), "test")
        return buffer

    @override
    def connected(
        self,
        context: tuple[Node, Deferred],
        positions: list[float],
        controls: Controls,
        *,
        trace: Trace,
    ) -> Session:
        """Connect navigation to the test clock and action server."""
        node, events = context
        node.set_parameters([Parameter("use_sim_time", value=True)])
        self.simulated(node, self._start)
        buffer = self.mapped(node)
        goals: list[str] = []
        endpoint = Nav2Stub(goals.append, goals.copy, positions.append)
        commands = Nav2(node, self._rotations).navigation(
            endpoint,
            controls,
            mapping=(buffer,),
            trace=trace,
        )
        commands.update()
        return commands, endpoint, self.callbacks(node), events, buffer

    def __call__(
        self,
        context: tuple[Node, Deferred],
        positions: list[float],
        *,
        deferred: bool,
        stop: Callable[[], None],
    ) -> Session:
        """Track submitted positions and ROS messages on one simulated clock."""
        return self.connected(
            context,
            positions,
            Controls(
                stop,
                context[1].callback if deferred else lambda callback: callback,
            ),
            trace=Trace(),
        )


created_node = _Node("/follow/enabled:=~/enabled")
_requests = _Published("/follow/enabled")
session = _requests.session
expiry = _requests.expiry
stamped_pose = _Capture(12, 50_000_000)
_timeline = _Timeline(stamped_pose)
advance_clock = _timeline.advance
begin_follow = _timeline.begin
accept_goal = _timeline.accept
acknowledge = _timeline.acknowledge
finish_goal = _timeline.finish
simulation = _Simulation(13, "/clock")
simulated = simulation.simulated
mapped_buffer = simulation.mapped
connected = simulation.connected
