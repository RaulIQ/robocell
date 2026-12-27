"""Record a matched-input ROS 2 command check on isolated topics."""

from collections.abc import Callable, Iterator
from contextlib import ExitStack
from dataclasses import asdict, dataclass
from fractions import Fraction
from json import dumps, loads
from queue import SimpleQueue
from time import monotonic
from typing import Generic, Protocol, TypeVar, final, override
from uuid import uuid4

from geometry_msgs.msg import Twist, TwistStamped
from rclpy.context import Context
from rclpy.executors import Executor, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.time import Time
from robocell_lite import clock, records, trace
from robocell_lite import contracts as c

from robocell_sim.ros.messages import Header, String, Vector3

_T = TypeVar("_T")
_TIMEOUT = 5.0
_MISMATCH = "Unexpected ROS replay message or stamp"


@final
@dataclass(frozen=True)
class Replay:
    """Replay public observations on isolated ROS topics."""

    _policy: c.Controller
    _revision: str

    def __call__(self, source: trace.Trace) -> trace.Trace:
        """Capture fresh commands under the same controller settings."""
        schedule = _Schedule(source)(self._revision)
        self._policy.reset()
        with (
            Context() as context,
            ExitStack() as cleanup,
            SingleThreadedExecutor(context=context) as executor,
        ):
            node = Node(
                "replay",
                namespace=f"/lite_{uuid4().hex}",
                use_global_arguments=False,
                context=context,
            )
            cleanup.callback(node.destroy_node)
            executor.add_node(node)
            events = tuple(
                _Session(_Topics(node, executor), self._policy)(schedule)
            )
        return trace.Trace(
            source.scenario,
            events,
            source.controller,
            trace.Revisions(self._revision, source.revisions.controller),
        )


_Ticks = Iterator[tuple[clock.Tick, c.Observation]]


@final
@dataclass(frozen=True)
class _Schedule:
    """Check time units and provenance before opening ROS endpoints."""

    _source: trace.Trace

    def __call__(self, revision: str) -> _Ticks:
        source, run = self._source, self._source.scenario.run
        if any(
            value.strip() in {"", "unknown"}
            for value in (
                revision,
                source.revisions.controller,
                source.revisions.simulator,
            )
        ):
            error = "Expected explicit simulator and controller revisions"
            raise ValueError(error)
        if (Fraction(str(run.step)) * 1_000_000_000).denominator != 1:
            error = "ROS replay requires whole nanoseconds per step"
            raise ValueError(error)
        if (
            not source.events
            or source.events[-1].data != "finished"
            or source.events[-1].time != run.duration
        ):
            error = "Expected a finished recording at the duration boundary"
            raise ValueError(error)
        return zip(
            clock.reset(run, source.scenario.camera).ticks,
            trace.observations(source, run.duration),
            strict=True,
        )


@final
@dataclass(frozen=True)
class _Session:
    """Drive the exchange on the exact clock grid of the recorded trial."""

    _topics: "_Topics"
    _policy: c.Controller

    def __call__(self, schedule: _Ticks) -> Iterator[c.Event]:
        receive = _Input(self._topics(String, "observation"))
        issue = _Output(self._topics(TwistStamped, "request"))
        for index, (tick, original) in enumerate(schedule):
            view = receive(original, tick.time)
            yield c.Event(tick.time, 2 * index, view)
            yield c.Event(
                tick.time,
                2 * index + 1,
                "finished"
                if tick.finished
                else issue(view.time, self._policy.step(view)),
            )


@final
@dataclass(frozen=True)
class _Topics:
    """Connect reliable local ROS endpoints before sending a sample."""

    _node: Node
    _executor: Executor

    def __call__(self, kind: type[_T], topic: str) -> "_Exchange[_T]":
        mail: SimpleQueue[_T] = SimpleQueue()
        publisher = self._node.create_publisher(kind, topic, 2)
        self._node.create_subscription(kind, topic, mail.put, 2)
        deadline = monotonic() + _TIMEOUT
        while publisher.get_subscription_count() != 1:
            if monotonic() >= deadline:
                error = f"ROS replay discovery timed out for {topic}"
                raise TimeoutError(error)
            self._executor.spin_once(timeout_sec=0.01)
        return _Exchange(publisher.publish, self._executor, mail)


@final
@dataclass(frozen=True)
class _Exchange(Generic[_T]):
    """Allow only one outstanding message on this channel."""

    _publish: Callable[[_T], None]
    _executor: Executor
    _mail: SimpleQueue[_T]

    def __call__(self, message: _T) -> _T:
        deadline = monotonic() + _TIMEOUT
        self._publish(message)
        while self._mail.empty():
            if monotonic() >= deadline:
                error = "ROS replay response timed out"
                raise TimeoutError(error)
            self._executor.spin_once(timeout_sec=0.01)
        result = self._mail.get_nowait()
        if result != message:
            raise ValueError(_MISMATCH)
        return result


@final
@dataclass(frozen=True)
class _Output:
    """Encode the requested velocity before any simulator limits apply."""

    _exchange: _Exchange[TwistStamped]

    def __call__(
        self, time: float, decision: c.Command | c.Action
    ) -> c.Command:
        fields = asdict(decision)
        command: c.Command = records.command(fields.get("command", fields))
        message = TwistStamped(
            header=Header(stamp=Time(nanoseconds=round(time * 1e9)).to_msg()),
            twist=Twist(
                linear=Vector3(x=float(command.linear)),
                angular=Vector3(z=float(command.angular)),
            ),
        )
        result = self._exchange(message)
        return c.Command(result.twist.linear.x, result.twist.angular.z)


class _Decoding(Protocol):
    """Rebuild immutable public records from the received JSON."""

    def samples(self, value: str) -> c.Observation: ...


@final
@dataclass(frozen=True)
class _Input(_Decoding):
    """Check byte equality before decoding an isolated public snapshot."""

    _exchange: _Exchange[String]

    def __call__(self, view: c.Observation, time: float) -> c.Observation:
        packet = dumps(asdict(view), allow_nan=False, separators=(",", ":"))
        result = self._exchange(String(data=packet))
        if view.time != time:
            error = "Mismatched ROS observation or clock tick"
            raise ValueError(error)
        return self.samples(result.data)

    @override
    def samples(self, value: str) -> c.Observation:
        data = loads(value)
        grid = data["map"]["grid"]
        grid["origin"] = c.Point(**grid["origin"])
        observations = data["samples"]
        for packet in (*observations["frames"], *observations["scans"]):
            stamp = packet["stamp"]
            packet["stamp"] = c.Stamp(
                stamp["captured"], stamp["delivered"], c.Pose(**stamp["pose"])
            )
        frames = tuple(
            c.Frame(
                item["stamp"],
                tuple(
                    c.Detection(d["id"], c.Point(**d["position"]))
                    for d in item["detections"]
                ),
            )
            for item in observations["frames"]
        )
        scans = tuple(
            c.Scan(
                item["stamp"],
                tuple(c.Ray(**ray) for ray in item["rays"]),
            )
            for item in observations["scans"]
        )
        return c.Observation(
            data["time"],
            c.Pose(**data["pose"]),
            c.Map(c.Grid(**grid), tuple(data["map"]["cells"])),
            c.Samples(frames, scans),
        )
