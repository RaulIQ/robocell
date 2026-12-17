#!/usr/bin/env python3
"""Switch RTAB-Map between mapping and recovery within one session."""

import json
import math
import time
from collections import deque
from contextlib import suppress
from dataclasses import dataclass
from functools import partial
from typing import TYPE_CHECKING, Literal, Protocol, final, override

import rclpy
from nav_msgs.msg import Odometry
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from rtabmap_msgs.msg import Info
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import Empty

from robocell_sim.recovery import Motion, Recovery
from robocell_sim.ros.implementations.clock.timed import Timed

if TYPE_CHECKING:
    from collections.abc import Callable

    from rclpy.client import Client

    from robocell_sim.recovery import Correction
    from robocell_sim.ros.interfaces.topic import Topic

_TIMEOUT = 5
_Response = Literal["pending", "acknowledged", "empty", "timeout"]


class _Reply(Protocol):
    """Asynchronous response from a mode service."""

    def done(self) -> bool: ...
    def result(self) -> object: ...


class _Request(Protocol):
    """One bounded mode service call."""

    def __call__(self, now: float) -> _Response: ...


@final
@dataclass(frozen=True)
class Pending(_Request):
    """Keep the request and its wall clock start together."""

    _future: _Reply
    _sent: float

    @override
    def __call__(self, now: float) -> _Response:
        """Prefer a completed reply even at the timeout boundary."""
        if self._future.done():
            response = self._future.result()
            return "acknowledged" if response is not None else "empty"
        return "timeout" if now - self._sent > _TIMEOUT else "pending"


class _Switching(Protocol):
    """Serialize RTAB-Map mode changes."""

    def switch(
        self, state: Recovery, acknowledge: "Callable[[], None]"
    ) -> None: ...

    def poll(self, mode: str, acknowledge: "Callable[[], None]") -> None: ...


@final
@dataclass(frozen=True)
class _Modes(_Switching):
    """Allow one outstanding service request at a time."""

    _clients: dict[str, "Client"]
    _pending: deque[tuple[Pending, "Callable[[], None]"]]
    _warn: "Callable[[str], None]"

    @override
    def switch(
        self, state: Recovery, acknowledge: "Callable[[], None]"
    ) -> None:
        """Send a mode request or retire the previous one."""
        mode = state.requested
        client = self._clients[mode]
        if self._pending:
            self.poll(mode, acknowledge)
        elif state.mode != mode and client.service_is_ready():
            future = client.call_async(Empty.Request())
            self._pending.append(
                (
                    Pending(future, time.monotonic()),
                    partial(client.remove_pending_request, future),
                )
            )

    @override
    def poll(self, mode: str, acknowledge: "Callable[[], None]") -> None:
        """Retire the pending call on completion or timeout."""
        request, remove = self._pending[0]
        match request(time.monotonic()):
            case "pending":
                return
            case "acknowledged":
                acknowledge()
            case "timeout":
                remove()
                self._warn(f"RTAB-Map did not confirm {mode} mode")
        self._pending.clear()


class _Reporting(Protocol):
    """Recovery events for Home and diagnostic logs."""

    def report(self, event: str, **details: object) -> None: ...
    def trigger(self, **details: object) -> None: ...
    def timeout(self, state: Recovery, now: int) -> None: ...
    def switched(self, state: Recovery) -> None: ...


@final
@dataclass(frozen=True)
class _Events(_Reporting):
    """Publish recovery progress on the simulation clock."""

    _clock: Timed
    _status: "Topic"
    _info: "Callable[[str], object]"

    @override
    def report(self, event: str, **details: object) -> None:
        """Timestamp one diagnostic event."""
        self._info(
            json.dumps(
                {"event": event, "time": self._clock.now() / 1e9, **details},
                sort_keys=True,
            )
        )

    @override
    def trigger(self, **details: object) -> None:
        """Suspend Home for a new attempt."""
        self.report("recovery_triggered", **details)
        self._status.publish(String(data="recovering"))

    @override
    def timeout(self, state: Recovery, now: int) -> None:
        """Report an expired attempt once."""
        self.report(
            "recovery_timeout",
            elapsed_s=(now - state.started) / 1e9,
            last_match=state.evidence.stamp / 1e9,
        )
        self._status.publish(String(data="failed"))

    @override
    def switched(self, state: Recovery) -> None:
        """Release Home only after a successful return to mapping."""
        if state.mode == "mapping" and not state.failed:
            self._status.publish(String(data="ready"))
        self._info(f"RTAB-Map switched to {state.mode}")
        self.report("recovery_mode", mode=state.mode)


class _Listening(Protocol):
    """Sensor and service inputs to one recovery session."""

    def receive(self, message: Odometry) -> None: ...
    def request(
        self, _: Empty.Request, response: Empty.Response
    ) -> Empty.Response: ...
    def observe(self, message: LaserScan) -> None: ...
    def match(self, message: Info) -> None: ...
    def correction(self, message: Info) -> "Correction | tuple[()]": ...


@final
@dataclass(frozen=True)
class _Inputs(_Listening):
    """Freeze ROS observations before returning to the executor."""

    _clock: Timed
    _state: deque[Recovery]
    _events: _Reporting

    @override
    def receive(self, message: Odometry) -> None:
        """Record wheel motion at acquisition time."""
        point = message.pose.pose.position
        self._state[0] = self._state[0].receive(
            Motion(
                Time.from_msg(message.header.stamp).nanoseconds,
                message.twist.twist.linear.x,
                message.twist.twist.angular.z,
                (point.x, point.y),
            )
        )

    @override
    def request(
        self, _: Empty.Request, response: Empty.Response
    ) -> Empty.Response:
        """Handle a manual recovery request."""
        previous = self._state[0]
        self._state[0] = previous.request(self._clock.now())
        if self._state[0] is not previous:
            self._events.trigger(source="request")
        return response

    @override
    def observe(self, message: LaserScan) -> None:
        """Report the start of recovery after wheel slip."""
        previous = self._state[0]
        self._state[0] = previous.scan(
            self._clock.now(),
            Time.from_msg(message.header.stamp).nanoseconds,
            tuple(message.ranges),
        )
        if previous.phase != self._state[0].phase:
            motion = previous.survey.motion
            self._events.trigger(
                travel_m=math.dist(
                    previous.survey.baseline[0].position, motion.position
                ),
                angular_speed_rad_s=motion.angular,
            )

    @override
    def correction(self, message: Info) -> "Correction | tuple[()]":
        """Extract a finite planar transform from a populated observation."""
        transform = message.odom_cache.map_to_odom
        point, rotation = transform.translation, transform.rotation
        if not (
            (message.wm_state or message.stats_keys)
            and math.isclose(
                math.hypot(rotation.x, rotation.y, rotation.z, rotation.w),
                1.0,
                abs_tol=1e-5,
            )
            and math.isfinite(math.hypot(point.x, point.y, point.z))
        ):
            return ()
        heading = math.atan2(
            2 * (rotation.w * rotation.z + rotation.x * rotation.y),
            1 - 2 * (rotation.y**2 + rotation.z**2),
        )
        return point.x, point.y, heading

    @override
    def match(self, message: Info) -> None:
        """Queue each accepted reference with its own map correction."""
        stamp = Time.from_msg(message.header.stamp).nanoseconds
        correction = self.correction(message)
        previous = self._state[0]
        state = previous.match(
            self._clock.now(),
            stamp,
            message.loop_closure_id if correction else 0,
            message.proximity_detection_id if correction else 0,
            nodes=len(message.wm_state),
            correction=correction,
        )
        self._state[0] = state
        if state.phase == "localization" and not state.survey.impact:
            self._events.report(
                "localization_candidate",
                stamp=stamp / 1e9,
                loop=message.loop_closure_id,
                proximity=message.proximity_detection_id,
                valid=bool(correction),
                accepted=state.evidence.stamp != previous.evidence.stamp,
            )


class _Updating(Protocol):
    """Advance the recovery session on each steady timer tick."""

    def __call__(self) -> None: ...
    def confirm(self, now: int) -> None: ...
    def acknowledge(self, now: int) -> None: ...


@final
@dataclass(frozen=True)
class _Cycle(_Updating):
    """Coordinate simulated deadlines with the mode service."""

    _clock: Timed
    _state: deque[Recovery]
    _events: _Reporting
    _modes: _Switching

    @override
    def __call__(self) -> None:
        """Check timeouts before consuming one reference and a service reply."""
        now = self._clock.now()
        previous = self._state[0]
        self._state[0] = previous.advance(now)
        if self._state[0].failed and not previous.failed:
            self._events.timeout(self._state[0], now)
        self.confirm(now)
        self._modes.switch(self._state[0], partial(self.acknowledge, now))

    @override
    def confirm(self, now: int) -> None:
        """Consume the oldest settled source once."""
        state = self._state[0]
        if not state.due(now):
            return
        candidate = state.evidence.pending[0]
        settled = candidate.settle(now)
        if not settled:
            return
        (match,) = settled
        self._state[0] = state.observe(match, candidate.stamp)
        self._events.report(
            "localization_correction",
            correction=list(match.correction),
            confirmations=len(self._state[0].confirmations),
            consistent=self._state[0].phase == "leaving",
            loop=match.loop,
            proximity=match.proximity,
            match_stamp=candidate.stamp / 1e9,
        )

    @override
    def acknowledge(self, now: int) -> None:
        """Apply a successful service reply at the current simulation time."""
        self._state[0] = self._state[0].acknowledge(now)
        self._events.switched(self._state[0])


def subscribe(node: Node, inputs: _Listening, cycle: _Updating) -> None:
    """Connect recovery requests, configured sensors and the steady timer."""
    node.create_service(Empty, "/localization/recover", inputs.request)
    node.create_subscription(
        Odometry, "/odometry/filtered", inputs.receive, qos_profile_sensor_data
    )
    if node.declare_parameter("detect_slip", value=True).value:
        node.create_subscription(
            LaserScan, "/scan/slam", inputs.observe, qos_profile_sensor_data
        )
    node.create_subscription(
        Info, "/info", inputs.match, qos_profile_sensor_data
    )
    node.create_timer(
        0.05, cycle, clock=Clock(clock_type=ClockType.STEADY_TIME)
    )


def recovery(node: Node) -> None:
    """Bind the simulated clock, scan and RTAB-Map services to one session."""
    clock = Timed(node)
    clients = {
        mode: node.create_client(Empty, f"/rtabmap/set_mode_{mode}")
        for mode in ("mapping", "localization")
    }
    status = node.create_publisher(
        String,
        "/localization/recovery",
        QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
    )
    status.publish(String(data="ready"))
    state = deque([Recovery()], maxlen=1)
    logger = node.get_logger()
    events = _Events(clock, status, logger.info)
    subscribe(
        node,
        _Inputs(clock, state, events),
        _Cycle(
            clock,
            state,
            events,
            _Modes(clients, deque(maxlen=1), logger.warning),
        ),
    )
    rclpy.spin(node)


def main() -> None:
    """Release the recovery node on shutdown."""
    rclpy.init()
    node = Node("mapping_recovery")
    try:
        with suppress(KeyboardInterrupt, ExternalShutdownException):
            recovery(node)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
