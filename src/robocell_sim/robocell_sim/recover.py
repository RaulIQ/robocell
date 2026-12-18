#!/usr/bin/env python3
"""Switch RTAB-Map between mapping and recovery within one session."""

import json
import math
import time
from contextlib import ExitStack, suppress
from dataclasses import dataclass
from functools import partial
from typing import TYPE_CHECKING, Literal, Protocol, final, override

import rclpy
from rclpy.clock import Clock
from rclpy.clock_type import ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from rclpy.utilities import try_shutdown
from rtabmap_msgs.msg import Info
from std_srvs.srv import Empty

from robocell_sim.recovery import Recovery
from robocell_sim.reference_frame import ReferenceFrame
from robocell_sim.ros.implementations.clock.timed import Timed
from robocell_sim.ros.implementations.latest import Latest
from robocell_sim.ros.messages import LaserScan, Odometry, String

if TYPE_CHECKING:
    from collections.abc import Callable, Mapping

    from rclpy.client import Client
    from rclpy.impl.rcutils_logger import RcutilsLogger

    from robocell_sim.references import Correction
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

    _clients: "Mapping[str,Client]"
    _pending: Latest[tuple[Pending, "Callable[[], None]"]]
    _warn: "Callable[[str], None]"

    @override
    def switch(
        self, state: Recovery, acknowledge: "Callable[[], None]"
    ) -> None:
        """Send a mode request or retire the previous one."""
        current, mode = state.status().modes()
        client = self._clients[mode]
        if self._pending.read():
            self.poll(mode, acknowledge)
        elif current != mode and client.service_is_ready():
            future = client.call_async(Empty.Request())
            self._pending.write(
                (
                    Pending(future, time.monotonic()),
                    partial(client.remove_pending_request, future),
                )
            )

    @override
    def poll(self, mode: str, acknowledge: "Callable[[], None]") -> None:
        """Retire the pending call on completion or timeout."""
        request, remove = self._pending.read()[0]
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
        started, stamp = state.status().timing()
        self.report(
            "recovery_timeout",
            elapsed_s=(now - started) / 1e9,
            last_match=stamp / 1e9,
        )
        self._status.publish(String(data="failed"))

    @override
    def switched(self, state: Recovery) -> None:
        """Release Home only after a successful return to mapping."""
        mode, _ = state.status().modes()
        if mode == "mapping" and not state.status().stage()[1]:
            self._status.publish(String(data="ready"))
        self._info(f"RTAB-Map switched to {mode}")
        self.report("recovery_mode", mode=mode)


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
    _state: Latest[Recovery]
    _events: _Reporting

    @override
    def receive(self, message: Odometry) -> None:
        """Record wheel motion at acquisition time."""
        point = message.pose.pose.position
        self._state.write(
            self._state.read()[0].receive(
                (
                    Time.from_msg(message.header.stamp).nanoseconds,
                    message.twist.twist.linear.x,
                    message.twist.twist.angular.z,
                    (point.x, point.y),
                )
            )
        )

    @override
    def request(
        self, _: Empty.Request, response: Empty.Response
    ) -> Empty.Response:
        """Handle a manual recovery request."""
        previous = self._state.read()[0]
        state = previous.control().trigger(self._clock.now(), manual=True)
        self._state.write(state)
        if state is not previous:
            self._events.trigger(source="request")
        return response

    @override
    def observe(self, message: LaserScan) -> None:
        """Report the start of recovery after wheel slip."""
        previous = self._state.read()[0]
        state, travel = previous.scan(
            self._clock.now(),
            Time.from_msg(message.header.stamp).nanoseconds,
            tuple(message.ranges),
        )
        self._state.write(state)
        if travel:
            self._events.trigger(
                travel_m=travel[0], angular_speed_rad_s=travel[1]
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
        previous = self._state.read()[0]
        state = previous.localization().match(
            self._clock.now(),
            ReferenceFrame(
                stamp,
                (message.loop_closure_id, message.proximity_detection_id)
                if correction
                else (0, 0),
            ),
            nodes=len(message.wm_state),
            correction=correction,
        )
        self._state.write(state)
        if state.localization().ready():
            self._events.report(
                "localization_candidate",
                stamp=stamp / 1e9,
                loop=message.loop_closure_id,
                proximity=message.proximity_detection_id,
                valid=bool(correction),
                accepted=state.status().timing()[1]
                != previous.status().timing()[1],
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
    _state: Latest[Recovery]
    _events: _Reporting
    _modes: _Switching

    @override
    def __call__(self) -> None:
        """Check timeouts before consuming one reference and a service reply."""
        now = self._clock.now()
        previous = self._state.read()[0]
        state = previous.control().advance(now)
        self._state.write(state)
        if state.status().stage()[1] and not previous.status().stage()[1]:
            self._events.timeout(state, now)
        self.confirm(now)
        self._modes.switch(
            self._state.read()[0], partial(self.acknowledge, now)
        )

    @override
    def confirm(self, now: int) -> None:
        """Consume the oldest settled source once."""
        localization = self._state.read()[0].localization()
        due = localization.oldest(now)
        if not due:
            return
        state, matches = localization.confirm(now, due[0])
        if not matches:
            return
        self._state.write(state)
        loop, proximity, correction = matches[0]
        self._events.report(
            "localization_correction",
            correction=list(correction),
            confirmations=len(state.localization().history()[1]),
            consistent=state.status().stage()[0] == "leaving",
            loop=loop,
            proximity=proximity,
            match_stamp=due[0] / 1e9,
        )

    @override
    def acknowledge(self, now: int) -> None:
        """Apply a successful service reply at the current simulation time."""
        state = self._state.read()[0].control().acknowledge(now)
        self._state.write(state)
        self._events.switched(state)


class _Wiring(Protocol):
    """Register the ROS inputs and steady timer."""

    def subscribe(self, inputs: _Listening, cycle: _Updating) -> None: ...


@final
@dataclass(frozen=True)
class _Session(_Wiring):
    """Connect the simulated clock, scan and RTAB-Map services."""

    _node: Node

    @override
    def subscribe(self, inputs: _Listening, cycle: _Updating) -> None:
        """Connect requests, sensors and the steady timer."""
        node = self._node
        node.create_service(Empty, "/localization/recover", inputs.request)
        node.create_subscription(
            Odometry,
            "/odometry/filtered",
            inputs.receive,
            qos_profile_sensor_data,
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

    def __call__(self) -> None:
        """Bind the clock, scan and RTAB-Map services to one session."""
        clock = Timed(self._node)
        clients = {
            mode: self._node.create_client(Empty, f"/rtabmap/set_mode_{mode}")
            for mode in ("mapping", "localization")
        }
        profile: Callable[..., QoSProfile] = QoSProfile
        status = self._node.create_publisher(
            String,
            "/localization/recovery",
            profile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        status.publish(String(data="ready"))
        state = Latest((Recovery(),))
        logger: Callable[[], RcutilsLogger] = self._node.get_logger
        events = _Events(clock, status, logger().info)
        self.subscribe(
            _Inputs(clock, state, events),
            _Cycle(
                clock,
                state,
                events,
                _Modes(clients, Latest(), logger().warning),
            ),
        )


def main() -> None:
    """Release the recovery node on shutdown."""
    rclpy.init()
    node = Node("mapping_recovery")
    with ExitStack() as resources:
        resources.callback(try_shutdown)
        resources.callback(node.destroy_node)
        with suppress(KeyboardInterrupt, ExternalShutdownException):
            _Session(node)()
            rclpy.spin(node)


if __name__ == "__main__":
    main()
