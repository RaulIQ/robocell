#!/usr/bin/env python3
"""Switch RTAB-Map between mapping and recovery within one session."""

import json
import math
import time
from contextlib import suppress
from typing import TYPE_CHECKING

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

if TYPE_CHECKING:
    from robocell_sim.ros.messages import Transform


def recovery(node: Node) -> None:
    """Bind the simulated clock, scan and RTAB-Map services to one attempt."""
    clock = node.get_clock()
    corrections: dict[int, Transform] = {}
    clients = {
        mode: node.create_client(Empty, f"/rtabmap/set_mode_{mode}")
        for mode in ("mapping", "localization")
    }
    status = node.create_publisher(
        String, "/localization/recovery",
        QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
    )
    status.publish(String(data="ready"))
    state = Recovery()
    pending = None
    sent = 0.0

    def report(event: str, **details: object) -> None:
        node.get_logger().info(
            json.dumps(
                {
                    "event": event,
                    "time": clock.now().nanoseconds / 1e9,
                    **details,
                },
                sort_keys=True,
            )
        )

    def receive(message: Odometry) -> None:
        nonlocal state
        point = message.pose.pose.position
        state = state.receive(
            Motion(
                Time.from_msg(message.header.stamp).nanoseconds,
                message.twist.twist.linear.x,
                message.twist.twist.angular.z,
                (point.x, point.y),
            )
        )

    def trigger(**details: object) -> None:
        corrections.clear()
        report("recovery_triggered", **details)
        status.publish(String(data="recovering"))

    def request(_: Empty.Request, response: Empty.Response) -> Empty.Response:
        nonlocal state
        previous = state
        state = state.request(clock.now().nanoseconds)
        if state is not previous:
            trigger(source="request")
        return response

    def observe(message: LaserScan) -> None:
        nonlocal state
        previous = state
        state = state.scan(
            clock.now().nanoseconds,
            Time.from_msg(message.header.stamp).nanoseconds,
            tuple(message.ranges),
        )
        if previous.phase != state.phase:
            motion = previous.survey.motion
            trigger(
                travel_m=math.dist(previous.survey.baseline[0].position, motion.position),
                angular_speed_rad_s=motion.angular,
            )

    def match(message: Info) -> None:
        nonlocal state
        stamp = Time.from_msg(message.header.stamp).nanoseconds
        point, rotation = (
            message.odom_cache.map_to_odom.translation,
            message.odom_cache.map_to_odom.rotation,
        )
        valid = (
            bool(message.wm_state or message.stats_keys)
            and math.isclose(
                math.hypot(rotation.x, rotation.y, rotation.z, rotation.w),
                1.0,
                abs_tol=1e-5,
            )
            and math.isfinite(math.hypot(point.x, point.y, point.z))
        )
        previous = state
        state = state.match(
            clock.now().nanoseconds,
            stamp,
            message.loop_closure_id if valid else 0,
            message.proximity_detection_id if valid else 0,
            nodes=len(message.wm_state),
        )
        if state.evidence.stamp != previous.evidence.stamp:
            corrections[stamp] = message.odom_cache.map_to_odom
        if state.phase == "localization" and not state.survey.impact:
            report(
                "localization_candidate",
                stamp=stamp / 1e9,
                loop=message.loop_closure_id,
                proximity=message.proximity_detection_id,
                valid=valid,
                accepted=state.evidence.stamp != previous.evidence.stamp,
            )

    def confirm(now: int) -> None:
        nonlocal state
        if not state.due(now):
            return
        candidate = state.evidence.pending[0]
        transform = corrections.pop(candidate.stamp)
        rotation = transform.rotation
        heading = math.atan2(
            2 * (rotation.w * rotation.z + rotation.x * rotation.y),
            1 - 2 * (rotation.y**2 + rotation.z**2),
        )
        correction = (transform.translation.x, transform.translation.y, heading)
        state = state.confirm(now, candidate.stamp, correction)
        report(
            "localization_correction",
            correction=list(correction),
            confirmations=len(state.confirmations),
            consistent=state.phase == "leaving",
            loop=candidate.loop,
            proximity=candidate.proximity,
            match_stamp=candidate.stamp / 1e9,
        )

    def switch() -> None:
        nonlocal pending, sent, state
        now = clock.now().nanoseconds
        previous = state
        state = state.advance(now)
        if state.failed and not previous.failed:
            report(
                "recovery_timeout",
                elapsed_s=(now - state.started) / 1e9,
                last_match=state.evidence.stamp / 1e9,
            )
            status.publish(String(data="failed"))
        confirm(now)
        requested = state.requested
        if pending is not None:
            if pending.done():
                response = pending.result()
                pending = None
                if response is not None:
                    state = state.acknowledge(now)
                    mode = state.mode
                    if mode == "mapping" and not state.failed:
                        status.publish(String(data="ready"))
                    node.get_logger().info(f"RTAB-Map switched to {mode}")
                    report("recovery_mode", mode=mode)
            elif time.monotonic() - sent > 5:
                clients[requested].remove_pending_request(pending)
                pending = None
                node.get_logger().warning(f"RTAB-Map did not confirm {requested} mode")
            return
        if requested != state.mode and clients[requested].service_is_ready():
            pending = clients[requested].call_async(Empty.Request())
            sent = time.monotonic()

    node.create_service(Empty, "/localization/recover", request)
    node.create_subscription(
        Odometry, "/odometry/filtered", receive, qos_profile_sensor_data
    )
    if node.declare_parameter("detect_slip", True).value:
        node.create_subscription(
            LaserScan, "/scan/slam", observe, qos_profile_sensor_data
        )
    node.create_subscription(Info, "/info", match, qos_profile_sensor_data)
    node.create_timer(0.05, switch, clock=Clock(clock_type=ClockType.STEADY_TIME))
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
