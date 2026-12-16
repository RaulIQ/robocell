#!/usr/bin/env python3
"""Switch RTAB-Map between mapping and recovery within one session."""

import json
import math
import time
from contextlib import suppress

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
from tf2_ros import Buffer, TransformException, TransformListener

from robocell_sim.recovery import Match, Recovery, accepted, blocked, released


def recovery(node: Node) -> None:
    """Bind the simulated clock, scan and RTAB-Map services to one attempt."""
    clock = node.get_clock()
    buffer = Buffer()
    listener = TransformListener(buffer, node)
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
    odometry = Odometry()
    impact: float | None = None
    anchor = None
    loaded = False
    last_match = 0
    candidate: tuple[int, int, int] | None = None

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
        nonlocal odometry, impact, last_match
        odometry = message
        if impact is not None and released(impact, message.twist.twist.linear.x):
            last_match = max(last_match, Time.from_msg(message.header.stamp).nanoseconds)
            impact = None

    def trigger(**details: object) -> None:
        nonlocal state, candidate, last_match
        last_match = clock.now().nanoseconds
        state = state.trigger(last_match)
        candidate = None
        report("recovery_triggered", **details)
        status.publish(String(data="recovering"))

    def request(_: Empty.Request, response: Empty.Response) -> Empty.Response:
        nonlocal impact
        if state.phase == "mapping" or (state.phase == "localization" and state.failed):
            impact = odometry.twist.twist.linear.x
            trigger(source="request")
        return response

    def observe(message: LaserScan) -> None:
        nonlocal anchor
        if not loaded or state.phase != "mapping":
            return
        stamp = Time.from_msg(message.header.stamp).nanoseconds
        age = abs(stamp - Time.from_msg(odometry.header.stamp).nanoseconds)
        if age > 200_000_000 or abs(odometry.twist.twist.angular.z) > 0.18:
            anchor = None
            return
        point = odometry.pose.pose.position
        if anchor is None:
            anchor = (stamp, point.x, point.y, message.ranges)
            return
        elapsed = stamp - anchor[0]
        if elapsed < 0 or elapsed > 1_500_000_000:
            anchor = (stamp, point.x, point.y, message.ranges)
            return
        if elapsed >= 1_000_000_000:
            travel = math.hypot(point.x - anchor[1], point.y - anchor[2])
            if blocked(anchor[3], message.ranges, travel):
                trigger(
                    travel_m=travel,
                    angular_speed_rad_s=odometry.twist.twist.angular.z,
                )
            anchor = (stamp, point.x, point.y, message.ranges)

    def match(message: Info) -> None:
        nonlocal loaded, last_match, candidate
        loaded = loaded or len(message.wm_state) >= 3
        if state.phase != "localization" or impact is not None:
            return
        stamp = Time.from_msg(message.header.stamp).nanoseconds
        recognized = accepted(
            stamp, last_match, message.loop_closure_id, message.proximity_detection_id
        )
        report(
            "localization_candidate",
            stamp=stamp / 1e9,
            loop=message.loop_closure_id,
            proximity=message.proximity_detection_id,
            accepted=recognized,
        )
        if not recognized:
            return
        last_match = stamp
        candidate = (
            clock.now().nanoseconds + 150_000_000,
            message.loop_closure_id,
            message.proximity_detection_id,
        )

    def confirm() -> None:
        nonlocal state, candidate
        if candidate is None or clock.now().nanoseconds < candidate[0]:
            return
        try:
            stamped = buffer.lookup_transform("map", "odom", Time())
        except TransformException:
            return
        if Time.from_msg(stamped.header.stamp).nanoseconds < last_match:
            return
        _, loop, proximity = candidate
        candidate = None
        transform = stamped.transform
        rotation = transform.rotation
        heading = math.atan2(
            2 * (rotation.w * rotation.z + rotation.x * rotation.y),
            1 - 2 * (rotation.y**2 + rotation.z**2),
        )
        observation = Match(
            loop,
            proximity,
            (transform.translation.x, transform.translation.y, heading),
        )
        state = state.observe(observation)
        report(
            "localization_correction",
            correction=list(observation.correction),
            confirmations=len(state.confirmations),
            consistent=state.phase == "leaving",
            loop=loop,
            proximity=proximity,
            match_stamp=last_match / 1e9,
            tf_stamp=Time.from_msg(stamped.header.stamp).nanoseconds / 1e9,
        )

    def switch() -> None:
        nonlocal pending, sent, state, anchor, last_match, candidate
        confirm()
        now = clock.now().nanoseconds
        previous = state
        state = state.advance(now)
        if state.failed and not previous.failed:
            report(
                "recovery_timeout",
                elapsed_s=(now - state.started) / 1e9,
                last_match=last_match / 1e9,
            )
            status.publish(String(data="failed"))
        requested = state.requested
        if pending is not None:
            if pending.done():
                response = pending.result()
                pending = None
                if response is not None:
                    state = state.acknowledge()
                    mode = state.mode
                    if mode == "localization":
                        last_match = clock.now().nanoseconds
                    else:
                        status.publish(String(data="ready"))
                    anchor = None
                    candidate = None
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
    try:
        rclpy.spin(node)
    finally:
        listener.unregister()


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
