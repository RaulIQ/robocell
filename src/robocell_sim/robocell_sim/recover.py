#!/usr/bin/env python3
"""Switch RTAB-Map between mapping and recovery within one session."""

import json
import math
import time
from collections import deque

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from rtabmap_msgs.msg import Info
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import Empty
from tf2_ros import Buffer, TransformException, TransformListener

from robocell_sim.recovery import Match, accepted, blocked, confirmed, released, retained

rclpy.init()
try:
    node = Node("mapping_recovery")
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
    started = 0.0
    failed = False
    mode = "mapping"
    requested = mode
    pending = None
    sent = 0.0
    odometry = Odometry()
    impact: float | None = None
    anchor = None
    loaded = False
    confirmations = deque(maxlen=1)
    last_match = 0
    candidate: tuple[int, int, int] | None = None

    def report(event: str, **details: object) -> None:
        node.get_logger().info(
            json.dumps(
                {
                    "event": event,
                    "time": node.get_clock().now().nanoseconds / 1e9,
                    **details,
                },
                sort_keys=True,
            )
        )

    def receive(message: Odometry) -> None:
        global odometry, impact, last_match
        odometry = message
        if impact is not None and released(impact, message.twist.twist.linear.x):
            last_match = max(last_match, Time.from_msg(message.header.stamp).nanoseconds)
            impact = None

    def trigger(**details: object) -> None:
        global requested, started, failed, candidate, last_match
        requested = "localization"
        started = time.monotonic()
        failed = False
        candidate = None
        last_match = node.get_clock().now().nanoseconds
        confirmations.clear()
        report("recovery_triggered", **details)
        status.publish(String(data="recovering"))

    def request(_: Empty.Request, response: Empty.Response) -> Empty.Response:
        global impact
        if mode == requested and (mode == "mapping" or failed):
            impact = odometry.twist.twist.linear.x
            trigger(source="request")
        return response

    def observe(message: LaserScan) -> None:
        global anchor
        if not loaded or mode != "mapping" or requested != mode:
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
        global loaded, last_match, candidate
        loaded = loaded or len(message.wm_state) >= 3
        if mode != "localization" or requested != mode or impact is not None:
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
            node.get_clock().now().nanoseconds + 150_000_000,
            message.loop_closure_id,
            message.proximity_detection_id,
        )

    def confirm() -> None:
        global requested, candidate
        if candidate is None or node.get_clock().now().nanoseconds < candidate[0]:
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
        consistent = confirmed(observation, confirmations)
        confirmations.append(retained(observation, confirmations))
        report(
            "localization_correction",
            correction=list(observation.correction),
            confirmations=len(confirmations),
            consistent=consistent,
            loop=loop,
            proximity=proximity,
            match_stamp=last_match / 1e9,
            tf_stamp=Time.from_msg(stamped.header.stamp).nanoseconds / 1e9,
        )
        if consistent:
            requested = "mapping"

    def switch() -> None:
        global pending, sent, mode, anchor, last_match, candidate, failed
        confirm()
        if not failed and (mode != "mapping" or requested != mode):
            if time.monotonic() - started > 25:
                failed = True
                report(
                    "recovery_timeout",
                    elapsed_s=time.monotonic() - started,
                    last_match=last_match / 1e9,
                )
                status.publish(String(data="failed"))
        if pending is not None:
            if pending.done():
                response = pending.result()
                pending = None
                if response is not None:
                    mode = requested
                    if mode == "localization":
                        last_match = node.get_clock().now().nanoseconds
                    else:
                        status.publish(String(data="ready"))
                    anchor = None
                    candidate = None
                    confirmations.clear()
                    node.get_logger().info(f"RTAB-Map switched to {mode}")
                    report("recovery_mode", mode=mode)
            elif time.monotonic() - sent > 5:
                clients[requested].remove_pending_request(pending)
                pending = None
                node.get_logger().warning(f"RTAB-Map did not confirm {requested} mode")
            return
        if requested != mode and clients[requested].service_is_ready():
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
    node.create_timer(0.05, switch)
    rclpy.spin(node)
finally:
    rclpy.try_shutdown()
