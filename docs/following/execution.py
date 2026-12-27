"""Execute production ArUco following against deterministic MuJoCo props."""

import base64
import csv
import json
import math
import os
import shlex
import signal
import subprocess
import time
import zlib
from collections import deque
from collections.abc import Callable
from dataclasses import dataclass, field
from pathlib import Path
from typing import final

import matplotlib
import numpy as np
import rclpy

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from action_msgs.msg import GoalStatus, GoalStatusArray  # type: ignore[import-untyped]
from geometry_msgs.msg import Point32, Polygon, PoseStamped, Twist  # type: ignore[import-untyped]  # ROS generates message modules without types
from map_msgs.msg import OccupancyGridUpdate
from nav_msgs.msg import OccupancyGrid, Odometry  # type: ignore[import-untyped]  # ROS generates message modules without types
from nav_msgs.msg import Path as NavPath
from rclpy.clock import Clock
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.subscription import Subscription
from rclpy.time import Time
from rclpy.utilities import try_shutdown
from robocell_sim.reference_frame import ReferenceFrame
from robocell_sim.ros.implementations.command.navigation import (
    Controls,
    Trace,
    Nav2,
    Shutdown,
)
from robocell_sim.ros.messages import (
    Buffer,
    TransformException,
    TransformListener,
)
from rtabmap_msgs.msg import Info, OdomInfo  # type: ignore[import-untyped]
from sensor_msgs.msg import JointState, LaserScan  # type: ignore[import-untyped]  # ROS generates message modules without types
from std_msgs.msg import String  # type: ignore[import-untyped]  # ROS generates message modules without types
from std_srvs.srv import Empty

from docs.following.full_map import occupancy, outage
from docs.following.metrics import Pose, Sample, State, gates, measure, odometry
from docs.following.occlusion import Occlusion
from docs.following.pacing import Pacing
from docs.following.partial_map import camera, initialize, reveal, unknown
from docs.following.profile import Profile
from docs.following.report import Record
from docs.following.rotation import Rotation
from docs.following.scenarios import (
    CAPTURE_OUTAGES,
    LIMITS,
    RETREAT_END,
    Scenario,
    command,
    corridor_command,
    manual,
    robot_origin,
    target_origin,
)


@final
@dataclass(frozen=True)
class Collector:
    """Collect timestamped truth and robot responses without feedback control."""

    _samples: list[Sample]
    _events: dict[str, list[float]]
    _state: list[State]
    _response: list[tuple[float, float, tuple[float, float], str, tuple[float, float]]]

    def moment(self) -> float:
        """Return the latest simulation timestamp."""
        return self._response[0][0]

    def robot(self, message: Odometry) -> None:
        """Record a world-frame robot sample and obstacle visibility."""
        pose = message.pose.pose
        response = self._response[0]
        moment = stamp(message)
        state = self._state[0]
        current = State(
            Pose(
                pose.position.x,
                pose.position.y,
                yaw(pose.orientation.z, pose.orientation.w),
            ),
            state.target,
            state.obstacle,
        )
        self._state[0] = current
        speed = math.hypot(message.twist.twist.linear.x, message.twist.twist.linear.y)
        self._response[0] = (
            moment,
            speed,
            response[2],
            response[3],
            response[4],
        )
        self._samples.append(Sample(moment, current, speed, response[2], *response[4]))
        if exposed(current) and not self._events["visible"]:
            self._events["visible"].append(moment)

    def target(
        self, message: PoseStamped, origin: tuple[float, float, float] = (-2.1, -2.5, 0.0),
    ) -> None:
        """Update only the metric view of the target."""
        state = self._state[0]
        self._state[0] = State(
            state.robot,
            world(
                message.pose.position.x,
                message.pose.position.y,
                yaw(message.pose.orientation.z, message.pose.orientation.w),
                origin,
            ),
            state.obstacle,
        )

    def obstacle(self, message: PoseStamped) -> None:
        """Update only the metric view of the moving obstacle."""
        state = self._state[0]
        self._state[0] = State(
            state.robot,
            state.target,
            world(
                message.pose.position.x,
                message.pose.position.y,
                yaw(message.pose.orientation.z, message.pose.orientation.w),
            ),
        )

    def observation(self, message: PoseStamped) -> None:
        """Record valid camera acquisitions for latency measurements."""
        self._events["detection"].append(stamp(message))

    def goal(self, message: String) -> None:
        """Count only the choices reported by the map planner."""
        state = self._state[0]
        if math.hypot(state.target.x - state.robot.x, state.target.y - state.robot.y) < 1.3:
            return
        if message.data in {"frontier", "direct"}:
            self._events[f"{message.data}_goal"].append(self.moment())

    def command(self, message: Twist) -> None:
        """Record the velocity actually selected by the multiplexer."""
        moment, speed, _, status, error = self._response[0]
        self._response[0] = (
            moment,
            speed,
            (message.linear.x, message.angular.z),
            status,
            error,
        )

    def status(self, message: String) -> None:
        """Record the transition from a detected target to a lost one."""
        moment, speed, velocity, previous, error = self._response[0]
        self._response[0] = (moment, speed, velocity, message.data, error)
        if previous == "detected" and message.data != "detected":
            self._events["loss"].append(moment)

    def localization(self, error: float, drift: float) -> None:
        """Record map-pose error without exposing it to robot control."""
        moment, speed, velocity, status, _ = self._response[0]
        self._response[0] = (moment, speed, velocity, status, (error, drift))

    def contact(self, message: String) -> None:
        """Record a named physical contact reported by MuJoCo."""
        self._events["contact"].append(self.moment())
        if message.data == "pallet":
            self._events["pallet"].append(self.moment())

    def mapping(self, message: OccupancyGrid) -> None:
        """Count known free cells without feeding the map to scenario control."""
        self._events["free_cells"].append(float(message.data.count(0)))


def stamp(message: Odometry | OdomInfo | PoseStamped) -> float:
    """Read a ROS header timestamp as simulation seconds."""
    header = message.header
    return header.stamp.sec + header.stamp.nanosec * 1e-9


def yaw(z: float, w: float) -> float:
    """Convert a planar quaternion into a heading."""
    return 2 * math.atan2(z, w)


def world(
    x: float, y: float, heading: float,
    origin: tuple[float, float, float] = (-2.1, -2.5, 0.0),
) -> Pose:
    """Convert the simulator's spawn-relative odometry pose into world."""
    return Pose(
        origin[0] + math.cos(origin[2]) * x - math.sin(origin[2]) * y,
        origin[1] + math.sin(origin[2]) * x + math.cos(origin[2]) * y,
        heading + origin[2],
    )


def map_correction(buffer: Buffer) -> tuple[float, float, float] | None:
    """Read the current map correction used by recovery and Home."""
    try:
        transform = buffer.lookup_transform("map", "odom", Time()).transform
    except TransformException:
        return None
    return (
        transform.translation.x,
        transform.translation.y,
        yaw(transform.rotation.z, transform.rotation.w),
    )


def exposed(state: State) -> bool:
    """Check whether the obstacle enters the forward camera corridor."""
    robot = state.robot
    obstacle = state.obstacle
    x = obstacle.x - robot.x
    y = obstacle.y - robot.y
    forward = math.cos(robot.yaw) * x + math.sin(robot.yaw) * y
    lateral = -math.sin(robot.yaw) * x + math.cos(robot.yaw) * y
    return 0.0 < forward < 2.0 and abs(lateral) < 0.6


def obstacle_origin(scenario: Scenario) -> Pose:
    """Place the obstacle across the path or across the camera ray."""
    if scenario.name == "loss_recovery":
        return Pose(-1.22, -1.72, -math.pi / 2)
    return (
        Pose(-1.0, -1.0, -math.pi / 2)
        if scenario.name == "crossing_obstacle"
        else Pose(0.0, -2.5, math.pi)
    )


def collector(scenario: Scenario) -> Collector:
    """Create evidence with the documented initial world state."""
    return Collector(
        [],
        {
            "detection": [],
            "loss": [],
            "visible": [],
            "contact": [],
            "pallet": [],
            "recovering": [],
            "recovered": [],
            "free_cells": [],
            "recovery_cells": [],
            "home_goal": [],
            "home_result": [],
            "home_cells": [],
            "match": [],
            "frontier_goal": [],
            "direct_goal": [],
            "search": [],
            "observed_goal": [],
            "expired": [],
            "cancel": [],
        },
        [
            State(
                Pose(*robot_origin(scenario)),
                Pose(*target_origin(scenario)),
                obstacle_origin(scenario),
            )
        ],
        [(0.0, 0.0, (0.0, 0.0), "waiting", (math.nan, math.nan))],
    )


def workshop_camera(scenario: Scenario) -> bool:
    """Keep the operator's RGB-D cadence for corridor and pallet drives."""
    return bool(scenario.route) or scenario.name == "collision_home"


def launch(
    scenario: Scenario,
    seed: int,
    show: bool,
    *,
    rviz: bool = True,
    slam: bool = False,
    landmarks: bool = False,
    recovery: bool = True,
    database: Path | None = None,
    depth_cloud: bool | None = None,
    visual_fusion: bool = False,
    interactive: bool = False,
    predictive: bool = False,
    full_map: bool = False,
    partial_map: bool = False,
) -> list[str]:
    """Build the bounded production launch command for one scenario."""
    obstacle = obstacle_origin(scenario)
    target = target_origin(scenario)
    ideal = full_map or partial_map
    if depth_cloud is None:
        depth_cloud = slam and (database is None or not database.exists())
    return [
        "ros2",
        "launch",
        "robocell_sim",
        "follow.launch.xml",
        "fake_target:=true",
        *(["predictive:=true"] if predictive else []),
        *(["full_map:=true"] if ideal else []),
        *(["partial_map:=true"] if partial_map else []),
        *(["target_observation:=/validation/target"] if scenario.name in CAPTURE_OUTAGES else []),
        *(["corridor:=true"] if scenario.route and not scenario.fixture else []),
        *([f"fixture:={scenario.fixture}", "search_timeout:=16.0"] if scenario.fixture else []),
        *(["grid_range:=1.4"] if scenario.name == "partial" else []),
        *(["interactive_rgbd:=true"] if interactive or workshop_camera(scenario) else []),
        *(["search_timeout:=2.0"] if scenario.name == "corner_timeout" else []),
        *(["corner:=true"] if scenario.name in {"corner_reacquisition", "corner_timeout", "corner_cancel", "blocked_search"} else []),
        f"fake_obstacle:={'true' if scenario.name in {'crossing_obstacle', 'loss_recovery'} else 'false'}",
        f"headless:={'false' if show else 'true'}",
        f"rviz:={'true' if show and rviz else 'false'}",
        "teleop:=false",
        f"slam:={str(slam).lower()}",
        f"landmarks:={str(landmarks).lower()}",
        "recover:=" + str(scenario.name == "collision_home" and recovery).lower(),
        *([f"rtabmap_database:={database}"] if database is not None else []),
        *(["depth_cloud:=true"] if depth_cloud and not ideal else []),
        f"visual_fusion:={str(visual_fusion and not ideal).lower()}",
        *(["detect_slip:=false"] if scenario.name == "collision_home" else []),
        *(["grid_range:=2.0"] if scenario.name == "map_expansion" else []),
        f"target_spawn:={list(target)}",
        "target_height:=0.05" if scenario.route else "target_height:=0.2",
        f"obstacle_spawn:=[{obstacle.x}, {obstacle.y}, {obstacle.yaw}]",
        "robot_yaw:=0.0",
        f"seed:={seed}",
        f"duration:={scenario.duration + 60}",
    ]


@final
@dataclass(frozen=True)
class Localization:
    """Raw Home outcomes, encoder errors and matched camera timestamps."""

    results: list[tuple[int, float]] = field(default_factory=list)
    errors: list[tuple[float, float]] = field(default_factory=list)
    reports: dict[float, tuple[bool, int, int]] = field(default_factory=dict)
    visuals: set[float] = field(default_factory=set)


@final
@dataclass(frozen=True)
class Audit:
    """Preserve raw timing, geometry and forecast evidence for paired replay."""

    _evidence: Collector
    _trace: list[dict[str, object]]
    _start: Callable[[], float | None]
    _clock: Clock

    def record(self, name: str, data: object) -> None:
        beginning = self._start()
        now = self._evidence.moment()
        self._trace.append({
            "event": name, "time": now - beginning if beginning is not None else 0.0,
            "receipt_ns": self._clock.now().nanoseconds, "data": data,
        })

    def contact(self, message: String) -> None:
        self._evidence.contact(message)
        self.record("contact", message.data)

    def spin(self, message: GoalStatusArray) -> None:
        if any(goal.status == GoalStatus.STATUS_EXECUTING for goal in message.status_list):
            self._evidence._events.setdefault("spin_executing", []).append(self._evidence.moment())
        self.record("spin", [
            (bytes(item.goal_info.goal_id.uuid).hex(), item.status)
            for item in message.status_list
        ])

    def target(self, pose: PoseStamped) -> None:
        position = self._evidence._state[0].target
        self.record("truth", {
            "stamp_ns": Time.from_msg(pose.header.stamp).nanoseconds,
            "world": [position.x, position.y],
        })

    def capture(self, pose: PoseStamped) -> None:
        position = pose.pose.position
        self.record("capture", {
            "stamp_ns": Time.from_msg(pose.header.stamp).nanoseconds,
            "frame": pose.header.frame_id, "point": [position.x, position.y],
        })

    def mapping(self, message: OccupancyGrid, source: str = "map") -> None:
        info = message.info
        self.record(source, {
            "stamp_ns": Time.from_msg(message.header.stamp).nanoseconds,
            "frame": message.header.frame_id, "width": info.width, "height": info.height,
            "resolution": info.resolution,
            "origin": [info.origin.position.x, info.origin.position.y,
                       yaw(info.origin.orientation.z, info.origin.orientation.w)],
            "cells": base64.b64encode(zlib.compress(message.data.tobytes())).decode("ascii"),
        })

    def prediction(self, message: String) -> None:
        report = json.loads(message.data)
        self.record("prediction", report)
        if report.get("action") == "travel" and report.get("goal"):
            self._evidence._events["search"].append(self._evidence.moment())


@final
@dataclass(frozen=True)
class Recording:
    """Evidence from one scenario, independent of the launch process."""

    evidence: Collector
    maps: deque[OccupancyGrid] = field(default_factory=lambda: deque(maxlen=1))
    trace: list[dict[str, object]] = field(default_factory=list)
    localization: Localization = field(default_factory=Localization)

    def interrupt(self, stop: Callable[[], None], stamp: int) -> None:
        """Stop the operator trial once, on measured rotation."""
        events = self.evidence._events
        if not events["cancel"] and events.get("spin_executing") and Rotation(self.trace).interrupt():
            stop()
            events["cancel"].append(stamp / 1e9)


def observe(
    node: Node, scenario: Scenario, recording: Recording,
    home_buffer: Buffer | None, start: Callable[[], float | None],
    *, visual_fusion: bool,
) -> tuple[list[Subscription], Trace]:
    """Record sensor, planner and Home events on the scenario timeline."""
    evidence = recording.evidence
    maps = recording.maps
    trace = recording.trace
    observations: deque[PoseStamped] = deque(maxlen=32)

    def detected(message: PoseStamped) -> None:
        observations.append(message)
        evidence.observation(message)

    def goal(message: PoseStamped) -> None:
        for observation in reversed(observations):
            if observation.header.stamp == message.header.stamp:
                evidence._events["observed_goal"].append(evidence.moment())
                break

    audit = Audit(evidence, trace, start, node.get_clock())
    origin = robot_origin(scenario)

    def target(message: PoseStamped) -> None:
        evidence.target(message, origin)
        if scenario.fixture:
            audit.target(message)

    subscriptions: list[Subscription] = [
        node.create_subscription(Odometry, "/ground_truth/odom", evidence.robot, 10),
        node.create_subscription(
            PoseStamped, "/target/ground_truth", target, 10 if scenario.fixture else 1
        ),
        node.create_subscription(
            PoseStamped, "/obstacle/ground_truth", evidence.obstacle, 1
        ),
        node.create_subscription(PoseStamped, "/target/pose", detected, 1),
        node.create_subscription(PoseStamped, "/goal_update", goal, 1),
        node.create_subscription(String, "/follow/goal_mode", evidence.goal, 10),
        node.create_subscription(
            String, "/follow/search_status",
            lambda message: evidence._events["expired"].append(evidence.moment())
            if message.data == "search expired" else None, 1,
        ),
        node.create_subscription(
            PoseStamped, "/follow/search_goal",
            lambda _: evidence._events["search"].append(evidence.moment()), 1,
        ),
        node.create_subscription(Twist, "/cmd_vel", evidence.command, 10),
        node.create_subscription(
            String, "/contacts", audit.contact if scenario.fixture else evidence.contact, 10
        ),
        node.create_subscription(
            OccupancyGrid,
            "/map",
            lambda message: (evidence.mapping(message), maps.append(message)),
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        ),
    ]
    if scenario.route:
        def record(event: str, data: object) -> None:
            beginning = start()
            if beginning is not None:
                trace.append({"event": event, "time": evidence.moment() - beginning, "data": data})

        def plan(path: NavPath) -> None:
            record("plan", {
                "frame": path.header.frame_id,
                "points": [(pose.pose.position.x, pose.pose.position.y) for pose in path.poses],
            })

        def navigation_status(message: GoalStatusArray) -> None:
            record("navigation", [
                (bytes(goal.goal_info.goal_id.uuid).hex(), goal.status)
                for goal in message.status_list
            ])

        subscriptions.extend([
            node.create_subscription(NavPath, "/plan", plan, 1),
            node.create_subscription(GoalStatusArray, "/navigate_to_pose/_action/status",
                                     navigation_status, 10),
            node.create_subscription(String, "/target/status",
                                     lambda msg: record("visibility", msg.data), 10),
        ])
    if scenario.fixture:
        def patch(message: OccupancyGridUpdate) -> None:
            audit.record("costmap_update", {
                "stamp_ns": Time.from_msg(message.header.stamp).nanoseconds,
                "x": message.x, "y": message.y,
                "width": message.width, "height": message.height,
                "cells": base64.b64encode(zlib.compress(message.data.tobytes())).decode("ascii"),
            })

        policy = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        subscriptions.extend([
            node.create_subscription(OccupancyGrid, "/map", lambda msg: audit.mapping(msg), policy),
            node.create_subscription(OccupancyGrid, "/home/map",
                                     lambda msg: audit.mapping(msg, "home"), policy),
            node.create_subscription(OccupancyGrid, "/home/global_costmap/costmap",
                                     lambda msg: audit.mapping(msg, "costmap"), policy),
            node.create_subscription(OccupancyGridUpdate, "/home/global_costmap/costmap_updates",
                                     patch, 10),
            node.create_subscription(String, "/follow/prediction", audit.prediction, 100),
            node.create_subscription(GoalStatusArray, "/spin/_action/status", audit.spin, 10),
            node.create_subscription(PoseStamped, "/target/pose", audit.capture, 10),
        ])
    if scenario.name == "blocked_search":
        footprint = node.create_publisher(Polygon, "/local_costmap/footprint", 1)
        evidence._events.update({"blocked": [], "retry": [], "controller_abort": []})

        def clearance(left: float) -> None:
            footprint.publish(Polygon(points=[
                Point32(x=x, y=y) for x, y in (
                    (0.134, left), (0.134, -0.141), (-0.166, -0.141), (-0.166, left)
                )
            ]))

        def obstruction(_: PoseStamped) -> None:
            if not evidence._events["blocked"]:
                clearance(0.75)

        def release(_: PoseStamped) -> None:
            evidence._events["blocked"].append(evidence.moment())
            clearance(0.141)

        def abort(message: GoalStatusArray) -> None:
            searches = evidence._events["search"]
            if searches and not evidence._events["controller_abort"] and any(
                Time.from_msg(goal.goal_info.stamp).nanoseconds / 1e9 >= searches[0]
                and goal.status == GoalStatus.STATUS_ABORTED for goal in message.status_list
            ):
                evidence._events["controller_abort"].append(evidence.moment())

        def retry(message: GoalStatusArray) -> None:
            failures = evidence._events["blocked"]
            if failures and not evidence._events["retry"] and any(
                Time.from_msg(goal.goal_info.stamp).nanoseconds / 1e9 >= failures[0]
                and goal.status == GoalStatus.STATUS_EXECUTING
                for goal in message.status_list
            ) and not any(t > failures[0] for t in evidence._events["detection"]):
                evidence._events["retry"].append(evidence.moment())

        subscriptions.extend([
            node.create_subscription(PoseStamped, "/follow/search_goal", obstruction, 1),
            node.create_subscription(PoseStamped, "/follow/failed_viewpoint", release, 1),
            node.create_subscription(GoalStatusArray, "/follow_path/_action/status", abort, 10),
            node.create_subscription(GoalStatusArray, "/navigate_to_pose/_action/status", retry, 10),
        ])
    results = recording.localization.results
    recovery_state = "ready"
    last_match = 0
    current_error: float | None = None

    wheel_errors = recording.localization.errors
    reports = recording.localization.reports
    visuals = recording.localization.visuals

    def registration(message: OdomInfo) -> None:
        moment = stamp(message)
        reports[moment] = (message.lost, message.inliers, message.features)
        trace.append({
            "event": "odom_info", "time": moment, "features": message.features,
            "inliers": message.inliers, "lost": message.lost,
        })

    def wheel_drift(message: Odometry) -> None:
        """Measure encoder drift during the impact before any sensor fusion."""
        point = message.pose.pose.position
        truth = evidence._state[0].robot
        odom = world(point.x, point.y, 0.0, origin)
        wheel_errors.append((
            evidence.moment(), math.hypot(odom.x - truth.x, odom.y - truth.y)
        ))

    def localized(message: Odometry) -> None:
        """Measure corrected map pose against truth without feeding it back."""
        nonlocal current_error
        if home_buffer is None:
            return
        point = message.pose.pose.position
        truth = evidence._state[0].robot
        odom = world(point.x, point.y, 0.0, origin)
        drift = math.hypot(odom.x - truth.x, odom.y - truth.y)
        correction = map_correction(home_buffer)
        if correction is None:
            current_error = None
            evidence.localization(math.nan, drift)
            return
        x, y, heading = correction
        estimate = world(
            x + math.cos(heading) * point.x - math.sin(heading) * point.y,
            y + math.sin(heading) * point.x + math.cos(heading) * point.y,
            0.0, origin,
        )
        current_error = math.hypot(estimate.x - truth.x, estimate.y - truth.y)
        evidence.localization(current_error, drift)
        trace.append({
            "event": "pose",
            "time": stamp(message),
            "truth_time": evidence.moment(),
            "spawn": origin,
            "truth": [truth.x, truth.y, truth.yaw],
            "map": [estimate.x, estimate.y, origin[2] + heading + yaw(
                message.pose.pose.orientation.z, message.pose.pose.orientation.w
            )],
            "map_to_odom": list(correction),
            "odom_from_base": [point.x, point.y, yaw(
                message.pose.pose.orientation.z, message.pose.pose.orientation.w
            )],
        })

    def match(message: Info) -> None:
        nonlocal last_match
        moment = Time.from_msg(message.header.stamp).nanoseconds
        recognized = ReferenceFrame(
            moment, (message.loop_closure_id, message.proximity_detection_id)
        ).accepted(last_match)
        correction = (
            map_correction(home_buffer) if home_buffer is not None else None
        )
        entry: dict[str, object] = {
            "event": "match",
            "time": moment / 1e9,
            "loop": message.loop_closure_id,
            "proximity": message.proximity_detection_id,
            "accepted": recognized,
        }
        if correction is not None:
            entry["map_to_odom"] = list(correction)
        if current_error is not None:
            entry["map_error"] = current_error
        trace.append(entry)
        if recognized:
            last_match = moment
            evidence._events["match"].append(moment / 1e9)

    def recovering(message: String) -> None:
        nonlocal recovery_state
        cells = evidence._events["free_cells"]
        if message.data == "ready" and recovery_state != "ready":
            evidence._events["recovered"].append(evidence.moment())
            if cells:
                evidence._events["recovery_cells"].append(cells[-1])
        if message.data == "recovering":
            evidence._events["recovering"].append(evidence.moment())
        recovery_state = message.data
        entry: dict[str, object] = {
            "event": "recovery", "time": evidence.moment(), "state": message.data,
        }
        correction = (
            map_correction(home_buffer) if home_buffer is not None else None
        )
        if correction is not None:
            entry["map_to_odom"] = list(correction)
        if current_error is not None:
            entry["map_error"] = current_error
        trace.append(entry)

    if home_buffer is not None:
        subscriptions.append(
            node.create_subscription(Odometry, "/odometry/filtered", localized, 10)
        )
        subscriptions.append(
            node.create_subscription(Info, "/info", match, qos_profile_sensor_data)
        )
        subscriptions.append(node.create_subscription(
            String, "/localization/recovery", recovering,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        ))
    if scenario.name == "collision_home":
        subscriptions.append(
            node.create_subscription(
                Odometry, "/wheel/odometry", wheel_drift, qos_profile_sensor_data
            )
        )
        if visual_fusion:
            subscriptions.append(
                node.create_subscription(
                    OdomInfo, "/odom_info", registration, qos_profile_sensor_data
                )
            )
            subscriptions.append(
                node.create_subscription(
                    Odometry,
                    "/fusion/visual",
                    lambda message: visuals.add(stamp(message)),
                    qos_profile_sensor_data,
                )
            )
    subscriptions.append(node.create_subscription(String, "/target/status", evidence.status, 1))

    def completed_home(status: int) -> None:
        truth = evidence._state[0].robot
        error = math.hypot(truth.x + 2.1, truth.y + 2.5)
        results.append((status, error))
        evidence._events["home_result"].append(evidence.moment())
        trace.append({
            "event": "home_result", "time": evidence.moment(),
            "status": status, "truth_error_m": error,
        })

    def rejected_home() -> None:
        trace.append({"event": "home_rejected", "time": evidence.moment()})

    def sent_home(pose: PoseStamped) -> None:
        print(
            f"Home goal in {pose.header.frame_id}: "
            f"({pose.pose.position.x:.3f}, {pose.pose.position.y:.3f})",
            flush=True,
        )
        moment = evidence.moment()
        evidence._events["home_goal"].append(moment)
        if maps:
            evidence._events["home_cells"].append(float(maps[-1].data.count(0)))
        trace.append({
            "event": "home_goal", "time": moment,
            "goal": [pose.pose.position.x, pose.pose.position.y],
        })

    return subscriptions, Trace((sent_home,), (completed_home,), (rejected_home,))


def execute(
    scenario: Scenario,
    output: Path,
    seed: int,
    domain: int,
    show: bool,
    *,
    rviz: bool = True,
    slam: bool = False,
    landmarks: bool = False,
    recovery: bool = True,
    database: Path | None = None,
    depth_cloud: bool | None = None,
    visual_fusion: bool = False,
    profile: bool = False,
    interactive: bool = False,
    predictive: bool = False,
    full_map: bool = False,
    partial_map: bool = False,
    initial_scan: bool = False,
) -> Record:
    """Run one scenario and save raw evidence beside its computed outcome."""
    output.mkdir(parents=True, exist_ok=False)
    commandline = launch(
        scenario,
        seed,
        show,
        slam=slam,
        rviz=rviz,
        landmarks=landmarks,
        recovery=recovery,
        depth_cloud=depth_cloud,
        visual_fusion=visual_fusion,
        interactive=interactive,
        predictive=predictive,
        full_map=full_map,
        partial_map=partial_map,
        database=database if database is not None else output / "rtabmap.db",
    )
    if profile:
        commandline.append("profile:=true")
    (output / "command.txt").write_text(shlex.join(commandline) + "\n")
    environment = {**os.environ, "ROS_DOMAIN_ID": str(domain)}
    evidence = collector(scenario)
    rclpy.init(domain_id=domain)
    node = rclpy.create_node(
        f"validation_{scenario.name}",
        parameter_overrides=[Parameter("use_sim_time", value=True)],
    )
    if full_map or partial_map:
        source = occupancy(scenario)
        grid = unknown(source) if partial_map else source
        policy = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        maps = node.create_publisher(OccupancyGrid, "/map", policy)
        if partial_map:
            if initial_scan:
                initialize(source, grid)
            view = camera(scenario)
            charts = node.create_publisher(OccupancyGrid, "/home/map", policy)
            node.create_timer(0.5, lambda: charts.publish(grid))

        def publish_map() -> None:
            if partial_map and evidence.moment() > 0:
                reveal(source, grid, *view(evidence._state[0].robot),
                       1.4 if scenario.name == "partial" else 3.0)
            grid.header.stamp = node.get_clock().now().to_msg()
            maps.publish(grid)

        node.create_timer(0.25, publish_map)
    trigger = (
        node.create_client(Empty, "/localization/recover")
        if scenario.name == "collision_home" and recovery else None
    )
    pacing = Pacing(node) if scenario.name == "frame_pacing" else None
    probe = Profile(node) if profile else None
    impact_sent = False
    publishers = (
        node.create_publisher(Twist, "/cube/cmd_vel", 1),
        node.create_publisher(Twist, "/obstacle/cmd_vel", 1),
        node.create_publisher(Twist, "/cmd_vel_manual", 1),
    )
    navigation = Nav2(node)
    action = navigation.client()
    lock = navigation.inhibit()

    home_buffer = (
        Buffer(node=node)
        if scenario.fixture or scenario.name in {"home_return", "collision_home"}
        else None
    )
    home_listeners = (
        [TransformListener(home_buffer, node)] if home_buffer is not None else []
    )

    wheels = False
    scan = -1.0
    beginning: float | None = None
    route = deque(scenario.route)
    recording = Recording(evidence)
    if scenario.name in CAPTURE_OUTAGES:
        outage(node, lambda: beginning, recording.trace, CAPTURE_OUTAGES[scenario.name])

    def scanned(_: LaserScan) -> None:
        nonlocal scan
        if scan < 0:
            scan = evidence.moment()

    def ready(_: JointState) -> None:
        nonlocal wheels
        wheels = True

    def stop() -> None:
        publishers[2].publish(Twist())

    subscriptions, home = observe(
        node, scenario, recording, home_buffer, lambda: beginning, visual_fusion=visual_fusion
    )
    subscriptions.extend([
        node.create_subscription(LaserScan, "/scan/navigation", scanned, 10),
        node.create_subscription(JointState, "/joint_states", ready, 10),
    ])
    requested = navigation.navigation(
        action, Controls(stop, lambda callback: callback), trace=home,
        mapping=(home_buffer,) if home_buffer is not None else (),
    )
    completed = False
    previous = ""
    home_cancelled = False
    home_sent = False
    duration = 0.0
    with (output / "launch.log").open("w") as stream:
        process = subprocess.Popen(
            commandline,
            env=environment,
            stdout=stream,
            stderr=subprocess.STDOUT,
            start_new_session=True,
        )
        try:
            deadline = time.monotonic() + scenario.duration + 60
            while time.monotonic() < deadline:
                requested.update()
                if process.poll() is not None:
                    raise RuntimeError(
                        f"Launch exited early with code {process.returncode}"
                    )
                if (
                    beginning is None
                    and evidence.moment() > 0
                    and wheels
                    and action.server_is_ready()  # type: ignore[no-untyped-call]
                    and scan >= 0
                    and evidence.moment() - scan >= 1.0
                    and publishers[0].get_subscription_count() > 0
                    and (not slam or bool(recording.maps))
                    and (not scenario.fixture or node.count_publishers("/contacts") > 0)
                    and (
                        scenario.name not in {"crossing_obstacle", "loss_recovery"}
                        or publishers[1].get_subscription_count() > 0
                    )
                ):
                    beginning = evidence.moment()
                    if scenario.fixture:
                        recording.trace.append({"event": "start", "time": beginning})
                        if scenario.fixture == "forked":
                            recording.trace[-1]["mode"] = (
                                "predictive" if "predictive:=true" in commandline else "search"
                            )
                    if probe is not None:
                        probe.sample()
                    print(
                        f"Scenario starts at simulation {beginning:.3f} s",
                        flush=True,
                    )
                    if scenario.name != "collision_home":
                        requested.toggle("follow")
                elapsed = (
                    evidence.moment() - beginning if beginning is not None else 0.0
                )
                if (
                    trigger is not None
                    and not impact_sent
                    and evidence._events["pallet"]
                    and trigger.service_is_ready()
                ):
                    trigger.call_async(Empty.Request())
                    impact_sent = True
                if (
                    scenario.name in {"corner_cancel", "operator_cancel"} and evidence._events["search"]
                    and not evidence._events["cancel"]
                    and evidence.moment() >= evidence._events["search"][0] + 1.0
                ):
                    requested.stop()
                    evidence._events["cancel"].append(evidence.moment())
                if scenario.name == "spin_cancel" and beginning is not None:
                    recording.interrupt(requested.stop, node.get_clock().now().nanoseconds)
                if elapsed >= scenario.duration:
                    break
                if (
                    scenario.name == "home_return"
                    and elapsed >= 12.0
                    and not home_cancelled
                ):
                    requested.stop()
                    home_cancelled = True
                if (
                    (
                        (scenario.name == "home_return" and elapsed >= 14.0)
                        or (scenario.name == "collision_home" and elapsed >= 36.0)
                    )
                    and not home_sent
                    and (trigger is None or bool(evidence._events["recovered"]))
                    and requested.available()
                ):
                    requested.toggle("home")
                    home_sent = True
                if scenario.name == "collision_home" and elapsed < 36.0:
                    publishers[2].publish(velocity(*manual(scenario, elapsed)))
                velocities = command(scenario, elapsed)
                if beginning is not None and scenario.route and (route or not scenario.fixture):
                    cube = evidence._state[0].target
                    velocities = (corridor_command(route, cube.x, cube.y, cube.yaw), (0.0, 0.0))
                if scenario.fixture and beginning is not None:
                    progress, label = requested.status().follow()
                    if label != previous:
                        recording.trace.append({"event": "owner", "time": elapsed, "data": label})
                        previous = label
                        if label == "following" and progress.requested() and not progress.searching():
                            evidence._events.setdefault("following", []).append(evidence.moment())
                    recording.trace.append({"event": "cube", "time": elapsed, "data": velocities[0]})
                publishers[0].publish(velocity(*velocities[0]))
                if not scenario.fixture:
                    publishers[1].publish(velocity(*velocities[1]))
                rclpy.spin_once(node, timeout_sec=0.02)
            completed = (
                beginning is not None
                and evidence.moment() - beginning >= scenario.duration
            )
            if probe is not None and beginning is not None:
                probe.sample()
                duration = evidence.moment() - beginning
            for publisher in publishers[:1] if scenario.fixture else publishers:
                publisher.publish(Twist())
            rclpy.spin_once(node, timeout_sec=0.05)
        finally:
            if node.context.ok():
                Shutdown(
                    requested, lambda: rclpy.spin_once(node, timeout_sec=0.01), lock
                )()
            home_listeners.clear()
            for subscription in subscriptions:
                node.destroy_subscription(subscription)
            node.destroy_node()
            try_shutdown()
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
            try:
                process.wait(timeout=20)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait(timeout=5)
    return score(
        scenario, output, recording, beginning=beginning, completed=completed,
        recovery=recovery, visual_fusion=visual_fusion,
        full_map=full_map,
        pacing=pacing, probe=probe, duration=duration,
    )


def score(
    scenario: Scenario, output: Path, recording: Recording,
    *, beginning: float | None, completed: bool, recovery: bool, visual_fusion: bool,
    pacing: Pacing | None = None, probe: Profile | None = None, duration: float = 0.0,
    full_map: bool = False,
) -> Record:
    """Score and save a captured run after all ROS resources have closed."""
    evidence = recording.evidence
    localization = recording.localization
    results = localization.results
    samples, events = align(evidence._samples, evidence._events, beginning or 0.0)
    if scenario.route:
        with (output / "navigation.jsonl").open("w") as stream:
            for entry in recording.trace:
                stream.write(json.dumps(entry) + "\n")
    if recording.maps:
        save_map(output, recording.maps[-1])
    save(output, samples, events)
    metrics = measure(scenario, samples, events)
    if scenario.name == "collision_home" and visual_fusion and beginning is not None:
        metrics.update(odometry(localization.reports, localization.visuals, beginning, evidence._events))
    contacts = events.get("pallet", [])
    if beginning is not None and contacts:
        metrics["wheel_impact_error_m"] = max(
            (
                error
                for moment, error in localization.errors
                if contacts[0] <= moment - beginning < RETREAT_END
            ),
            default=0.0,
        )
    if pacing is not None and beginning is not None:
        metrics.update(pacing.report(output, beginning))
        path = [s.state.robot for s in samples if 8 <= s.moment <= 24]
        if path:
            metrics["resumed_travel_m"] = math.hypot(
                path[-1].x - path[0].x, path[-1].y - path[0].y
            )
    failures = gates(scenario, metrics, LIMITS, recovery=recovery)
    if full_map and (
        not recording.maps
        or any(value < 0 for value in recording.maps[0].data)
        or any(
            message.info != recording.maps[0].info
            or message.data != recording.maps[0].data
            for message in recording.maps
        )
    ):
        failures.append("The complete map did not remain fixed")
    if scenario.fixture:
        trial = Occlusion.workshop(scenario)
        metrics.update(trial.score(samples, events, recording.trace, full_map=full_map))
        failures.extend(trial.failures(metrics))
    if probe is not None and beginning is not None:
        metrics.update(probe.report(output, duration))
        if not metrics["matched_commands"]:
            failures.append("No velocity command matched a scored frame")
    if scenario.name in {"home_return", "collision_home"}:
        with (output / "localization.jsonl").open("w") as stream:
            for entry in recording.trace:
                stream.write(json.dumps(entry) + "\n")
        if not results or results[-1][0] != GoalStatus.STATUS_SUCCEEDED:
            failures.append("Nav2 did not report a successful Home result")
        elif results[-1][1] > 0.25:
            failures.append("Nav2 reported Home success outside the 0.25 m tolerance")
    if not completed:
        failures.append(f"scenario did not reach {scenario.duration:.1f} s")
    outcome: dict[str, object] = {**metrics, "failures": failures}
    (output / "outcome.json").write_text(
        json.dumps(outcome, indent=2, allow_nan=True) + "\n"
    )
    return Record(scenario, samples, events, outcome)


def align(
    samples: list[Sample], events: dict[str, list[float]], beginning: float
) -> tuple[list[Sample], dict[str, list[float]]]:
    """Drop startup evidence and rebase the remaining timestamps."""
    return (
        [
            Sample(
                sample.moment - beginning,
                sample.state,
                sample.speed,
                sample.command,
                sample.map_error,
                sample.odom_error,
            )
            for sample in samples
            if sample.moment >= beginning
        ],
        {
            name: (
                moments
                if name in {"free_cells", "recovery_cells", "home_cells"}
                else [moment - beginning for moment in moments if moment >= beginning]
            )
            for name, moments in events.items()
        },
    )


def velocity(linear: float, angular: float) -> Twist:
    """Build a planar velocity message."""
    message = Twist()
    message.linear.x = linear
    message.angular.z = angular
    return message


def save_map(output: Path, grid: OccupancyGrid) -> None:
    """Save the final occupancy grid as metadata and a grayscale image."""
    info = grid.info
    pixels = np.array(
        [127 if value < 0 else 255 - value * 2.55 for value in grid.data],
        dtype=np.uint8,
    ).reshape((info.height, info.width))
    figure, axis = plt.subplots(figsize=(8, 5))
    axis.imshow(pixels, cmap="gray", origin="lower", interpolation="nearest")
    axis.set_xlabel("map x [cells]")
    axis.set_ylabel("map y [cells]")
    axis.set_title("Final occupancy map")
    figure.tight_layout()
    figure.savefig(output / "map_expansion.png", dpi=160)
    plt.close(figure)
    (output / "map.json").write_text(
        json.dumps(
            {
                "frame_id": grid.header.frame_id,
                "resolution": info.resolution,
                "width": info.width,
                "height": info.height,
                "origin": {
                    "x": info.origin.position.x,
                    "y": info.origin.position.y,
                    "z": info.origin.position.z,
                },
            },
            indent=2,
        )
        + "\n"
    )


def save(output: Path, samples: list[Sample], events: dict[str, list[float]]) -> None:
    """Save raw metric inputs for independent recalculation."""
    with (output / "samples.csv").open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(
            [
                "time",
                "robot_x",
                "robot_y",
                "robot_yaw",
                "target_x",
                "target_y",
                "target_yaw",
                "obstacle_x",
                "obstacle_y",
                "obstacle_yaw",
                "speed",
                "command_linear",
                "command_angular",
                "map_error",
                "odom_error",
            ]
        )
        for sample in samples:
            writer.writerow(
                [
                    sample.moment,
                    sample.state.robot.x,
                    sample.state.robot.y,
                    sample.state.robot.yaw,
                    sample.state.target.x,
                    sample.state.target.y,
                    sample.state.target.yaw,
                    sample.state.obstacle.x,
                    sample.state.obstacle.y,
                    sample.state.obstacle.yaw,
                    sample.speed,
                    sample.command[0],
                    sample.command[1],
                    sample.map_error,
                    sample.odom_error,
                ]
            )
    (output / "events.json").write_text(json.dumps(events, indent=2) + "\n")
