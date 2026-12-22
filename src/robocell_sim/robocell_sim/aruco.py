#!/usr/bin/env python3
"""Publish fresh ArUco target observations in the navigation frame."""

from collections import deque
from collections.abc import Callable
from contextlib import ExitStack, suppress
from dataclasses import dataclass
from functools import partial
from typing import TYPE_CHECKING, final

import cv2
import rclpy
from cv_bridge import CvBridge
from message_filters import (  # type: ignore[import-untyped]  # ROS generates message modules without types
    ApproximateTimeSynchronizer,
    SimpleFilter,
    Subscriber,
)
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.publisher import Publisher
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time

from robocell_sim.robot.implementations.detection.detection import Detected
from robocell_sim.robot.implementations.detection.projection import Projected
from robocell_sim.robot.implementations.detection.recent import Recent
from robocell_sim.ros.implementations.camera.surveyed import Surveyed
from robocell_sim.ros.implementations.clock.session import Session
from robocell_sim.ros.implementations.clock.timed import Timed
from robocell_sim.ros.implementations.latest import Latest
from robocell_sim.ros.implementations.pose.located import Located
from robocell_sim.ros.implementations.pose.observed import Observed
from robocell_sim.ros.implementations.pose.sighted import (
    Marker,
    Sighted,
    String,
)
from robocell_sim.ros.implementations.settings.declared import Declared
from robocell_sim.ros.interfaces.sighting import Sighting
from robocell_sim.ros.messages import (
    Buffer,
    CameraInfo,
    Image,
    PoseStamped,
    TimeReference,
    TransformListener,
)

if TYPE_CHECKING:
    from rclpy.impl.rcutils_logger import RcutilsLogger

_MARKERS = 50


@final
@dataclass(frozen=True)
class _Capture:
    """Forward camera frames with their transport timing."""

    _frames: Publisher
    _forward: Callable[[Image], None]

    def __call__(self, image: Image, info: dict[str, int]) -> None:
        """Relay a frame and record its transport timestamp."""
        if self._frames.get_subscription_count():
            self._frames.publish(
                TimeReference(
                    header=image.header,
                    time_ref=Time(
                        nanoseconds=info["source_timestamp"]
                    ).to_msg(),
                )
            )
        self._forward(image)


@final
@dataclass(frozen=True)
class _Trace:
    """Record the measured pose on demand."""

    _locate: Callable[[PoseStamped], None]
    _camera: Publisher

    def __call__(self, goal: PoseStamped) -> None:
        """Observe the pose before publishing a diagnostic copy."""
        self._locate(goal)
        if self._camera.get_subscription_count():
            self._camera.publish(goal)


@final
@dataclass(frozen=True)
class _Images:
    """Pair RGB input and pose delivery with optional profiling."""

    _node: Node
    _locate: Located

    def __call__(
        self, *, profile: bool
    ) -> tuple[SimpleFilter, Callable[[PoseStamped], None]]:
        """Route both camera timestamps and measured poses when profiling."""
        if not profile:
            return Subscriber(
                self._node,
                Image,
                "/camera/image_raw",
                qos_profile=qos_profile_sensor_data,
            ), self._locate
        camera = self._node.create_publisher(PoseStamped, "/profile/camera", 10)
        frames = self._node.create_publisher(TimeReference, "/profile/rgb", 10)
        images = SimpleFilter()
        subscribe: Callable[..., object] = self._node.create_subscription
        subscribe(
            Image,
            "/camera/image_raw",
            _Capture(frames, images.signalMessage),
            qos_profile_sensor_data,
        )
        return images, _Trace(self._locate, camera)


@final
@dataclass(frozen=True)
class _Camera:
    """Synchronize RGB, depth and calibration for one marker detector."""

    _node: Node
    _identifier: int
    _profile: bool

    def __call__(
        self, recent: Recent, located: Located, target: Sighting
    ) -> None:
        """Connect the synchronized frames to the detector and preview."""
        bridge = CvBridge()
        observed = Observed(
            Detected(
                cv2.aruco.ArucoDetector(
                    cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
                ),
                self._identifier,
                Projected((3, 3)),
            ),
            bridge,
        )
        annotated = self._node.create_publisher(
            Image, "/camera/aruco/image_raw", qos_profile_sensor_data
        )
        images, observe = _Images(self._node, located)(profile=self._profile)
        survey = Surveyed(
            recent,
            observed,
            (bridge, (annotated, annotated.get_subscription_count)),
            (observe, target.report),
        )
        depths = Subscriber(
            self._node,
            Image,
            "/camera/depth_registered/image_raw",
            qos_profile=qos_profile_sensor_data,
        )
        calibrations = Subscriber(
            self._node,
            CameraInfo,
            "/camera/camera_info",
            qos_profile=qos_profile_sensor_data,
        )
        synchronizer = ApproximateTimeSynchronizer(
            [images, depths, calibrations], 5, 0.02
        )
        synchronizer.registerCallback(survey)


@final
@dataclass(frozen=True)
class _Target:
    """Connect the target pose, marker and latched status to ROS."""

    _node: Node
    _identifier: int

    def __call__(self) -> Sighting:
        """Advertise the target while waiting for the first observation."""
        if not 0 <= self._identifier < _MARKERS:
            error = "ArUco marker ID must be between 0 and 49"
            raise ValueError(error)
        logger: Callable[[], RcutilsLogger] = self._node.get_logger
        output = self._node.create_publisher(PoseStamped, "/target/pose", 1)
        points = self._node.create_publisher(Marker, "/target/marker", 1)
        policy: Callable[..., QoSProfile] = QoSProfile
        status = self._node.create_publisher(
            String,
            "/target/status",
            policy(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        status.publish(String(data="waiting"))
        return Sighted(
            Timed(self._node),
            (status, (points, points.get_subscription_count), output),
            (self._identifier, logger().info, logger().warning),
            Latest((("waiting", 0),)),
        )


@final
@dataclass(frozen=True)
class _Tracking:
    """Track a configured marker in the navigation frame."""

    _node: Node
    _buffer: Buffer
    _settings: Declared

    def __call__(self) -> None:
        """Schedule transform retries and expiry on the observation clock."""
        identifier = self._settings.whole("marker_id", 0)
        target = _Target(self._node, identifier)()
        located = Located(
            self._buffer,
            self._settings.text("target_frame", "odom"),
            target,
            deque(maxlen=16),
        )
        recent = Recent(Timed(self._node))
        self._node.create_timer(0.02, partial(located.flush, recent))
        _Camera(
            self._node,
            identifier,
            self._settings.flag("profile", default=False),
        )(recent, located, target)
        self._node.create_timer(0.1, target.expire)


def main() -> None:
    """Run the standalone detector until ROS stops."""
    with (
        suppress(KeyboardInterrupt, ExternalShutdownException),
        Session() as running,
        ExitStack() as resources,
    ):
        node = rclpy.create_node("aruco")
        resources.callback(node.destroy_node)
        buffer = Buffer(node=node)
        resources.callback(TransformListener(buffer, node).unregister)
        _Tracking(node, buffer, Declared(node))()
        while running() and node.context.ok():
            rclpy.spin_once(node, timeout_sec=0.1)


if __name__ == "__main__":
    main()
