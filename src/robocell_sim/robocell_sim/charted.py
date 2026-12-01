#!/usr/bin/env python3
"""Retain verified robot coverage alongside SLAM occupancy for Home."""

from array import array
from copy import deepcopy
from dataclasses import dataclass
from math import atan2, cos, floor, sin
from typing import final

import numpy as np
import numpy.typing as npt
import rclpy
from nav_msgs.msg import OccupancyGrid, Odometry  # type: ignore[import-untyped]
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time

from robocell_sim.ros.interfaces.topic import Topic
from robocell_sim.ros.messages import Buffer, TransformException, TransformListener

_STEP = 0.025
_RADIUS = 0.10


def coverage(
    cells: npt.NDArray[np.int8], trail: npt.NDArray[np.int64]
) -> tuple[npt.NDArray[np.int8], npt.NDArray[np.int64]]:
    """Extend the grid to the driven trail and fill only its unknown cells."""
    height, width = cells.shape
    lower = np.minimum(trail.min(axis=0), 0)
    upper = np.maximum(trail.max(axis=0) + 1, (width, height))
    padded = np.pad(
        cells,
        ((-lower[1], upper[1] - height), (-lower[0], upper[0] - width)),
        constant_values=-1,
    )
    x, y = (trail - lower).T
    padded[y, x] = np.maximum(padded[y, x], 0)
    return padded, lower


@final
@dataclass(frozen=True)
class Charted:
    """Publish SLAM occupancy augmented by the measured robot footprint."""

    _buffer: Buffer
    _output: Topic
    _maps: list[OccupancyGrid]
    _trail: set[tuple[int, int]]

    def observe(self, message: Odometry) -> None:
        """Keep one sample per small patch of driven odometry."""
        point = message.pose.pose.position
        self._trail.add((floor(point.x / _STEP), floor(point.y / _STEP)))

    def map(self, message: OccupancyGrid) -> None:
        """Retain the latest full map."""
        self._maps[:] = [message]

    def publish(self) -> None:
        """Apply the current SLAM transform to the retained trail."""
        if not self._maps or not self._trail:
            return
        message = self._maps[0]
        try:
            transform = self._buffer.lookup_transform(
                message.header.frame_id, "odom", Time()
            ).transform
        except TransformException:
            return
        rotation = transform.rotation
        yaw = atan2(
            2 * (rotation.w * rotation.z + rotation.x * rotation.y),
            1 - 2 * (rotation.y**2 + rotation.z**2),
        )
        origin = message.info.origin.position
        spacing = message.info.resolution
        points = (np.array(tuple(self._trail)) + 0.5) * _STEP
        offsets = np.arange(-_RADIUS, _RADIUS + _STEP / 2, _STEP)
        footprint = np.array(
            [(x, y) for x in offsets for y in offsets if x * x + y * y <= _RADIUS**2]
        )
        positions = points @ ((cos(yaw), sin(yaw)), (-sin(yaw), cos(yaw)))
        positions += (
            transform.translation.x - origin.x,
            transform.translation.y - origin.y,
        )
        trail = np.floor((positions[:, None, :] + footprint) / spacing)
        cells, lower = coverage(
            np.asarray(message.data, dtype=np.int8).reshape(
                message.info.height, message.info.width
            ),
            trail.reshape(-1, 2).astype(np.int64),
        )
        result = OccupancyGrid(header=message.header, info=deepcopy(message.info))
        result.info.origin.position.x = origin.x + lower[0] * spacing
        result.info.origin.position.y = origin.y + lower[1] * spacing
        result.info.height, result.info.width = cells.shape
        result.data = array("b", cells.tobytes())
        self._output.publish(result)


def main() -> None:
    """Connect the Home map to SLAM and filtered odometry."""
    rclpy.init()
    node = rclpy.create_node("charted")
    policy = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    buffer = Buffer(node=node)
    listener = TransformListener(buffer, node)
    chart = Charted(
        buffer, node.create_publisher(OccupancyGrid, "/home/map", policy), [], set()
    )
    node.create_subscription(OccupancyGrid, "/map", chart.map, policy)
    node.create_subscription(Odometry, "/odometry/filtered", chart.observe, 10)
    node.create_timer(0.5, chart.publish)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        listener.unregister()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
