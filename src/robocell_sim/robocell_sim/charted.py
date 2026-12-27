#!/usr/bin/env python3
"""Retain verified robot coverage alongside SLAM occupancy for Home."""

from array import array
from collections.abc import Iterator
from contextlib import ExitStack, suppress
from copy import deepcopy
from dataclasses import dataclass
from math import atan2, cos, floor, sin
from typing import Protocol, final, override

import numpy as np
import numpy.typing as npt
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from rclpy.utilities import try_shutdown

from robocell_sim.ros.implementations.latest import Latest
from robocell_sim.ros.implementations.pose.coverage import Coverage
from robocell_sim.ros.interfaces.topic import Topic
from robocell_sim.ros.messages import (
    Buffer,
    OccupancyGrid,
    Odometry,
    Transform,
    TransformException,
    TransformListener,
)

_STEP = 0.025
_RADIUS = 0.10


class _Trail(Protocol):
    """Record each patch once."""

    def add(self, patch: tuple[int, int], /) -> None: ...
    def __iter__(self) -> Iterator[tuple[int, int]]: ...
    def __len__(self) -> int: ...


class _Charted(Protocol):
    """Publish SLAM occupancy augmented by the measured robot footprint."""

    def observe(self, message: Odometry) -> None: ...
    def map(self, message: OccupancyGrid) -> None: ...
    def publish(self) -> None: ...
    def trail(
        self, message: OccupancyGrid, transform: Transform
    ) -> npt.NDArray[np.int64]: ...
    def grid(
        self, message: OccupancyGrid, transform: Transform
    ) -> OccupancyGrid: ...


@final
@dataclass(frozen=True)
class Charted(_Charted):
    """Publish SLAM occupancy augmented by the measured robot footprint."""

    _buffer: Buffer
    _output: Topic
    _maps: Latest[OccupancyGrid]
    _trail: _Trail

    @override
    def observe(self, message: Odometry) -> None:
        """Keep one sample per small patch of driven odometry."""
        point = message.pose.pose.position
        self._trail.add((floor(point.x / _STEP), floor(point.y / _STEP)))

    @override
    def map(self, message: OccupancyGrid) -> None:
        """Retain the latest full map."""
        previous = self._maps.read()
        if not previous or Time.from_msg(message.header.stamp) >= Time.from_msg(
            previous[0].header.stamp
        ):
            self._maps.write(message)

    @override
    def publish(self) -> None:
        """Apply the current SLAM transform to the retained trail."""
        if not (maps := self._maps.read()) or not self._trail:
            return
        message = maps[0]
        try:
            transform = self._buffer.lookup_transform(
                message.header.frame_id, "odom", Time()
            ).transform
        except TransformException:
            return
        self._output.publish(self.grid(message, transform))

    @override
    def trail(
        self, message: OccupancyGrid, transform: Transform
    ) -> npt.NDArray[np.int64]:
        """Project the robot footprint onto the current map."""
        rotation = transform.rotation
        yaw = atan2(
            2 * (rotation.w * rotation.z + rotation.x * rotation.y),
            1 - 2 * (rotation.y**2 + rotation.z**2),
        )
        origin = message.info.origin.position
        points = (np.array(tuple(self._trail)) + 0.5) * _STEP
        offsets = np.arange(-_RADIUS, _RADIUS + _STEP / 2, _STEP)
        footprint = np.array(
            [
                (x, y)
                for x in offsets
                for y in offsets
                if x * x + y * y <= _RADIUS**2
            ]
        )
        positions = points @ ((cos(yaw), sin(yaw)), (-sin(yaw), cos(yaw)))
        positions += (
            transform.translation.x - origin.x,
            transform.translation.y - origin.y,
        )
        trail = np.floor(
            (positions[:, None, :] + footprint) / message.info.resolution
        )
        return np.asarray(trail.reshape(-1, 2), dtype=np.int64)

    @override
    def grid(
        self, message: OccupancyGrid, transform: Transform
    ) -> OccupancyGrid:
        """Extend the map without changing the source message."""
        origin = message.info.origin.position
        spacing = message.info.resolution
        cells, lower = Coverage(
            np.asarray(message.data, dtype=np.int8).reshape(
                message.info.height, message.info.width
            ),
        )(self.trail(message, transform))
        result = OccupancyGrid(
            header=message.header, info=deepcopy(message.info)
        )
        result.info.origin.position.x = origin.x + lower[0] * spacing
        result.info.origin.position.y = origin.y + lower[1] * spacing
        result.info.height, result.info.width = cells.shape
        result.data = array("b", cells.tobytes())
        return result


def main() -> None:
    """Connect the Home map to SLAM and filtered odometry."""
    rclpy.init()
    with ExitStack() as resources:
        resources.callback(try_shutdown)
        node = rclpy.create_node("charted")
        resources.callback(node.destroy_node)
        buffer = Buffer(node=node)
        resources.callback(TransformListener(buffer, node).unregister)
        _Mapping(node)(buffer)


@final
@dataclass(frozen=True)
class _Mapping:
    """Wire map and odometry inputs to the publication timer."""

    _node: Node

    def __call__(self, buffer: Buffer) -> None:
        """Subscribe to the map and odometry."""
        policy = QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL
        )
        chart = Charted(
            buffer,
            self._node.create_publisher(OccupancyGrid, "/home/map", policy),
            Latest(),
            set(),
        )
        self._node.create_subscription(OccupancyGrid, "/map", chart.map, policy)
        self._node.create_subscription(
            Odometry, "/odometry/filtered", chart.observe, 10
        )
        self._node.create_timer(0.5, chart.publish)
        with suppress(KeyboardInterrupt):
            rclpy.spin(self._node)


if __name__ == "__main__":
    main()
