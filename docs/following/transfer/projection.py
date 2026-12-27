"""Align public ROS measurements with the common Lite scenario frame."""

from dataclasses import dataclass, replace
from math import atan2, cos, hypot, inf, isclose, isfinite, isnan, pi, sin
from typing import Protocol, final, override

import numpy as np
import numpy.typing as npt
from geometry_msgs.msg import Quaternion
from robocell_lite import contracts as c
from robocell_lite.geometry import world
from robocell_sim.ros.messages import (
    LaserScan,
    OccupancyGrid,
    Odometry,
    PoseStamped,
    Transform,
)

_Sightings = tuple[PoseStamped, ...]
_OCCUPIED = 65
_FULL = 100
_RGB = c.Pose(0.076, 0, 0)
_DEPTH = c.Pose(0.076, -0.015, 0)


class _Projection(Protocol):
    """Align estimates, delayed sensor samples and SLAM cells."""

    def pose(self, odom: Odometry) -> c.Pose: ...
    def frame(self, stamp: c.Stamp, sightings: _Sightings) -> c.Frame: ...
    def scan(self, stamp: c.Stamp, scan: LaserScan, count: int) -> c.Scan: ...
    def map(self, grid: OccupancyGrid, correction: Transform) -> c.Map: ...


def _require(message: str, *, valid: bool) -> None:
    if not valid:
        raise ValueError(message)


def _planar(x: float, y: float, q: Quaternion) -> c.Pose:
    _require("Invalid planar position", valid=isfinite(x) and isfinite(y))
    _require(
        "Invalid planar rotation",
        valid=(
            isclose(hypot(q.z, q.w), 1.0, abs_tol=1e-6)
            and isclose(hypot(q.x, q.y), 0.0, abs_tol=1e-6)
        ),
    )
    return c.Pose(x, y, 2 * atan2(q.z, q.w))


def _capture(stamp: c.Stamp, mount: c.Pose) -> c.Stamp:
    _require(
        "Invalid measurement timing",
        valid=0 <= stamp.captured <= stamp.delivered < inf,
    )
    pose = world(stamp.pose, mount)
    _require(
        "Invalid pose at capture",
        valid=all(map(isfinite, (pose.x, pose.y, pose.yaw))),
    )
    return replace(stamp, pose=pose)


def _ray(scan: LaserScan, index: int) -> c.Ray:
    angle = scan.angle_min + index * scan.angle_increment
    distance = scan.ranges[index]
    if isnan(distance):
        ray = c.Ray(angle, 0.0, "invalid")
    elif distance < scan.range_min:
        ray = c.Ray(angle, scan.range_min, "blind")
    elif distance > scan.range_max:
        ray = c.Ray(angle, scan.range_max, "miss")
    else:
        ray = c.Ray(angle, distance, "hit")
    return ray


def _beams(scan: LaserScan, count: int) -> tuple[c.Ray, ...]:
    last = len(scan.ranges) - 1
    _require("Invalid native ray count", valid=0 < count <= last + 1)
    _require(
        "Invalid depth limits",
        valid=0 < scan.range_min < scan.range_max < inf,
    )
    first, step = scan.angle_min, scan.angle_increment
    _require(
        "Inconsistent depth bearings",
        valid=(
            all(map(isfinite, (first, step, scan.angle_max)))
            and step != 0
            and isclose(first + last * step, scan.angle_max, abs_tol=1e-6)
        ),
    )
    if count == 1:
        return (_ray(scan, min(last, max(0, round(-first / step)))),)
    indexes = (round(i * last / (count - 1)) for i in range(count))
    rays = tuple(_ray(scan, i) for i in indexes)
    return rays if step > 0 else rays[::-1]


def _bounds(width: int, height: int, resolution: float) -> None:
    _require(
        "Invalid grid dimensions",
        valid=min(width, height) > 0 and 0 < resolution < inf,
    )


def _index(values: npt.NDArray[np.float64]) -> npt.NDArray[np.float64]:
    """Snap roundoff at an exact cell edge before taking the floor."""
    edge = np.rint(values)
    tolerance = 8 * np.spacing(np.maximum(1.0, np.abs(values)))
    return np.floor(np.where(np.abs(values - edge) <= tolerance, edge, values))


def _axes(yaw: float) -> tuple[float, float]:
    """Keep quarter turns exact before multiplying by metre-scale offsets."""
    x, y = cos(yaw), sin(yaw)
    if yaw % (pi / 2) == 0:
        return round(x), round(y)
    return x, y


def _sample(
    grid: c.Grid, spawn: c.Pose, transform: c.Pose, origin: c.Pose
) -> tuple[npt.NDArray[np.float64], npt.NDArray[np.float64]]:
    """Express destination centres relative to the source origin in metres."""
    step = grid.resolution
    x = grid.origin.x - spawn.x + (np.arange(grid.width) + 0.5) * step
    y = grid.origin.y - spawn.y + (np.arange(grid.height)[:, None] + 0.5) * step
    a, b = _axes(transform.yaw - spawn.yaw)
    u = (transform.x - origin.x) + a * x - b * y
    v = (transform.y - origin.y) + b * x + a * y
    a, b = _axes(origin.yaw)
    return a * u + b * v, a * v - b * u


def _cells(
    source: OccupancyGrid,
    x: npt.NDArray[np.float64],
    y: npt.NDArray[np.float64],
) -> tuple[int, ...]:
    info = source.info
    cells = np.asarray(source.data).reshape(info.height, info.width)
    _require(
        "Invalid grid cells",
        valid=bool(((cells >= -1) & (cells <= _FULL)).all()),
    )
    column, row = _index(x / info.resolution), _index(y / info.resolution)
    height, width = cells.shape
    inside = (column >= 0) & (column < width) & (row >= 0) & (row < height)
    values = cells[row[inside].astype(int), column[inside].astype(int)]
    result = np.full(inside.shape, -1, dtype=np.int8)
    result[inside] = np.where(values < 0, -1, (values >= _OCCUPIED) * _FULL)
    return tuple(result.ravel().tolist())


@final
@dataclass(frozen=True)
class Projection(_Projection):
    """Place public measurements using only the fixed odom alignment."""

    _spawn: c.Pose
    _grid: c.Grid

    def __post_init__(self) -> None:
        """Validate the fixed alignment once for the whole session."""
        grid, pose = self._grid, self._spawn
        _bounds(grid.width, grid.height, grid.resolution)
        _require(
            "Invalid grid or odom origin",
            valid=all(
                map(
                    isfinite,
                    (grid.origin.x, grid.origin.y, pose.x, pose.y, pose.yaw),
                )
            ),
        )

    @override
    def pose(self, odom: Odometry) -> c.Pose:
        """Align the filtered base estimate with the scenario."""
        _require(
            "Unexpected odometry frame",
            valid=(
                odom.header.frame_id == "odom"
                and odom.child_frame_id == "base_footprint"
            ),
        )
        pose = odom.pose.pose
        return world(
            self._spawn,
            _planar(pose.position.x, pose.position.y, pose.orientation),
        )

    @override
    def frame(self, stamp: c.Stamp, sightings: _Sightings) -> c.Frame:
        """Record one exposure with a measured position or a sampled miss."""
        _require("Expected at most one sighting", valid=len(sightings) <= 1)
        return c.Frame(
            _capture(stamp, _RGB),
            tuple(self._marker(item) for item in sightings),
        )

    def _marker(self, sighting: PoseStamped) -> c.Detection:
        _require(
            "Unexpected sighting frame",
            valid=sighting.header.frame_id == "odom",
        )
        position = sighting.pose.position
        _require(
            "Invalid marker position",
            valid=isfinite(position.x) and isfinite(position.y),
        )
        point = world(self._spawn, c.Pose(position.x, position.y, 0))
        return c.Detection("blue", c.Point(point.x, point.y))

    @override
    def scan(self, stamp: c.Stamp, scan: LaserScan, count: int) -> c.Scan:
        """Keep measured range and bearing at selected native beam indexes."""
        _require(
            "Unexpected depth frame",
            valid=scan.header.frame_id == "camera_depth_frame",
        )
        _require("Unexpected beam interval", valid=scan.time_increment == 0)
        return c.Scan(_capture(stamp, _DEPTH), _beams(scan, count))

    @override
    def map(self, grid: OccupancyGrid, correction: Transform) -> c.Map:
        """Project destination centres through odom to the source map."""
        _require("Unexpected grid frame", valid=grid.header.frame_id == "map")
        info, origin = grid.info, grid.info.origin
        _bounds(info.width, info.height, info.resolution)
        _require(
            "Incomplete grid",
            valid=len(grid.data) == info.width * info.height,
        )
        transform = _planar(
            correction.translation.x,
            correction.translation.y,
            correction.rotation,
        )
        source = _planar(
            origin.position.x,
            origin.position.y,
            origin.orientation,
        )
        x, y = _sample(self._grid, self._spawn, transform, source)
        return c.Map(self._grid, _cells(grid, x, y))
