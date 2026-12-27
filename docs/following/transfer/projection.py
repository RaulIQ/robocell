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
_Array = npt.NDArray[np.float64]
_OCCUPIED = 65
_FULL = 100


class _Projection(Protocol):
    """Align estimates, delayed sensor samples and SLAM cells."""

    def pose(self, odom: Odometry) -> c.Pose: ...
    def frame(self, stamp: c.Stamp, sightings: _Sightings) -> c.Frame: ...
    def scan(self, stamp: c.Stamp, scan: LaserScan, count: int) -> c.Scan: ...
    def map(self, grid: OccupancyGrid, correction: Transform) -> c.Map: ...


@final
@dataclass(frozen=True)
class _Requirement:
    """Reject an invalid measurement before projection."""

    _message: str

    def __call__(self, *, valid: bool) -> None:
        if not valid:
            raise ValueError(self._message)


@final
@dataclass(frozen=True)
class _Planar:
    """Combine a planar quaternion with its measured translation."""

    _rotation: Quaternion

    def __call__(self, x: float, y: float) -> c.Pose:
        q = self._rotation
        _Requirement("Invalid planar position")(
            valid=isfinite(x) and isfinite(y)
        )
        _Requirement("Invalid planar rotation")(
            valid=(
                isclose(hypot(q.z, q.w), 1.0, abs_tol=1e-6)
                and isclose(hypot(q.x, q.y), 0.0, abs_tol=1e-6)
            ),
        )
        return c.Pose(x, y, 2 * atan2(q.z, q.w))


@final
@dataclass(frozen=True)
class _Mount:
    """Locate a sensor at acquisition, preserving both timestamps."""

    _offset: c.Pose

    def __call__(self, stamp: c.Stamp) -> c.Stamp:
        _Requirement("Invalid measurement timing")(
            valid=0 <= stamp()["captured"] <= stamp()["delivered"] < inf,
        )
        pose = world(stamp()["pose"], self._offset)
        _Requirement("Invalid pose at capture")(
            valid=all(map(isfinite, (pose()["x"], pose()["y"], pose()["yaw"]))),
        )
        return replace(stamp, _pose=pose)


_RGB = _Mount(c.Pose(0.076, 0, 0))
_DEPTH = _Mount(c.Pose(0.076, -0.015, 0))


@final
@dataclass(frozen=True)
class _Ray:
    """Interpret a single native beam at its measured bearing."""

    _scan: LaserScan

    def __call__(self, index: int) -> c.Ray:
        angle = self._scan.angle_min + index * self._scan.angle_increment
        distance = self._scan.ranges[index]
        if isnan(distance):
            ray = c.Ray(angle, 0.0, "invalid")
        elif distance < self._scan.range_min:
            ray = c.Ray(angle, self._scan.range_min, "blind")
        elif distance > self._scan.range_max:
            ray = c.Ray(angle, self._scan.range_max, "miss")
        else:
            ray = c.Ray(angle, distance, "hit")
        return ray


@final
@dataclass(frozen=True)
class _Beams:
    """Select a finite subset of native returns in ascending bearing order."""

    _count: int

    def __call__(self, scan: LaserScan) -> tuple[c.Ray, ...]:
        last = len(scan.ranges) - 1
        _Requirement("Invalid native ray count")(
            valid=0 < self._count <= last + 1
        )
        _Requirement("Invalid depth limits")(
            valid=0 < scan.range_min < scan.range_max < inf,
        )
        first, step = scan.angle_min, scan.angle_increment
        _Requirement("Inconsistent depth bearings")(
            valid=(
                all(map(isfinite, (first, step, scan.angle_max)))
                and step != 0
                and isclose(first + last * step, scan.angle_max, abs_tol=1e-6)
            ),
        )
        if self._count == 1:
            return (_Ray(scan)(min(last, max(0, round(-first / step)))),)
        indexes = (
            round(i * last / (self._count - 1)) for i in range(self._count)
        )
        rays = tuple(map(_Ray(scan), indexes))
        return rays if step > 0 else rays[::-1]


@final
@dataclass(frozen=True)
class _Bounds:
    """Require a positive extent and a usable metric scale."""

    _width: int
    _height: int

    def __call__(self, resolution: float) -> None:
        _Requirement("Invalid grid dimensions")(
            valid=min(self._width, self._height) > 0 and 0 < resolution < inf,
        )


@final
@dataclass(frozen=True)
class _Index:
    """Snap roundoff at an exact cell edge before taking the floor."""

    _resolution: float

    def __call__(self, metres: _Array) -> _Array:
        values = metres / self._resolution
        edge = np.rint(values)
        tolerance = 8 * np.spacing(np.maximum(1.0, np.abs(values)))
        result: _Array = np.floor(
            np.where(np.abs(values - edge) <= tolerance, edge, values)
        )
        return result


@final
@dataclass(frozen=True)
class _Axes:
    """Keep quarter turns exact before multiplying by metre-scale offsets."""

    _yaw: float

    def __call__(self) -> tuple[float, float]:
        x, y = cos(self._yaw), sin(self._yaw)
        if self._yaw % (pi / 2) == 0:
            return round(x), round(y)
        return x, y


@final
@dataclass(frozen=True)
class _Centres:
    """Express destination centres relative to the source origin in metres."""

    _grid: c.Grid
    _spawn: c.Pose

    def __call__(
        self, transform: c.Pose, origin: c.Pose
    ) -> tuple[_Array, _Array]:
        grid, spawn = self._grid(), self._spawn()
        offset = grid["origin"]()
        shift, base = transform(), origin()
        step = grid["resolution"]
        x = offset["x"] - spawn["x"] + (np.arange(grid["width"]) + 0.5) * step
        y = (
            offset["y"]
            - spawn["y"]
            + (np.arange(grid["height"])[:, None] + 0.5) * step
        )
        a, b = _Axes(shift["yaw"] - spawn["yaw"])()
        u = (shift["x"] - base["x"]) + a * x - b * y
        v = (shift["y"] - base["y"]) + b * x + a * y
        a, b = _Axes(base["yaw"])()
        return a * u + b * v, a * v - b * u


@final
@dataclass(frozen=True)
class _Cells:
    """Sample SLAM occupancy while preserving unobserved cells."""

    _source: OccupancyGrid

    def __call__(self, x: _Array, y: _Array) -> tuple[int, ...]:
        info = self._source.info
        cells = np.asarray(self._source.data).reshape(info.height, info.width)
        _Requirement("Invalid grid cells")(
            valid=bool(((cells >= -1) & (cells <= _FULL)).all()),
        )
        index = _Index(info.resolution)
        column, row = index(x), index(y)
        inside = (
            (column >= 0)
            & (column < info.width)
            & (row >= 0)
            & (row < info.height)
        )
        values = cells[row[inside].astype(int), column[inside].astype(int)]
        result = np.full(inside.shape, -1, dtype=np.int8)
        result[inside] = np.where(values < 0, -1, (values >= _OCCUPIED) * _FULL)
        return tuple(result.ravel().tolist())


@final
@dataclass(frozen=True)
class _Detection:
    """Map a measured marker face into the scenario frame."""

    _spawn: c.Pose

    def __call__(self, sighting: PoseStamped) -> c.Detection:
        _Requirement("Unexpected sighting frame")(
            valid=sighting.header.frame_id == "odom",
        )
        position = sighting.pose.position
        _Requirement("Invalid marker position")(
            valid=isfinite(position.x) and isfinite(position.y),
        )
        point = world(self._spawn, c.Pose(position.x, position.y, 0))
        return c.Detection("blue", c.Point(point()["x"], point()["y"]))


@final
@dataclass(frozen=True)
class Projection(_Projection):
    """Place public measurements using only the fixed odom alignment."""

    _spawn: c.Pose
    _grid: c.Grid

    def __post_init__(self) -> None:
        """Validate the fixed alignment once for the whole session."""
        grid, pose = self._grid(), self._spawn()
        _Bounds(grid["width"], grid["height"])(grid["resolution"])
        origin = grid["origin"]()
        values = (origin["x"], origin["y"], pose["x"], pose["y"], pose["yaw"])
        _Requirement("Invalid grid or odom origin")(
            valid=all(map(isfinite, values))
        )

    @override
    def pose(self, odom: Odometry) -> c.Pose:
        """Align the filtered base estimate with the scenario."""
        _Requirement("Unexpected odometry frame")(
            valid=(
                odom.header.frame_id == "odom"
                and odom.child_frame_id == "base_footprint"
            ),
        )
        pose = odom.pose.pose
        return world(
            self._spawn,
            _Planar(pose.orientation)(pose.position.x, pose.position.y),
        )

    @override
    def frame(self, stamp: c.Stamp, sightings: _Sightings) -> c.Frame:
        """Record one exposure with a measured position or a sampled miss."""
        _Requirement("Expected at most one sighting")(valid=len(sightings) <= 1)
        return c.Frame(
            _RGB(stamp),
            tuple(map(_Detection(self._spawn), sightings)),
        )

    @override
    def scan(self, stamp: c.Stamp, scan: LaserScan, count: int) -> c.Scan:
        """Keep measured range and bearing at selected native beam indexes."""
        _Requirement("Unexpected depth frame")(
            valid=scan.header.frame_id == "camera_depth_frame",
        )
        _Requirement("Unexpected beam interval")(valid=scan.time_increment == 0)
        return c.Scan(_DEPTH(stamp), _Beams(count)(scan))

    @override
    def map(self, grid: OccupancyGrid, correction: Transform) -> c.Map:
        """Project destination centres through odom to the source map."""
        _Requirement("Unexpected grid frame")(
            valid=grid.header.frame_id == "map"
        )
        info, origin = grid.info, grid.info.origin
        _Bounds(info.width, info.height)(info.resolution)
        _Requirement("Incomplete grid")(
            valid=len(grid.data) == info.width * info.height,
        )
        transform = _Planar(correction.rotation)(
            correction.translation.x,
            correction.translation.y,
        )
        source = _Planar(origin.orientation)(
            origin.position.x, origin.position.y
        )
        x, y = _Centres(self._grid, self._spawn)(transform, source)
        return c.Map(self._grid, _Cells(grid)(x, y))
