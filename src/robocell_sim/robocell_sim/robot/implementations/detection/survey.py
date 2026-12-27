"""Partial occupancy and marker estimates from the Waffle Pi RGB-D pair."""

from __future__ import annotations

from dataclasses import dataclass
from math import cos, radians, sin, tan
from typing import TYPE_CHECKING, final

import cv2
import numpy as np
import numpy.typing as npt

if TYPE_CHECKING:
    from robocell_sim.episode import Pose

_RGB = 540 / tan(radians(42.5) / 2)
_DEPTH = 360 / tan(radians(40) / 2)
_RANGE = 4.0
_SIDE = 80
_Depth = npt.NDArray[np.float32]
_Marker = tuple[()] | tuple[int, float, float]


@final
@dataclass(frozen=True)
class _Position:
    """Locate a measured marker plane in the odometry frame."""

    _pose: Pose
    _depth: _Depth

    def __call__(self, identity: int, u: float, v: float) -> _Marker:
        """Sample within the face using the two camera calibrations."""
        left = (960 - u) / _RGB
        row = round(360 + (v - 540) * _DEPTH / _RGB)
        column = round(640 - left * _DEPTH)
        if not (
            0 <= row < self._depth.shape[0]
            and 0 <= column < self._depth.shape[1]
        ):
            return ()
        distance = float(self._depth[row, column])
        return _Plane(self._pose, identity)(distance, left)


@final
@dataclass(frozen=True)
class _Plane:
    """Project a valid forward distance along the observed RGB bearing."""

    _pose: Pose
    _identity: int

    def __call__(self, distance: float, left: float) -> _Marker:
        """Reject background returns outside the calibrated range."""
        if not 0 < distance <= _RANGE:
            return ()
        x, y, angle = self._pose
        forward, across = 0.076 + distance, left * distance
        return (
            self._identity,
            x + forward * cos(angle) - across * sin(angle),
            y + forward * sin(angle) + across * cos(angle),
        )


@final
@dataclass(frozen=True)
class _Detection:
    """Accept only the two configured marker identities."""

    _position: _Position

    def __call__(self, image: npt.NDArray[np.uint8]) -> _Marker:
        """Read a marker ID and centroid directly from the rendered image."""
        detector = cv2.aruco.ArucoDetector(
            cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        )
        corners, identifiers, _ = detector.detectMarkers(image)
        detected = () if identifiers is None else identifiers
        for outline, identity in zip(corners, detected, strict=True):
            if int(identity[0]) in {0, 1}:
                u, v = np.mean(outline.reshape(4, 2), axis=0)
                return self._position(int(identity[0]), float(u), float(v))
        return ()


@final
@dataclass(frozen=True)
class _Rays:
    """Cells reached by a horizontal depth slice up to its first returns."""

    _pose: Pose

    def __call__(
        self, depth: _Depth
    ) -> tuple[npt.NDArray[np.int64], npt.NDArray[np.bool_]]:
        """Project one depth ray per eight image columns."""
        x, y, angle = self._pose
        ranges = depth[360, ::8]
        distance = np.minimum(np.linspace(0, _RANGE, 101)[:, None], ranges)
        forward = distance + 0.076
        across = distance * ((640 - np.arange(0, 1280, 8)) / _DEPTH) - 0.015
        columns = np.floor(
            40 + 10 * (x + forward * cos(angle) - across * sin(angle))
        )
        rows = np.floor(
            40 + 10 * (y + forward * sin(angle) + across * cos(angle))
        )
        inside = (
            (columns >= 0) & (columns < _SIDE) & (rows >= 0) & (rows < _SIDE)
        )
        return (columns + rows * _SIDE)[inside].astype(np.int64), (
            distance >= ranges
        )[inside]


@final
@dataclass(frozen=True)
class Survey:
    """Retain measured free space and depth returns between captures."""

    _cells: tuple[int, ...]

    def __call__(
        self, pose: Pose, images: tuple[npt.NDArray[np.uint8], _Depth]
    ) -> tuple[tuple[int, ...], _Marker]:
        """Project the depth scan and RGB observation through odometry."""
        image, depth = images
        indexes, occupied = _Rays(pose)(depth)
        cells = np.array(self._cells, dtype=np.int8)
        cells[indexes] = 0
        cells[indexes[occupied]] = 100
        return tuple(cells.tolist()), _Detection(_Position(pose, depth))(image)
