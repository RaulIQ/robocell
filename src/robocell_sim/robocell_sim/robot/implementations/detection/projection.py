"""Metric target positions reconstructed from registered RGB-D images."""

from dataclasses import dataclass
from typing import final, override

import cv2
import numpy as np
import numpy.typing as npt

from robocell_sim.robot.implementations.detection.missing_depth import (
    MissingDepthError,
)
from robocell_sim.robot.interfaces.projection import Projection


@final
@dataclass(frozen=True)
class Projected(Projection):
    """Project a marker through the median depth of its eroded interior."""

    _erosion: tuple[int, int]

    @override
    def __call__(
        self,
        corners: npt.NDArray[np.float64],
        depth: npt.NDArray[np.uint16],
        matrix: npt.NDArray[np.float64],
    ) -> tuple[float, float, float]:
        polygon = np.rint(corners).astype(np.int32)
        x, y, width, height = cv2.boundingRect(polygon)
        rows, columns = self._erosion
        left, top = max(0, x - columns // 2), max(0, y - rows // 2)
        right = min(depth.shape[1], x + width + columns // 2)
        bottom = min(depth.shape[0], y + height + rows // 2)
        if right <= left or bottom <= top:
            raise MissingDepthError("requires valid depth")
        region = depth[top:bottom, left:right]
        mask = np.zeros(region.shape, dtype=np.uint8)
        cv2.fillPoly(mask, [polygon], (1,), offset=(-left, -top))
        interior = cv2.erode(mask, np.ones(self._erosion, dtype=np.uint8))
        samples = region[interior != 0]
        valid = samples[samples != 0]
        if valid.size == 0:
            error = "requires valid depth"
            raise MissingDepthError(error)
        center = np.mean(corners, axis=0)
        distance = float(np.median(valid)) / 1000.0
        return (
            float((center[0] - matrix[0, 2]) * distance / matrix[0, 0]),
            float((center[1] - matrix[1, 2]) * distance / matrix[1, 1]),
            distance,
        )
