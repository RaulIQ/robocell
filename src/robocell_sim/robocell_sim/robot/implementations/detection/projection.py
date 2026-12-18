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
        region, offset = self.region(polygon, depth)
        valid = self.samples(region, polygon, offset)
        center = np.mean(corners, axis=0)
        distance = float(np.median(valid)) / 1000.0
        return (
            float((center[0] - matrix[0, 2]) * distance / matrix[0, 0]),
            float((center[1] - matrix[1, 2]) * distance / matrix[1, 1]),
            distance,
        )

    @override
    def region(
        self, polygon: npt.NDArray[np.int32], depth: npt.NDArray[np.uint16]
    ) -> tuple[npt.NDArray[np.uint16], tuple[int, int]]:
        """Crop depth to the visible marker and erosion margin."""
        x, y, width, height = cv2.boundingRect(polygon)
        rows, columns = self._erosion
        left, top = max(0, x - columns // 2), max(0, y - rows // 2)
        right = min(depth.shape[1], x + width + columns // 2)
        bottom = min(depth.shape[0], y + height + rows // 2)
        if right <= left or bottom <= top:
            error = "requires valid depth"
            raise MissingDepthError(error)
        return depth[top:bottom, left:right], (-left, -top)

    @override
    def samples(
        self,
        region: npt.NDArray[np.uint16],
        polygon: npt.NDArray[np.int32],
        offset: tuple[int, int],
    ) -> npt.NDArray[np.uint16]:
        """Keep valid depth samples within the eroded outline."""
        mask = np.zeros(region.shape, dtype=np.uint8)
        cv2.fillPoly(mask, [polygon], (1,), offset=offset)
        interior = cv2.erode(mask, np.ones(self._erosion, dtype=np.uint8))
        samples = region[interior != 0]
        valid = samples[samples != 0]
        if valid.size == 0:
            error = "requires valid depth"
            raise MissingDepthError(error)
        return np.asarray(valid, dtype=np.uint16)
