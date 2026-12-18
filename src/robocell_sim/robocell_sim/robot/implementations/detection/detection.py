"""Locate configured ArUco markers in registered RGB-D images."""

from dataclasses import dataclass
from functools import partial
from typing import final, override

import cv2
import numpy as np
import numpy.typing as npt

from robocell_sim.robot.interfaces.detection import Detection, DetectionSource
from robocell_sim.robot.interfaces.projection import Projection


@final
@dataclass(frozen=True)
class Detected(DetectionSource):
    """Locate and outline a configured marker using calibrated depth."""

    _detector: cv2.aruco.ArucoDetector
    _identifier: int
    _projection: Projection

    @override
    def __call__(
        self,
        image: npt.NDArray[np.uint8],
        depth: npt.NDArray[np.uint16],
        matrix: npt.NDArray[np.float64],
    ) -> Detection:
        corners, identifiers, _ = self._detector.detectMarkers(image)
        matches = [
            (outline, identifier)
            for outline, identifier in zip(
                corners,
                ()
                if identifiers is None
                else np.asarray(identifiers).reshape(-1),
                strict=True,
            )
            if int(identifier) == self._identifier
        ]
        if not matches:
            error = "Configured marker was not detected"
            raise ValueError(error)
        outline, identifier = matches[0]
        position = self._projection(
            outline.reshape(4, 2).astype(np.float64), depth, matrix
        )
        return position, partial(_Preview(image, outline), int(identifier))


@final
@dataclass(frozen=True)
class _Preview:
    """Draw the selected outline only when the preview is requested."""

    _image: npt.NDArray[np.uint8]
    _outline: cv2.typing.MatLike

    def __call__(self, identifier: int) -> npt.NDArray[np.uint8]:
        """Draw one marker on a copy of the captured image."""
        preview = self._image.copy()
        cv2.aruco.drawDetectedMarkers(
            preview, [self._outline], np.array([identifier], dtype=np.int32)
        )
        return preview
