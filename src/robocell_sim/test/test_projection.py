"""Tests for reconstructing target positions from aligned RGB-D images."""

import numpy as np
import pytest
from hamcrest import assert_that, equal_to
from robocell_sim.robot.implementations.detection.missing_depth import (
    MissingDepthError,
)
from robocell_sim.robot.implementations.detection.projection import Projected


def test_projection_uses_the_marker_center_and_median_depth() -> None:
    """The projection reconstructs a metric position in the optical frame."""
    depth = np.full((83, 97), 1730, dtype=np.uint16)
    depth[31:37, 54:61:2] = 0
    assert_that(
        Projected((3, 3))(
            np.array([[52.0, 28.0], [62.5, 28.0], [62.5, 39.0], [52.0, 39.0]]),
            depth,
            np.array([[93.0, 0.0, 48.0], [0.0, 87.0, 41.0], [0.0, 0.0, 1.0]]),
        ),
        equal_to(
            ((57.25 - 48.0) * 1.73 / 93.0, (33.5 - 41.0) * 1.73 / 87.0, 1.73)
        ),
        "the projection did not reconstruct the calibrated marker position",
    )


def test_projection_rejects_a_marker_without_valid_depth() -> None:
    """A detected outline alone cannot provide a three-dimensional position."""
    with pytest.raises(MissingDepthError) as error:
        Projected((3, 3))(
            np.array([[12.0, 9.0], [22.0, 9.0], [22.0, 19.0], [12.0, 19.0]]),
            np.zeros((31, 37), dtype=np.uint16),
            np.array([[73.0, 0.0, 18.0], [0.0, 71.0, 15.0], [0.0, 0.0, 1.0]]),
        )
    assert_that(
        str(error.value),
        equal_to("Marker requires valid depth"),
        "the projection did not reject missing marker depth",
    )


def test_projection_erodes_the_polygon_but_keeps_edge_samples() -> None:
    """Projection erodes the polygon but keeps samples on the image edge."""
    depth = np.zeros((19, 37), dtype=np.uint16)
    depth[3:13, 9] = 900
    depth[7, 0] = 1261
    depth[8, 2] = 1732
    assert_that(
        Projected((3, 3))(
            np.array([[-2.0, 3.0], [9.0, 3.0], [9.0, 12.0], [-2.0, 12.0]]),
            depth,
            np.eye(3),
        )[2],
        equal_to(1.4965),
        "cropping did not preserve the median at the image edge",
    )


def test_projection_cannot_wrap_an_outside_marker_onto_the_opposite_edge() -> (
    None
):
    """Projection cannot wrap an outside marker onto the opposite edge."""
    with pytest.raises(MissingDepthError) as error:
        Projected((3, 3))(
            np.array([[-8.0, 5.0], [-2.0, 5.0], [-2.0, 16.0], [-8.0, 16.0]]),
            np.full((27, 38), 1945, dtype=np.uint16),
            np.eye(3),
        )
    assert_that(
        str(error.value),
        equal_to("Marker requires valid depth"),
        "the camera did not reject a marker outside the image",
    )
