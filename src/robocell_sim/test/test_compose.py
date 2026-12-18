"""Tests for the ROS transport in the simulation container."""

from pathlib import Path

import yaml
from defusedxml import ElementTree
from hamcrest import assert_that, equal_to, has_item


def test_compose_requests_room_for_rgbd_bursts_without_kernel_changes() -> None:
    """Cyclone DDS can accept a lower host limit on the receive buffer."""
    compose = yaml.safe_load(
        (Path(__file__).parents[3] / "compose.yaml").read_text()
    )
    environment = dict(
        entry.split("=", 1)
        for entry in compose["services"]["dev"]["environment"]
    )
    assert_that(
        [
            setting.attrib
            for setting in ElementTree.fromstring(
                environment["CYCLONEDDS_URI"]
            ).findall("./Domain/Internal/SocketReceiveBufferSize")
        ],
        equal_to([{"max": "4MiB"}]),
        "the shared camera process did not request a larger receive buffer",
    )


def test_compose_enables_the_dds_camera_relay_by_default() -> None:
    """Compose enables the DDS camera relay by default."""
    compose = yaml.safe_load(
        (Path(__file__).parents[3] / "compose.yaml").read_text()
    )
    assert_that(
        compose["services"]["dev"]["environment"],
        has_item("ROBOCELL_CAMERA_RELAY=${ROBOCELL_CAMERA_RELAY:-true}"),
        "Compose did not enable the camera relay by default",
    )
