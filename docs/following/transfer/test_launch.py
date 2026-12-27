"""Sensor wiring for the paired MuJoCo experiment."""

from pathlib import Path
from typing import TYPE_CHECKING

import pytest
from defusedxml import ElementTree
from hamcrest import assert_that, equal_to
from launch import LaunchContext
from launch.frontend.parse_substitution import parse_substitution
from launch.substitutions import SubstitutionFailure
from launch.utilities import perform_substitutions

if TYPE_CHECKING:
    from xml.etree.ElementTree import ElementTree as Tree


def sensors() -> "Tree":
    """Load the sensor launch as shipped with the experiment."""
    return ElementTree.parse(Path(__file__).with_name("sensors.launch.xml"))


def production(name: str) -> "Tree":
    """Load the matching launch from the same source revision."""
    directory = Path(__file__).parents[3] / "src/robocell_sim/launch"
    return ElementTree.parse(directory / f"{name}.launch.xml")


def test_only_sensor_nodes_and_mapping_are_started() -> None:
    """The driver and policy run separately from the launch."""
    launch = sensors()
    assert_that(
        (
            sorted(node.attrib["exec"] for node in launch.findall(".//node")),
            sorted(
                node.attrib["plugin"]
                for node in launch.findall(".//composable_node")
            ),
            sorted(
                Path(node.attrib["file"]).name
                for node in launch.findall(".//include")
            ),
        ),
        equal_to(
            (
                [
                    "ekf_node",
                    "gyro.py",
                    "odometry.py",
                    "robot_state_publisher",
                    "slam_scan",
                    "visual_fusion.py",
                ],
                ["depth_image_proc::RegisterNode", "robocell_camera::Aruco"],
                ["depth_scan.launch.xml", "rtabmap.launch.xml"],
            ),
        ),
        "The trial did not isolate the sensor graph from command sources",
    )


def test_the_map_requires_an_explicit_path() -> None:
    """Every trial names its own file before launch."""
    assert_that(
        [
            arg.get("default")
            for arg in sensors().findall("./arg[@name='rtabmap_database']")
        ],
        equal_to([None]),
        "RTAB-Map did not require a separate database path",
    )


def test_the_map_cannot_reuse_an_old_database(tmp_path: Path) -> None:
    """Starting a fresh map cannot load a previous experiment."""
    path = tmp_path / "previous.db"
    path.touch()
    context = LaunchContext()
    context.launch_configurations["rtabmap_database"] = str(path)
    check = sensors().findall("./let[@name='check_database']")[0]
    with pytest.raises(SubstitutionFailure):
        perform_substitutions(
            context, parse_substitution(check.attrib["value"])
        )


def test_slam_receives_direct_streams_and_navigation_scans() -> None:
    """The graph combines the raw RGB-D input and a ten-hertz scan."""
    assert_that(
        {
            Path(include.attrib["file"]).name: {
                arg.attrib["name"]: arg.attrib["value"]
                for arg in include.findall("arg")
            }
            for include in sensors().findall("include")
        },
        equal_to(
            {
                "rtabmap.launch.xml": {
                    "rtabmap_database": "$(var rtabmap_database)",
                    "camera_relay": "false",
                    "register_depth": "false",
                    "scan_topic": "/scan/navigation",
                    "localize": "false",
                },
                "depth_scan.launch.xml": {
                    "container": "/rgbd_container",
                    "period": "0.1",
                },
            }
        ),
        "SLAM did not use the paired camera and scan schedule",
    )


@pytest.mark.parametrize(
    ("name", "selector"),
    [
        ("workshop", "node[@name='ekf_filter_node'][@if]"),
        ("workshop", "node[@exec='odometry.py']"),
        ("workshop", "node[@exec='robot_state_publisher']"),
        ("workshop", "node[@exec='visual_fusion.py']"),
        ("follow", "node[@exec='slam_scan']"),
        ("follow", ".//composable_node[@name='register_node']"),
    ],
)
def test_settings_match_the_follow_graph(name: str, selector: str) -> None:
    """Fusion, registration and scan settings follow the real launch."""
    reference = production(name).findall(selector)[0]
    current = sensors().findall(selector.removesuffix("[@if]"))[0]
    assert_that(
        [(child.tag, child.attrib) for child in current],
        equal_to([(child.tag, child.attrib) for child in reference]),
        "The sensor settings did not match the production launch",
    )


def test_aruco_profiles_marker_zero_in_odometry() -> None:
    """Capture stamps, IDs and coordinates match the trial interface."""
    assert_that(
        {
            param.attrib["name"]: param.attrib["value"]
            for param in sensors().findall(
                "./load_composable_node[@target='/rgbd_container']"
                "/composable_node[@name='aruco']/param"
            )
        },
        equal_to(
            {
                "profile": "true",
                "marker_id": "0",
                "target_frame": "odom",
                "use_sim_time": "true",
            }
        ),
        "ArUco did not profile the trial marker in the odometry frame",
    )
