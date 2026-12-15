"""Tests for the shared navigation depth scan."""

from pathlib import Path

import pytest
from defusedxml import ElementTree
from hamcrest import assert_that, equal_to
from launch import LaunchContext
from launch.conditions import IfCondition
from launch.frontend.parse_substitution import parse_substitution
from launch.utilities import perform_substitutions


@pytest.mark.parametrize(
    ("mode", "interactive", "period"),
    [("mapping", "false", 0.034), ("follow", "false", 0.034), ("follow", "true", 0.068)],
)
@pytest.mark.parametrize("source", ["depth", "lidar"])
@pytest.mark.parametrize("relay", ["true", "false"])
def test_only_depth_launches_load_one_scanner_at_the_camera_period(
    mode: str, interactive: str, period: float, source: str, relay: str
) -> None:
    launch = ElementTree.parse(Path(__file__).parents[1] / f"launch/{mode}.launch.xml")
    context = LaunchContext()
    context.launch_configurations.update(
        scan_source=source, interactive_rgbd=interactive, camera_relay=relay
    )
    assert_that(
        [
            (
                include.find("./arg[@name='container']").attrib["value"],
                float(perform_substitutions(
                    context,
                    parse_substitution(include.find("./arg[@name='period']").attrib["value"]),
                )),
            )
            for include in launch.iter("include")
            if include.attrib["file"].endswith("/depth_scan.launch.xml")
            and IfCondition(parse_substitution(include.attrib["if"])).evaluate(context)
        ],
        equal_to([("/rgbd_container", period)] if source == "depth" else []),
        "the scanner was missing, duplicated or configured for the wrong mode",
    )


def test_depth_scan_keeps_the_navigation_projection_and_intra_process_delivery() -> None:
    launch = ElementTree.parse(Path(__file__).parents[1] / "launch/depth_scan.launch.xml")
    assert_that(
        [
            (
                {param.attrib["name"]: param.attrib["value"] for param in node.findall("param")},
                {remap.attrib["from"]: remap.attrib["to"] for remap in node.findall("remap")},
            )
            for node in launch.findall(
                "./load_composable_node[@target='$(var container)']"
                "/composable_node[@plugin='robocell_scan::Depth']"
                "/extra_arg[@name='use_intra_process_comms'][@value='true']/.."
            )
        ],
        equal_to([(
            {
                "use_sim_time": "true", "output_frame": "camera_depth_frame",
                "range_min": "0.45", "range_max": "4.25", "scan_height": "33",
                "scan_time": "$(var period)",
            },
            {
                "depth": "/camera/depth/image_raw",
                "depth_camera_info": "/camera/depth/camera_info",
                "scan": "/scan/depth",
            },
        )]),
        "the shared scanner lost its projection, topics or intra-process transport",
    )
