"""Tests for the shared navigation depth scan."""

from pathlib import Path

import pytest
from defusedxml import ElementTree
from hamcrest import assert_that, equal_to
from launch import LaunchContext
from launch.frontend.parse_substitution import parse_substitution
from launch.utilities import perform_substitutions


@pytest.mark.parametrize(
    ("mode", "interactive", "period"),
    [
        ("mapping", "false", 0.034),
        ("follow", "false", 0.034),
        ("follow", "true", 0.068),
    ],
)
@pytest.mark.parametrize("relay", ["true", "false"])
def test_only_depth_launches_load_one_scanner_at_the_camera_period(
    mode: str, interactive: str, period: float, relay: str
) -> None:
    """Only depth launches load one scanner at the camera period."""
    launch = ElementTree.parse(
        Path(__file__).parents[1] / f"launch/{mode}.launch.xml"
    )
    context = LaunchContext()
    context.launch_configurations.update(
        interactive_rgbd=interactive, camera_relay=relay
    )
    assert_that(
        [
            (
                include.findall("./arg[@name='container']")[0].attrib["value"],
                float(
                    perform_substitutions(
                        context,
                        parse_substitution(
                            include.findall("./arg[@name='period']")[0].attrib[
                                "value"
                            ]
                        ),
                    )
                ),
            )
            for include in launch.iter("include")
            if include.attrib["file"].endswith("/depth_scan.launch.xml")
        ],
        equal_to([("/rgbd_container", period)]),
        "the mode did not select the expected scanner count",
    )


def test_depth_scan_keeps_projection_and_intra_process_delivery() -> None:
    """Depth scan keeps the navigation projection and intra process delivery."""
    launch = ElementTree.parse(
        Path(__file__).parents[1] / "launch/depth_scan.launch.xml"
    )
    assert_that(
        [
            (
                {
                    param.attrib["name"]: param.attrib["value"]
                    for param in node.findall("param")
                },
                {
                    remap.attrib["from"]: remap.attrib["to"]
                    for remap in node.findall("remap")
                },
            )
            for node in launch.findall(
                "./load_composable_node[@target='$(var container)']"
                "/composable_node[@plugin='robocell_scan::Depth']"
                "/extra_arg[@name='use_intra_process_comms'][@value='true']/.."
            )
        ],
        equal_to(
            [
                (
                    {
                        "use_sim_time": "true",
                        "output_frame": "camera_depth_frame",
                        "range_min": "0.45",
                        "range_max": "4.25",
                        "scan_height": "33",
                        "scan_time": "$(var period)",
                    },
                    {
                        "depth": "/camera/depth/image_raw",
                        "depth_camera_info": "/camera/depth/camera_info",
                        "scan": "/scan/depth",
                    },
                )
            ]
        ),
        "the scanner did not preserve projection, topics and transport",
    )
