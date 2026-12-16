"""Resolve the ROS launch graph without starting processes or services."""

import os
from collections import Counter
from dataclasses import dataclass
from pathlib import Path
from typing import final

import pytest
from hamcrest import assert_that, equal_to, has_entries
from launch import LaunchContext
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.utilities import (
    normalize_to_list_of_substitutions,
    perform_substitutions,
    visit_all_entities_and_collect_futures,
)
from launch_ros.actions import LifecycleNode, LoadComposableNodes, Node
from launch_ros.actions.load_composable_nodes import (
    get_composable_node_load_request,
)
from launch_ros.descriptions import ComposableNode

from test.workshop import arguments


def _index(directory: Path, patch: pytest.MonkeyPatch) -> None:
    index = directory / "share/ament_index/resource_index/packages"
    index.mkdir(parents=True)
    (index / "robocell_sim").touch()
    (directory / "share/robocell_sim").symlink_to(
        Path(__file__).parents[1], target_is_directory=True
    )
    patch.setenv(
        "AMENT_PREFIX_PATH", f"{directory}:{os.environ['AMENT_PREFIX_PATH']}"
    )


@final
@dataclass(frozen=True)
class Graph:
    """Started executables, components and effective RTAB-Map string parameters."""

    nodes: list[str]
    parameters: dict[str, str]
    odometry: dict[str, str]


def _components(
    context: LaunchContext, descriptions: list[ComposableNode], graph: Graph
) -> None:
    for description in descriptions:
        request = get_composable_node_load_request(description, context)
        if request is None:
            continue
        graph.nodes.append(request.node_name)
        if request.node_name in {"rtabmap", "rgbd_odometry"}:
            target = (
                graph.parameters if request.node_name == "rtabmap" else graph.odometry
            )
            target.update(
                (param.name, param.value.string_value)
                for param in request.parameters
            )


@pytest.fixture
def graph(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> Graph:
    """Observe resolved launch actions without creating ROS processes."""
    _index(tmp_path, monkeypatch)
    result = Graph([], {}, {})
    initialize = LoadComposableNodes.__init__

    def process(node: Node, context: LaunchContext) -> None:
        result.nodes.append(
            perform_substitutions(
                context,
                normalize_to_list_of_substitutions(node.node_executable),
            )
        )

    def load(
        action: LoadComposableNodes,
        *,
        composable_node_descriptions: list[ComposableNode],
        **options: object,
    ) -> None:
        initialize(
            action,
            composable_node_descriptions=composable_node_descriptions,
            **options,
        )
        monkeypatch.setattr(
            action,
            "execute",
            lambda context: _components(
                context, composable_node_descriptions, result
            ),
        )

    monkeypatch.setattr(Node, "execute", process)
    monkeypatch.setattr(LifecycleNode, "execute", process)
    monkeypatch.setattr(LoadComposableNodes, "__init__", load)
    return result


def _visit(mode: str, options: dict[str, str]) -> None:
    context = LaunchContext()
    context.launch_configurations.update(options)
    source = AnyLaunchDescriptionSource(
        str(Path(__file__).parents[1] / "launch" / f"{mode}.launch.xml")
    )
    visit_all_entities_and_collect_futures(
        source.get_launch_description(context), context
    )


@pytest.mark.parametrize(
    ("mode", "options", "error"),
    [
        ("follow", {"localize": "true", "slam": "false"}, "slam"),
        ("follow", {"recover": "true", "slam": "false"}, "slam"),
        ("follow", {"localize": "true", "recover": "true"}, "recover"),
        ("workshop", {"recover": "true"}, "workshop"),
        ("workshop", {"slam": "true"}, "workshop"),
        ("mapping", {"slam": "false"}, "slam"),
        ("mapping", {"recover": "true", "localize": "true"}, "recover"),
    ],
)
def test_invalid_profiles_cannot_start_nodes(
    mode: str,
    options: dict[str, str],
    error: str,
    graph: Graph,
) -> None:
    """Reject the conflict before launching the simulator or a component."""
    with pytest.raises(RuntimeError, match=error):
        _visit(mode, options)
    assert_that(
        graph.nodes, equal_to([]), "a node started before profile validation"
    )


@pytest.mark.parametrize(
    ("profile", "expected"),
    [
        (("workshop", ""), (0, 0, 0, 0, 0)),
        (("mapping", "localize"), (1, 1, 1, 1, 0)),
        (("mapping", "recover"), (1, 1, 1, 1, 1)),
        (("cube", "localize"), (1, 1, 1, 1, 0)),
        (("mapping", ""), (1, 1, 1, 1, 0)),
        (("follow", ""), (1, 1, 0, 0, 0)),
        (("follow", "localize"), (1, 1, 1, 1, 0)),
        (("follow", "recover"), (1, 1, 1, 1, 1)),
        (("cube", ""), (1, 1, 1, 1, 0)),
        (("cube", "recover"), (1, 1, 1, 1, 1)),
    ],
)
def test_workshop_profiles_start_each_required_node_once(
    profile: tuple[str, str],
    tmp_path: Path,
    expected: tuple[int, ...],
    graph: Graph,
) -> None:
    """Feed the actual shell arguments into ROS to inspect the effective graph."""
    mode, _ = profile
    launch, options = arguments(tmp_path, *profile)
    _visit(launch, options)
    counts = Counter(graph.nodes)
    assert_that(
        (
            counts["main.py"],
            counts["lidar.py"],
            counts["depth_scan"],
            tuple(
                counts[name]
                for name in (
                    "component_container_mt",
                    "camera_relay",
                    "register_node",
                    "rtabmap",
                    "recover.py",
                )
            ),
        ),
        equal_to((1, 0, int(mode != "workshop"), expected)),
        f"the {mode} profile did not start the expected nodes in {graph.nodes}",
    )


@pytest.mark.parametrize("feature", ["localize", "recover"])
def test_disabling_the_relay_preserves_depth_registration(
    feature: str,
    graph: Graph,
) -> None:
    """Keep depth registration active when frames bypass the relay."""
    _visit("follow", {"camera_relay": "false", feature: "true"})
    assert_that(
        (
            graph.nodes.count("camera_relay"),
            graph.nodes.count("register_node"),
            graph.nodes.count("rtabmap"),
        ),
        equal_to((0, 1, 1)),
        "disabling the relay removed registration or RTAB-Map",
    )


@pytest.mark.parametrize(
    ("feature", "incremental"), [("localize", "false"), ("recover", "true")]
)
def test_follow_selects_the_requested_database_mode(
    feature: str,
    incremental: str,
    graph: Graph,
) -> None:
    """Use a fixed map for localization and keep mapping during recovery."""
    _visit("follow", {feature: "true"})
    assert_that(
        graph.parameters["Mem/IncrementalMemory"],
        equal_to(incremental),
        "RTAB-Map did not receive the selected database mode",
    )


def test_rgbd_odometry_tracks_multiscale_corners_between_depth_frames(
    graph: Graph,
) -> None:
    """Keep enough matches when the pallet hides the floor during retreat."""
    _visit("follow", {"slam": "true", "visual_fusion": "true"})
    assert_that(
        graph.odometry,
        has_entries(
            {
                "Odom/Strategy": "1",
                "Vis/CorType": "1",
                "Vis/FeatureType": "2",
                "FAST/Threshold": "7",
                "ORB/ScaleFactor": "1.2",
                "ORB/NLevels": "8",
                "Vis/EstimationType": "0",
                "Vis/InlierDistance": "0.015",
            }
        ),
        "RGB-D odometry did not use frame-to-frame optical flow with depth",
    )


@pytest.mark.parametrize("mode", ["workshop", "mapping", "follow"])
def test_ros_defaults_to_the_depth_camera(mode: str, graph: Graph) -> None:
    """The simulator starts without a separate range driver on every entry point."""
    _visit(mode, {})
    counts = Counter(graph.nodes)
    assert_that(
        (counts["lidar.py"], counts["depth_scan"], counts["rtabmap"]),
        equal_to((0, int(mode != "workshop"), int(mode == "mapping"))),
        f"the default {mode} graph did not use the camera alone for ranging",
    )


@pytest.mark.parametrize(
    ("mode", "distance", "planes"),
    [
        ("mapping", "0.05", "true"),
        ("planar", "0.1", "true"),
        ("localize", "0.2", "false"),
        ("recover", "0.2", "false"),
    ],
)
def test_depth_cloud_mapping_limits_correspondences_during_in_place_turns(
    mode: str, distance: str, planes: str, graph: Graph
) -> None:
    """Keep the wider point matching used to recover from large wheel drift."""
    options = {"depth_cloud": "false" if mode == "planar" else "true"}
    if mode in {"recover", "localize"}:
        options[mode] = "true"
    _visit("mapping", options)
    assert_that(
        (
            graph.parameters["Icp/MaxCorrespondenceDistance"],
            graph.parameters["Icp/PointToPlane"],
        ),
        equal_to((distance, planes)),
        f"the {mode} profile did not select the expected cloud registration",
    )


def test_cube_mapping_rejects_an_inconsistent_loop_after_home(
    tmp_path: Path, graph: Graph
) -> None:
    """A false closure after Home had a normalized error of 2.89."""
    launch, settings = arguments(tmp_path, "cube", "")
    _visit(launch, settings)
    assert_that(
        graph.parameters.get("RGBD/OptimizeMaxError"),
        equal_to("2.0"),
        "the cube profile did not bound the graph error after loop closure",
    )
