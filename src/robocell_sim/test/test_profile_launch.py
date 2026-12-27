"""Resolve the ROS launch graph without starting processes or services."""

import os
from collections import Counter
from pathlib import Path
from typing import TypedDict, final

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
from rclpy.context import Context
from rclpy.node import Node as Probe

from test import workshop


def arguments(
    directory: Path,
    mode: str,
    feature: str,
) -> tuple[str, dict[str, str]]:
    """Collect arguments including cube defaults and database selection."""
    capture = directory / "launch"
    database = directory / "map.db"
    if feature == "localize":
        database.write_bytes(b"map")
    environment = {
        **os.environ,
        "PATH": f"{workshop.commands(directory)}:{os.environ['PATH']}",
        "CAPTURE": str(capture),
        "ROBOCELL_MODE": mode,
        "ROBOCELL_LOCALIZE": str(feature == "localize").lower(),
        "ROBOCELL_RECOVER": str(feature == "recover").lower(),
        "ROBOCELL_RTABMAP_DATABASE": str(database),
    }
    workshop.run(environment)
    _, _, launch, *options = capture.read_text().splitlines()
    return launch.removesuffix(".launch.xml"), dict(
        argument.split(":=", 1) for argument in options
    )


def register(directory: Path, patch: pytest.MonkeyPatch) -> None:
    """Expose the source launch files in a temporary ament index."""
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
class Graph(TypedDict):
    """Executables and effective mapping parameters observed at launch."""

    nodes: list[str]
    parameters: dict[str, str]
    odometry: dict[str, str]


def record_components(
    context: LaunchContext, descriptions: list[ComposableNode], graph: Graph
) -> None:
    """Capture component names and mapping parameters."""
    for description in descriptions:
        request = get_composable_node_load_request(description, context)
        if request is None:
            continue
        graph["nodes"].append(request.node_name)
        if request.node_name in {"rtabmap", "rgbd_odometry"}:
            target = (
                graph["parameters"]
                if request.node_name == "rtabmap"
                else graph["odometry"]
            )
            target.update(
                (param.name, param.value.string_value)
                for param in request.parameters
            )


@pytest.fixture
def graph(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> Graph:
    """Observe resolved launch actions without creating ROS processes."""
    register(tmp_path, monkeypatch)
    result = Graph(nodes=[], parameters={}, odometry={})
    instrument(monkeypatch, result)
    return result


def instrument(monkeypatch: pytest.MonkeyPatch, result: Graph) -> None:
    """Capture nodes before ROS starts their processes."""
    initialize = LoadComposableNodes.__init__

    def process(node: Node, context: LaunchContext) -> None:
        result["nodes"].append(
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
            lambda context: record_components(
                context, composable_node_descriptions, result
            ),
        )

    monkeypatch.setattr(Node, "execute", process)
    monkeypatch.setattr(LifecycleNode, "execute", process)
    monkeypatch.setattr(LoadComposableNodes, "__init__", load)


def visit(mode: str, options: dict[str, str]) -> None:
    """Evaluate a profile with the specified launch arguments."""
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
        visit(mode, options)
    assert_that(
        graph["nodes"], equal_to([]), "node startup did not wait for validation"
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
    """Resolve the ROS graph using shell arguments."""
    mode, _ = profile
    launch, options = arguments(tmp_path, *profile)
    visit(launch, options)
    counts = Counter(graph["nodes"])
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
        f"{mode} did not start the expected nodes in {graph['nodes']}",
    )


@pytest.mark.parametrize("feature", ["localize", "recover"])
def test_disabling_the_relay_preserves_depth_registration(
    feature: str,
    graph: Graph,
) -> None:
    """Keep depth registration active when frames bypass the relay."""
    visit("follow", {"camera_relay": "false", feature: "true"})
    assert_that(
        (
            graph["nodes"].count("camera_relay"),
            graph["nodes"].count("register_node"),
            graph["nodes"].count("rtabmap"),
        ),
        equal_to((0, 1, 1)),
        "registration and RTAB-Map did not survive relay removal",
    )


@pytest.mark.parametrize(("partial", "charts"), [("false", 1), ("true", 0)])
def test_ideal_map_starts_prediction_without_a_mapper(
    graph: Graph, partial: str, charts: int
) -> None:
    """Keep the live detector and planner with only a fixed map transform."""
    visit(
        "follow",
        {
            "slam": "true",
            "full_map": "true",
            "partial_map": partial,
            "predictive": "true",
            "fake_target": "true",
        },
    )
    counts = Counter(graph["nodes"])
    assert_that(
        tuple(
            counts[name]
            for name in (
                "rtabmap",
                "rgbd_odometry",
                "static_transform_publisher",
                "aruco",
                "charted.py",
                "planner_server",
                "approached.py",
            )
        ),
        equal_to((0, 0, 1, 1, charts, 2, 1)),
        "The ideal map did not isolate the prediction graph",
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
    visit("follow", {feature: "true"})
    assert_that(
        graph["parameters"]["Mem/IncrementalMemory"],
        equal_to(incremental),
        "RTAB-Map did not receive the selected database mode",
    )


def test_rgbd_odometry_tracks_multiscale_corners_between_depth_frames(
    graph: Graph,
) -> None:
    """Keep enough matches when the pallet hides the floor during retreat."""
    visit("follow", {"slam": "true", "visual_fusion": "true"})
    assert_that(
        graph["odometry"],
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
    """Use the depth camera at every entry point."""
    visit(mode, {})
    counts = Counter(graph["nodes"])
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
    visit("mapping", options)
    assert_that(
        (
            graph["parameters"]["Icp/MaxCorrespondenceDistance"],
            graph["parameters"]["Icp/PointToPlane"],
        ),
        equal_to((distance, planes)),
        f"the {mode} profile did not select the expected cloud registration",
    )


def test_cube_mapping_rejects_an_inconsistent_loop_after_home(
    tmp_path: Path, graph: Graph
) -> None:
    """A false closure after Home had a normalized error of 2.89."""
    launch, settings = arguments(tmp_path, "cube", "")
    visit(launch, settings)
    assert_that(
        graph["parameters"].get("RGBD/OptimizeMaxError"),
        equal_to("2.0"),
        "the cube profile did not bound the graph error after loop closure",
    )


def test_recovery_cannot_start_a_disconnected_cloud_map(graph: Graph) -> None:
    """A local closure in an isolated graph erased 0.96 m of correction."""
    visit("follow", {"depth_cloud": "true", "recover": "true"})
    assert_that(
        graph["parameters"].get("Rtabmap/StartNewMapOnLoopClosure"),
        equal_to("true"),
        "mapping did not require a link to the recovered map",
    )


def test_recovery_rejects_inconsistent_cloud_links(graph: Graph) -> None:
    """A match with 18 inliers produced a 0.31 m translation error."""
    visit("follow", {"depth_cloud": "true", "recover": "true"})
    assert_that(
        graph["parameters"],
        has_entries({"Vis/EstimationType": "0", "Vis/InlierDistance": "0.015"}),
        "recovery did not check correspondence distances in both depth frames",
    )


def test_recovery_can_reopen_an_existing_cloud_map(graph: Graph) -> None:
    """A graph error ratio of 2.83 blocked a correct 249-inlier match at 2.0."""
    visit("follow", {"depth_cloud": "true", "recover": "true"})
    assert_that(
        graph["parameters"]["RGBD/OptimizeMaxError"],
        equal_to("3.0"),
        "recovery did not keep the original graph error limit for old maps",
    )


def test_recovery_detects_multiscale_cloud_features(graph: Graph) -> None:
    """The stored visual words yielded only 16 matches for a 17-inlier link."""
    visit("follow", {"depth_cloud": "true", "recover": "true"})
    assert_that(
        graph["parameters"],
        has_entries(
            {
                "RGBD/MaxOdomCacheSize": "0",
                "Kp/DetectorStrategy": "2",
                "Vis/FeatureType": "2",
                "ORB/ScaleFactor": "1.2",
                "ORB/NLevels": "8",
                "Vis/MinInliers": "17",
            }
        ),
        "recovery did not verify sparse loop closures with multiscale ORB",
    )


def test_recovery_rechecks_older_cloud_maps_with_current_features(
    graph: Graph,
) -> None:
    """An old map supplied too few matches with a different detector."""
    visit("follow", {"depth_cloud": "true", "recover": "true"})
    assert_that(
        graph["parameters"].get("RGBD/LoopClosureReextractFeatures"),
        equal_to("true"),
        "recovery did not recalculate features for the stored keyframe",
    )


@pytest.mark.parametrize(
    ("feature", "cloud", "limit"),
    [
        ("recover", "false", "3.0"),
        ("localize", "true", "3.0"),
        ("slam", "true", "2.0"),
    ],
)
def test_other_profiles_keep_their_graph_policy(
    feature: str, cloud: str, limit: str, graph: Graph
) -> None:
    """Only depth recovery needs to anchor a new mapping session."""
    visit("follow", {"depth_cloud": cloud, feature: "true"})
    assert_that(
        (
            graph["parameters"].get("RGBD/MaxOdomCacheSize"),
            graph["parameters"]["RGBD/OptimizeMaxError"],
            graph["parameters"].keys()
            & {
                "Kp/DetectorStrategy",
                "Vis/FeatureType",
                "Vis/EstimationType",
                "Vis/InlierDistance",
                "ORB/ScaleFactor",
                "ORB/NLevels",
                "Rtabmap/StartNewMapOnLoopClosure",
                "RGBD/LoopClosureReextractFeatures",
            },
        ),
        equal_to(("10", limit, set())),
        f"the {feature} profile did not retain its graph policy",
    )


def commands(
    patch: pytest.MonkeyPatch, directory: Path, options: dict[str, str]
) -> dict[str, list[str]]:
    """Stop after launch_ros expands node arguments in their actual order."""
    register(directory, patch)
    result: dict[str, list[str]] = {}

    def record(node: Node, context: LaunchContext) -> None:
        name = node.node_name.removeprefix(node.UNSPECIFIED_NODE_NAMESPACE)
        if name in {
            "/planner_server",
            "/bt_navigator",
            "/home/planner_server",
        }:
            result.setdefault(name, []).extend(
                perform_substitutions(context, arg) for arg in node.cmd[1:]
            )

    patch.setattr("launch.actions.ExecuteProcess.execute", record)
    patch.setattr(LoadComposableNodes, "execute", lambda *_: None)
    visit("follow", options)
    return result


@pytest.mark.parametrize("name", ["/planner_server", "/bt_navigator"])
def test_follow_loads_one_navigation_file_per_node(
    name: str, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Count resolved sources before ROS merges identical parameters."""
    args = commands(monkeypatch, tmp_path, {})[name]
    assert_that(
        args.count(str(tmp_path / "share/robocell_sim/config/follow.yaml")),
        equal_to(1),
        f"{name} did not receive exactly one default parameter file",
    )


def test_launch_overrides_navigation_without_reconfiguring_home(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Resolve conflicting YAML and launch settings through ROS itself."""
    config = tmp_path / "experiment.yaml"
    config.write_text(
        "planner_server:\n  ros__parameters:\n"
        "    expected_planner_frequency: 7.3\n"
        "bt_navigator:\n  ros__parameters:\n    global_frame: wrong\n"
        "    bt_loop_duration: 17\n"
        "    default_nav_to_pose_bt_xml: wrong.xml\n"
    )
    args = commands(
        monkeypatch,
        tmp_path,
        {"slam": "true", "nav_params": str(config), "follow_tree": "trial.xml"},
    )
    assert_that(
        (
            parameters(args["/planner_server"], "expected_planner_frequency"),
            parameters(
                args["/bt_navigator"],
                "global_frame",
                "bt_loop_duration",
                "default_nav_to_pose_bt_xml",
            ),
            args["/home/planner_server"].count(
                str(tmp_path / "share/robocell_sim/config/home.yaml")
            ),
            args["/home/planner_server"].count(str(config)),
        ),
        equal_to(((7.3,), ("map", 17, "trial.xml"), 1, 0)),
        "navigation overrides did not preserve the Home planner",
    )


def parameters(args: list[str], *names: str) -> tuple[object, ...]:
    """Read the effective values after ROS resolves the node command line."""
    with Context() as context:
        probe = Probe(
            "probe",
            context=context,
            cli_args=args,
            automatically_declare_parameters_from_overrides=True,
        )
        return tuple(probe.get_parameter(name).value for name in names)


def test_follow_defaults_to_odometry_and_the_bundled_tree(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """Keep the original planner and default frame when SLAM is off."""
    args = commands(monkeypatch, tmp_path, {})
    assert_that(
        (
            parameters(args["/planner_server"], "GridBased.tolerance"),
            parameters(
                args["/bt_navigator"],
                "global_frame",
                "default_nav_to_pose_bt_xml",
            ),
        ),
        equal_to(
            (
                (0.1,),
                (
                    "odom",
                    str(tmp_path / "share/robocell_sim/config/follow.xml"),
                ),
            )
        ),
        "navigation did not retain the default planner and behavior tree",
    )
