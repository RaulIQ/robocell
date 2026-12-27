"""Tests for connecting target following to the workshop."""

from math import ceil, hypot, radians, tan
from pathlib import Path

import pytest
import yaml
from defusedxml import ElementTree
from hamcrest import assert_that, equal_to
from launch import LaunchContext
from launch.frontend.parse_substitution import parse_substitution
from launch.utilities import perform_substitutions
from robocell_sim.robot.implementations.following.revolution import (
    ACCELERATION,
    SPEED,
)
from robocell_sim.robot.implementations.following.sweep import RADIUS


def test_follow_sends_both_command_sources_through_the_mux() -> None:
    """Manual commands take priority over Nav2 before reaching the driver."""
    root = Path(__file__).parents[1]
    launch = ElementTree.parse(root / "launch/follow.launch.xml")
    config = yaml.safe_load((root / "config/follow.yaml").read_text())
    mux = config["twist_mux"]["ros__parameters"]
    assert_that(
        (
            [
                arg.get("value")
                for arg in launch.findall("./include/arg[@name='panel_topic']")
            ],
            [
                remap.get("to")
                for remap in launch.findall(
                    "./node[@name='controller_server']/remap[@from='cmd_vel']"
                )
            ],
            [
                remap.get("to")
                for remap in launch.findall(
                    "./node[@name='twist_mux']/remap[@from='cmd_vel_out']"
                )
            ],
            mux["topics"]["manual"]["priority"]
            > mux["topics"]["navigation"]["priority"],
            mux["use_stamped"],
            config["controller_server"]["ros__parameters"][
                "enable_stamped_cmd_vel"
            ],
        ),
        equal_to(
            (
                ["/cmd_vel_manual"],
                ["/cmd_vel_nav"],
                ["/cmd_vel"],
                True,
                False,
                False,
            )
        ),
        "following did not route manual and navigation commands safely",
    )


def test_shutdown_lock_cannot_expire_or_block_manual_stop() -> None:
    """Keep an unresolved shutdown locked even after the panel exits."""
    root = Path(__file__).parents[1]
    config = yaml.safe_load((root / "config/follow.yaml").read_text())
    mux = config["twist_mux"]["ros__parameters"]
    lock = mux["locks"]["shutdown"]
    assert_that(
        (
            lock["topic"],
            lock["timeout"],
            mux["topics"]["navigation"]["priority"]
            < lock["priority"]
            < mux["topics"]["manual"]["priority"],
        ),
        equal_to(("/navigation/inhibit", 0.0, True)),
        "shutdown did not inhibit navigation independently of manual Stop",
    )


def test_follow_drops_previous_goal_updates_when_restarted() -> None:
    """A fresh behavior tree starts with an empty GoalUpdater."""
    assert_that(
        yaml.safe_load(
            (Path(__file__).parents[1] / "config/follow.yaml").read_text()
        )["bt_navigator"]["ros__parameters"].get("always_reload_bt_xml"),
        equal_to(obj=True),
        "following did not reset its behavior tree for a new goal",
    )


def test_follow_forwards_the_cube_option_to_the_workshop() -> None:
    """The follow launch turns on the cube through mapping and workshop."""
    launch = Path(__file__).parents[1] / "launch"
    assert_that(
        [
            ElementTree.parse(launch / f"{name}.launch.xml").find(
                path + "[@name='fake_target'][@value='$(var fake_target)']"
            )
            is not None
            for name, path in (
                ("follow", "./include/arg"),
                ("mapping", "./include/arg"),
                ("workshop", "./node[@exec='main.py']/param"),
                ("workshop", "./node[@exec='panel.py']/param"),
            )
        ],
        equal_to([True, True, True, True]),
        "the follow launch did not enable both ends of cube control",
    )


def test_follow_forwards_reproducible_scenario_options() -> None:
    """Forward noise, target poses, obstacle poses and time bounds."""
    launch = ElementTree.parse(
        Path(__file__).parents[1] / "launch/follow.launch.xml"
    )
    assert_that(
        {
            arg.get("name"): arg.get("value")
            for arg in launch.findall("./include/arg")
            if arg.get("name")
            in {
                "fake_obstacle",
                "target_height",
                "obstacle_spawn",
                "seed",
                "duration",
                "target_spawn",
                "robot_yaw",
                "landmarks",
            }
        },
        equal_to(
            {
                "fake_obstacle": "$(var fake_obstacle)",
                "target_height": "$(var target_height)",
                "obstacle_spawn": "$(var obstacle_spawn)",
                "seed": "$(var seed)",
                "duration": "$(var duration)",
                "target_spawn": "$(var target_spawn)",
                "robot_yaw": "$(var robot_yaw)",
                "landmarks": "$(var landmarks)",
            }
        ),
        "the follow launch did not forward reproducible scenario options",
    )


def test_follow_uses_direct_control_without_bus_arguments() -> None:
    """The scenario runner can use the default simulator control."""
    assert_that(
        {
            arg.get("name")
            for arg in ElementTree.parse(
                Path(__file__).parents[1] / "launch/follow.launch.xml"
            ).iter("arg")
            if arg.get("name", "").startswith("can_")
        },
        equal_to(set()),
        "Follow did not remove the obsolete bus arguments",
    )


def test_follow_view_displays_the_cube_marker() -> None:
    """The map displays the simulated cube whenever its marker arrives."""
    config = yaml.safe_load(
        (Path(__file__).parents[1] / "rviz/follow.rviz").read_text()
    )
    assert_that(
        [
            (display["Enabled"], display["Topic"]["Value"])
            for display in config["Visualization Manager"]["Displays"]
            if display["Class"] == "rviz_default_plugins/Marker"
            and display["Name"] == "Follow cube"
        ],
        equal_to([(True, "/cube/marker")]),
        "RViz did not display the simulated cube marker",
    )


def test_follow_launch_connects_both_costmaps_to_the_selected_scan() -> None:
    """The planner and controller both remap the configured scan topic."""
    root = ElementTree.parse(
        Path(__file__).parents[1] / "launch/follow.launch.xml"
    )
    assert_that(
        [
            root.find(f"./node[@name='{name}']/remap[@from='/scan']")
            is not None
            for name in ("planner_server", "controller_server")
        ],
        equal_to([True, True]),
        "the selected scan did not reach both Nav2 costmaps",
    )


def test_follow_costmaps_accept_scan_points_above_the_floor() -> None:
    """Both observation sources allow the D415 scan plane above the floor."""
    config = yaml.safe_load(
        (Path(__file__).parents[1] / "config/follow.yaml").read_text()
    )
    assert_that(
        [
            config[name][name]["ros__parameters"][layer]["scan"].get(
                "max_obstacle_height"
            )
            for name in ("local_costmap", "global_costmap")
            for layer in ("visibility", "obstacle_layer")
        ],
        equal_to([0.2] * 4),
        "the costmap sources did not accept above-floor camera observations",
    )


@pytest.mark.parametrize(
    ("localize", "recover", "expected"),
    [
        ("true", "false", "true"),
        ("false", "true", "true"),
        ("false", "false", "false"),
    ],
)
def test_follow_starts_slam_for_depth_localization_or_recovery(
    localize: str,
    recover: str,
    expected: str,
) -> None:
    """Follow starts SLAM for depth localization or recovery."""
    launch = ElementTree.parse(
        Path(__file__).parents[1] / "launch/follow.launch.xml"
    )
    context = LaunchContext()
    context.launch_configurations.update(localize=localize, recover=recover)
    context.launch_configurations["slam"] = perform_substitutions(
        context,
        parse_substitution(
            launch.findall("./arg[@name='slam']")[0].attrib["default"]
        ),
    )
    group = launch.findall(
        "./group/include[@file='$(find-pkg-share robocell_sim)"
        "/launch/rtabmap.launch.xml']/.."
    )[0]
    assert_that(
        perform_substitutions(context, parse_substitution(group.attrib["if"])),
        equal_to(expected),
        "the SLAM group did not match the requested follow profile",
    )


def test_follow_starts_without_a_mapping_process() -> None:
    """Following starts the workshop directly without a SLAM transform."""
    launch = ElementTree.parse(
        Path(__file__).parents[1] / "launch/follow.launch.xml"
    )
    assert_that(
        launch.findall("./include")[0].get("file"),
        equal_to("$(find-pkg-share robocell_sim)/launch/workshop.launch.xml"),
        "following did not remove its mapping dependency",
    )


def test_follow_uses_rolling_windows_in_odometry() -> None:
    """Neither navigation costmap needs a static map."""
    config = yaml.safe_load(
        (Path(__file__).parents[1] / "config/follow.yaml").read_text()
    )
    assert_that(
        [
            (
                config[name][name]["ros__parameters"]["global_frame"],
                config[name][name]["ros__parameters"].get("rolling_window"),
                config[name][name]["ros__parameters"]["plugins"],
            )
            for name in ("global_costmap", "local_costmap")
        ],
        equal_to(
            [
                (
                    "odom",
                    True,
                    ["visibility", "obstacle_layer", "inflation_layer"],
                )
            ]
            * 2
        ),
        "following did not use rolling costmaps independent of a static map",
    )


def test_follow_uses_mppi_for_differential_drive() -> None:
    """The controller samples trajectories for a differential drive."""
    config = yaml.safe_load(
        (Path(__file__).parents[1] / "config/follow.yaml").read_text()
    )
    assert_that(
        (
            config["controller_server"]["ros__parameters"]["FollowPath"][
                "plugin"
            ],
            config["controller_server"]["ros__parameters"]["FollowPath"].get(
                "motion_model"
            ),
        ),
        equal_to(("nav2_mppi_controller::MPPIController", "DiffDrive")),
        "following did not use differential-drive MPPI",
    )


def test_cube_enables_target_scoring_inside_mppi() -> None:
    """Cube mode scores camera alignment alongside collision checks."""
    root = Path(__file__).parents[1]
    config = yaml.safe_load((root / "config/follow.yaml").read_text())
    launch = ElementTree.parse(root / "launch/follow.launch.xml")
    critics = config["controller_server"]["ros__parameters"]["FollowPath"][
        "critics"
    ]
    assert_that(
        (
            [
                critic
                for critic in critics
                if critic in {"CostCritic", "TargetCritic"}
            ],
            [
                param.get("value")
                for param in launch.findall(
                    "./node[@name='controller_server']/param"
                    "[@name='FollowPath.TargetCritic.enabled']"
                )
            ],
            launch.findall(
                "./node[@name='controller_server']/param"
                "[@name='FollowPath.CostCritic.consider_footprint']"
            )[0].get("value"),
        ),
        equal_to(
            (
                ["CostCritic", "TargetCritic"],
                ["$(var fake_target)"],
                "$(var fake_target)",
            )
        ),
        "the cube did not enable target scoring alongside collision checks",
    )


def test_follow_view_shows_navigation_costs_and_paths() -> None:
    """The navigation view shows current costs instead of a SLAM map."""
    config = yaml.safe_load(
        (Path(__file__).parents[1] / "rviz/follow.rviz").read_text()
    )
    assert_that(
        (
            config["Visualization Manager"]["Global Options"]["Fixed Frame"],
            [
                display["Topic"]["Value"]
                for display in config["Visualization Manager"]["Displays"]
                if display["Class"] == "rviz_default_plugins/Map"
            ],
        ),
        equal_to(
            ("odom", ["/global_costmap/costmap", "/local_costmap/costmap"])
        ),
        "the navigation view did not display rolling costs in odometry",
    )


def test_follow_displays_a_live_depth_cloud_without_mapping() -> None:
    """A depth projection supplies the RViz cloud without a SLAM process."""
    root = Path(__file__).parents[1]
    launch = ElementTree.parse(root / "launch/follow.launch.xml")
    config = yaml.safe_load((root / "rviz/follow.rviz").read_text())
    assert_that(
        (
            launch.find(".//composable_node[@name='point_cloud_xyz_node']")
            is not None,
            [
                (display["Topic"]["Value"], display["Decay Time"])
                for display in config["Visualization Manager"]["Displays"]
                if display["Class"] == "rviz_default_plugins/PointCloud2"
            ],
        ),
        equal_to((True, [("/camera/depth/points", 0)])),
        "the follow view did not show a live depth cloud without mapping",
    )


def test_follow_view_keeps_the_scene_fixed_while_the_robot_follows() -> None:
    """The odometry grid stays fixed as objects move."""
    config = yaml.safe_load(
        (Path(__file__).parents[1] / "rviz/follow.rviz").read_text()
    )
    assert_that(
        config["Visualization Manager"]["Views"]["Current"]["Target Frame"],
        equal_to("odom"),
        "the follow view did not anchor object motion to the stationary scene",
    )


def test_follow_installs_depth_preview_dependencies() -> None:
    """The development image provides the nodes used by the depth preview."""
    dockerfile = (Path(__file__).parents[3] / "docker/Dockerfile").read_text()
    assert_that(
        [
            f"ros-jazzy-{package}" in dockerfile
            for package in ("image-proc", "depth-image-proc")
        ],
        equal_to([True, True]),
        "the follow image did not install depth preview dependencies",
    )


def test_follow_decimates_only_the_display_cloud() -> None:
    """The cloud uses a smaller image while navigation keeps raw depth."""
    launch = ElementTree.parse(
        Path(__file__).parents[1] / "launch/follow.launch.xml"
    )
    assert_that(
        (
            [
                param.get("value")
                for param in launch.findall(
                    ".//composable_node[@name='depth_preview']/param"
                    "[@name='decimation_x']"
                )
            ],
            [
                param.get("value")
                for param in launch.findall(
                    ".//composable_node[@name='depth_preview']/param"
                    "[@name='decimation_y']"
                )
            ],
            launch.findall(
                ".//composable_node[@name='point_cloud_xyz_node']"
                "/remap[@from='image_rect']"
            )[0].get("to"),
            ElementTree.parse(
                Path(__file__).parents[1] / "launch/depth_scan.launch.xml"
            )
            .findall(
                ".//composable_node[@plugin='robocell_scan::Depth']"
                "/remap[@from='depth']"
            )[0]
            .get("to"),
        ),
        equal_to(
            (
                ["4"],
                ["4"],
                "/camera/depth/preview/image_raw",
                "/camera/depth/image_raw",
            )
        ),
        "the cloud did not reduce display traffic independently of navigation",
    )


def test_follow_observes_aruco_instead_of_ground_truth() -> None:
    """The cube launch registers depth and supplies only visual target poses."""
    root = Path(__file__).parents[1]
    launch = ElementTree.parse(root / "launch/follow.launch.xml")
    assert_that(
        (
            launch.findall("./include/arg[@name='target_topic']")[0].get(
                "value"
            ),
            [
                remap.get("to")
                for remap in launch.findall(
                    ".//composable_node[@name='register_node']/remap"
                )
                if remap.get("from") in {"depth/image_rect", "rgb/camera_info"}
            ],
            launch.findall(
                ".//composable_node[@name='aruco']/param[@name='marker_id']"
            )[0].get("value"),
        ),
        equal_to(
            (
                "/target/ground_truth",
                ["/camera/depth/image_raw", "/camera/camera_info"],
                "$(var marker_id)",
            )
        ),
        "the follow launch did not use ArUco observations",
    )


def test_follow_displays_camera_detection_beside_ground_truth() -> None:
    """RViz shows the annotated image and separates camera and true markers."""
    config = yaml.safe_load(
        (Path(__file__).parents[1] / "rviz/follow.rviz").read_text()
    )
    displays = config["Visualization Manager"]["Displays"]
    assert_that(
        (
            [
                display["Topic"]["Value"]
                for display in displays
                if display["Class"] == "rviz_default_plugins/Image"
            ],
            [
                display["Topic"]["Value"]
                for display in displays
                if display["Class"] == "rviz_default_plugins/Marker"
            ],
        ),
        equal_to(
            (
                [
                    "/camera/image_raw",
                    "/camera/depth/image_raw",
                    "/camera/aruco/image_raw",
                ],
                ["/cube/marker", "/target/marker"],
            )
        ),
        "RViz did not display the camera detection beside ground truth",
    )


def test_follow_slam_does_not_change_navigation_frames() -> None:
    """SLAM maps in the background while Nav2 keeps rolling odometry frames."""
    root = Path(__file__).parents[1]
    launch = (root / "launch/follow.launch.xml").read_text()
    config = yaml.safe_load((root / "config/follow.yaml").read_text())
    assert_that(
        (
            "follow_slam.yaml" in launch,
            [
                (
                    config[name][name]["ros__parameters"]["global_frame"],
                    config[name][name]["ros__parameters"]["rolling_window"],
                )
                for name in ("global_costmap", "local_costmap")
            ],
        ),
        equal_to((False, [("odom", True), ("odom", True)])),
        "SLAM did not preserve the rolling navigation frames",
    )


def test_follow_opens_a_separate_map_window_only_with_rviz() -> None:
    """SLAM gets its own map view without changing the follow view."""
    root = Path(__file__).parents[1]
    launch = ElementTree.parse(root / "launch/follow.launch.xml")
    config = yaml.safe_load((root / "rviz/mapping.rviz").read_text())
    assert_that(
        (
            [
                (
                    node.get("name"),
                    node.get("if"),
                    node.get("args"),
                )
                for node in launch.findall("./group/node[@name='map_view']")
            ],
            config["Visualization Manager"]["Global Options"]["Fixed Frame"],
        ),
        equal_to(
            (
                [
                    (
                        "map_view",
                        "$(var rviz)",
                        "-d $(find-pkg-share robocell_sim)/rviz/mapping.rviz",
                    )
                ],
                "map",
            )
        ),
        "the SLAM map did not get a separate optional RViz window",
    )


def test_home_tree_does_not_replace_home_with_aruco() -> None:
    """The home behavior tree plans only to the requested home pose."""
    tree = ElementTree.parse(Path(__file__).parents[1] / "config/home.xml")
    assert_that(
        (
            tree.find(".//GoalUpdater") is None,
            tree.findall(".//FollowPath")[0].get("controller_id"),
        ),
        equal_to((True, "HomePath")),
        "the home goal did not survive a marker update",
    )


def test_home_controller_rotates_toward_the_path() -> None:
    """The Home controller can start with a path behind the robot."""
    config = yaml.safe_load(
        (Path(__file__).parents[1] / "config/follow.yaml").read_text()
    )
    controller = config["controller_server"]["ros__parameters"]
    assert_that(
        (
            controller["HomePath"]["plugin"],
            controller["HomePath"].get("use_rotate_to_heading"),
            controller["HomePath"].get("use_collision_detection"),
        ),
        equal_to(
            (
                "nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController",
                True,
                True,
            )
        ),
        "the home controller cannot rotate to its path with collision checking",
    )


def test_follow_can_start_slam_on_the_adapted_scan() -> None:
    """Optional SLAM consumes the existing time-aligned scan stream."""
    launch = ElementTree.parse(
        Path(__file__).parents[1] / "launch/follow.launch.xml"
    )
    assert_that(
        [
            (group.get("if"), remap.attrib, include.get("file"))
            for group in launch.findall("./group")
            for remap in group.findall("./set_remap")
            for include in group.findall("./include")
        ],
        equal_to(
            [
                (
                    "$(var slam)",
                    {"from": "/scan/slam", "to": "/scan/navigation"},
                    (
                        "$(find-pkg-share robocell_sim)/launch"
                        "/rtabmap.launch.xml"
                    ),
                )
            ]
        ),
        "follow did not wire optional SLAM to the adapted scan",
    )


def test_cube_follow_requests_native_rgb_resolution() -> None:
    """The simulated cube uses the camera's full RGB resolution."""
    launch = ElementTree.parse(
        Path(__file__).parents[1] / "launch/follow.launch.xml"
    )
    context = LaunchContext()
    context.launch_configurations["fake_target"] = "true"
    value = launch.findall("./include/arg[@name='rgb_decimation']")[0].attrib[
        "value"
    ]
    assert_that(
        perform_substitutions(context, parse_substitution(value)),
        equal_to("1"),
        "cube follow did not preserve the native RGB resolution",
    )


def blind_zone(root: Path, cell: float) -> float:
    """Cover the outer depth ray and one cell diagonal of grid rounding."""
    scan = ElementTree.parse(root / "launch/depth_scan.launch.xml")
    depth = float(
        scan.findall(".//param[@name='range_min']")[0].attrib["value"]
    )
    camera = ElementTree.parse(root / "models/waffle_pi/waffle_pi.xml").findall(
        ".//camera[@name='camera_depth']"
    )[0]
    width, height = map(int, camera.attrib["resolution"].split())
    side = width / height * tan(radians(float(camera.attrib["fovy"])) / 2)
    return ceil(hypot(depth, depth * side) / cell + hypot(1, 1)) * cell


@pytest.mark.parametrize("name", ["global_costmap", "local_costmap"])
def test_clearing_rays_preserve_hits_inside_the_depth_blind_zone(
    name: str,
) -> None:
    """The visibility layer clears up to the obstacle layer's near limit."""
    root = Path(__file__).parents[1]
    config = yaml.safe_load((root / "config/follow.yaml").read_text())
    grid = config[name][name]["ros__parameters"]
    radius = blind_zone(root, grid["resolution"])
    rays = grid["visibility"]["scan"]
    assert_that(
        (
            rays["clearing"],
            rays["marking"],
            rays["raytrace_max_range"],
            grid["obstacle_layer"]["scan"]["raytrace_min_range"],
            grid["obstacle_layer"]["floor"]["raytrace_min_range"],
        ),
        equal_to((True, False, radius, radius, radius)),
        "The free rays did not meet the protected camera range",
    )


def test_follow_uses_observed_floor_to_clear_both_costmaps() -> None:
    """Use floor returns for clearing without marking them as obstacles."""
    config = yaml.safe_load(
        (Path(__file__).parents[1] / "config/follow.yaml").read_text()
    )
    layers = [
        config[name][name]["ros__parameters"]["obstacle_layer"]
        for name in ("global_costmap", "local_costmap")
    ]
    assert_that(
        [
            (layer.get("observation_sources"), layer.get("floor"))
            for layer in layers
        ],
        equal_to(
            [
                (
                    "scan floor",
                    {
                        "topic": "/camera/depth/points",
                        "data_type": "PointCloud2",
                        "min_obstacle_height": -0.05,
                        "max_obstacle_height": 0.05,
                        "marking": False,
                        "clearing": True,
                        "raytrace_min_range": 0.65,
                        "raytrace_max_range": 4.25,
                    },
                )
            ]
            * 2
        ),
        "the rolling costmaps did not use a clearing-only floor source",
    )


def test_home_tracks_the_plan_until_the_controller_finishes() -> None:
    """Home replans alongside a single path-tracking action."""
    tree = ElementTree.parse(Path(__file__).parents[1] / "config/home.xml")
    assert_that(
        [node.tag for node in tree.findall(".//PipelineSequence/*")],
        equal_to(["RateController", "FollowPath"]),
        "Home did not keep the active turn or tracking action",
    )


def test_follow_guides_approach_goals_with_the_slam_map() -> None:
    """The approach node receives the switch that enables map frontiers."""
    launch = ElementTree.parse(
        Path(__file__).parents[1] / "launch/follow.launch.xml"
    )
    assert_that(
        [
            param.get("value")
            for param in launch.findall(
                "./node[@exec='approached.py']/param[@name='slam']"
            )
        ],
        equal_to(["$(var slam)"]),
        "the approach node did not receive the map-frontier switch",
    )


def test_home_plans_against_the_accumulated_slam_map() -> None:
    """Home uses the SLAM planner while Follow retains the default planner."""
    root = Path(__file__).parents[1]
    home = ElementTree.parse(root / "config/home.xml")
    follow = ElementTree.parse(root / "config/follow.xml")
    config = yaml.safe_load((root / "config/home.yaml").read_text())
    grid = config["/home/global_costmap/global_costmap"]["ros__parameters"]
    assert_that(
        (
            home.findall(".//ComputePathToPose")[0].get("server_name"),
            follow.findall(".//ComputePathToPose")[0].get("server_name"),
            grid["global_frame"],
            grid["rolling_window"],
            grid["static_layer"]["map_topic"],
        ),
        equal_to(
            ("/home/compute_path_to_pose", None, "map", False, "/home/map")
        ),
        "home and follow do not use independent planners",
    )


def test_follow_launch_passes_rtabmap_arguments_to_slam() -> None:
    """Cube mode forwards the database and recovery switches."""
    launch = ElementTree.parse(
        Path(__file__).parents[1] / "launch/follow.launch.xml"
    )
    assert_that(
        {
            argument.get("name"): argument.get("value")
            for argument in launch.findall("./group/include/arg")
            if argument.get("name")
            in {"localize", "recover", "rtabmap_database", "scan_topic"}
        },
        equal_to(
            {
                "localize": "$(var localize)",
                "recover": "$(var recover)",
                "rtabmap_database": "$(var rtabmap_database)",
                "scan_topic": "/scan/navigation",
            }
        ),
        "cube mode did not forward the RTAB-Map settings",
    )


def test_home_can_back_up_once_after_a_recoverable_planning_failure() -> None:
    """Check the guarded escape from an inflated start near the pallet."""
    root = Path(__file__).parents[1]
    tree = ElementTree.parse(root / "config/home.xml")
    recovery = tree.findall(".//ForceSuccess/Sequence/*")
    config = yaml.safe_load((root / "config/follow.yaml").read_text())
    server = config["behavior_server"]["ros__parameters"]
    launch = ElementTree.parse(root / "launch/follow.launch.xml")
    assert_that(
        (
            [item.tag for item in recovery],
            [item.attrib for item in tree.findall(".//RunOnce/BackUp")],
            server["behavior_plugins"],
            [
                item.get("to")
                for item in launch.findall(
                    "./node[@name='behavior_server']/remap[@from='cmd_vel']"
                )
            ],
        ),
        equal_to(
            (
                ["WouldAPlannerRecoveryHelp", "RunOnce"],
                [
                    {
                        "backup_dist": "-0.15",
                        "backup_speed": "0.06",
                        "time_allowance": "5.0",
                    }
                ],
                ["wait", "backup", "spin"],
                ["/cmd_vel_nav"],
            )
        ),
        "Home cannot perform a single guarded backup through the "
        "navigation mux",
    )


def test_follow_enables_camera_and_control_probes_only_when_profiling() -> None:
    """A profile needs the DDS clock, camera observation and MPPI input."""
    launch = ElementTree.parse(
        Path(__file__).parents[1] / "launch/follow.launch.xml"
    )
    assert_that(
        (
            [
                arg.get("default")
                for arg in launch.findall("./arg[@name='profile']")
            ],
            [
                (node.get("name"), param.get("name"))
                for node in launch.iter()
                for param in node.findall("./param[@value='$(var profile)']")
            ],
        ),
        equal_to(
            (
                ["false"],
                [
                    ("camera_relay", "profile"),
                    ("aruco", "profile"),
                    ("controller_server", "FollowPath.TargetCritic.profile"),
                ],
            )
        ),
        "the launch did not opt all probes into the same profile",
    )


def test_follow_composes_the_camera_pipeline_in_the_rgbd_container() -> None:
    """Both branches of the image pipeline use intra-process delivery."""
    launch = ElementTree.parse(
        Path(__file__).parents[1] / "launch/follow.launch.xml"
    )
    assert_that(
        sorted(
            node.attrib["plugin"]
            for node in launch.findall(
                "./load_composable_node[@target='/rgbd_container']"
                "/composable_node"
                "/extra_arg[@name='use_intra_process_comms'][@value='true']/.."
            )
        ),
        equal_to(
            [
                "depth_image_proc::PointCloudXyzNode",
                "depth_image_proc::RegisterNode",
                "image_proc::CropDecimateNode",
                "robocell_camera::Aruco",
            ]
        ),
        "the image components did not share the RGB-D container",
    )


@pytest.mark.parametrize("cube", ["true", "false"])
def test_follow_registers_depth_once_during_depth_slam(cube: str) -> None:
    """The cube and RTAB-Map must never both register the same image."""
    root = Path(__file__).parents[1] / "launch"
    launch = ElementTree.parse(root / "follow.launch.xml")
    mapping = ElementTree.parse(root / "rtabmap.launch.xml")
    context = LaunchContext()
    context.launch_configurations["fake_target"] = cube
    context.launch_configurations["register_depth"] = perform_substitutions(
        context,
        parse_substitution(
            launch.findall(".//arg[@name='register_depth']")[0].attrib["value"]
        ),
    )
    assert_that(
        sum(
            perform_substitutions(
                context, parse_substitution(node.attrib["if"])
            ).lower()
            == "true"
            for tree in (launch, mapping)
            for node in tree.findall(
                ".//composable_node[@plugin='depth_image_proc::RegisterNode']"
            )
        ),
        equal_to(1),
        "the camera did not have exactly one registration publisher",
    )


def test_prediction_requires_an_explicit_slam_launch() -> None:
    """Keep normal Search and non-SLAM launches unchanged."""
    launch = ElementTree.parse(
        Path(__file__).parents[1] / "launch/follow.launch.xml"
    )
    assert_that(
        (
            [
                item.get("default")
                for item in launch.findall("./arg[@name='predictive']")
            ],
            [
                item.get("value")
                for item in launch.findall(
                    "./node[@exec='approached.py']/param[@name='predictive']"
                )
            ],
        ),
        equal_to((["false"], ["$(and $(var slam) $(var predictive))"])),
        "Launch did not restrict predictive recovery to opt-in SLAM",
    )


def test_spin_cancellation_cannot_override_shutdown_or_manual_commands() -> (
    None
):
    """A refused cancellation must mask only navigation until release."""
    root = Path(__file__).parents[1]
    config = yaml.safe_load((root / "config/follow.yaml").read_text())
    mux = config["twist_mux"]["ros__parameters"]
    lock = mux["locks"]["spin"]
    assert_that(
        (
            lock["topic"],
            lock["timeout"],
            mux["topics"]["navigation"]["priority"]
            < lock["priority"]
            < mux["topics"]["manual"]["priority"],
        ),
        equal_to(("/navigation/spin_inhibit", 0.0, True)),
        "The independent Spin lock did not preserve manual priority",
    )


def test_spin_clearance_and_budget_match_the_behavior_server() -> None:
    """Track changes to footprint dimensions, padding and rotation limits."""
    root = Path(__file__).parents[1]
    config = yaml.safe_load((root / "config/follow.yaml").read_text())
    server = config["behavior_server"]["ros__parameters"]
    grid = config["local_costmap"]["local_costmap"]["ros__parameters"]
    padding = grid["footprint_padding"]
    radius = max(
        hypot(abs(x) + padding, abs(y) + padding)
        for x, y in yaml.safe_load(grid["footprint"])
    )
    assert_that(
        (server["max_rotational_vel"], server["rotational_acc_lim"], radius),
        equal_to((SPEED, ACCELERATION, RADIUS)),
        "The preflight check did not match the configured base and Spin limits",
    )
