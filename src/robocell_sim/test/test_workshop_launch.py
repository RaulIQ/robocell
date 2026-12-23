"""Tests for the launch file of the workshop."""

import math
from pathlib import Path
from typing import TYPE_CHECKING

import pytest
from defusedxml import ElementTree
from hamcrest import assert_that, close_to, equal_to
from launch import LaunchContext
from launch.conditions import IfCondition
from launch.frontend.parse_substitution import parse_substitution
from launch.utilities import perform_substitutions

if TYPE_CHECKING:
    from xml.etree.ElementTree import ElementTree as Tree


def test_workshop_launch_enables_graphical_control_by_default() -> None:
    """The workshop offers graphical control at its maximum initial speeds."""
    assert_that(
        {
            argument.attrib["name"]: argument.get("default", "")
            for argument in ElementTree.parse(
                Path(__file__).parents[1] / "launch/workshop.launch.xml"
            ).iter("arg")
            if argument.get("name") in {"teleop", "speed", "turn"}
        },
        equal_to({"teleop": "true", "speed": "0.26", "turn": "1.8"}),
        "launch did not enable graphical control at the selected speeds",
    )


def test_workshop_launch_opens_an_optional_control_panel() -> None:
    """Keyboard control opens our panel directly with an explicit off switch."""
    assert_that(
        [
            (
                node.get("pkg"),
                node.get("if"),
                node.get("launch-prefix"),
                {
                    param.get("name"): param.get("value")
                    for param in node.iter("param")
                },
            )
            for node in ElementTree.parse(
                Path(__file__).parents[1] / "launch/workshop.launch.xml"
            ).iter("node")
            if node.get("exec") == "panel.py"
        ],
        equal_to(
            [
                (
                    "robocell_sim",
                    "$(var teleop)",
                    None,
                    {
                        "fake_target": "$(var fake_target)",
                        "slam": "$(and $(equals $(var workshop_mode) "
                        "follow) $(var slam))",
                        "speed": "$(var speed)",
                        "turn": "$(var turn)",
                        "use_sim_time": "true",
                    },
                )
            ]
        ),
        "launch did not open the panel directly with selected speeds",
    )


def test_workshop_launch_disables_extra_windows_by_default() -> None:
    """The plots remain opt-in alongside the viewer, RViz and panel."""
    assert_that(
        {
            argument.attrib["name"]: argument.get("default", "")
            for argument in ElementTree.parse(
                Path(__file__).parents[1] / "launch/workshop.launch.xml"
            ).iter("arg")
            if argument.get("name") in {"route", "camera"}
        },
        equal_to(
            {
                "route": "false",
                "camera": "false",
            }
        ),
        "launch did not disable extra windows by default",
    )


def test_workshop_launch_passes_window_flags_to_the_simulator() -> None:
    """Window flags reach the simulator as arguments rather than parameters."""
    assert_that(
        [
            node.get("args")
            for node in ElementTree.parse(
                Path(__file__).parents[1] / "launch/workshop.launch.xml"
            ).iter("node")
            if node.get("exec") == "main.py"
        ],
        equal_to(
            [
                (
                    "--headless=$(var headless) --duration=$(var duration) "
                    "--route=$(var route) --camera=$(var camera) "
                    "--rgb-decimation=$(var rgb_decimation) "
                    "--interactive-rgbd=$(var interactive_rgbd) "
                    "--robot-yaw=$(var robot_yaw) "
                    "--landmarks=$(var landmarks) --corner=$(var corner) "
                    "--corridor=$(var corridor) --fixture=$(var fixture)"
                )
            ]
        ),
        "launch did not pass requested window flags to the simulator",
    )


def test_workshop_launch_fixes_odom_in_the_world() -> None:
    """A static transform hangs odom from the world frame of MuJoCo."""
    assert_that(
        [
            node.get("args", "").split()[-4:]
            for node in ElementTree.parse(
                Path(__file__).parents[1] / "launch/workshop.launch.xml"
            ).iter("node")
            if node.get("exec") == "static_transform_publisher"
        ],
        equal_to([["--frame-id", "world", "--child-frame-id", "odom"]]),
        "launch file did not hang odom from the world frame",
    )


def test_workshop_launch_allows_slam_to_own_odom() -> None:
    """The static parent can be disabled when SLAM publishes map to odom."""
    assert_that(
        [
            node.get("if")
            for node in ElementTree.parse(
                Path(__file__).parents[1] / "launch/workshop.launch.xml"
            ).iter("node")
            if node.get("exec") == "static_transform_publisher"
        ],
        equal_to(["$(var fixed_odom)"]),
        "workshop did not allow SLAM to own the odom parent",
    )


def test_workshop_launch_starts_odom_where_the_robot_starts() -> None:
    """Odom sits at the start keyframe of the workshop, x, y and heading."""
    qpos = [
        float(value)
        for value in next(
            key.get("qpos", "")
            for key in ElementTree.parse(
                Path(__file__).parents[1]
                / "models/waffle_pi/workshop_interior.xml"
            ).iter("key")
            if key.get("name") == "start"
        ).split()
    ]
    launch = ElementTree.parse(
        Path(__file__).parents[1] / "launch/workshop.launch.xml"
    )
    args = next(
        node.get("args", "").split()
        for node in launch.iter("node")
        if node.get("exec") == "static_transform_publisher"
    )
    defaults = {
        argument.attrib["name"]: argument.get("default", "")
        for argument in launch.iter("arg")
    }
    args[args.index("--yaw") + 1] = defaults["robot_yaw"]
    assert_that(
        math.dist(
            [
                float(defaults.get(value, value))
                for flag in ("--x", "--y", "--yaw")
                for value in [args[args.index(flag) + 1]]
            ],
            (qpos[0], qpos[1], 2 * math.atan2(qpos[6], qpos[3])),
        ),
        close_to(0.0, 1e-6),
        "odom did not sit where the robot starts in the workshop",
    )


def test_workshop_launch_runs_the_odometry_on_simulated_time() -> None:
    """The odometry starts with the simulator and follows simulated time."""
    assert_that(
        [
            {
                param.get("name"): param.get("value")
                for param in node.iter("param")
            }
            for node in ElementTree.parse(
                Path(__file__).parents[1] / "launch/workshop.launch.xml"
            ).iter("node")
            if node.get("exec") == "odometry.py"
        ],
        equal_to([{"use_sim_time": "true"}]),
        "launch file did not run the odometry on simulated time",
    )


def test_workshop_launch_passes_the_noise_to_the_simulator() -> None:
    """The simulator gets the bias, both noises and the seed from arguments."""
    assert_that(
        [
            {
                param.get("name"): param.get("value")
                for param in node.iter("param")
            }
            for node in ElementTree.parse(
                Path(__file__).parents[1] / "launch/workshop.launch.xml"
            ).iter("node")
            if node.get("exec") == "main.py"
        ],
        equal_to(
            [
                {
                    "gyro_variance": "$(var gyro_variance)",
                    "accelerometer_variance": "$(var accelerometer_variance)",
                    "target_topic": "$(var target_topic)",
                    "target_frame": "$(var target_frame)",
                    "fake_target": "$(var fake_target)",
                    "fake_obstacle": "$(var fake_obstacle)",
                    "target_spawn": "$(var target_spawn)",
                    "target_height": "$(var target_height)",
                    "obstacle_spawn": "$(var obstacle_spawn)",
                    "gyro_bias": "$(var gyro_bias)",
                    "gyro_noise": "$(var gyro_noise)",
                    "accelerometer_noise": "$(var accelerometer_noise)",
                    "seed": "$(var seed)",
                }
            ]
        ),
        "launch file did not pass the noise arguments to the simulator",
    )


def test_workshop_launch_defaults_the_variances_to_the_noises_squared() -> None:
    """Unless set by hand, the driver reports the variance the board adds."""
    assert_that(
        {
            argument.attrib["name"]: argument.get("default", "")
            for argument in ElementTree.parse(
                Path(__file__).parents[1] / "launch/workshop.launch.xml"
            ).iter("arg")
            if argument.get("name", "").endswith("_variance")
        },
        equal_to(
            {
                "gyro_variance": "$(eval '$(var gyro_noise) ** 2')",
                "accelerometer_variance": (
                    "$(eval '$(var accelerometer_noise) ** 2')"
                ),
            }
        ),
        "variances did not default to the squares of the noises",
    )


def test_workshop_launch_runs_the_filter_with_its_configuration() -> None:
    """The EKF starts with the workshop and loads the installed sensor setup."""
    assert_that(
        [
            (
                node.get("pkg"),
                node.get("name"),
                [param.attrib for param in node.iter("param")],
            )
            for node in ElementTree.parse(
                Path(__file__).parents[1] / "launch/workshop.launch.xml"
            ).iter("node")
            if node.get("exec") == "ekf_node" and node.get("if") is None
        ],
        equal_to(
            [
                (
                    "robot_localization",
                    "ekf_filter_node",
                    [
                        {
                            "from": (
                                "$(find-pkg-share robocell_sim)/config/ekf.yaml"
                            )
                        }
                    ],
                )
            ]
        ),
        "launch file did not start the EKF with its sensor configuration",
    )


def test_workshop_launch_starts_gyro_calibration_on_simulated_time() -> None:
    """The filter receives gyro measurements after stationary calibration."""
    assert_that(
        [
            {
                param.get("name"): param.get("value")
                for param in node.iter("param")
            }
            for node in ElementTree.parse(
                Path(__file__).parents[1] / "launch/workshop.launch.xml"
            ).iter("node")
            if node.get("exec") == "gyro.py"
        ],
        equal_to(
            [
                {
                    "use_sim_time": "true",
                    "duration": "$(var gyro_calibration_duration)",
                }
            ]
        ),
        "workshop did not start gyro calibration on simulated time",
    )


def test_the_simulator_remaps_both_images_and_both_calibrations_together() -> (
    None
):
    """The simulator remaps both images and both calibrations together."""
    launch = ElementTree.parse(
        Path(__file__).parents[1] / "launch/workshop.launch.xml"
    )
    assert_that(
        {
            remap.attrib["from"]: remap.attrib["to"]
            for remap in launch.findall("./node[@exec='main.py']/remap")
        },
        equal_to(
            {
                f"/camera/{suffix}": f"$(var camera_prefix)/{suffix}"
                for suffix in (
                    "image_raw",
                    "depth/image_raw",
                    "camera_info",
                    "depth/camera_info",
                )
            }
        ),
        "the streams did not stay in the selected camera namespace",
    )


def resolve(context: LaunchContext, expression: str) -> str:
    """Evaluate the workshop expression in its parent context."""
    return perform_substitutions(context, parse_substitution(expression))


def camera(value: str, launch: "Tree", workshop: "Tree") -> LaunchContext:
    """Resolve the relay and simulator prefix in launch order."""
    context = LaunchContext()
    context.launch_configurations.update(
        camera_relay=value, fake_target="false", slam="false"
    )
    for setting in launch.findall("./let"):
        context.launch_configurations[setting.attrib["name"]] = resolve(
            context, setting.attrib["value"]
        )
    relay = launch.findall("./include/arg[@name='relay']")[0]
    context.launch_configurations["relay"] = resolve(
        context, relay.attrib["value"]
    )
    prefix = workshop.findall("./let[@name='camera_prefix']")[0]
    context.launch_configurations["camera_prefix"] = resolve(
        context, prefix.attrib["value"]
    )
    return context


def relay(mode: str, launch: "Tree", context: LaunchContext) -> bool:
    """Check whether the requested launch starts a camera relay."""
    if mode == "mapping":
        argument = launch.findall("./include/arg[@name='camera_relay']")[0]
        context.launch_configurations["camera_relay"] = resolve(
            context, argument.attrib["value"]
        )
        launch = ElementTree.parse(
            Path(__file__).parents[1] / "launch/rtabmap.launch.xml"
        )
    component = launch.findall(
        "./node_container/composable_node[@name='camera_relay']"
    )[0]
    return IfCondition(parse_substitution(component.attrib["if"])).evaluate(
        context
    )


@pytest.mark.parametrize("mode", ["follow", "mapping"])
@pytest.mark.parametrize("value", ["true", "True", "1", "false", "False", "0"])
def test_depth_launches_choose_one_publisher_for_each_camera_topic(
    mode: str, value: str
) -> None:
    """Depth launches choose one publisher for each camera topic."""
    root = Path(__file__).parents[1] / "launch"
    launch = ElementTree.parse(root / f"{mode}.launch.xml")
    workshop = ElementTree.parse(root / "workshop.launch.xml")
    context = camera(value, launch, workshop)
    enabled = relay(mode, launch, context)
    topics = workshop.findall("./node[@exec='main.py']/remap")
    expected = value in {"true", "True", "1"}
    assert_that(
        (enabled, [resolve(context, topic.attrib["to"]) for topic in topics]),
        equal_to(
            (
                expected,
                [
                    ("/sim" if expected else "") + topic.attrib["from"]
                    for topic in topics
                ],
            )
        ),
        "the camera relay and simulator did not agree on the public publisher",
    )


@pytest.mark.parametrize("mode", ["workshop", "mapping", "follow"])
def test_launch_has_no_legacy_scan_options(mode: str) -> None:
    """The camera is the only source of range data."""
    launch = ElementTree.parse(
        Path(__file__).parents[1] / f"launch/{mode}.launch.xml"
    )
    assert_that(
        {a.get("name") for a in launch.iter("arg")}
        & {
            "scan_source",
            "lidar_port",
            "lidar_range_max",
            "radar",
            "survey",
            "slam_params_file",
        },
        equal_to(set()),
        "the launch file did not remove obsolete sensor controls",
    )
