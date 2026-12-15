"""Tests for the workshop mapping launch."""

from pathlib import Path

from defusedxml import ElementTree
from hamcrest import assert_that, equal_to


def test_mapping_launch_removes_the_static_parent_of_odom() -> None:
    """SLAM owns map to odom without the workshop world to odom link."""
    assert_that(
        [
            argument.get("value")
            for include in ElementTree.parse(
                Path(__file__).parents[1] / "launch/mapping.launch.xml"
            ).iter("include")
            if include.get("file", "").endswith("workshop.launch.xml")
            for argument in include.iter("arg")
            if argument.get("name") == "fixed_odom"
        ],
        equal_to(["false"]),
        "mapping did not remove the static parent of odom",
    )


def test_mapping_launch_activates_slam_on_simulated_time() -> None:
    """The upstream launch configures and activates the mapping lifecycle."""
    assert_that(
        [
            {
                argument.get("name"): argument.get("value")
                for argument in include.iter("arg")
            }
            for include in ElementTree.parse(
                Path(__file__).parents[1] / "launch/mapping.launch.xml"
            ).iter("include")
            if include.get("file", "").endswith("online_async_launch.py")
        ],
        equal_to(
            [
                {
                    "autostart": "true",
                    "use_lifecycle_manager": "false",
                    "use_sim_time": "true",
                    "slam_params_file": ("$(var slam_params_file)"),
                }
            ]
        ),
        "mapping did not activate SLAM with its simulated-time configuration",
    )


def test_mapping_launch_selects_the_map_view() -> None:
    """RViz uses map as its fixed frame in mapping mode."""
    launch = ElementTree.parse(Path(__file__).parents[1] / "launch/mapping.launch.xml")
    assert_that(
        (
            [
                argument.get("default")
                for argument in launch.findall("./arg[@name='rviz_config']")
            ],
            [
                argument.get("value")
                for argument in launch.findall("./include/arg[@name='rviz_config']")
            ],
        ),
        equal_to(
            (
                ["$(find-pkg-share robocell_sim)/rviz/mapping.rviz"],
                ["$(var rviz_config)"],
            )
        ),
        "mapping did not select and forward the default map view",
    )


def test_mapping_launch_rectifies_driver_scans_on_simulated_time() -> None:
    """Mapping starts the adapter alongside its original driver."""
    assert_that(
        [
            {
                parameter.get("name"): parameter.get("value")
                for parameter in node.iter("param")
                if parameter.get("name") == "use_sim_time"
            }
            for node in ElementTree.parse(
                Path(__file__).parents[1] / "launch/mapping.launch.xml"
            ).iter("node")
            if node.get("pkg") == "robocell_scan" and node.get("exec") == "slam_scan"
        ],
        equal_to([{"use_sim_time": "true"}]),
        "mapping did not start the fixed-grid adapter on simulated time",
    )


def test_mapping_launch_accepts_a_recorded_slam_configuration() -> None:
    """A run can retain its exact SLAM settings without editing the package."""
    assert_that(
        [
            argument.get("value")
            for include in ElementTree.parse(
                Path(__file__).parents[1] / "launch/mapping.launch.xml"
            ).iter("include")
            if include.get("file", "").endswith("online_async_launch.py")
            for argument in include.iter("arg")
            if argument.get("name") == "slam_params_file"
        ],
        equal_to(["$(var slam_params_file)"]),
        "mapping did not accept the recorded SLAM configuration",
    )


def test_mapping_launch_selects_the_camera_producer_for_slam() -> None:
    """The camera converter sends its sector scan to the SLAM adapter."""
    root = ElementTree.parse(Path(__file__).parents[1] / "launch/mapping.launch.xml")
    assert_that(
        [
            node.get("to")
            for node in root.findall(
                "./load_composable_node[@target='/rgbd_container']"
                "/composable_node[@plugin='robocell_scan::Depth']/remap[@from='scan']"
            )
        ],
        equal_to(["/scan/depth"]),
        "the depth camera converter did not publish a sector scan",
    )


def test_mapping_launch_starts_slam_toolbox_only_for_lidar() -> None:
    """RTAB-Map replaces SLAM Toolbox when the depth source is selected."""
    assert_that(
        [
            include.get("if")
            for include in ElementTree.parse(
                Path(__file__).parents[1] / "launch/mapping.launch.xml"
            ).iter("include")
            if include.get("file", "").endswith("online_async_launch.py")
        ],
        equal_to(["$(eval \"'$(var scan_source)' == 'lidar'\")"]),
        "depth mode did not leave map to odom to RTAB-Map alone",
    )


def test_mapping_launch_registers_and_synchronizes_rgbd_frames() -> None:
    """Depth is reprojected into the RGB camera before exact synchronization."""
    launch = ElementTree.parse(Path(__file__).parents[1] / "launch/rtabmap.launch.xml")
    output = next(arg.get("default") for arg in launch.iter("arg") if arg.get("name") == "rgbd_output")
    nodes = [
        node
        for node in launch.iter()
        if node.get("pkg") in {"depth_image_proc", "rtabmap_sync"}
    ]
    assert_that(
        [
            (
                node.get("name", node.get("exec")),
                {
                    parameter.get("name"): parameter.get("value")
                    for parameter in node.iter("param")
                    if parameter.get("name") in {"approx_sync", "decimation"}
                },
                {
                    remap.get("from"): (
                        output if remap.get("to") == "$(var rgbd_output)" else remap.get("to")
                    )
                    for remap in node.iter("remap")
                },
            )
            for node in nodes
        ],
        equal_to(
            [
                (
                    "register_node",
                    {},
                    {
                        "depth/image_rect": "/camera/depth/image_raw",
                        "depth/camera_info": "/camera/depth/camera_info",
                        "rgb/camera_info": "/camera/camera_info",
                        "depth_registered/image_rect": (
                            "/camera/depth_registered/image_raw"
                        ),
                    },
                ),
                (
                    "rgbd_sync",
                    {"approx_sync": "false", "decimation": "2"},
                    {
                        "rgb/image": "/camera/image_raw",
                        "depth/image": "/camera/depth_registered/image_raw",
                        "rgb/camera_info": "/camera/camera_info",
                        "rgbd_image": "/camera/rgbd_image",
                    },
                ),
            ]
        ),
        "RGB and depth were not registered and synchronized into one RGB-D frame",
    )


def test_mapping_launch_uses_visual_pose_without_duplicate_odom_tf() -> None:
    """Visual odometry is diagnostic and RTAB-Map alone owns map to odom."""
    launch = ElementTree.parse(Path(__file__).parents[1] / "launch/rtabmap.launch.xml")
    nodes = [
        node
        for node in launch.iter("composable_node")
        if node.get("name") in {"rgbd_odometry", "rtabmap"}
    ]
    assert_that(
        [
            (
                node.get("name"),
                {
                    parameter.get("name"): parameter.get("value")
                    for parameter in node.iter("param")
                    if parameter.get("name")
                    in {
                        "frame_id",
                        "odom_frame_id",
                        "map_frame_id",
                        "publish_tf",
                        "publish_null_when_lost",
                        "subscribe_rgbd",
                    }
                },
                {
                    remap.get("from"): remap.get("to")
                    for remap in node.iter("remap")
                    if remap.get("from") in {"odom", "rgbd_image"}
                },
            )
            for node in nodes
        ],
        equal_to(
            [
                (
                    "rgbd_odometry",
                    {
                        "frame_id": "base_footprint",
                        "odom_frame_id": "odom",
                        "publish_tf": "false",
                        "publish_null_when_lost": "false",
                        "subscribe_rgbd": "true",
                    },
                    {
                        "odom": "/visual/odometry",
                        "rgbd_image": "/camera/rgbd_image",
                    },
                ),
                (
                    "rtabmap",
                    {
                        "frame_id": "base_footprint",
                        "odom_frame_id": "odom",
                        "map_frame_id": "map",
                        "publish_tf": "true",
                        "subscribe_rgbd": "true",
                    },
                    {
                        "odom": "/odometry/filtered",
                        "rgbd_image": "/camera/rgbd_image",
                    },
                ),
            ]
        ),
        "visual odometry and RTAB-Map did not get separate diagnostic and TF roles",
    )


def test_mapping_launch_projects_filtered_rgbd_depth_to_the_rtabmap_grid() -> None:
    """RTAB-Map builds the planar grid using obstacle heights in the depth frame."""
    launch = ElementTree.parse(Path(__file__).parents[1] / "launch/rtabmap.launch.xml")
    node = launch.find("./node_container/composable_node[@name='rtabmap']")
    assert_that(
        {
            parameter.get("name"): parameter.get("value")
            for parameter in node.iter("param")
            if parameter.get("name", "").startswith("Grid/")
        },
        equal_to(
            {
                "Grid/3D": "'false'",
                "Grid/Sensor": "'2'",
                "Grid/RangeMax": "$(var grid_range)",
                "Grid/NormalsSegmentation": "'false'",
                "Grid/MaxGroundHeight": "'0.02'",
                "Grid/MaxObstacleHeight": "'0.4'",
                "Grid/RayTracing": "'true'",
            }
        ),
        "RTAB-Map did not project filtered image depth into a 2D grid",
    )


def test_mapping_launch_keeps_the_planar_scan_for_registration() -> None:
    """RTAB-Map consumes the planar scan alongside RGB-D frames."""
    launch = ElementTree.parse(Path(__file__).parents[1] / "launch/rtabmap.launch.xml")
    node = launch.find("./node_container/composable_node[@name='rtabmap']")
    assert_that(
        (
            node.find("param[@name='subscribe_scan']").get("value"),
            node.find("param[@name='approx_sync']").get("value"),
            node.find("remap[@from='scan']").get("to"),
            launch.find("./arg[@name='scan_topic']").get("default"),
        ),
        equal_to(
            (
                "$(eval \"'$(var depth_cloud)' != 'true'\")",
                "true",
                "$(var scan_topic)",
                "/scan/slam",
            )
        ),
        "RTAB-Map did not align the planar depth scan with RGB-D frames",
    )


def test_recovery_loads_all_map_nodes() -> None:
    """Localization and recovery can match beyond the last estimated pose."""
    launch = ElementTree.parse(Path(__file__).parents[1] / "launch/rtabmap.launch.xml")
    node = launch.find("./node_container/composable_node[@name='rtabmap']")
    parameters = {param.get("name"): param.get("value") for param in node.iter("param")}
    assert_that(
        (
            node.get("args", ""),
            parameters.get("database_path"),
            parameters.get("Mem/IncrementalMemory"),
            parameters.get("Mem/InitWMWithAllNodes"),
            parameters.get("RGBD/StartAtOrigin"),
        ),
        equal_to(
            (
                "",
                "$(var rtabmap_database)",
                "'$(eval \"'false' if '$(var localize)' == 'true' else 'true'\")'",
                (
                    "'$(eval \"'true' if '$(var localize)' == 'true' "
                    "or '$(var recover)' == 'true' else 'false'\")'"
                ),
                "'$(eval \"'true' if '$(var localize)' == 'true' else 'false'\")'",
            )
        ),
        "RTAB-Map did not load the graph for localization and recovery",
    )


def test_recovery_accepts_sparse_visual_matches_with_confirmation() -> None:
    """Recovery tolerates sparse views but still requires two corrections."""
    launch = ElementTree.parse(Path(__file__).parents[1] / "launch/rtabmap.launch.xml")
    parameters = {
        parameter.get("name"): parameter.get("value")
        for parameter in launch.find("./node_container/composable_node[@name='rtabmap']").iter("param")
    }
    assert_that(
        parameters.get("Vis/MinInliers"),
        equal_to(
            "'$(eval \"'17' if '$(var recover)' == 'true' or '$(var cloud_mapping)' == 'true' else '20'\")'"
        ),
        "recovery did not set the sparse visual matching threshold",
    )


def test_mapping_launch_uses_planar_icp_for_rgbd_scan_registration() -> None:
    """Mapping and localization use planar ICP with separate search limits."""
    launch = ElementTree.parse(Path(__file__).parents[1] / "launch/rtabmap.launch.xml")
    node = launch.find("./node_container/composable_node[@name='rtabmap']")
    parameters = {param.get("name"): param.get("value") for param in node.iter("param")}
    assert_that(
        (
            parameters.get("Reg/Strategy"),
            parameters.get("Reg/Force3DoF"),
            parameters.get("RGBD/NeighborLinkRefining"),
            parameters.get("Optimizer/GravitySigma"),
            parameters.get("RGBD/ProximityPathMaxNeighbors"),
            parameters.get("RGBD/ProximityMaxPaths"),
            parameters.get("RGBD/ProximityGlobalScanMap"),
            parameters.get("Icp/MaxCorrespondenceDistance"),
            parameters.get("Icp/MaxRotation"),
            parameters.get("Icp/PointToPlane"),
        ),
        equal_to(
            (
                "'$(eval \"'2' if '$(var cloud_mapping)' == 'true' else '1'\")'",
                "'true'",
                "'$(eval \"'false' if '$(var recover)' == 'true' else 'true'\")'",
                "'0'",
                "'10'",
                "'$(eval \"'1' if '$(var localize)' == 'true' or '$(var cloud_mapping)' == 'true' else '3'\")'",
                "'false'",
                "'$(eval \"'0.2' if '$(var localize)' == 'true' or '$(var recover)' == 'true' or '$(var cloud_mapping)' == 'true' else '0.1'\")'",
                "'$(eval \"'0.15' if '$(var localize)' == 'true' or '$(var recover)' == 'true' or '$(var cloud_mapping)' == 'true' else '0.78'\")'",
                "'$(eval \"'false' if '$(var localize)' == 'true' or '$(var recover)' == 'true' or '$(var cloud_mapping)' == 'true' else 'true'\")'",
            )
        ),
        "mapping and localization did not use the configured planar ICP limits",
    )


def test_cloud_mapping_keeps_loop_links_available_for_statistics() -> None:
    """A wide visual search verifies one proximity path without deleting links."""
    launch = ElementTree.parse(Path(__file__).parents[1] / "launch/rtabmap.launch.xml")
    parameters = {
        parameter.get("name"): parameter.get("value")
        for parameter in launch.find("./node_container/composable_node[@name='rtabmap']").iter("param")
    }
    assert_that(
        tuple(parameters.get(name) for name in (
            "Vis/CorGuessWinSize", "RGBD/OptimizeMaxErrorRepairRadius"
        )),
        equal_to((
            "'$(eval \"'0' if '$(var cloud_mapping)' == 'true' else '40'\")'",
            "'0.0'",
        )),
        "cloud mapping could delete a loop link needed for statistics",
    )


def test_depth_slam_shares_rgbd_frames_inside_one_process() -> None:
    """Registration and RTAB-Map share their RGB-D transport."""
    launch = ElementTree.parse(Path(__file__).parents[1] / "launch/rtabmap.launch.xml")
    containers = launch.findall(
        "./node_container[@pkg='rclcpp_components'][@exec='component_container_mt']"
    )
    assert_that(
        [
            [
                (node.get("plugin"), node.get("name"))
                for node in container.findall(
                    "./composable_node/extra_arg[@name='use_intra_process_comms']"
                    "[@value='true']/.."
                )
            ]
            for container in containers
        ],
        equal_to(
            [[
                ("robocell_camera::Relay", "camera_relay"),
                ("depth_image_proc::RegisterNode", "register_node"),
                ("rtabmap_sync::RGBDSync", "rgbd_sync"),
                ("rtabmap_odom::RGBDOdometry", "rgbd_odometry"),
                ("rtabmap_slam::CoreWrapper", "rtabmap"),
                ("rtabmap_util::PointCloudXYZ", "recovery_cloud"),
            ]]
        ),
        "depth SLAM did not share frames between registration and RTAB-Map",
    )


def test_camera_components_are_available_without_the_navigation_package() -> None:
    """Mapping and following load camera plugins independently of MPPI."""
    root = Path(__file__).parents[1]
    assert_that(
        [
            (component.get("pkg"), component.get("plugin"))
            for name in ("rtabmap", "follow")
            for component in ElementTree.parse(
                root / f"launch/{name}.launch.xml"
            ).iter("composable_node")
            if component.get("name") in {"camera_relay", "aruco"}
        ],
        equal_to([
            ("robocell_camera", "robocell_camera::Relay"),
            ("robocell_camera", "robocell_camera::Relay"),
            ("robocell_camera", "robocell_camera::Aruco"),
        ]),
        "the camera components did not load from the independent camera package",
    )
