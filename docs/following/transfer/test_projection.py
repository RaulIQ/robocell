"""Public ROS observations projected without any simulator access."""

from __future__ import annotations

from math import cos, inf, nan, pi, sin

import pytest
from geometry_msgs.msg import Pose, Quaternion
from hamcrest import assert_that, equal_to
from robocell_sim.ros.messages import (
    LaserScan,
    OccupancyGrid,
    Odometry,
    PoseStamped,
    Transform,
)

try:
    from robocell_lite import contracts as c

    from docs.following.transfer.projection import Projection
except ModuleNotFoundError as error:
    if error.name != "robocell_lite":
        raise
    pytestmark = pytest.mark.skip(reason="Optional RoboCell Lite is absent")


def projection() -> Projection:
    """Place odom's forward axis along scenario north."""
    return Projection(
        c.Pose(-0.5, 0.5, pi / 2),
        c.Grid(c.Point(-2, -1), 4, 3, 1),
    )


def rotation(yaw: float) -> Quaternion:
    """Represent a planar rotation about the vertical axis."""
    return Quaternion(z=sin(yaw / 2), w=cos(yaw / 2))


def stamp() -> c.Stamp:
    """Deliver an exposure after the robot turned south."""
    return c.Stamp(1.7, 1.9, c.Pose(1.25, 2.1, -pi / 2))


def test_odometry_uses_the_initial_alignment_once() -> None:
    """Rotate both the displacement and local heading."""
    message = Odometry(child_frame_id="base_footprint")
    message.header.frame_id = "odom"
    message.pose.pose.position.x = 2.25
    message.pose.pose.position.y = -1.5
    message.pose.pose.orientation = rotation(-0.3)
    pose = projection().pose(message)
    assert_that(
        (pose()["x"], pose()["y"], pose()["yaw"]),
        equal_to(pytest.approx((1, 2.75, pi / 2 - 0.3))),
        "the estimated robot pose was not aligned with the scenario",
    )


def test_frame_uses_the_observed_marker_in_odom() -> None:
    """Keep the original face measurement even after the ROS buffer changes."""
    sighting = PoseStamped()
    sighting.header.frame_id = "odom"
    sighting.pose.position.x = 1.25
    sighting.pose.position.y = 1.125
    frame = projection().frame(stamp(), (sighting,))
    sighting.pose.position.x = -3.1
    assert_that(
        frame,
        equal_to(
            c.Frame(
                c.Stamp(1.7, 1.9, c.Pose(1.25, 2.1 - 0.076, -pi / 2)),
                (c.Detection("blue", c.Point(-1.625, 1.75)),),
            )
        ),
        "the detector measurement or its capture pose was not preserved",
    )


def test_a_miss_still_delivers_one_exposure() -> None:
    """Empty detections and no delivery are distinct."""
    frame = projection().frame(stamp(), ())
    assert_that(
        frame,
        equal_to(c.Frame(c.Stamp(1.7, 1.9, c.Pose(1.25, 2.024, -pi / 2)), ())),
        "a completed miss did not retain its timing and sensor pose",
    )


def test_frame_cannot_combine_several_observations() -> None:
    """The native detector selects a single marker."""
    sighting = PoseStamped()
    sighting.header.frame_id = "odom"
    with pytest.raises(ValueError, match="sighting"):
        projection().frame(stamp(), (sighting, sighting))


def scan(values: list[float], increment: float = 0.125) -> LaserScan:
    """Centre a native scan on the forward axis."""
    limit = (len(values) - 1) * increment / 2
    message = LaserScan(
        range_min=0.5,
        range_max=4.25,
        angle_min=-limit,
        angle_max=limit,
        angle_increment=increment,
        ranges=values,
    )
    message.header.frame_id = "camera_depth_frame"
    return message


@pytest.mark.parametrize(
    ("distance", "status", "expected"),
    [
        (nan, "invalid", 0.0),
        (-inf, "blind", 0.5),
        (0.25, "blind", 0.5),
        (0.5, "hit", 0.5),
        (3.125, "hit", 3.125),
        (4.25, "hit", 4.25),
        (4.5, "miss", 4.25),
        (inf, "miss", 4.25),
    ],
)
def test_scan_uses_the_native_limits(
    distance: float, status: str, expected: float
) -> None:
    """Translate invalid returns into finite distances with explicit states."""
    sample = projection().scan(stamp(), scan([0.75, distance, 2.5]), 1)
    assert_that(
        [
            (ray()["angle"], ray()["status"], ray()["distance"])
            for ray in sample()["rays"]
        ],
        equal_to([(0, status, expected)]),
        "the centre return did not preserve the native range evidence",
    )


def test_depth_uses_the_mount_at_capture() -> None:
    """The depth camera sits right of RGB and moves with the heading."""
    sample = projection().scan(stamp(), scan([1.25, 1.5, 2.5]), 3)
    assert_that(
        sample()["stamp"],
        equal_to(c.Stamp(1.7, 1.9, c.Pose(1.235, 2.024, -pi / 2))),
        "the delayed scan did not account for the depth baseline",
    )


def test_scan_preserves_actual_bearings_in_ascending_order() -> None:
    """Subsample a reversed scan, including the first and last bearings."""
    message = scan([1.0, 1.1, 1.25, 2.5, 3.0, 4.0], -0.125)
    sample = projection().scan(stamp(), message, 4)
    assert_that(
        [(ray()["angle"], ray()["distance"]) for ray in sample()["rays"]],
        equal_to(
            [
                (-0.3125, 4.0),
                (-0.0625, 2.5),
                (0.0625, 1.25),
                (0.3125, 1.0),
            ]
        ),
        "the subsample did not preserve native ray angles and order",
    )


@pytest.mark.parametrize("count", [0, 4])
def test_scan_cannot_invent_measurements(count: int) -> None:
    """Refuse an invalid request for a subset of the native beams."""
    with pytest.raises(ValueError, match="count"):
        projection().scan(stamp(), scan([1.25, 1.5, 2.0]), count)


def grid() -> OccupancyGrid:
    """Represent two columns with alternating known and unknown cells."""
    message = OccupancyGrid()
    message.header.frame_id = "map"
    message.info.width = 2
    message.info.height = 3
    message.info.resolution = 1.0
    message.info.origin.position.x = 4.5
    message.info.origin.position.y = -3.5
    message.info.origin.orientation = rotation(pi / 2)
    message.data = [0, 100, 100, 0, -1, 100]
    return message


def test_map_accounts_for_three_distinct_frames() -> None:
    """Resolve cells by rotating odom, the map correction and the map origin."""
    source = grid()
    correction = Transform(rotation=rotation(pi / 2))
    correction.translation.x = 3.0
    correction.translation.y = -2.0
    result = projection().map(source, correction)
    source.data[0] = 100
    assert_that(
        result,
        equal_to(
            c.Map(
                c.Grid(c.Point(-2, -1), 4, 3, 1),
                (-1, 100, 0, -1, 100, 0, 100, -1, -1, -1, -1, -1),
            )
        ),
        "the map did not preserve its orientation or bottom-up row order",
    )


def test_grid_resamples_centres_after_a_map_correction() -> None:
    """Check half-open bounds and native Floor occupancy thresholds."""
    view = Projection(c.Pose(0, 0, 0), c.Grid(c.Point(-0.25, -0.25), 5, 1, 0.5))
    source = grid()
    source.info.origin = Pose(orientation=rotation(0))
    source.data = [64, 65, -1, -1, 0, 100]
    correction = Transform(rotation=rotation(0))
    before = view.map(source, correction)
    correction.translation.x = -0.5
    after = view.map(source, correction)
    assert_that(
        (before()["cells"], after()["cells"]),
        equal_to(((0, 0, 100, 100, -1), (-1, 0, 0, 100, 100))),
        "the correction did not shift samples at the source cell boundaries",
    )


@pytest.mark.parametrize("values", [[0], [-2] * 6, [101] * 6])
def test_map_rejects_malformed_cells(values: list[int]) -> None:
    """Never use truncated maps or out-of-domain evidence."""
    message = grid()
    message.data = values
    with pytest.raises(ValueError, match="grid"):
        projection().map(message, Transform(rotation=rotation(0)))


@pytest.mark.parametrize("resolution", [0.0, -0.5, nan, inf])
def test_map_requires_finite_positive_resolution(resolution: float) -> None:
    """Invalid scales cannot define a cell."""
    message = grid()
    message.info.resolution = resolution
    with pytest.raises(ValueError, match="grid"):
        projection().map(message, Transform(rotation=rotation(0)))


def test_projection_rejects_an_unusable_destination() -> None:
    """Check the requested output grid as well as its source."""
    with pytest.raises(ValueError, match="grid"):
        Projection(c.Pose(0, 0, 0), c.Grid(c.Point(0, 0), 0, 3, 1)).map(
            grid(), Transform(rotation=rotation(0))
        )


def test_projection_cannot_replace_a_bad_transform_with_identity() -> None:
    """Zero quaternions do not define a rotation."""
    with pytest.raises(ValueError, match="rotation"):
        projection().map(grid(), Transform(rotation=Quaternion(w=0.0)))


def test_odometry_must_be_in_odom() -> None:
    """An unlabelled measurement cannot be treated as odometry."""
    with pytest.raises(ValueError, match="frame"):
        projection().pose(Odometry())


def test_detection_must_be_in_odom() -> None:
    """Reject the camera optical frame even for plausible coordinates."""
    sighting = PoseStamped()
    sighting.header.frame_id = "camera_rgb_optical_frame"
    with pytest.raises(ValueError, match="frame"):
        projection().frame(stamp(), (sighting,))


def test_scan_must_be_in_the_depth_frame() -> None:
    """An unrelated scan has a different sensor mount."""
    message = scan([1.25, 2.0])
    message.header.frame_id = "base_link"
    with pytest.raises(ValueError, match="frame"):
        projection().scan(stamp(), message, 2)


def test_map_must_be_in_the_slam_frame() -> None:
    """An odom grid cannot accept a second correction."""
    message = grid()
    message.header.frame_id = "odom"
    with pytest.raises(ValueError, match="frame"):
        projection().map(message, Transform(rotation=rotation(0)))


def test_half_turn_preserves_the_inclusive_lower_boundary() -> None:
    """Map the cell centre at (0, 1) to (0, 0.5) on the first column."""
    view = Projection(c.Pose(0, 0, 0), c.Grid(c.Point(-0.5, 0.5), 1, 1, 1))
    source = grid()
    source.info.origin = Pose(orientation=rotation(0))
    correction = Transform(rotation=rotation(pi))
    correction.translation.y = 1.5
    assert_that(
        view.map(source, correction)()["cells"],
        equal_to((0,)),
        "roundoff did not preserve the inclusive left edge",
    )


def test_frame_cannot_arrive_before_capture() -> None:
    """Reject reversed timestamps even for a sampled miss."""
    with pytest.raises(ValueError, match="timing"):
        projection().frame(c.Stamp(0.7, 0.6, stamp()()["pose"]), ())


def test_frame_cannot_report_a_nonfinite_position() -> None:
    """Fail on unusable detections before writing a v1 trace."""
    sighting = PoseStamped()
    sighting.header.frame_id = "odom"
    sighting.pose.position.x = nan
    with pytest.raises(ValueError, match="position"):
        projection().frame(stamp(), (sighting,))


def test_scan_rejects_an_inconsistent_angle_span() -> None:
    """A missing beam cannot silently change the aperture."""
    message = scan([1.25, 2.0])
    message.angle_max += 0.5
    with pytest.raises(ValueError, match="bearing"):
        projection().scan(stamp(), message, 2)


def test_native_scan_subset_preserves_both_edges() -> None:
    """Select 35 distinct native beams from a D415-width scan."""
    message = scan([1 + i / 1024 for i in range(1280)], 0.0009)
    rays = projection().scan(stamp(), message, 35)()["rays"]
    assert_that(
        (
            len({ray()["angle"] for ray in rays}),
            rays[0]()["distance"],
            rays[17]()["distance"],
            rays[-1]()["distance"],
        ),
        equal_to((35, 1, 1.625, message.ranges[-1])),
        "the subset did not span the native range samples",
    )


def test_scan_cannot_assign_a_single_pose_to_a_rolling_exposure() -> None:
    """The stationary exposure convention requires zero beam interval."""
    message = scan([1.25, 1.5])
    message.time_increment = 0.005
    with pytest.raises(ValueError, match="interval"):
        projection().scan(stamp(), message, 2)


@pytest.mark.parametrize("height", [1.0, 2.0, 3.0, 4.0, 5.0])
@pytest.mark.parametrize(("shift", "expected"), [(0.0, 0), (1e-10, -1)])
def test_rotation_preserves_the_left_edge_of_a_fine_map(
    height: float, shift: float, expected: int
) -> None:
    """Distinguish a half-turn at the edge from a point just outside it."""
    view = Projection(
        c.Pose(0, 0, 0),
        c.Grid(c.Point(shift - 0.05, height - 0.05), 1, 1, 0.1),
    )
    source = grid()
    source.info.origin = Pose(orientation=rotation(0))
    source.info.resolution = 0.05
    correction = Transform(rotation=rotation(pi))
    correction.translation.y = height + 0.025
    assert_that(
        view.map(source, correction)()["cells"],
        equal_to((expected,)),
        "the cell did not respect the lower bound after a half-turn",
    )


def test_invalid_spawn_cannot_start_a_projection() -> None:
    """Reject the bad alignment before the first measurement arrives."""
    with pytest.raises(ValueError, match="origin"):
        Projection(c.Pose(1.7, 0, nan), c.Grid(c.Point(0, 0), 2, 3, 0.4))
