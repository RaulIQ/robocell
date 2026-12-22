"""Recovery deadlines and evidence from RTAB-Map."""

import math
from concurrent.futures import Future
from types import SimpleNamespace

import pytest
import rclpy
from geometry_msgs.msg import Quaternion
from hamcrest import assert_that, equal_to
from rclpy.node import Node
from robocell_sim.recover import Pending, main
from robocell_sim.recovery import Recovery
from robocell_sim.ros.implementations.pose.planar import Planar
from rtabmap_msgs.msg import Info


@pytest.mark.parametrize(
    ("now", "expected"), [(142.25, "pending"), (142.251, "timeout")]
)
def test_a_service_cannot_wait_past_five_seconds(
    now: float, expected: str
) -> None:
    """Check the wall clock limit without advancing simulation time."""
    assert_that(
        Pending(Future(), 137.25)(now),
        equal_to(expected),
        "The mode request did not respect its steady clock deadline",
    )


@pytest.mark.parametrize(
    ("components", "planar"),
    [
        ((0.0, 0.0, math.sqrt(0.5), math.sqrt(0.5)), math.pi / 2),
        ((0.5, 0.5, 0.5, 0.5), math.pi / 4),
    ],
    ids=["planar", "tilted"],
)
def test_recovery_keeps_roll_in_the_heading(
    components: tuple[float, float, float, float],
    planar: float,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """Planar yaw matches only when the robot has no roll."""
    message = Info()
    message.wm_state = [17]
    transform = message.odom_cache.map_to_odom
    x, y, z, w = components
    transform.rotation = Quaternion(x=x, y=y, z=z, w=w)
    assert_that(
        tuple(
            round(value, 9)
            for value in (
                *correction(monkeypatch, message),
                Planar(transform).yaw(),
            )
        ),
        equal_to((0.0, 0.0, round(math.pi / 2, 9), round(planar, 9))),
        "recovery did not account for the full quaternion",
    )


@pytest.mark.parametrize(
    ("norm", "expected"),
    [
        (0.0, ()),
        (1.000009, (0.0, 0.0, 0.0)),
        (1.000011, ()),
        (math.nan, ()),
        (math.inf, ()),
    ],
)
def test_recovery_requires_a_nearly_unit_quaternion(
    norm: float, expected: tuple[float, ...], monkeypatch: pytest.MonkeyPatch
) -> None:
    """An invalid observation cannot supply a correction."""
    message = Info()
    message.stats_keys = ["observed"]
    message.odom_cache.map_to_odom.rotation.w = norm
    assert_that(
        correction(monkeypatch, message),
        equal_to(expected),
        "recovery did not enforce the quaternion tolerance",
    )


def correction(patch: pytest.MonkeyPatch, message: Info) -> tuple[float, ...]:
    """Record the evidence that the actual Info callback offers recovery."""
    values: list[tuple[float, ...]] = []

    def spin(node: Node) -> None:
        receive = next(
            s.callback for s in node.subscriptions if s.topic_name == "/info"
        )
        receive(message)

    def match(
        *_args: object, correction: tuple[float, ...], **_kwargs: object
    ) -> Recovery:
        values.append(correction)
        return Recovery()

    patch.setattr(rclpy, "spin", spin)
    patch.setattr(
        Recovery,
        "localization",
        lambda _: SimpleNamespace(match=match, ready=lambda: False),
    )
    main()
    return values[0]


def test_empty_recovery_evidence_cannot_supply_a_correction(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """A unit quaternion alone does not establish a map match."""
    message = Info()
    message.odom_cache.map_to_odom.rotation.w = 1.0
    assert_that(
        correction(monkeypatch, message),
        equal_to(()),
        "recovery did not reject an empty observation",
    )
