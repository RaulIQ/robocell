"""Search lifecycle on a simulation clock without a ROS node."""

from dataclasses import dataclass
from typing import final

from hamcrest import assert_that, equal_to
from robocell_sim.robot.implementations.following.search import Search
from robocell_sim.robot.implementations.following.search_session import Session
from robocell_sim.robot.interfaces.searching import Point
from robocell_sim.robot.interfaces.seeking import Projection, View


@final
@dataclass(frozen=True)
class Corridor:
    """Offer the first reachable camera position along the observed track."""

    _points: tuple[Point, ...]

    def __call__(self, previous: Point, last: Point) -> Projection:
        """Keep the test robot at the origin."""
        choices: dict[tuple[Point, ...], View] = {
            self._points[:index]: (point, 0.18, "map")
            for index, point in enumerate(self._points)
        }
        return previous, last, choices.__getitem__


def test_an_idle_session_waits_for_enablement() -> None:
    """Observations alone cannot request a search."""
    seen = Session(Search(1_730_000_000)).remember(812, (3.17, 0.54))
    assert_that(
        seen.advance(783_000_000, 1.21, Corridor(()), mapped=True)[1],
        equal_to(("wait",)),
        "An idle session did not wait for Follow",
    )


def test_enablement_starts_at_the_cached_capture_time() -> None:
    """A delayed enable can use the sighting available at toggle time."""
    seen = Session(Search(1_730_000_000)).remember(812, (3.17, 0.54))
    active = seen.enable(b"request", 812)
    assert_that(
        active.advance(1_730_000_812, 1.21, Corridor(()), mapped=False)[1],
        equal_to(("expire", b"request", 812)),
        "The cached observation did not set the deadline",
    )


def test_a_new_request_cannot_inherit_an_ineligible_sighting() -> None:
    """A new request can arrive without delivery of the intervening Stop."""
    first = Session(Search(1_730_000_000)).enable(b"first", 730)
    seen = first.remember(812, (3.17, 0.54))
    second = seen.enable(b"second", 813)
    assert_that(
        second.advance(1_730_000_812, 1.21, Corridor(()), mapped=False)[1],
        equal_to(("wait",)),
        "A new request did not discard the old deadline",
    )


def test_a_settled_target_requires_no_viewpoint() -> None:
    """Hold position when the lost target was stationary at stand-off."""
    active = Session(Search(1_730_000_000)).enable(b"request", 513)
    seen = active.remember(812, (1.13, 0.08)).remember(917, (1.14, 0.07))
    assert_that(
        seen.advance(783_000_000, 1.21, Corridor(()), mapped=True)[1],
        equal_to(("wait",)),
        "Search did not hold position for a settled target",
    )


def test_delayed_events_cannot_replace_the_current_viewpoint() -> None:
    """Keep the selected viewpoint until the matching attempt fails."""
    active = Session(Search(1_730_000_000)).enable(b"request", 513)
    seen = active.remember(812, (3.17, 0.54))
    point = (1.49, 0.15)
    lost, view = seen.advance(
        783_000_000, 1.21, Corridor((point,)), mapped=True
    )
    delayed = lost.remember(811, (0.45, 0.31)).enable(b"request", 513)
    stale = delayed.reject(782_999_999, point).reject(783_000_000, (2.1, 0.13))
    assert_that(
        stale.advance(983_000_000, 1.21, Corridor(()), mapped=True)[1],
        equal_to(view),
        "Delayed events did not preserve the current viewpoint",
    )


def test_a_replacement_cannot_extend_the_original_deadline() -> None:
    """Replace a blocked viewpoint and expire once at the original deadline."""
    active = Session(Search(1_730_000_000)).enable(b"request", 513)
    seen = active.remember(812, (3.17, 0.54))
    point = (1.49, 0.15)
    road = Corridor((point, (2.31, 0.43)))
    lost, _ = seen.advance(783_000_000, 1.21, road, mapped=True)
    retry, view = lost.reject(783_000_000, point).advance(
        798_000_000, 1.21, road, mapped=True
    )
    ended, event = retry.advance(1_730_000_812, 1.21, road, mapped=True)
    idle = ended.remember(1_810_000_000, (1.97, 0.54))
    assert_that(
        (view, event, idle.advance(2_710_000_000, 1.21, road, mapped=True)[1]),
        equal_to(
            (
                ("viewpoint", ((2.31, 0.43), 0.18, "map")),
                ("expire", b"request", 812),
                ("wait",),
            )
        ),
        "A rejected viewpoint did not lead to one bounded replacement",
    )


def test_reacquisition_discards_the_viewpoint_and_rejections() -> None:
    """A new loss may search the same corridor again."""
    active = Session(Search(1_730_000_000)).enable(b"request", 513)
    seen = active.remember(812, (3.17, 0.54))
    point = (1.49, 0.15)
    road = Corridor((point, (2.31, 0.43)))
    lost, view = seen.advance(783_000_000, 1.21, road, mapped=True)
    failed = lost.reject(783_000_000, point)
    retry, _ = failed.advance(798_000_000, 1.21, road, mapped=True)
    found = retry.remember(923_000_000, (3.11, 0.46))
    assert_that(
        (
            found.advance(978_000_000, 1.21, road, mapped=True)[1],
            found.advance(1_650_000_000, 1.21, road, mapped=True)[1],
        ),
        equal_to((("follow",), view)),
        "Reacquisition did not reset the previous loss",
    )


def test_stop_prevents_later_viewpoints_and_expiry() -> None:
    """A zero request withdraws the whole search."""
    active = Session(Search(1_730_000_000)).enable(b"request", 513)
    seen = active.remember(812, (3.17, 0.54))
    road = Corridor(((1.53, 0.38),))
    lost, _ = seen.advance(783_000_000, 1.21, road, mapped=True)
    stopped = lost.enable(bytes(16), 0)
    assert_that(
        (
            stopped.advance(873_000_000, 1.21, road, mapped=True)[1],
            stopped.advance(1_730_000_812, 1.21, road, mapped=True)[1],
        ),
        equal_to((("wait",), ("wait",))),
        "Stop did not silence the previous search",
    )


def test_a_request_can_rearm_after_a_superseded_expiry() -> None:
    """A later capture can restart the same request after expiry."""
    seen = Session(Search(1_730_000_000)).remember(812, (3.17, 0.54))
    active = seen.enable(b"request", 812)
    expired, _ = active.advance(1_730_000_812, 1.21, Corridor(()), mapped=False)
    cached = expired.remember(1_813_000_000, (2.91, -0.47))
    resumed = cached.enable(b"request", 1_813_000_000)
    assert_that(
        resumed.advance(2_013_000_000, 1.21, Corridor(()), mapped=False)[1],
        equal_to(("follow",)),
        "An expiry did not allow rearming from a newer observation",
    )


def test_forecasting_preserves_the_original_sightings_until_expiry() -> None:
    """Request a fresh decision every tick without refreshing the capture."""
    session = Session(Search(1_730_000_000)).enable(b"new", 17)
    seen = session.remember(51, (0.25, 0.1)).remember(441, (0.31, 0.1))
    first, event = seen.advance(
        512_000_000, 1.17, Corridor(()), mapped="predictive"
    )
    second, again = first.advance(
        1_722_111_003, 1.17, Corridor(()), mapped="predictive"
    )
    history = ((51, (0.25, 0.1)), (441, (0.31, 0.1)))
    desired = ("predict", b"new", (history, ((0.25, 0.1),), ()))
    assert_that(
        (
            event,
            again,
            second.advance(1_730_000_441, 1.17, Corridor(()), mapped=False)[1],
        ),
        equal_to((desired, desired, ("expire", b"new", 441))),
        "Planning did not preserve the acquisition deadline and history",
    )


def test_capture_on_deadline_cannot_replace_the_expiring_stamp() -> None:
    """Handle a camera callback delivered just before the timer."""
    session = Session(Search(1_730_000_000)).enable(b"new", 17)
    lost = session.remember(51, (0.25, 0.1))
    seen = lost.remember(1_730_000_051, (0.35, 0.2), strict=True)
    assert_that(
        seen.advance(1_730_000_051, 1.17, Corridor(()), mapped="predictive")[1],
        equal_to(("expire", b"new", 51)),
        "The late capture did not retain the old expiry stamp",
    )
