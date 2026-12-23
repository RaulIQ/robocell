"""Follow and Home status rendered from navigation decisions."""

from __future__ import annotations

from dataclasses import dataclass
from typing import TYPE_CHECKING, final

if TYPE_CHECKING:
    from robocell_sim.display.interfaces.follow_view import FollowView
    from robocell_sim.ros.interfaces.navigation import Status


@final
@dataclass(frozen=True)
class Feedback:
    """Operator actions offered in the current navigation state."""

    _follow: FollowView
    _home: tuple[FollowView, ...]

    def __call__(self, state: Status, *, available: bool) -> None:
        """Render Follow and any available Home controls."""
        pursuit, target = state.follow()
        returning, _ = state.returning()
        follow = self._follow
        follow.button("Cancel follow" if pursuit.requested() else "Follow cube")
        follow.enabled(value=not returning.busy() and not pursuit.stopping())
        suffix = " · waiting" if pursuit.requested() else ""
        follow.status(
            {
                "idle": "",
                "ready": "Target ready",
                "detected": "Target detected",
                "waiting": "Waiting for a fresh cube pose",
                "starting": "Starting follow",
                "unavailable": "Waiting for Nav2 and the cube pose",
                "following": "Following cube",
                "scan": "Waiting to scan",
                "scanning": "Turning to find the cube",
                "passive": "Stopped · select Follow cube to restart",
                "searching": "Searching for target",
                "inspected": "Trying another viewpoint",
                "blocked": "Search route blocked",
                "expired": "Search expired",
                "canceling": "Canceling follow",
                "canceled": "Follow canceled",
                "ended": "Follow ended",
                "rejected": "Nav2 rejected the cube goal",
                "refused": "Nav2 did not cancel the goal",
            }.get(target, f"Target {target}{suffix}")
        )
        for home in self._home:
            _Home(home)(state, available=available)


@final
@dataclass(frozen=True)
class _Home:
    """Home readiness and cancellation controls."""

    _home: FollowView

    def __call__(self, state: Status, *, available: bool) -> None:
        """Offer Home while localization and navigation permit it."""
        returning, _ = state.returning()
        self._home.button("Cancel home" if returning.busy() else "Home")
        self._home.enabled(value=available)
        _Message(self._home)(state, available=available)


@final
@dataclass(frozen=True)
class _Message:
    """Home status with localization failures taking priority."""

    _home: FollowView

    def __call__(self, state: Status, *, available: bool) -> None:
        """Display readiness or the latest trip result."""
        returning, trip = state.returning()
        if not returning.available():
            self._home.status(
                "Home stopped because localization recovery failed"
            )
        elif not available:
            self._home.status("SLAM unavailable")
        elif returning.paused():
            self._home.status("Home paused for localization")
        else:
            self._home.status(
                {
                    "ready": "Home ready",
                    "waiting": "Waiting for navigation",
                    "returning": "Returning home",
                    "reached": "Home reached",
                    "ended": "Home navigation ended",
                    "canceling": "Canceling home",
                    "canceled": "Home canceled",
                    "unavailable": "Nav2 unavailable",
                    "rejected": "Home goal rejected",
                    "refused": "Nav2 did not cancel Home",
                }[trip]
            )
