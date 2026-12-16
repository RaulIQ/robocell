"""Follow status rendered in a Tk control panel."""

from __future__ import annotations

from dataclasses import dataclass
from tkinter import ttk
from typing import TYPE_CHECKING, final, override

from robocell_sim.display.interfaces.follow_view import FollowView

if TYPE_CHECKING:
    from robocell_sim.ros.interfaces.navigation import Status


@final
@dataclass(frozen=True)
class Labeled(FollowView):
    """Display follow status using the panel's label and button."""

    _status: ttk.Label
    _button: ttk.Button

    @override
    def status(self, text: str) -> None:
        self._status.configure(text=text)

    @override
    def button(self, text: str) -> None:
        self._button.configure(text=text)

    @override
    def enabled(self, *, value: bool) -> None:
        self._button.state(["!disabled" if value else "disabled"])


def present(
    state: Status, follow: FollowView, home: FollowView | None, *, available: bool
) -> None:
    """Render the operator's next actions from the current navigation state."""
    pursuit = state.pursuit
    follow.button("Cancel follow" if pursuit.requested() else "Follow cube")
    follow.enabled(value=not state.home.busy() and not pursuit.stopping())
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
            "searching": "Searching for target",
            "inspected": "Trying another viewpoint",
            "blocked": "Search route blocked",
            "expired": "Search expired",
            "canceling": "Canceling follow",
            "canceled": "Follow canceled",
            "ended": "Follow ended",
            "rejected": "Nav2 rejected the cube goal",
            "refused": "Nav2 did not cancel the goal",
        }.get(state.target, f"Target {state.target}{suffix}")
    )
    if home is None:
        return
    home.button("Cancel home" if state.home.busy() else "Home")
    home.enabled(value=available)
    if not state.home.available():
        home.status("Home stopped because localization recovery failed")
    elif not available:
        home.status("SLAM unavailable")
    elif state.home.paused():
        home.status("Home paused for localization")
    else:
        home.status(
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
            }[state.trip]
        )
