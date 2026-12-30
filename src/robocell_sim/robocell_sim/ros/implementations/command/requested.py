"""One immutable Follow decision with its latest observation."""

from dataclasses import dataclass, replace
from typing import Protocol, Self, final, override

from rclpy.time import Time
from robocell_algorithms.interfaces.pursuing import Outcome, Pursuing

from robocell_sim.ros.interfaces.following import Following, Snapshot
from robocell_sim.ros.messages import PoseStamped


class _Request(Following, Protocol):
    """Preserve target observations across operator and Nav2 updates."""

    def offer(
        self,
        pose: PoseStamped,
        *,
        search: bool,
        visible: bool = False,
        supersede: bool = False,
    ) -> "Requested": ...
    def lose(self, reason: str) -> "Requested": ...
    def toggle(self) -> "Requested": ...
    def goal(self, outcome: Outcome) -> "Requested": ...


class _Ordering(Protocol):
    """Decide whether each stream can replace the active goal."""

    def viewpoint(self, stamp: int, *, visible: bool) -> tuple[Self, bool]: ...
    def sighting(
        self, pose: PoseStamped, *, searching: bool, visible: bool
    ) -> tuple[Self, bool]: ...
    def reset(self, *, detected: bool = False) -> Self: ...
    def confirm(self, reason: str) -> tuple[PoseStamped, ...]: ...
    def stamp(self, target: tuple[PoseStamped, ...]) -> int: ...


@final
@dataclass(frozen=True)
class _History(_Ordering):
    """Keep capture and publication order across visibility changes."""

    _capture: int = -1
    _publication: int = -1
    _detected: bool = False
    _pending: tuple[PoseStamped, ...] = ()

    @override
    def stamp(self, target: tuple[PoseStamped, ...]) -> int:
        return (
            Time.from_msg(target[0].header.stamp).nanoseconds
            if target
            else self._capture
        )

    @override
    def viewpoint(self, stamp: int, *, visible: bool) -> tuple[Self, bool]:
        if stamp < self._capture or stamp <= self._publication:
            return self, False
        return replace(self, _publication=stamp), not visible

    @override
    def sighting(
        self, pose: PoseStamped, *, searching: bool, visible: bool
    ) -> tuple[Self, bool]:
        stamp = self.stamp((pose,))
        if stamp < self.stamp(self._pending) or (
            not visible and stamp == self._capture
        ):
            return self, False
        if searching and stamp < self._publication and not self._detected:
            history = replace(self, _pending=(pose,))
            accepted = False
        else:
            history = replace(
                self, _capture=stamp, _pending=(), _detected=False
            )
            accepted = True
        return history, accepted

    @override
    def reset(self, *, detected: bool = False) -> Self:
        return replace(self, _detected=detected, _pending=())

    @override
    def confirm(self, reason: str) -> tuple[PoseStamped, ...]:
        return self._pending if reason == "reacquired" else ()


@final
@dataclass(frozen=True)
class Requested(_Request):
    """Preserve observation order across target loss and action callbacks."""

    _pursuit: Pursuing
    _target: tuple[PoseStamped, ...] = ()
    _history: _History = _History()
    _event: str = "idle"

    @override
    def snapshot(self) -> Snapshot:
        """Capture pursuit, event and observation at the same instant."""
        return (
            self._pursuit,
            self._event,
            self._target,
            self._history.stamp(self._target),
        )

    @override
    def offer(
        self,
        pose: PoseStamped,
        *,
        search: bool,
        visible: bool = False,
        supersede: bool = False,
    ) -> "Requested":
        """Keep ambiguous camera updates until detection confirms them."""
        if search:
            history, accepted = self._history.viewpoint(
                Time.from_msg(pose.header.stamp).nanoseconds, visible=visible
            )
            pursuit = self._pursuit.seek(
                changed=not self._target
                or self._target[0].pose.position != pose.pose.position
                or (
                    supersede
                    and self._target[0].pose.orientation
                    != pose.pose.orientation
                ),
                supersede=supersede,
            )
            event = "searching"
        else:
            history, accepted = self._history.sighting(
                pose,
                searching=self._pursuit.status().searching(),
                visible=visible,
            )
            pursuit = self._pursuit.sight(visible=True)
            event = self._event if pursuit.status().requested() else "ready"
        if accepted and (not search or pursuit.status().searching()):
            return Requested(pursuit, (pose,), history, event)
        return (
            self
            if history is self._history
            else replace(self, _history=history)
        )

    @override
    def lose(self, reason: str) -> "Requested":
        """Preserve both clocks across loss and cancellation."""
        state = Requested(
            self._pursuit.sight(visible=False),
            (),
            self._history.reset(detected=reason == "reacquired"),
            reason,
        )
        for pose in self._history.confirm(reason):
            return state.offer(pose, search=False)
        return state

    @override
    def toggle(self) -> "Requested":
        """Apply an operator request without losing the last observation."""
        pursuit = self._pursuit.toggle()
        return replace(
            self,
            _pursuit=pursuit,
            _history=self._history.reset(),
            _event="waiting" if pursuit.status().requested() else "canceled",
        )

    @override
    def goal(self, outcome: Outcome) -> "Requested":
        """Apply a Nav2 reply without refreshing the target."""
        pursuit, event, _ = outcome
        return replace(self, _pursuit=pursuit, _event=event)
