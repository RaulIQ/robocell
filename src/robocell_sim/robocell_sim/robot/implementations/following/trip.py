"""Handover between pursuit and a return to the start pose."""

from dataclasses import dataclass
from typing import final, override

from robocell_sim.robot.interfaces.coordinating import (
    Change,
    Coordinating,
    Decision,
    Status,
)
from robocell_sim.robot.interfaces.returning import Event, Returning


@final
@dataclass(frozen=True)
class Trip(Coordinating):
    """Keep Home exclusive until the last goal releases motion."""

    _state: Returning
    _event: str = "ready"

    @override
    def goal(self, event: Event, label: str) -> "Trip":
        return Trip(self._state.event(event), label)

    @override
    def change(
        self, event: Change, *, fresh: bool, released: bool, now: int = 0
    ) -> tuple["Trip", Decision]:
        if event == "follow":
            return self, "wait" if self._state.busy() else "follow"
        if event == "home" and not self._state.busy():
            if fresh and self._state.available():
                return Trip(self._state.event("request"), "waiting"), "stop"
            return self, "wait"
        if event == "home" or event == "stop":
            label = "canceled" if self._state.busy() else self._event
            return Trip(self._state.event("stop"), label), "stop"
        state = self._state if event == "refresh" else self._state.event(event)
        label = self._event
        if state.busy() and not fresh:
            state = state.event("stop")
            label = "canceled"
        action = state.decision(released=released, now=now)
        if action == "cancel":
            return Trip(state.event("cancel", now=now), "canceling"), action
        return Trip(state, label), action

    @override
    def status(self) -> Status:
        return self._state, self._event
