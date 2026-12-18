"""Handover between pursuit and a return to the start pose."""

from dataclasses import dataclass
from typing import Literal, Protocol, final, override

from robocell_sim.robot.interfaces.coordinating import (
    Change,
    Coordinating,
    Decision,
    Status,
)
from robocell_sim.robot.interfaces.returning import Event, Returning


class _Handoff(Coordinating, Protocol):
    """Distinguish operator commands from localization updates."""

    def request(
        self, event: Literal["follow", "home", "stop"], *, fresh: bool
    ) -> tuple["Trip", Decision]: ...
    def advance(
        self, *, fresh: bool, released: bool, now: int
    ) -> tuple["Trip", Decision]: ...


@final
@dataclass(frozen=True)
class Trip(_Handoff):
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
        match event:
            case "home" | "stop" | "follow":
                return self.request(event, fresh=fresh)
            case "refresh":
                trip = self
            case _:
                trip = self.goal(event, self._event)
        return trip.advance(fresh=fresh, released=released, now=now)

    @override
    def request(
        self, event: Literal["follow", "home", "stop"], *, fresh: bool
    ) -> tuple["Trip", Decision]:
        if event == "follow":
            result: tuple[Trip, Decision] = (
                self,
                "wait" if self._state.busy() else "follow",
            )
        elif event == "home" and not self._state.busy():
            result = (
                (self.goal("request", "waiting"), "stop")
                if fresh and self._state.available()
                else (self, "wait")
            )
        else:
            result = (
                self.goal(
                    "stop", "canceled" if self._state.busy() else self._event
                ),
                "stop",
            )
        return result

    @override
    def advance(
        self, *, fresh: bool, released: bool, now: int
    ) -> tuple["Trip", Decision]:
        state = self._state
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
