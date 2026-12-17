"""Handover between pursuit and a return to the start pose."""

from dataclasses import dataclass
from typing import final, override

from robocell_sim.robot.implementations.following.returning import Return
from robocell_sim.robot.interfaces.coordinating import Change, Coordinating, Decision
from robocell_sim.robot.interfaces.returning import Event


@final
@dataclass(frozen=True)
class Trip(Coordinating):
    """Keep Home exclusive from the request until the last goal releases motion."""

    state: Return
    event: str = "ready"
    action: Decision = "wait"

    @override
    def goal(self, event: Event, label: str) -> "Trip":
        return Trip(self.state.event(event), label)

    @override
    def change(
        self, event: Change, *, fresh: bool, released: bool, now: int = 0
    ) -> "Trip":
        if event == "follow":
            return Trip(self.state, self.event, "wait" if self.state.busy() else "follow")
        if event == "home" and not self.state.busy():
            if fresh and self.state.available():
                return Trip(self.state.event("request"), "waiting", "stop")
            return Trip(self.state, self.event)
        if event == "home" or event == "stop":
            label = "canceled" if self.state.busy() else self.event
            return Trip(self.state.event("stop"), label, "stop")
        state = self.state if event == "refresh" else self.state.event(event)
        label = self.event
        if state.busy() and not fresh:
            state = state.event("stop")
            label = "canceled"
        action = state.decision(released=released, now=now)
        if action == "cancel":
            return Trip(state.event("cancel", now=now), "canceling", action)
        return Trip(state, label, action)
