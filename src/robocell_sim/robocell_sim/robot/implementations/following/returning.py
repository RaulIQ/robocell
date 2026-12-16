"""Home ownership independent of action handles, transforms and clocks."""

from dataclasses import dataclass, replace
from typing import Literal, final, override

from robocell_sim.robot.interfaces.returning import Action, Event, Returning


@final
@dataclass(frozen=True)
class Return(Returning):
    """Keep the Home request separate from the lifetime of its Nav2 goal."""

    _goal: Literal["idle", "pending", "active", "canceling", "refused"] = "idle"
    _intent: Literal["home", "resume", "stop"] = "stop"
    _recovery: Literal["ready", "recovering", "failed"] = "ready"

    @override
    def event(self, event: Event) -> "Return":
        match event:
            case "request":
                state = (
                    self
                    if self.busy() or not self.available()
                    else replace(self, _intent="home")
                )
            case "stop":
                state = replace(
                    self,
                    _intent="stop",
                    _goal="active" if self._goal == "refused" else self._goal,
                )
            case "ready" | "failed" | "recovering":
                state = self._localize(event)
            case _:
                state = self._action(event)
        return state

    def _localize(
        self, status: Literal["ready", "failed", "recovering"]
    ) -> "Return":
        intent = self._intent
        if status == "failed":
            intent = "stop"
        elif status == "recovering" and intent == "home":
            intent = "resume"
        return replace(self, _recovery=status, _intent=intent)

    def _action(self, event: Event) -> "Return":
        match event:
            case "sent":
                state = replace(self, _goal="pending", _intent="home")
            case "accepted":
                state = replace(self, _goal="active")
            case "cancel" | "refused":
                state = replace(
                    self, _goal="canceling" if event == "cancel" else "refused"
                )
            case _:
                resume = self.paused() and event != "succeeded"
                state = replace(
                    self, _goal="idle", _intent="home" if resume else "stop"
                )
        return state

    @override
    def decision(self, *, released: bool) -> Action:
        action: Action = "wait"
        if self._goal == "idle":
            if self.busy() and released and self._recovery == "ready":
                action = "start"
        elif self._intent != "home":
            action = "cancel" if self._goal == "active" else "hold"
        return action

    @override
    def busy(self) -> bool:
        return self._intent != "stop" or self._goal != "idle"

    @override
    def paused(self) -> bool:
        return self._intent == "resume" or (
            self._intent == "home" and self._recovery == "recovering"
        )

    @override
    def available(self) -> bool:
        return self._recovery != "failed"
