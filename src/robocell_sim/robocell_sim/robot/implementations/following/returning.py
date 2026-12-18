"""Home ownership independent of action handles, transforms and clocks."""

from dataclasses import dataclass, replace
from typing import Literal, Protocol, final, override

from robocell_sim.robot.interfaces.returning import Action, Event, Returning


@final
@dataclass(frozen=True)
class Return(Returning):
    """Keep the Home request separate from the lifetime of its Nav2 goal."""

    _goal: Literal["idle", "pending", "active", "canceling", "refused"] = "idle"
    _intent: Literal["home", "resume", "stop"] = "stop"
    _recovery: Literal["ready", "recovering", "failed"] = "ready"
    _retry: int = 0

    @override
    def event(self, event: Event, *, now: int = 0) -> "Return":
        match event:
            case "request":
                state = (
                    self
                    if self.busy() or not self.available()
                    else replace(self, _intent="home")
                )
            case "stop":
                state = replace(self, _intent="stop")
            case "ready" | "failed" | "recovering":
                state = _Transition(self, self._intent).localize(event)
            case _:
                state = _Transition(self, self._intent).action(event, now)
        return state

    @override
    def decision(self, *, released: bool, now: int = 0) -> Action:
        action: Action = "wait"
        if self._goal == "idle":
            if self.busy() and released and self._recovery == "ready":
                action = "start"
        elif self._intent != "home":
            retry = self._goal == "refused" and now >= self._retry
            action = "cancel" if self._goal == "active" or retry else "hold"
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


class _Update(Protocol):
    """Distinguish localization changes from action acknowledgments."""

    def localize(
        self, status: Literal["ready", "failed", "recovering"]
    ) -> Return: ...
    def action(self, event: Event, now: int) -> Return: ...


@final
@dataclass(frozen=True)
class _Transition(_Update):
    """Preserve interrupted Home intent through recovery and cancellation."""

    _state: Return
    _intent: Literal["home", "resume", "stop"]

    @override
    def localize(
        self, status: Literal["ready", "failed", "recovering"]
    ) -> "Return":
        intent = self._intent
        if status == "failed":
            intent = "stop"
        elif status == "recovering" and intent == "home":
            intent = "resume"
        return replace(self._state, _recovery=status, _intent=intent)

    @override
    def action(self, event: Event, now: int) -> "Return":
        match event:
            case "sent":
                state = replace(self._state, _goal="pending", _intent="home")
            case "accepted" | "refused":
                state = replace(
                    self._state,
                    _goal="active" if event == "accepted" else "refused",
                )
            case "cancel":
                state = replace(
                    self._state, _goal="canceling", _retry=now + 250_000_000
                )
            case _:
                resume = self._state.paused() and event != "succeeded"
                state = replace(
                    self._state,
                    _goal="idle",
                    _intent="home" if resume else "stop",
                )
        return state
