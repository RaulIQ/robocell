"""Ownership of an explicitly permitted map planner."""

from dataclasses import dataclass, replace
from typing import Self, final, override

from robocell_sim.robot.implementations.detection.recent import (
    GOAL_LIMIT,
    OBSERVATION,
)
from robocell_sim.robot.interfaces.predicting import (
    Directive,
    Episode,
    Reserving,
)


@final
@dataclass(frozen=True)
class Reservation(Reserving):
    """Fence stale commands and revoke travel before releasing the planner."""

    _episode: Episode | tuple[()] = ()
    _stamp: int = -1
    _action: str = ""
    _observed: int = -1

    @override
    def accept(self, directive: Directive, request: bytes, now: int) -> Self:
        episode, stamp, action, _ = directive
        owner, capture, deadline = episode
        allowed = (
            episode == self._episode if self._episode else action == "claim"
        )
        fresh = (
            self.ordered(stamp, action)
            and stamp - capture > OBSERVATION[-1]
            and max(stamp, now) < deadline
            and OBSERVATION.start <= now - stamp <= GOAL_LIMIT
        )
        selected = self
        if action == "release" and (
            episode == self._episode
            or (not self._episode and request == owner and capture <= now)
        ):
            return Reservation(
                (),
                max(min(stamp, now), self._stamp),
                "",
                max(capture + 1, self._observed),
            )
        if (
            allowed
            and request == owner
            and self.current(capture)
            and fresh
            and self._action not in {"scan", "waiting", "reacquired"}
        ):
            selected = replace(
                self, _episode=episode, _stamp=stamp, _action=action
            )
        return selected

    @override
    def ordered(self, stamp: int, action: str) -> bool:
        withdrawal = action == "scan" or (
            action == "hold" and self._action == "travel"
        )
        return stamp > self._stamp or (withdrawal and stamp == self._stamp)

    @override
    def current(self, stamp: int) -> bool:
        return stamp >= self._observed and (
            not self._episode or stamp >= self._episode[1]
        )

    @override
    def observe(self, stamp: int) -> Self:
        if self._episode and stamp > self._episode[1]:
            return replace(
                self, _action="reacquired", _observed=max(stamp, self._observed)
            )
        return replace(self, _observed=max(stamp, self._observed))

    @override
    def status(
        self, now: int, *, localized: bool = True
    ) -> tuple[Episode | tuple[()], str]:
        expired = (
            self._episode
            and now >= self._episode[2]
            and self._action != "reacquired"
        )
        action = (
            "suspended"
            if not localized and self._action == "travel"
            else self._action
        )
        return self._episode, "expired" if expired else action
