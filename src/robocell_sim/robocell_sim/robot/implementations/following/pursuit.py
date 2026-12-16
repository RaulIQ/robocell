"""State transitions for safe target following."""

from dataclasses import dataclass, replace
from typing import Literal, final, override

from robocell_sim.robot.interfaces.pursuing import Decision, Pursuing, Stage


@final
@dataclass(frozen=True, kw_only=True)
class Pursuit(Pursuing):
    """Coordinate operator intent, goal lifetime and target availability."""

    _intent: Literal["follow", "stop"]
    _stage: Stage
    _visible: bool
    _search: Literal["off", "ready", "active"] = "off"

    @override
    def toggle(self) -> "Pursuit":
        visible = self._visible and not self.searching()
        return replace(
            self, _intent="stop" if self.requested() else "follow", _visible=visible,
            _search="ready" if visible and not self.requested() else "off",
        )

    @override
    def sight(self, *, visible: bool) -> "Pursuit":
        search = "ready" if self.requested() and (visible or self.searching()) else self._search
        return replace(self, _visible=visible, _search=search)

    @override
    def seek(self, *, changed: bool = False) -> "Pursuit":
        if self.requested() and self._search in {"ready", "active"}:
            stage = "idle" if changed and self._stage == "blocked" else self._stage
            return replace(self, _stage=stage, _visible=True, _search="active")
        return self

    @override
    def searching(self) -> bool:
        return self._search == "active"

    @override
    def goal(self, stage: Stage) -> "Pursuit":
        return replace(self, _stage=stage)

    @override
    def decision(self) -> Decision:
        wanted = self.requested() and self._visible
        result: Decision = "wait"
        if wanted and (
            self._stage == "idle"
            or (self._stage in {"arrived", "blocked"} and not self.searching())
        ):
            result = "start"
        elif self._stage in {"active", "viewpoint"} and (
            not wanted or (self._stage == "viewpoint") != self.searching()
        ):
            result = "cancel"
        return result

    @override
    def requested(self) -> bool:
        return self._intent == "follow"

    @override
    def stopping(self) -> bool:
        return not self.requested() and not self.released()

    @override
    def released(self) -> bool:
        return not self.requested() and self._stage in {"idle", "arrived", "blocked"}
