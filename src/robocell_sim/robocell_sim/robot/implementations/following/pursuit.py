"""State transitions for safe target following."""

from dataclasses import dataclass, replace
from typing import Literal, final, override

from robocell_sim.robot.interfaces.pursuing import (
    Decision,
    Event,
    Outcome,
    Pursuing,
    Stage,
)


@final
@dataclass(frozen=True, kw_only=True)
class Pursuit(Pursuing):
    """Coordinate operator intent, goal lifetime and target availability."""

    _intent: Literal["follow", "restart", "stop"]
    _stage: Stage
    _visible: bool
    _search: Literal["off", "ready", "active"] = "off"

    @override
    def toggle(self) -> "Pursuit":
        visible = self._visible and not self.searching()
        intent: Literal["restart", "follow"] = (
            "restart" if self.stopping() else "follow"
        )
        return replace(
            self,
            _intent="stop" if self.requested() else intent,
            _visible=visible,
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
        if self._intent == "restart" and stage in {"idle", "arrived", "blocked"}:
            return replace(self, _stage=stage, _intent="follow")
        return replace(self, _stage=stage)

    @override
    def event(self, event: Event, *, changed: bool = False) -> Outcome:
        search = self._stage in {"seeking", "viewpoint", "leaving"}
        match event:
            case "sent":
                return Outcome(
                    self.goal("seeking" if self.searching() else "pending"), "starting"
                )
            case "accepted":
                return (
                    Outcome(self.goal("viewpoint"), "searching")
                    if search
                    else Outcome(self.goal("active"), "following")
                )
            case "rejected":
                pending = self._stage in {"pending", "seeking"}
                current = (
                    pending
                    and not changed
                    and self._intent != "restart"
                    and search == self.searching()
                )
                pursuit = (
                    self.goal("blocked" if current and search else "idle")
                    if pending
                    else self
                )
                return Outcome(
                    pursuit.sight(visible=False)
                    if current and not search
                    else pursuit,
                    "rejected",
                    report=current and search,
                )
            case "cancel":
                return Outcome(
                    self.goal("leaving" if search else "canceling"),
                    "lost" if self.requested() else "canceling",
                )
            case "refused":
                return Outcome(
                    self.goal("viewpoint" if search else "active"), "refused"
                )
            case _:
                return self._finish(event, changed=changed)

    def _finish(self, event: Event, *, changed: bool) -> Outcome:
        if self._stage not in {"active", "viewpoint", "canceling", "leaving"}:
            return Outcome(self, "ended")
        completed = event in {"aborted", "succeeded"}
        search = (
            self._intent == "follow"
            and self.searching()
            and (self._stage == "viewpoint" or (self._stage == "leaving" and completed))
        )
        pursuit = self.goal("blocked" if search and not changed else "idle")
        if search and completed:
            return Outcome(
                pursuit,
                "inspected" if event == "succeeded" else "blocked",
                report=True,
            )
        return Outcome(pursuit, "canceled" if event == "canceled" else "ended")

    @override
    def decision(self) -> Decision:
        wanted = self._intent == "follow" and self._visible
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
        return self._intent != "stop"

    @override
    def stopping(self) -> bool:
        return self._intent != "follow" and not self.released()

    @override
    def released(self) -> bool:
        return not self.requested() and self._stage in {"idle", "arrived", "blocked"}
