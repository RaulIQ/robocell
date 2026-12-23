"""State transitions for safe target following."""

from dataclasses import dataclass, replace
from typing import Literal, Protocol, final, override

from robocell_sim.robot.interfaces.pursuing import (
    Decision,
    Event,
    Outcome,
    Progress,
    Pursuing,
    Response,
    Stage,
)


@final
@dataclass(frozen=True, kw_only=True)
class Pursuit(Pursuing):
    """Coordinate operator intent, goal lifetime and target availability."""

    _intent: Literal["follow", "restart", "stop"]
    _stage: Stage
    _visible: bool
    _search: Literal["off", "ready", "active", "replace"] = "off"

    @override
    def toggle(self) -> "Pursuit":
        visible = self._visible and not self.status().searching()
        intent: Literal["restart", "follow"] = (
            "restart" if self.status().stopping() else "follow"
        )
        return replace(
            self,
            _intent="stop" if self.status().requested() else intent,
            _visible=visible,
            _search="ready"
            if visible and not self.status().requested()
            else "off",
        )

    @override
    def sight(self, *, visible: bool) -> "Pursuit":
        search = (
            "ready"
            if self.status().requested()
            and (visible or self.status().searching())
            else self._search
        )
        return replace(self, _visible=visible, _search=search)

    @override
    def seek(
        self, *, changed: bool = False, supersede: bool = False
    ) -> "Pursuit":
        if self.status().requested() and (supersede or self._search != "off"):
            stage = (
                "idle" if changed and self._stage == "blocked" else self._stage
            )
            moving = self._stage in {"seeking", "viewpoint"}
            pending = self._search == "replace" or (supersede and changed)
            return replace(
                self,
                _stage=stage,
                _visible=True,
                _search="replace" if moving and pending else "active",
            )
        return self

    @override
    def status(self) -> Progress:
        return _Progress(self._intent, self._stage, self._visible, self._search)

    @override
    def response(self) -> Response:
        return _Response(self, self._intent, self._stage)


@final
@dataclass(frozen=True)
class _Progress(Progress):
    """Translate operator intent and goal ownership into motion decisions."""

    _intent: Literal["follow", "restart", "stop"]
    _stage: Stage
    _visible: bool
    _search: Literal["off", "ready", "active", "replace"] = "off"

    @override
    def searching(self) -> bool:
        return self._search in {"active", "replace"}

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
            self._search == "replace"
            or not wanted
            or (self._stage == "viewpoint") != self.searching()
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
    def released(self, *, motion: bool = False) -> bool:
        return (motion or not self.requested()) and self._stage in {
            "idle",
            "arrived",
            "blocked",
        }


class _Replies(Response, Protocol):
    """Distinguish late replies from responses to a current goal."""

    def reject(self, *, changed: bool) -> Outcome: ...
    def finish(self, event: Event, *, changed: bool) -> Outcome: ...
    def submit(self, event: Event) -> Outcome: ...


@final
@dataclass(frozen=True)
class _Response(_Replies):
    """Reconcile a Nav2 action with the operator request."""

    _pursuit: Pursuit
    _intent: str
    _stage: Stage

    @override
    def goal(self, stage: Stage) -> "Pursuit":
        if self._intent == "restart" and stage in {
            "idle",
            "arrived",
            "blocked",
        }:
            return replace(self._pursuit, _stage=stage, _intent="follow")
        return (
            replace(self._pursuit, _stage=stage, _search="active")
            if stage == "seeking"
            else replace(self._pursuit, _stage=stage)
        )

    @override
    def event(self, event: Event, *, changed: bool = False) -> Outcome:
        if event == "rejected":
            outcome = self.reject(changed=changed)
        elif event in {"sent", "accepted", "cancel", "refused"}:
            outcome = self.submit(event)
        else:
            outcome = self.finish(event, changed=changed)
        return outcome

    @override
    def submit(self, event: Event) -> Outcome:
        search = self._stage in {"seeking", "viewpoint", "leaving"}
        state = self._pursuit.status()
        stage: Stage
        if event == "sent":
            stage, label = (
                ("seeking" if state.searching() else "pending"),
                "starting",
            )
        elif event == "cancel":
            stage, label = (
                ("leaving" if search else "canceling"),
                ("lost" if state.requested() else "canceling"),
            )
        else:
            stage = "viewpoint" if search else "active"
            label = (
                "refused"
                if event == "refused"
                else ("searching" if search else "following")
            )
        return self.goal(stage), label, False

    @override
    def reject(self, *, changed: bool) -> Outcome:
        if self._stage not in {"pending", "seeking"}:
            return self._pursuit, "rejected", False
        search = self._stage == "seeking"
        current = (
            not changed
            and self._intent != "restart"
            and search == self._pursuit.status().searching()
        )
        pursuit = self.goal("blocked" if current and search else "idle")
        if current and not search:
            pursuit = pursuit.sight(visible=False)
        return pursuit, "rejected", current and search

    @override
    def finish(self, event: Event, *, changed: bool) -> Outcome:
        if self._stage not in {"active", "viewpoint", "canceling", "leaving"}:
            return self._pursuit, "ended", False
        completed = event in {"aborted", "succeeded"}
        search = (
            self._intent == "follow"
            and self._pursuit.status().searching()
            and (
                self._stage == "viewpoint"
                or (self._stage == "leaving" and completed)
            )
        )
        pursuit = self.goal("blocked" if search and not changed else "idle")
        label = "canceled" if event == "canceled" else "ended"
        if search and completed:
            label = "inspected" if event == "succeeded" else "blocked"
        return pursuit, label, search and completed
