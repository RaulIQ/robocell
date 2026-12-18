"""Protect mapping when wheel odometry disagrees with depth."""

from dataclasses import dataclass, replace
from math import dist, isfinite
from typing import Literal, Protocol, Self, final, override

from robocell_sim.depth import Depth
from robocell_sim.reference_frame import Candidate, ReferenceFrame
from robocell_sim.references import Correction, Match, References

Motion = tuple[int, float, float, tuple[float, float]]
_Phase = Literal["mapping", "entering", "localization", "leaving"]
_Attempt = tuple[int, bool]
_Ranges = tuple[float, ...]
_Scan = tuple[int, tuple[float, float], _Ranges]
_History = tuple[Match, ...]

_REST = 0.02
_SKEW = 200_000_000
_TURN = 0.18
_INTERVAL = 1_000_000_000
_LIFETIME = 1_500_000_000
_TIMEOUT = 25_000_000_000
_NODES = 3


class _Progress(Protocol):
    """Recovery state visible to service callbacks."""

    def stage(self) -> tuple[_Phase, bool]: ...
    def modes(self) -> tuple[str, str]: ...
    def timing(self) -> tuple[int, int]: ...


@final
@dataclass(frozen=True)
class _Status(_Progress):
    """Actual and requested service modes at one simulation instant."""

    _phase: _Phase
    _attempt: _Attempt
    _stamp: int

    @override
    def stage(self) -> tuple[_Phase, bool]:
        return self._phase, self._attempt[1]

    @override
    def modes(self) -> tuple[str, str]:
        return (
            "mapping"
            if self._phase in {"mapping", "entering"}
            else "localization",
            "mapping"
            if self._phase in {"mapping", "leaving"}
            else "localization",
        )

    @override
    def timing(self) -> tuple[int, int]:
        return self._attempt[0], self._stamp


class _Lifecycle(Protocol):
    """Manage a bounded attempt to resume mapping."""

    def trigger(self, stamp: int, *, manual: bool = False) -> "Recovery": ...
    def advance(self, stamp: int) -> "Recovery": ...
    def acknowledge(self, stamp: int = 0) -> "Recovery": ...


@final
@dataclass(frozen=True)
class _Control(_Lifecycle):
    """Simulation time budget and transitions around service requests."""

    _state: "Recovery"
    _status: _Progress
    _survey: "_Survey"
    _evidence: "_Evidence"

    @override
    def trigger(self, stamp: int, *, manual: bool = False) -> "Recovery":
        phase, failed = self._status.stage()
        if phase == "mapping" or (phase == "localization" and failed):
            return Recovery(
                "entering" if phase == "mapping" else "localization",
                (stamp, False),
                self._survey.reset(manual=manual),
                _Evidence(stamp),
            )
        return self._state

    @override
    def advance(self, stamp: int) -> "Recovery":
        phase, failed = self._status.stage()
        started, previous = self._status.timing()
        if not failed and phase != "mapping" and stamp - started > _TIMEOUT:
            return replace(
                self._state,
                _attempt=(started, True),
                _evidence=_Evidence(previous),
            )
        return self._state

    @override
    def acknowledge(self, stamp: int = 0) -> "Recovery":
        state = self._state
        phase, failed = self._status.stage()
        started, previous = self._status.timing()
        if phase == "entering":
            state = replace(
                state,
                _phase="localization",
                _evidence=replace(self._evidence, _stamp=max(stamp, previous)),
            )
        elif phase == "leaving":
            state = Recovery(
                _attempt=(started, True) if failed else (0, False),
                _survey=self._survey,
                _evidence=_Evidence(stamp),
            )
        return state


class _Measuring(Protocol):
    """Depth and wheel evidence for slip and release."""

    def reset(self, *, manual: bool) -> Self: ...
    def receive(self, motion: Motion, started: int) -> tuple[Self, bool]: ...
    def scan(self, stamp: int, ranges: _Ranges) -> tuple[Self, bool]: ...
    def travel(self) -> tuple[float, float]: ...
    def ready(self) -> tuple[bool, bool]: ...


@final
@dataclass(frozen=True)
class _Survey(_Measuring):
    """Wheel motion against the loaded map and the latest scan baseline."""

    _motion: Motion = (-1, 0.0, 0.0, (0.0, 0.0))
    _loaded: bool = False
    _baseline: tuple[_Scan, ...] = ()
    _impact: tuple[float, ...] = ()

    @override
    def reset(self, *, manual: bool) -> Self:
        return replace(
            self, _baseline=(), _impact=(self._motion[1],) if manual else ()
        )

    @override
    def ready(self) -> tuple[bool, bool]:
        return self._loaded, not self._impact

    @override
    def receive(self, motion: Motion, started: int) -> tuple[Self, bool]:
        stamp, speed, _, _ = motion
        if stamp <= self._motion[0]:
            return self, False
        released = (
            bool(self._impact)
            and stamp > started
            and (abs(speed) <= _REST or self._impact[0] * speed < 0)
        )
        return replace(
            self, _motion=motion, _impact=() if released else self._impact
        ), released

    @override
    def travel(self) -> tuple[float, float]:
        _, _, angular, position = self._motion
        return dist(self._baseline[0][1], position), angular

    @override
    def scan(self, stamp: int, ranges: _Ranges) -> tuple[Self, bool]:
        moment, _, angular, position = self._motion
        baseline: tuple[_Scan, ...] = ((stamp, position, ranges),)
        blocked = False
        if moment < 0 or abs(stamp - moment) > _SKEW or abs(angular) > _TURN:
            baseline = ()
        elif self._baseline:
            elapsed = stamp - self._baseline[0][0]
            if elapsed < _INTERVAL:
                baseline = self._baseline
            blocked = _INTERVAL <= elapsed <= _LIFETIME and Depth(
                self._baseline[0][2]
            ).blocked(ranges, self.travel()[0])
        return replace(self, _baseline=baseline), blocked


class _Observing(Protocol):
    """Match settled map corrections to distinct observations."""

    def enqueue(self, candidate: Candidate) -> Self: ...
    def settle(
        self, now: int, stamp: int, correction: Correction | tuple[()]
    ) -> tuple[Match, ...]: ...
    def oldest(self, now: int) -> tuple[int, ...]: ...
    def observe(self, observation: Match, stamp: int) -> tuple[Self, bool]: ...
    def history(self) -> tuple[int, _History]: ...


@final
@dataclass(frozen=True)
class _Evidence(_Observing):
    """Preserve observation order while transforms catch up to localization."""

    _stamp: int = 0
    _pending: tuple[Candidate, ...] = ()
    _confirmations: _History = ()
    _transform: int = 0

    @override
    def history(self) -> tuple[int, _History]:
        return self._stamp, self._confirmations

    @override
    def enqueue(self, candidate: Candidate) -> Self:
        return replace(
            self, _stamp=candidate[0], _pending=(*self._pending, candidate)
        )

    @override
    def oldest(self, now: int) -> tuple[int, ...]:
        if self._pending and now >= self._pending[0][1]:
            return (self._pending[0][0],)
        return ()

    @override
    def settle(
        self, now: int, stamp: int, correction: Correction | tuple[()]
    ) -> tuple[Match, ...]:
        candidates = tuple(item for item in self._pending if item[0] <= stamp)
        if candidates and stamp > self._transform:
            _, deadline, reference, original = candidates[-1]
            source = original or correction
            if now >= deadline and source and all(map(isfinite, source)):
                return ((*reference, source),)
        return ()

    @override
    def observe(self, observation: Match, stamp: int) -> tuple[Self, bool]:
        references = References(self._confirmations)
        consistent = references.confirmed(observation)
        return replace(
            self,
            _stamp=max(self._stamp, stamp),
            _pending=tuple(
                item
                for item in self._pending
                if not consistent and item[0] > stamp
            ),
            _confirmations=(references.retained(observation),),
            _transform=stamp,
        ), consistent


class _Locating(Protocol):
    """Localization observations for the active attempt."""

    def ready(self) -> bool: ...
    def match(
        self,
        now: int,
        frame: ReferenceFrame,
        *,
        nodes: int = 0,
        correction: Correction | tuple[()] = (),
    ) -> "Recovery": ...
    def confirm(
        self, now: int, stamp: int, correction: Correction | tuple[()] = ()
    ) -> tuple["Recovery", _History]: ...
    def oldest(self, now: int) -> tuple[int, ...]: ...
    def history(self) -> tuple[int, _History]: ...


@final
@dataclass(frozen=True)
class _Localization(_Locating):
    """Use only the observations attributable to this attempt."""

    _state: "Recovery"
    _survey: _Survey
    _evidence: _Evidence

    @override
    def ready(self) -> bool:
        phase, _ = self._state.status().stage()
        _, released = self._survey.ready()
        return phase == "localization" and released

    @override
    def history(self) -> tuple[int, _History]:
        return self._evidence.history()

    @override
    def oldest(self, now: int) -> tuple[int, ...]:
        return self._evidence.oldest(now)

    @override
    def match(
        self,
        now: int,
        frame: ReferenceFrame,
        *,
        nodes: int = 0,
        correction: Correction | tuple[()] = (),
    ) -> "Recovery":
        state = self._state
        if not self._survey.ready()[0] and nodes >= _NODES:
            state = replace(state, _survey=replace(self._survey, _loaded=True))
        if (
            self.ready()
            and not state.status().stage()[1]
            and frame.accepted(self.history()[0])
        ):
            state = replace(
                state,
                _evidence=self._evidence.enqueue(
                    frame.candidate(now, correction)
                ),
            )
        return state

    @override
    def confirm(
        self, now: int, stamp: int, correction: Correction | tuple[()] = ()
    ) -> tuple["Recovery", _History]:
        matches = self._evidence.settle(now, stamp, correction)
        if not matches or not self.ready() or self._state.status().stage()[1]:
            return self._state, ()
        evidence, consistent = self._evidence.observe(matches[0], stamp)
        return replace(
            self._state,
            _phase="leaving" if consistent else "localization",
            _evidence=evidence,
        ), matches


class _Recovering(Protocol):
    """Immutable recovery session driven by sensor and timer callbacks."""

    def status(self) -> _Progress: ...
    def control(self) -> _Lifecycle: ...
    def localization(self) -> _Locating: ...
    def receive(self, motion: Motion) -> Self: ...
    def scan(
        self, now: int, stamp: int, ranges: _Ranges
    ) -> tuple["Recovery", tuple[float, ...]]: ...


@final
@dataclass(frozen=True)
class Recovery(_Recovering):
    """Track a localization attempt until RTAB-Map confirms mapping again."""

    _phase: _Phase = "mapping"
    _attempt: _Attempt = (0, False)
    _survey: _Survey = _Survey()
    _evidence: _Evidence = _Evidence()

    @override
    def status(self) -> _Progress:
        """Report service modes and the simulation deadline."""
        return _Status(self._phase, self._attempt, self._evidence.history()[0])

    @override
    def control(self) -> _Lifecycle:
        """Handle service and timer transitions."""
        return _Control(self, self.status(), self._survey, self._evidence)

    @override
    def localization(self) -> _Locating:
        """Process observations against the current map."""
        return _Localization(self, self._survey, self._evidence)

    @override
    def receive(self, motion: Motion) -> Self:
        """Reset the evidence cutoff after the wheels stop or reverse."""
        survey, released = self._survey.receive(motion, self._attempt[0])
        evidence = self._evidence
        if released:
            evidence = replace(
                evidence, _stamp=max(evidence.history()[0], motion[0])
            )
        return replace(self, _survey=survey, _evidence=evidence)

    @override
    def scan(
        self, now: int, stamp: int, ranges: _Ranges
    ) -> tuple["Recovery", tuple[float, ...]]:
        """Detect wheel slip against successive scans of a loaded map."""
        state: Recovery = self
        travel: tuple[float, ...] = ()
        if (
            self._survey.ready()[0]
            and self._phase == "mapping"
            and stamp > self._evidence.history()[0]
        ):
            survey, blocked = self._survey.scan(stamp, ranges)
            if blocked:
                state = self.control().trigger(now)
                travel = self._survey.travel()
            else:
                state = replace(
                    self,
                    _survey=survey,
                    _evidence=replace(self._evidence, _stamp=stamp),
                )
        return state, travel
