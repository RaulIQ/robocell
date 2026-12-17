"""Evidence used to protect the map when wheel odometry disagrees with depth."""

from collections.abc import Sequence
from dataclasses import dataclass, replace
from math import dist, isfinite, remainder, tau
from statistics import median
from typing import Literal, Protocol, final, override

Correction = tuple[float, float, float]

_MIN_TRAVEL = 0.1
_MIN_POINTS = 60
_CONFIRMATIONS = 1
_TOLERANCE = 0.08


@final
@dataclass(frozen=True)
class Match:
    """Map correction associated with an RTAB-Map reference observation."""

    loop: int
    proximity: int
    correction: Correction


def blocked(before: Sequence[float], after: Sequence[float], travel: float) -> bool:
    """Detect wheel travel while overlapping depth returns stay in place."""
    if len(before) != len(after) or travel < _MIN_TRAVEL:
        return False
    changes = [
        abs(left - right)
        for left, right in zip(before, after, strict=True)
        if isfinite(left) and isfinite(right)
    ]
    return len(changes) >= _MIN_POINTS and median(changes) < 0.45 * travel


def released(impact: float, speed: float) -> bool:
    """Accept new evidence once the wheels stop or reverse after contact."""
    return abs(speed) <= 0.02 or impact * speed < 0


def accepted(stamp: int, previous: int, loop: int, proximity: int) -> bool:
    """Count each new accepted RTAB-Map observation once."""
    return stamp > previous and (loop > 0 or proximity > 0)


def retained(match: Match, history: Sequence[Match]) -> Match:
    """Keep a visual reference until another visual observation replaces it."""
    if history and history[-1].loop > 0 and match.loop <= 0:
        return history[-1]
    return match


def confirmed(match: Match, history: Sequence[Match]) -> bool:
    """Require agreement across distinct map reference nodes."""
    return len(history) == _CONFIRMATIONS and all(
        any(
            node > 0 and node not in (previous.loop, previous.proximity)
            for node in (match.loop, match.proximity)
        )
        and dist(match.correction[:2], previous.correction[:2]) < _TOLERANCE
        and abs(remainder(match.correction[2] - previous.correction[2], tau))
        < _TOLERANCE
        for previous in history
    )


@final
@dataclass(frozen=True)
class Motion:
    """Wheel motion and position at one odometry timestamp."""

    stamp: int
    speed: float
    angular: float
    position: tuple[float, float]


@final
@dataclass(frozen=True)
class Scan:
    """Depth baseline paired with the position at acquisition."""

    stamp: int
    position: tuple[float, float]
    ranges: tuple[float, ...]


@final
@dataclass(frozen=True)
class Survey:
    """Track wheel motion against the loaded map and the latest scan baseline."""

    motion: Motion = Motion(-1, 0.0, 0.0, (0.0, 0.0))
    loaded: bool = False
    baseline: tuple[Scan, ...] = ()
    impact: tuple[float, ...] = ()


class _Settling(Protocol):
    """An observation whose correction may arrive later."""

    def settle(
        self, now: int, correction: Correction | tuple[()] = ()
    ) -> tuple[Match, ...]: ...


@final
@dataclass(frozen=True)
class Candidate(_Settling):
    """A source correction and the earliest time its reference can settle."""

    stamp: int
    deadline: int
    _reference: tuple[int, int]
    _correction: Correction | tuple[()]

    @override
    def settle(
        self, now: int, correction: Correction | tuple[()] = ()
    ) -> tuple[Match, ...]:
        """Prefer the original correction over a delayed broadcast."""
        source = self._correction or correction
        if now >= self.deadline and source and all(map(isfinite, source)):
            return (Match(*self._reference, source),)
        return ()


@final
@dataclass(frozen=True)
class Evidence:
    """Preserve observation order while transforms catch up to localization."""

    stamp: int = 0
    pending: tuple[Candidate, ...] = ()
    confirmations: tuple[Match, ...] = ()
    transform: int = 0


@final
@dataclass(frozen=True)
class Attempt:
    """Simulation time budget for one localization request."""

    started: int = 0
    failed: bool = False


@final
@dataclass(frozen=True)
class Recovery:
    """Track a localization attempt until RTAB-Map confirms mapping again."""

    phase: Literal["mapping", "entering", "localization", "leaving"] = "mapping"
    attempt: Attempt = Attempt()
    survey: Survey = Survey()
    evidence: Evidence = Evidence()

    @property
    def started(self) -> int:
        return self.attempt.started

    @property
    def failed(self) -> bool:
        return self.attempt.failed

    @property
    def confirmations(self) -> tuple[Match, ...]:
        return self.evidence.confirmations

    @property
    def mode(self) -> str:
        return "mapping" if self.phase in {"mapping", "entering"} else "localization"

    @property
    def requested(self) -> str:
        return "mapping" if self.phase in {"mapping", "leaving"} else "localization"

    def receive(self, motion: Motion) -> "Recovery":
        if motion.stamp <= self.survey.motion.stamp:
            return self
        survey = replace(self.survey, motion=motion)
        if (
            survey.impact
            and motion.stamp > self.started
            and released(survey.impact[0], motion.speed)
        ):
            return replace(
                self,
                survey=replace(survey, impact=()),
                evidence=replace(self.evidence, stamp=max(self.evidence.stamp, motion.stamp)),
            )
        return replace(self, survey=survey)

    def request(self, stamp: int) -> "Recovery":
        state = self.trigger(stamp)
        if state is self:
            return self
        return replace(state, survey=replace(state.survey, impact=(self.survey.motion.speed,)))

    def scan(self, now: int, stamp: int, ranges: tuple[float, ...]) -> "Recovery":
        if not self.survey.loaded or self.phase != "mapping" or stamp <= self.evidence.stamp:
            return self
        motion = self.survey.motion
        baseline = self.survey.baseline
        state = replace(self, evidence=replace(self.evidence, stamp=stamp))
        if (
            motion.stamp < 0
            or abs(stamp - motion.stamp) > 200_000_000
            or abs(motion.angular) > 0.18
        ):
            return replace(state, survey=replace(self.survey, baseline=()))
        if baseline:
            previous = baseline[0]
            elapsed = stamp - previous.stamp
            if elapsed < 1_000_000_000:
                return state
            if elapsed <= 1_500_000_000 and blocked(
                previous.ranges, ranges, dist(previous.position, motion.position)
            ):
                return self.trigger(now)
        scan = Scan(stamp, motion.position, ranges)
        return replace(state, survey=replace(self.survey, baseline=(scan,)))

    def trigger(self, stamp: int) -> "Recovery":
        if self.phase == "mapping" or (self.phase == "localization" and self.failed):
            return Recovery(
                "entering" if self.phase == "mapping" else "localization",
                Attempt(stamp),
                replace(self.survey, baseline=(), impact=()),
                Evidence(stamp),
            )
        return self

    def advance(self, stamp: int) -> "Recovery":
        if not self.failed and self.phase != "mapping" and stamp - self.started > 25_000_000_000:
            return replace(
                self,
                attempt=Attempt(self.started, failed=True),
                evidence=Evidence(self.evidence.stamp),
            )
        return self

    def acknowledge(self, stamp: int = 0) -> "Recovery":
        if self.phase == "entering":
            return replace(
                self,
                phase="localization",
                evidence=replace(self.evidence, stamp=max(stamp, self.evidence.stamp)),
            )
        if self.phase == "leaving":
            return Recovery(
                attempt=self.attempt if self.failed else Attempt(),
                survey=self.survey,
                evidence=Evidence(stamp),
            )
        return self

    def match(
        self,
        now: int,
        stamp: int,
        loop: int,
        proximity: int,
        *,
        nodes: int = 0,
        correction: Correction | tuple[()] = (),
    ) -> "Recovery":
        """Queue a match with its source or wait for a delayed correction."""
        state = self
        if not self.survey.loaded and nodes >= 3:
            state = replace(self, survey=replace(self.survey, loaded=True))
        if (
            self.phase != "localization"
            or self.failed
            or self.survey.impact
            or not accepted(stamp, self.evidence.stamp, loop, proximity)
        ):
            return state
        candidate = Candidate(
            stamp, now + 150_000_000, (loop, proximity), correction
        )
        return replace(
            state,
            evidence=replace(
                self.evidence,
                stamp=stamp,
                pending=(*self.evidence.pending, candidate),
            ),
        )

    def due(self, now: int) -> bool:
        return bool(self.evidence.pending) and now >= self.evidence.pending[0].deadline

    def confirm(
        self, now: int, stamp: int, correction: Correction | tuple[()] = (),
    ) -> "Recovery":
        """Attribute a correction to the latest observation it can cover."""
        candidates = tuple(
            item for item in self.evidence.pending if item.stamp <= stamp
        )
        state = self
        if candidates and stamp > self.evidence.transform:
            matches = candidates[-1].settle(now, correction)
            if matches:
                state = self.observe(matches[0], stamp)
        return state

    def observe(self, observation: Match, stamp: int = 0) -> "Recovery":
        if self.phase != "localization" or self.failed or self.survey.impact:
            return self
        consistent = confirmed(observation, self.confirmations)
        return replace(
            self,
            phase="leaving" if consistent else "localization",
            evidence=replace(
                self.evidence,
                stamp=max(self.evidence.stamp, stamp),
                pending=tuple(
                    item
                    for item in self.evidence.pending
                    if not consistent and item.stamp > stamp
                ),
                confirmations=(retained(observation, self.confirmations),),
                transform=stamp,
            ),
        )
