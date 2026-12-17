"""The observation that owns the current Follow deadline."""

from dataclasses import dataclass, replace
from typing import Self, final, override

from robocell_sim.robot.interfaces.expiry import Expiry


@final
@dataclass(frozen=True)
class Deadline(Expiry):
    """Preserve direct sightings independently of later Search viewpoints."""

    _request: bytes = bytes(16)
    _cutoff: int = 0
    _observed: int = 0

    @override
    def remember(self, stamp: int) -> Self:
        return replace(self, _observed=stamp)

    @override
    def toggle(self, request: bytes, cutoff: int, *, cached: bool) -> Self:
        if not any(request):
            return replace(self, _request=request)
        return replace(
            self,
            _request=request,
            _cutoff=cutoff,
            _observed=self._observed if cached else cutoff,
        )

    @override
    def expire(self, request: bytes, stamp: int) -> Self:
        deadline = self
        if request == self._request and any(request):
            if stamp >= self._observed:
                deadline = replace(self, _request=bytes(16))
            elif stamp >= self._cutoff:
                deadline = replace(self, _cutoff=self._observed)
        return deadline

    @override
    def signal(self) -> tuple[bytes, int]:
        return self._request, self._cutoff
