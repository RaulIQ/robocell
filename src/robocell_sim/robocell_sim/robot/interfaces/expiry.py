"""Follow request and direct observation identity."""

from typing import Protocol, Self


class Expiry(Protocol):
    """Match Search expiry to the request that owns its deadline."""

    def remember(self, stamp: int) -> Self:
        """Keep the latest direct observation stamp."""
        ...

    def toggle(self, request: bytes, cutoff: int, *, cached: bool) -> Self:
        """Start or withdraw a request, preserving an eligible sighting."""
        ...

    def expire(self, request: bytes, stamp: int) -> Self:
        """Ignore an old event, rearm the planner or stop the request."""
        ...

    def signal(self) -> tuple[bytes, int]:
        """Form the request identity and cutoff for Search."""
        ...
