"""Lifetimes of devices served by a background thread."""

from typing import Protocol, TypeVar

_T_co = TypeVar("_T_co", covariant=True)


class Lifetime(Protocol[_T_co]):
    """Open a device and monitor its thread from the owner loop."""

    def __enter__(self) -> _T_co:
        """Start the thread and return the device."""
        ...

    def running(self) -> bool:
        """Check whether the device can still serve the owner."""
        ...

    def __exit__(self, *_details: object) -> None:
        """Stop the device and propagate any background failure."""
        ...
