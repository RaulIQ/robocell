"""Failure to select a reachable intermediate navigation goal."""

from dataclasses import dataclass
from typing import final


@final
@dataclass(frozen=True)
class UnreachableError(Exception):
    """Report that no connected frontier can serve as a goal."""

    _message: str
