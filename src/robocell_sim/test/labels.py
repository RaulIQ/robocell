"""Follow feedback recorded during a test."""

from dataclasses import dataclass
from typing import final


@final
@dataclass(frozen=True)
class View:
    """Capture follow button labels."""

    labels: list[str]

    def button(self, text: str) -> None:
        self.labels.append(text)

    def status(self, text: str) -> None:
        pass

    def enabled(self, *, value: bool) -> None:
        self.labels.append("enabled" if value else "disabled")
