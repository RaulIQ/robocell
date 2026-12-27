"""Use the existing follow and search policies through optional Lite v2."""

from dataclasses import dataclass
from typing import final, override

from robocell_lite.v2 import Policy, Report, View

from robocell_sim.lite import Lite


@final
@dataclass(frozen=True, slots=True)
class Follow(Policy):
    """Keep the original controller session and its scientific diagnostics."""

    _policy: Lite

    @override
    def reset(self) -> None:
        self._policy.reset()

    @override
    def step(self, view: View) -> Report:
        return view.delegate(self._policy.step)
