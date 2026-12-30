"""Check the shared Recovery-v0 contract on the Waffle Pi."""

import os
from typing import TYPE_CHECKING

import pytest

if TYPE_CHECKING or pytest.importorskip("gymnasium"):
    from robocell_bench_checks.test_environment import TestRecovery

__all__ = ["TestRecovery"]


@pytest.fixture
def identifier() -> str:
    return os.environ.get(
        "RECOVERY_ID",
        "robocell_sim.environment:RoboCell-Recovery-v0",
    )
