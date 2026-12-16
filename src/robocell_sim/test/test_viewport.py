"""Viewer controls at the boundary with MuJoCo."""

import contextlib
import threading
from argparse import Namespace
from collections.abc import Callable
from types import SimpleNamespace

import mujoco
import mujoco.viewer
import pytest
from hamcrest import assert_that, equal_to
from robocell_sim.display.implementations.viewport import viewport


def test_the_viewer_pauses_and_resumes_with_space(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """Space toggles the pause flag on every press."""
    pause = threading.Event()
    states: list[bool] = []

    def launch(
        _model: mujoco.MjModel,
        _data: mujoco.MjData,
        *,
        key_callback: Callable[[int], None],
    ) -> contextlib.nullcontext[SimpleNamespace]:
        for key in "  ":
            key_callback(ord(key))
            states.append(pause.is_set())
        return contextlib.nullcontext(SimpleNamespace())

    monkeypatch.setattr(mujoco.viewer, "launch_passive", launch)
    options = Namespace(headless="false", interactive_rgbd="false")
    data = mujoco.MjData(mujoco.MjModel.from_xml_string("<mujoco/>"))
    with viewport(data, options, pause):
        assert_that(
            states,
            equal_to([True, False]),
            "the viewer did not pause and resume",
        )
