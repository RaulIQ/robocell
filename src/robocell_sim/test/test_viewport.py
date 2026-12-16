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


def test_the_viewer_routes_space_and_nine_to_independent_controls(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """Press both keys before the first frame and resume with space."""
    pause = threading.Event()
    beams = threading.Event()
    states: list[tuple[bool, bool]] = []

    def launch(
        _model: mujoco.MjModel,
        _data: mujoco.MjData,
        *,
        key_callback: Callable[[int], None],
    ) -> contextlib.nullcontext[SimpleNamespace]:
        for key in " 9 ":
            key_callback(ord(key))
            states.append((pause.is_set(), beams.is_set()))
        return contextlib.nullcontext(
            SimpleNamespace(set_texts=lambda *_args: None)
        )

    monkeypatch.setattr(mujoco.viewer, "launch_passive", launch)
    options = Namespace(
        scan_source="lidar", headless="false", interactive_rgbd="false"
    )
    data = mujoco.MjData(mujoco.MjModel.from_xml_string("<mujoco/>"))
    with viewport(data, options, pause, beams):
        assert_that(
            states,
            equal_to([(True, False), (True, True), (False, True)]),
            "the viewer did not route the pause and beam keys independently",
        )
