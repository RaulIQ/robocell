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
from robocell_sim.display.implementations.viewport import Viewport


def test_headless_refresh_leaves_the_simulation_running() -> None:
    """A headless simulation can advance without an open display."""
    data = mujoco.MjData(mujoco.MjModel.from_xml_string("<mujoco/>"))
    options = Namespace(headless="true", interactive_rgbd="true")
    with Viewport(data, options, threading.Event())([(0.137, 0.021)]) as frames:
        elapsed = list(frames)
    assert_that(
        elapsed,
        equal_to([0.021]),
        "a headless refresh did not keep the simulation running",
    )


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
        return contextlib.nullcontext(SimpleNamespace(is_running=lambda: True))

    monkeypatch.setattr(mujoco.viewer, "launch_passive", launch)
    with Viewport(
        mujoco.MjData(mujoco.MjModel.from_xml_string("<mujoco/>")),
        Namespace(headless="false", interactive_rgbd="false"),
        pause,
    )(()):
        pass
    assert_that(
        states,
        equal_to([True, False]),
        "the viewer did not pause and resume",
    )


@pytest.mark.parametrize(
    ("mode", "expected"),
    [("true", [False, True, True]), ("false", [False] * 4)],
)
def test_a_delayed_viewer_refresh_cannot_trigger_a_burst(
    monkeypatch: pytest.MonkeyPatch, mode: str, expected: list[bool]
) -> None:
    """Interactive drawing waits a full interval after a slow frame."""
    data = mujoco.MjData(mujoco.MjModel.from_xml_string("<mujoco/>"))
    calls: list[bool] = []
    viewer = SimpleNamespace(
        user_scn=mujoco.MjvScene(data.model, 17),
        is_running=lambda: True,
        sync=lambda *, state_only=False: calls.append(state_only),
    )
    monkeypatch.setattr(
        mujoco.viewer,
        "launch_passive",
        lambda *_args, **_kwargs: contextlib.nullcontext(viewer),
    )
    options = Namespace(headless="false", interactive_rgbd=mode)
    with Viewport(data, options, threading.Event())(
        (moment, 0.01) for moment in (0.0, 0.016, 0.107, 0.113)
    ) as frames:
        list(frames)
    assert_that(
        calls,
        equal_to(expected),
        "the viewer did not preserve the requested wall-clock refresh rate",
    )
