#!/usr/bin/env python3
"""Graphical ROS control with explicit key release and focus handling."""

from __future__ import annotations

import math
import queue
import threading
import tkinter as tk
from collections.abc import Callable
from contextlib import suppress
from tkinter import ttk
from typing import TYPE_CHECKING

import rclpy
from action_msgs.msg import GoalStatus  # type: ignore[import-untyped]  # ROS generates message modules without types
from nav2_msgs.action import NavigateToPose  # type: ignore[import-untyped]  # Jazzy ships this module without typing information
from rclpy.action.client import ActionClient, ClientGoalHandle
from rclpy.executors import ExternalShutdownException
from rclpy.qos import DurabilityPolicy, QoSProfile

from robocell_sim.display.implementations.control.deferred import Deferred
from robocell_sim.display.implementations.control.follow_view import Labeled
from robocell_sim.display.implementations.control.intent import Intent
from robocell_sim.display.implementations.control.keyboard import Keyboard
from robocell_sim.display.implementations.control.layout import Layout, controls
from robocell_sim.display.implementations.control.readings import Readings
from robocell_sim.robot.implementations.command.held import Held
from robocell_sim.robot.implementations.detection.recent import Recent
from robocell_sim.robot.implementations.following.pursuit import Pursuit
from robocell_sim.ros.implementations.clock.spinning import Spinning
from robocell_sim.ros.implementations.clock.timed import Timed
from robocell_sim.ros.implementations.command.homed import (
    HOME_CONTROLLER,
    HOME_MAP_SKEW,
    HOME_MAP_TIMEOUT,
    HOME_TREE,
    Homed,
)
from robocell_sim.ros.implementations.command.manual import Manual, Twist
from robocell_sim.ros.implementations.command.navigated import Navigated
from robocell_sim.ros.implementations.command.requested import Requested, session
from robocell_sim.ros.implementations.settings.declared import Declared
from robocell_sim.ros.interfaces.follow_request import String
from robocell_sim.ros.messages import (
    Buffer,
    PoseStamped,
    TransformListener,
)

if TYPE_CHECKING:
    from rclpy.task import Future

    from robocell_sim.ros.interfaces.topic import Topic


_LINEAR = (0.01, 0.26)
_ANGULAR = (0.1, 1.8)


rclpy.init()
node = rclpy.create_node("control_panel")
settings = Declared(node)
speed = settings.number("speed", _LINEAR[1])
turn = settings.number("turn", _ANGULAR[1])
if not math.isfinite(speed) or not _LINEAR[0] <= speed <= _LINEAR[1]:
    error = "Control panel speed must be between 0.01 and 0.26 m/s"
    raise ValueError(error)
if not math.isfinite(turn) or not _ANGULAR[0] <= turn <= _ANGULAR[1]:
    error = "Control panel turn must be between 0.1 and 1.8 rad/s"
    raise ValueError(error)
events = Deferred(queue.SimpleQueue())
commands: queue.SimpleQueue[Held] = queue.SimpleQueue()
commands.put(Held(frozenset(), frozenset(), speed, turn))
topic = node.create_publisher(Twist, "/cmd_vel", 1)
cube = (
    node.create_publisher(Twist, "/cube/cmd_vel", 1)
    if settings.flag("fake_target", default=False)
    else None
)
navigation = (
    ActionClient(node, NavigateToPose, "/navigate_to_pose")  # type: ignore[no-untyped-call]  # Jazzy action client lacks annotations
    if cube is not None
    else None
)
home_buffer = (
    Buffer(node=node) if settings.flag("slam", default=False) else None
)
home_listener = (
    TransformListener(home_buffer, node) if home_buffer is not None else None
)
window = tk.Tk()
frame, linear, angular, status = Layout(window)()
selection = tk.StringVar(window, value="Robot")
selected: list[Topic] = [topic]
target: list[tuple[PoseStamped, float]] = []
goals: list[tuple[ClientGoalHandle, bool]] = []
pursuit = [Pursuit(_intent="stop", _stage="idle", _visible=False)]
following = ttk.Label(frame)
actions: list[Navigated] = []
requests: list[Requested] = []
home_updates: list[Callable[[], None]] = []
home_stops: list[Callable[[], None]] = []
focused = threading.Event()
closed = threading.Event()
releases: dict[str, str] = {}


intent = Intent(commands)
readings = Readings((linear, angular, status), focused)
manual = Manual(node.context, selected)


def publish() -> None:
    """Send and display the current command."""
    manual(intent().velocity())
    readings(intent())


def select() -> None:
    """Stop the previous source before changing the destination."""
    keys.stop()
    selected[0] = (
        cube if cube is not None and selection.get() == "Cube" else topic
    )


def transition() -> None:
    """Apply the new follow state when the Nav2 client is present."""
    if actions:
        actions[0].transition()


def focus(_event: tk.Event[tk.Misc]) -> None:
    """Check focus after Tk has transferred it between child widgets."""
    window.after_idle(observe)


def observe() -> None:
    """Stop when focus leaves the application without resuming old intent."""
    if closed.is_set():
        return
    if window.focus_displayof() is None:
        focused.clear()
        keys.stop()
        status.configure(text="Stopped · release keys before taking control")
    else:
        focused.set()
    readings(intent())


def pulse() -> None:
    """Refresh valid held intent independently of character repeat."""
    if not node.context.ok():
        close()
        return
    events.dispatch()
    if requests:
        requests[0].expire()
    for update in home_updates:
        update()
    if focused.is_set() and intent().velocity() != (0.0, 0.0):
        publish()
    window.after(50, pulse)


def stop() -> None:
    """Stop manual motion and cancel autonomous navigation."""
    keys.stop()
    stop_navigation()


def stop_navigation() -> None:
    """Cancel Follow and Home from the panel thread."""
    if not node.context.ok():
        return
    if selected[0] is not topic:
        topic.publish(Twist())
    if requests:
        requests[0].stop()
    for cancel in home_stops:
        cancel()


def press(event: tk.Event[tk.Misc]) -> str:
    """Apply the stop shortcuts to manual and autonomous motion."""
    result = keys.press(event)
    if focused.is_set() and event.keysym in {"Escape", "space", "k"}:
        stop_navigation()
    return result


def close() -> None:
    """Send zero before closing the window and releasing ROS resources."""
    if not closed.is_set():
        stop()
        closed.set()
        window.destroy()


keys = Keyboard(window, commands, (focused, releases), publish)
controls(frame, keys, stop)
if cube is not None:
    for column, name in enumerate(("Robot", "Cube")):
        ttk.Radiobutton(
            frame, text=name, value=name, variable=selection, command=select
        ).grid(row=7, column=column, sticky="w", pady=(12, 0))
    follow_button = ttk.Button(frame, text="Follow cube")
    view = Labeled(following, follow_button)
    requested = Requested(target, pursuit, view, session(node, pursuit, transition))
    requests.append(requested)
    follow_button.configure(command=requested.toggle)
    node.create_subscription(
        PoseStamped, "/goal_update", events.callback(requested.observe), 1
    )
    node.create_subscription(
        String, "/target/status", events.callback(requested.status), 1
    )
    if navigation is not None:
        actions.append(
            Navigated(
                navigation,
                (target, goals, pursuit),
                view,
                (keys.stop, requested.lose, events.callback,
                 node.create_publisher(PoseStamped, "/follow/failed_viewpoint", 1).publish),
            )
        )
    node.create_subscription(PoseStamped, "/follow/search_goal", events.callback(requested.search), 1)
    node.create_subscription(String, "/follow/search_status", events.callback(requested.status), 1)
    follow_button.grid(row=8, column=0, columnspan=2, sticky="ew", pady=(8, 0))
    following.grid(row=9, column=0, columnspan=2, sticky="w")


def configure_home(
    buffer: Buffer, navigation: ActionClient, requested: Requested, view: Labeled
) -> None:
    """Connect Home to the panel and coordinate ownership of Nav2."""
    home_button = ttk.Button(frame, text="Home")
    home_status = ttk.Label(frame)
    home_view = Labeled(home_status, home_button)
    home_queue: list[PoseStamped] = []
    home_goals: list[ClientGoalHandle] = []
    home_pending = False
    home_canceling = False
    recovery = "ready"
    slam = False
    resume = False
    destination: PoseStamped | None = None

    def observe_recovery(message: String) -> None:
        """Retain the latest localization recovery status."""
        nonlocal recovery
        recovery = message.data

    def finished_home(future: Future) -> None:
        """Release navigation ownership when Nav2 reports a terminal result."""
        response = future.result()  # type: ignore[no-untyped-call]
        result = response.status if response is not None else None
        if resume and destination is not None:
            pose = destination
            reset_home("Home paused for localization")
            home_queue.append(pose)
            home_view.button("Cancel home")
            view.enabled(value=False)
            return
        reset_home(
            {
                GoalStatus.STATUS_SUCCEEDED: "Home reached",
                GoalStatus.STATUS_CANCELED: "Home canceled",
            }.get(result, "Home navigation ended")
        )

    def reset_home(message: str) -> None:
        """Allow the operator to select another navigation mode."""
        nonlocal home_pending, home_canceling, resume, destination
        home_pending = False
        resume = False
        destination = None
        home_canceling = False
        home_queue.clear()
        home_goals.clear()
        home_view.button("Home")
        home_view.enabled(value=slam)
        home_view.status(message if slam else "SLAM unavailable")
        if pursuit[0] != pursuit[0].goal("pending"):
            view.enabled(value=True)

    def cancel_home(*, retry: bool = False) -> None:
        """Stop the robot even if goal acceptance is still pending."""
        nonlocal home_canceling, resume, destination
        resume = retry
        if not retry:
            destination = None
        if home_queue:
            reset_home("Home canceled")
        elif (home_pending or home_goals) and not home_canceling:
            home_canceling = True
            topic.publish(Twist())
            home_view.enabled(value=retry and slam)
            home_view.status(
                "SLAM unavailable"
                if not slam
                else "Home paused for localization"
                if retry
                else "Canceling home"
            )
            if home_goals:
                home_goals[0].cancel_goal_async().add_done_callback(
                    events.callback(canceled_home)
                )

    def canceled_home(future: Future) -> None:
        """Restore the cancel control if Nav2 rejects the request."""
        nonlocal home_canceling
        response = future.result()  # type: ignore[no-untyped-call]
        if home_goals and (response is None or not response.goals_canceling):
            home_canceling = False
            home_view.enabled(value=slam)
            home_view.status(
                "Nav2 did not cancel Home" if slam else "SLAM unavailable",
            )

    def accepted_home(future: Future) -> None:
        """Track the goal handle and honor cancellation requested in flight."""
        nonlocal home_pending
        home_pending = False
        goal = future.result()  # type: ignore[no-untyped-call]
        if goal is None or not goal.accepted:
            reset_home("Home canceled" if home_canceling else "Home goal rejected")
            return
        home_goals.append(goal)
        goal.get_result_async().add_done_callback(events.callback(finished_home))
        if home_canceling:
            goal.cancel_goal_async().add_done_callback(
                events.callback(canceled_home)
            )

    def update_home() -> None:
        """Cancel Home without fresh SLAM and send it only when safe."""
        nonlocal home_pending, destination, slam
        home.observe()
        if not home.available():
            slam = False
            if home_queue or home_pending or home_goals:
                cancel_home()
            home_view.enabled(value=False)
            home_view.status("SLAM unavailable")
            if home_canceling:
                topic.publish(Twist())
            return
        if not slam:
            slam = True
            home_view.enabled(value=not home_canceling)
            home_view.status(
                "Canceling home" if home_canceling else "Home ready",
            )
        if (
            recovery != "ready"
            and destination is not None
            and (home_pending or home_goals)
            and not home_canceling
        ):
            cancel_home(retry=True)
        if home_canceling:
            topic.publish(Twist())
        if not home_queue:
            return
        if recovery == "failed":
            reset_home("Home stopped: localization recovery failed")
            return
        if recovery != "ready":
            home_view.status("Home paused for localization")
            return
        if pursuit[0] != pursuit[0].goal("idle"):
            view.enabled(value=False)
            return
        if not navigation.server_is_ready():  # type: ignore[no-untyped-call]
            reset_home("Nav2 unavailable")
            return
        view.enabled(value=False)
        home_pending = True
        destination = home_queue.pop()
        home_view.status("Returning home")
        navigation.send_goal_async(
            NavigateToPose.Goal(
                pose=destination,
                controller_id=HOME_CONTROLLER,
                behavior_tree=HOME_TREE,
            )
        ).add_done_callback(events.callback(accepted_home))

    def send_home(pose: PoseStamped) -> None:
        """Queue the Home goal and release any active Follow request."""
        keys.stop()
        home_queue.append(pose)
        home_view.button("Cancel home")
        requested.stop()
        view.enabled(value=False)

    def toggle_home() -> None:
        """Start or cancel return with a single control."""
        if home_queue or home_pending or home_goals:
            keys.stop()
            cancel_home()
        elif home.available():
            home.home()
        else:
            home_view.enabled(value=False)
            home_view.status("SLAM unavailable")

    home = Homed(
        buffer,
        send_home,
        [],
        Recent(Timed(node), HOME_MAP_TIMEOUT, HOME_MAP_SKEW),
    )
    home_view.enabled(value=False)
    home_view.status("SLAM unavailable")
    node.create_subscription(
        String,
        "/localization/recovery",
        events.callback(observe_recovery),
        QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
    )
    home_updates.append(update_home)
    home_stops.append(cancel_home)
    home_button.configure(command=toggle_home)
    home_button.grid(row=10, column=0, columnspan=2, sticky="ew", pady=(8, 0))
    home_status.grid(row=11, column=0, columnspan=2, sticky="w")


if home_buffer is not None and navigation is not None and cube is not None:
    configure_home(home_buffer, navigation, requested, view)
window.bind("<KeyPress>", press)
window.bind("<KeyRelease>", keys.release)
window.bind("<FocusIn>", focus)
window.bind("<FocusOut>", focus)
window.protocol("WM_DELETE_WINDOW", close)
readings(intent())
window.after(50, pulse)
with Spinning(node):
    try:
        with suppress(KeyboardInterrupt, ExternalShutdownException):
            window.mainloop()
    finally:
        close()
