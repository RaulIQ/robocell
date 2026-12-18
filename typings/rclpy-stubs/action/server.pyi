from collections.abc import Callable
from typing import Any
from rclpy.node import Node

class ServerGoalHandle:
    request: Any
    def succeed(self) -> None: ...

class ActionServer:
    def __init__(
        self,
        node: Node,
        action_type: type,
        action_name: str,
        execute_callback: Callable[[ServerGoalHandle], object],
    ) -> None: ...
    def destroy(self) -> None: ...
