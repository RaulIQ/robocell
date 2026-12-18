from collections.abc import Callable
from launch import LaunchContext

class OpaqueFunction:
    def __init__(
        self, *, function: Callable[[LaunchContext], None]
    ) -> None: ...
