from collections.abc import Iterable

class LaunchContext:
    launch_configurations: dict[str, str]

class LaunchDescription:
    def __init__(self, initial_entities: Iterable[object] = ...) -> None: ...

class Substitution: ...
