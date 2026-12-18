from typing import Any

class Parameter:
    value: Any
    name: str
    def __init__(
        self, name: str, type_: object = ..., value: object = ...
    ) -> None: ...
