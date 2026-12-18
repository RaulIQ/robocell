from builtin_interfaces.msg import Time

class _UUID:
    uuid: list[int]

class GoalInfo:
    goal_id: _UUID
    stamp: Time
    def __init__(self, *, goal_id: _UUID = ..., stamp: Time = ...) -> None: ...

class GoalStatus:
    STATUS_UNKNOWN: int
    STATUS_SUCCEEDED: int
    STATUS_CANCELED: int
    STATUS_ABORTED: int
