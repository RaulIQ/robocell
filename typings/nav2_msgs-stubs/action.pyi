from geometry_msgs.msg import PoseStamped

class NavigateToPose:
    class Goal:
        pose: PoseStamped
        behavior_tree: str
        def __init__(
            self, *, pose: PoseStamped = ..., behavior_tree: str = ...
        ) -> None: ...

    class Result: ...

    class Impl:
        class GetResultService:
            class Response:
                status: int
                def __init__(self, *, status: int = ...) -> None: ...
