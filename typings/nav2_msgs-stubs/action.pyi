from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Header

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

class _Path:
    header: Header
    poses: list[PoseStamped]

class ComputePathToPose:
    class Goal:
        goal: PoseStamped
        start: PoseStamped
        use_start: bool
        planner_id: str
        def __init__(
            self,
            *,
            start: PoseStamped,
            goal: PoseStamped,
            use_start: bool,
            planner_id: str,
        ) -> None: ...

    class Result:
        path: _Path
        error_code: int
