from action_msgs.msg import GoalInfo

class CancelGoal:
    class Response:
        goals_canceling: list[GoalInfo]
        def __init__(
            self, *, goals_canceling: list[GoalInfo] = ...
        ) -> None: ...
