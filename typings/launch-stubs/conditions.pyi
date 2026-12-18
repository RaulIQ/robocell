from launch import LaunchContext, Substitution

class IfCondition:
    def __init__(
        self, predicate_expression: list[Substitution] | str
    ) -> None: ...
    def evaluate(self, context: LaunchContext) -> bool: ...
