"""ROS Jazzy message fields and keyword constructors."""

from collections.abc import MutableSequence, Sequence

from geometry_msgs.msg import TransformStamped

class TFMessage:
    transforms: MutableSequence[TransformStamped]
    def __init__(
        self, *, transforms: Sequence[TransformStamped] = ...
    ) -> None: ...
