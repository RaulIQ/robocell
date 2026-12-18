from collections.abc import Sequence
from std_msgs.msg import Header
from geometry_msgs.msg import Transform

class _Cache:
    map_to_odom: Transform

class Info:
    header: Header
    odom_cache: _Cache
    wm_state: Sequence[int]
    stats_keys: Sequence[str]
    loop_closure_id: int
    proximity_detection_id: int

class OdomInfo:
    header: Header
    inliers: int
    lost: bool
    def __init__(
        self,
        *,
        header: Header = ...,
        inliers: int = ...,
        features: int = ...,
        lost: bool = ...,
    ) -> None: ...
