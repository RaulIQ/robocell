from enum import IntEnum

class DurabilityPolicy(IntEnum):
    TRANSIENT_LOCAL = 1
    VOLATILE = 2

class ReliabilityPolicy(IntEnum):
    RELIABLE = 1
    BEST_EFFORT = 2

class QoSProfile:
    reliability: ReliabilityPolicy
    durability: DurabilityPolicy
    depth: int
    def __init__(
        self,
        *,
        depth: int,
        durability: DurabilityPolicy = ...,
        reliability: ReliabilityPolicy = ...,
    ) -> None: ...

qos_profile_sensor_data: QoSProfile
qos_profile_action_status_default: QoSProfile
