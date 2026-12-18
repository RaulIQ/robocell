"""ROS Jazzy message fields and keyword constructors."""

from array import array
from collections.abc import Sequence

import numpy as np
import numpy.typing as npt
from builtin_interfaces.msg import Time
from geometry_msgs.msg import Quaternion, Vector3
from std_msgs.msg import Header

class CameraInfo:
    header: Header
    height: int
    width: int
    distortion_model: str
    d: array[float]
    k: npt.NDArray[np.float64]
    r: npt.NDArray[np.float64]
    p: npt.NDArray[np.float64]
    binning_x: int
    binning_y: int
    roi: RegionOfInterest
    def __init__(
        self,
        *,
        header: Header = ...,
        height: int = ...,
        width: int = ...,
        distortion_model: str = ...,
        d: Sequence[float] = ...,
        k: Sequence[float] | npt.NDArray[np.float64] = ...,
        r: Sequence[float] | npt.NDArray[np.float64] = ...,
        p: Sequence[float] | npt.NDArray[np.float64] = ...,
        binning_x: int = ...,
        binning_y: int = ...,
        roi: RegionOfInterest = ...,
    ) -> None: ...

class Image:
    header: Header
    height: int
    width: int
    encoding: str
    is_bigendian: int
    step: int
    data: array[int]
    def __init__(
        self,
        *,
        header: Header = ...,
        height: int = ...,
        width: int = ...,
        encoding: str = ...,
        is_bigendian: int = ...,
        step: int = ...,
        data: Sequence[int] = ...,
    ) -> None: ...

class Imu:
    header: Header
    orientation: Quaternion
    orientation_covariance: npt.NDArray[np.float64]
    angular_velocity: Vector3
    angular_velocity_covariance: npt.NDArray[np.float64]
    linear_acceleration: Vector3
    linear_acceleration_covariance: npt.NDArray[np.float64]
    def __init__(
        self,
        *,
        header: Header = ...,
        orientation: Quaternion = ...,
        orientation_covariance: Sequence[float] | npt.NDArray[np.float64] = ...,
        angular_velocity: Vector3 = ...,
        angular_velocity_covariance: Sequence[float]
        | npt.NDArray[np.float64] = ...,
        linear_acceleration: Vector3 = ...,
        linear_acceleration_covariance: Sequence[float]
        | npt.NDArray[np.float64] = ...,
    ) -> None: ...

class JointState:
    header: Header
    name: list[str]
    position: array[float]
    velocity: array[float]
    effort: array[float]
    def __init__(
        self,
        *,
        header: Header = ...,
        name: Sequence[str] = ...,
        position: Sequence[float] = ...,
        velocity: Sequence[float] = ...,
        effort: Sequence[float] = ...,
    ) -> None: ...

class LaserScan:
    header: Header
    angle_min: float
    angle_max: float
    angle_increment: float
    time_increment: float
    scan_time: float
    range_min: float
    range_max: float
    ranges: array[float]
    intensities: array[float]
    def __init__(
        self,
        *,
        header: Header = ...,
        angle_min: float = ...,
        angle_max: float = ...,
        angle_increment: float = ...,
        time_increment: float = ...,
        scan_time: float = ...,
        range_min: float = ...,
        range_max: float = ...,
        ranges: Sequence[float] = ...,
        intensities: Sequence[float] = ...,
    ) -> None: ...

class TimeReference:
    header: Header
    time_ref: Time
    source: str
    def __init__(
        self, *, header: Header = ..., time_ref: Time = ..., source: str = ...
    ) -> None: ...

class RegionOfInterest:
    x_offset: int
    y_offset: int
    height: int
    width: int
    do_rectify: bool
    def __init__(
        self,
        *,
        x_offset: int = ...,
        y_offset: int = ...,
        height: int = ...,
        width: int = ...,
        do_rectify: bool = ...,
    ) -> None: ...
