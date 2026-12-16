"""Validate the selected workshop profile before any ROS node starts."""

from launch import LaunchContext, LaunchDescription
from launch.actions import OpaqueFunction


def _validate(context: LaunchContext) -> None:
    options = context.launch_configurations
    mode = options["workshop_mode"]
    if options["scan_source"] not in {"lidar", "depth"}:
        message = "scan_source must be lidar or depth"
        raise RuntimeError(message)
    for name in ("localize", "recover", "slam"):
        if options.get(name, "false") not in {"true", "false"}:
            message = f"{name} must be true or false"
            raise RuntimeError(message)
    if options.get("localize") == "true" or options.get("recover") == "true":
        _mapping(mode, options)


def _mapping(mode: str, options: dict[str, str]) -> None:
    if mode == "workshop":
        message = "The workshop requires mapping or follow mode for localization or recovery"
    elif options["scan_source"] != "depth":
        message = "Localization and recovery require depth scans"
    elif options.get("localize") == options.get("recover") == "true":
        message = "Cannot enable localize and recover together"
    elif mode == "follow" and options["slam"] != "true":
        message = "Follow requires slam:=true for localization or recovery"
    else:
        return
    raise RuntimeError(message)


def generate_launch_description() -> LaunchDescription:
    """Check the effective settings inherited from the launch entry point."""
    return LaunchDescription([OpaqueFunction(function=_validate)])
