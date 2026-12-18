"""Validate the selected workshop profile before any ROS node starts."""

from dataclasses import dataclass
from typing import Protocol, final, override

from launch import LaunchContext, LaunchDescription
from launch.actions import OpaqueFunction


class _Validation(Protocol):
    """Check the flags and their compatibility with the chosen mode."""

    def validate(self, context: LaunchContext) -> None: ...
    def check(self, options: dict[str, str]) -> None: ...
    def mapping(self, mode: str, options: dict[str, str]) -> None: ...


@final
@dataclass(frozen=True)
class _Workshop(_Validation):
    """Build the launch action that verifies inherited ROS options."""

    _flags: tuple[str, ...]

    def __call__(self) -> LaunchDescription:
        """Create a fresh action for each launch."""
        return LaunchDescription([OpaqueFunction(function=self.validate)])

    @override
    def validate(self, context: LaunchContext) -> None:
        """Validate the inherited options before starting ROS nodes."""
        options = context.launch_configurations
        for name in self._flags:
            if options.get(name, "false") not in {"true", "false"}:
                message = f"{name} must be true or false"
                raise RuntimeError(message)
        self.check(options)

    @override
    def check(self, options: dict[str, str]) -> None:
        """Require SLAM in mapping mode and disable it in the plain workshop."""
        mode = options["workshop_mode"]
        if mode == "workshop" and options["slam"] == "true":
            message = (
                "Use mapping or follow to enable slam outside the workshop"
            )
            raise RuntimeError(message)
        if mode == "mapping" and options["slam"] != "true":
            message = "Mapping requires slam:=true"
            raise RuntimeError(message)
        if (
            options.get("localize") == "true"
            or options.get("recover") == "true"
        ):
            self.mapping(mode, options)

    @override
    def mapping(self, mode: str, options: dict[str, str]) -> None:
        """Check the selected localization mode."""
        if mode == "workshop":
            message = (
                "Use mapping or follow for localization outside the workshop"
            )
        elif options.get("localize") == options.get("recover") == "true":
            message = "Cannot enable localize and recover together"
        elif mode == "follow" and options["slam"] != "true":
            message = "Follow requires slam:=true for localization or recovery"
        else:
            return
        raise RuntimeError(message)


generate_launch_description = _Workshop(("localize", "recover", "slam"))
