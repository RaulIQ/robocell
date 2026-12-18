from launch import LaunchContext, LaunchDescription

class AnyLaunchDescriptionSource:
    def __init__(self, launch_file_path: str) -> None: ...
    def get_launch_description(
        self, context: LaunchContext
    ) -> LaunchDescription: ...
