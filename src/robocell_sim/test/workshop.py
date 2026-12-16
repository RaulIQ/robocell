"""Capture the shell entry point without invoking colcon or ROS."""

import os
from pathlib import Path


def commands(tmp_path: Path) -> Path:
    """Create commands that capture launch arguments without starting ROS."""
    executables = tmp_path / "bin"
    executables.mkdir()
    (executables / "python").write_text("#!/bin/bash\nexit 0\n")
    (executables / "ros2").write_text(
        '#!/bin/bash\nprintf \'%s\\n\' "$@" > "$CAPTURE"\n'
    )
    (executables / "mktemp").write_text(
        "#!/bin/bash\nexec /usr/bin/mktemp "
        '--tmpdir="$CAPTURE_DIR" database.XXXXXX\n'
    )
    for executable in executables.iterdir():
        executable.chmod(0o755)
    return executables


def arguments(
    directory: Path, mode: str, source: str, feature: str
) -> tuple[str, dict[str, str]]:
    """Collect arguments including cube defaults and database selection."""
    capture = directory / "launch"
    database = directory / "map.db"
    if feature == "localize":
        database.write_bytes(b"map")
    environment = {
        **os.environ,
        "PATH": f"{commands(directory)}:{os.environ['PATH']}",
        "CAPTURE": str(capture),
        "ROBOCELL_MODE": mode,
        "ROBOCELL_SCAN_SOURCE": source,
        "ROBOCELL_LOCALIZE": str(feature == "localize").lower(),
        "ROBOCELL_RECOVER": str(feature == "recover").lower(),
        "ROBOCELL_RTABMAP_DATABASE": str(database),
    }
    run(environment)
    _, _, launch, *options = capture.read_text().splitlines()
    return launch.removesuffix(".launch.xml"), dict(
        argument.split(":=", 1) for argument in options
    )


def run(environment: dict[str, str]) -> None:
    """Bound the shell invocation without forking the Python interpreter."""
    script = Path(__file__).parents[3] / "docker/workshop.sh"
    process = os.posix_spawn(
        "/usr/bin/timeout",
        ["timeout", "-k", "2", "10", "/bin/bash", str(script)],
        environment,
    )
    status = os.waitstatus_to_exitcode(os.waitpid(process, 0)[1])
    if status:
        message = f"Workshop launcher exited with {status}"
        raise RuntimeError(message)
