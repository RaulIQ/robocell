"""Capture workshop launch arguments in an isolated directory."""

import os
from dataclasses import dataclass
from pathlib import Path
from typing import final


@final
@dataclass(frozen=True)
class _Commands:
    """Supply workshop commands in a private executable directory."""

    _directory: str

    def __call__(self, tmp_path: Path) -> Path:
        """Capture launch arguments without starting ROS."""
        executables = tmp_path / self._directory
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


@final
@dataclass(frozen=True)
class _Launch:
    """Run the workshop script with a bounded lifetime."""

    _script: Path

    def __call__(
        self,
        environment: dict[str, str],
        root: Path = Path(__file__).parents[3],
    ) -> None:
        """Bound the shell invocation without forking the Python interpreter."""
        script = root / self._script
        process = os.posix_spawn(
            "/usr/bin/timeout",
            ["timeout", "-k", "2", "10", "/bin/bash", str(script)],
            environment,
        )
        status = os.waitstatus_to_exitcode(os.waitpid(process, 0)[1])
        if status:
            message = f"Workshop launcher exited with {status}"
            raise RuntimeError(message)


commands = _Commands("bin")
run = _Launch(Path("docker/workshop.sh"))
