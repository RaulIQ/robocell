"""Tests for the workshop room the robot drives in."""

import math
import os
import secrets
import shutil
from pathlib import Path

import mujoco
import numpy as np
import pytest
from hamcrest import (
    all_of,
    assert_that,
    close_to,
    equal_to,
    greater_than,
    has_item,
    less_than,
)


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
    directory: Path, mode: str, feature: str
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
        "ROBOCELL_LOCALIZE": str(feature == "localize").lower(),
        "ROBOCELL_RECOVER": str(feature == "recover").lower(),
        "ROBOCELL_RTABMAP_DATABASE": str(database),
    }
    run(environment)
    _, _, launch, *options = capture.read_text().splitlines()
    return launch.removesuffix(".launch.xml"), dict(
        argument.split(":=", 1) for argument in options
    )


def run(
    environment: dict[str, str],
    root: Path = Path(__file__).parents[3],
) -> None:
    """Bound the shell invocation without forking the Python interpreter."""
    script = root / "docker/workshop.sh"
    process = os.posix_spawn(
        "/usr/bin/timeout",
        ["timeout", "-k", "2", "10", "/bin/bash", str(script)],
        environment,
    )
    status = os.waitstatus_to_exitcode(os.waitpid(process, 0)[1])
    if status:
        message = f"Workshop launcher exited with {status}"
        raise RuntimeError(message)


def test_workshop_walls_close_the_room() -> None:
    """A level ray from the middle of the room meets the furniture or a wall."""
    model = mujoco.MjModel.from_xml_path(
        str(Path(__file__).parents[1] / "models" / "waffle_pi" / "workshop.xml")
    )
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    angle = secrets.SystemRandom().uniform(-math.pi, math.pi)
    assert_that(
        mujoco.mj_ray(
            model,
            data,
            np.array([0.0, 0.0, 0.3]),
            np.array([math.cos(angle), math.sin(angle), 0.0]),
            np.array([1, 0, 0, 0, 0, 0], dtype=np.uint8),
            flg_static=True,
            bodyexclude=-1,
            geomid=np.zeros(1, dtype=np.int32),
        ),
        all_of(greater_than(0.0), less_than(3 * math.sqrt(2))),
        "a level ray from the middle did not meet a wall of the room",
    )


def test_workshop_starts_the_robot_clear_of_everything() -> None:
    """At the start the robot touches nothing but the floor."""
    model = mujoco.MjModel.from_xml_path(
        str(Path(__file__).parents[1] / "models" / "waffle_pi" / "workshop.xml")
    )
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, model.key("start").id)
    mujoco.mj_forward(model, data)
    assert_that(
        [
            pair
            for pair in data.contact.geom
            if model.geom("floor").id not in pair
        ],
        equal_to([]),
        "robot did not start clear of the walls and the furniture",
    )


def test_workshop_starts_the_robot_facing_north() -> None:
    """The start keyframe turns the robot towards the positive y axis."""
    model = mujoco.MjModel.from_xml_path(
        str(Path(__file__).parents[1] / "models" / "waffle_pi" / "workshop.xml")
    )
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, model.key("start").id)
    mujoco.mj_forward(model, data)
    assert_that(
        math.atan2(
            data.body("base_link").xmat[3], data.body("base_link").xmat[0]
        ),
        close_to(math.pi / 2, 1e-6),
        "robot did not start facing north",
    )


def test_landmarks_provide_four_low_distinct_fixtures() -> None:
    """The optional scene adds four fixtures within the depth grid height."""
    model = mujoco.MjModel.from_xml_path(
        str(
            Path(__file__).parents[1]
            / "models"
            / "waffle_pi"
            / "workshop_landmarks.xml"
        )
    )
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, model.key("start").id)
    mujoco.mj_forward(model, data)
    bodies = [
        model.body(index).name
        for index in range(model.nbody)
        if model.body(index).name.startswith("landmark_")
    ]
    ceiling = 0.4
    geometries = [
        index
        for index in range(model.ngeom)
        if model.geom(index).name.startswith("landmark_")
    ]
    assert_that(
        (
            bodies,
            len(geometries),
            all(
                0.0
                < data.geom(index).xpos[2] + model.geom(index).size[2]
                <= ceiling
                for index in geometries
            ),
        ),
        equal_to(
            (
                [
                    "landmark_west",
                    "landmark_south",
                    "landmark_east",
                    "landmark_north",
                ],
                7,
                True,
            )
        ),
        "landmarks did not provide four distinct fixtures below 0.4 m",
    )


def test_landmarks_leave_the_initial_robot_clear() -> None:
    """The experiment does not create a contact at the starting pose."""
    model = mujoco.MjModel.from_xml_path(
        str(
            Path(__file__).parents[1]
            / "models"
            / "waffle_pi"
            / "workshop_landmarks.xml"
        )
    )
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, model.key("start").id)
    mujoco.mj_forward(model, data)
    assert_that(
        [
            pair
            for pair in data.contact.geom
            if model.geom("floor").id not in pair
        ],
        equal_to([]),
        "the starting pose did not clear the landmark",
    )


def databases(
    tmp_path: Path, count: int, database: str, cloud: str
) -> list[str]:
    """Capture database arguments without building or launching ROS."""
    executables = commands(tmp_path)
    paths: list[str] = []
    for index in range(count):
        capture = tmp_path / f"arguments-{index}"
        environment = {
            **os.environ,
            "PATH": f"{executables}:{os.environ['PATH']}",
            "CAPTURE": str(capture),
            "CAPTURE_DIR": str(tmp_path),
            "ROBOCELL_MODE": "mapping",
            "ROBOCELL_RTABMAP_DATABASE": database,
            "ROBOCELL_DEPTH_CLOUD": cloud,
        }
        run(environment)
        paths.extend(
            line.removeprefix("rtabmap_database:=")
            for line in capture.read_text().splitlines()
            if line.startswith("rtabmap_database:=")
        )
    return paths


def checkout(directory: Path) -> Path:
    """Copy the launcher to a separate checkout with its own overlay."""
    root = directory / "other checkout"
    script = Path("docker/workshop.sh")
    (root / script.parent).mkdir(parents=True)
    shutil.copyfile(Path(__file__).parents[3] / script, root / script)
    (root / "install").mkdir()
    (root / "install/setup.bash").write_text('pwd >> "$CAPTURE.build"\n')
    return root


def mapping(directory: Path, root: Path, *, localize: bool) -> Path:
    """Collect the database selected by a launcher outside the caller's tree."""
    executables = commands(directory)
    (executables / "python").write_text('#!/bin/bash\npwd > "$CAPTURE.build"\n')
    if not localize:
        (executables / "mktemp").unlink()
    capture = directory / "launch"
    run(
        {
            **os.environ,
            "PATH": f"{executables}:{os.environ['PATH']}",
            "CAPTURE": str(capture),
            "CAPTURE_DIR": str(directory),
            "ROBOCELL_MODE": "mapping",
            "ROBOCELL_LOCALIZE": str(localize).lower(),
            "ROBOCELL_RTABMAP_DATABASE": "",
        },
        root,
    )
    return next(
        Path(line.removeprefix("rtabmap_database:="))
        for line in capture.read_text().splitlines()
        if line.startswith("rtabmap_database:=")
    )


def test_workshop_builds_and_sources_its_own_checkout(tmp_path: Path) -> None:
    """Another checkout can have a working but unrelated overlay."""
    root = checkout(tmp_path)
    database = mapping(tmp_path, root, localize=False)
    assert_that(
        (
            (tmp_path / "launch.build").read_text().splitlines(),
            database.parent,
        ),
        equal_to(([str(root), str(root)], root / "log")),
        "the build, overlay and mapping log did not share the script checkout",
    )


def test_workshop_localizes_using_a_copy_of_its_own_map(tmp_path: Path) -> None:
    """The working copy comes from the same checkout as the launcher."""
    root = checkout(tmp_path)
    reference = root / "src/robocell_sim/maps/workshop-depth.db"
    reference.parent.mkdir(parents=True)
    reference.write_bytes(secrets.token_bytes(29))
    database = mapping(tmp_path, root, localize=True)
    assert_that(
        (
            database.samefile(reference),
            database.read_bytes() == reference.read_bytes(),
        ),
        equal_to((False, True)),
        "localization did not copy the checkout's bundled map",
    )


def test_workshop_gives_each_new_mapping_run_its_own_database(
    tmp_path: Path,
) -> None:
    """Default mapping cannot silently continue the previous session."""
    paths = databases(tmp_path, 2, "", "")
    assert_that(
        (
            len(paths),
            len(set(paths)),
            all(path.startswith(str(tmp_path)) for path in paths),
            all(not Path(path).exists() for path in paths),
        ),
        equal_to((2, 2, True, True)),
        "separate mapping runs did not receive independent RTAB-Map databases",
    )


def test_workshop_reuses_only_an_explicitly_selected_database(
    tmp_path: Path,
) -> None:
    """An existing map remains available through its explicit path."""
    database = str(tmp_path / "existing map.db")
    assert_that(
        databases(tmp_path, 1, database, ""),
        equal_to([database]),
        "the explicitly selected RTAB-Map database was not reused",
    )


def test_workshop_keeps_a_relative_map_in_the_callers_directory(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Changing the launch directory cannot redirect a relative database."""
    monkeypatch.chdir(tmp_path)
    database = tmp_path / "selected map.db"
    database.write_bytes(secrets.token_bytes(23))
    assert_that(
        databases(tmp_path, 1, database.name, ""),
        equal_to([str(database)]),
        "the relative path did not select the caller's database",
    )


def test_workshop_uses_depth_clouds_for_a_new_mapping_database(
    tmp_path: Path,
) -> None:
    """New depth maps use the profile that corrects drift while mapping."""
    databases(tmp_path, 1, "", "")
    assert_that(
        (tmp_path / "arguments-0").read_text().splitlines(),
        has_item("depth_cloud:=true"),
        "new mapping did not select depth cloud registration",
    )


def test_workshop_preserves_planar_registration_for_existing_maps(
    tmp_path: Path,
) -> None:
    """Existing planar databases retain their compatible scan input."""
    database = tmp_path / "existing.db"
    database.write_bytes(b"existing planar database")
    databases(tmp_path, 1, str(database), "")
    assert_that(
        (tmp_path / "arguments-0").read_text().splitlines(),
        has_item("depth_cloud:=false"),
        "existing maps did not retain planar scan registration",
    )


def test_workshop_can_continue_an_existing_cloud_map(tmp_path: Path) -> None:
    """The selected database can retain cloud registration across sessions."""
    database = tmp_path / "existing.db"
    database.write_bytes(b"existing cloud database")
    databases(tmp_path, 1, str(database), "true")
    assert_that(
        (tmp_path / "arguments-0").read_text().splitlines(),
        has_item("depth_cloud:=true"),
        "the existing cloud map did not keep its selected registration",
    )


def test_workshop_can_select_planar_registration_for_a_fresh_map(
    tmp_path: Path,
) -> None:
    """Prefer the requested input for a new map."""
    databases(tmp_path, 1, "", "false")
    assert_that(
        (tmp_path / "arguments-0").read_text().splitlines(),
        has_item("depth_cloud:=false"),
        "fresh mapping did not use the selected planar registration",
    )


def test_plain_workshop_cannot_allocate_a_depth_database(
    tmp_path: Path,
) -> None:
    """Workshop runs must work even when database storage is unavailable."""
    executables = commands(tmp_path)
    (executables / "mktemp").write_text("#!/bin/bash\nexit 33\n")
    capture = tmp_path / "arguments"
    run(
        {
            **os.environ,
            "PATH": f"{executables}:{os.environ['PATH']}",
            "CAPTURE": str(capture),
            "ROBOCELL_MODE": "workshop",
            "ROBOCELL_RTABMAP_DATABASE": "",
        }
    )
    assert_that(
        capture.read_text().splitlines(),
        has_item("workshop.launch.xml"),
        "the plain workshop did not start without database storage",
    )
