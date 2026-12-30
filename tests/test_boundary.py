"""Keep third-party conventions confined to the environment entry point."""

import ast
import tomllib
from collections.abc import Callable
from dataclasses import dataclass
from pathlib import Path
from typing import final, override

import pytest
from hamcrest import assert_that, equal_to, instance_of


@final
@dataclass(frozen=True)
class Imports(ast.NodeVisitor):
    """Report imports that would pull the Gymnasium API into the core."""

    _report: Callable[[str], None]

    @override
    def visit_Import(self, node: ast.Import) -> None:
        for name in node.names:
            if {"gymnasium", "environment"}.intersection(name.name.split(".")):
                self._report(name.name)

    @override
    def visit_ImportFrom(self, node: ast.ImportFrom) -> None:
        module = node.module or ""
        if {"gymnasium", "environment"}.intersection(module.split(".")):
            self._report(module)
        for name in node.names:
            if name.name == "environment":
                self._report(name.name)


def test_eo_covers_the_simulator_except_its_gymnasium_entry_point() -> None:
    root = Path(__file__).resolve().parents[1]
    settings = tomllib.loads((root / "pyproject.toml").read_text("utf-8"))
    assert_that(
        settings["tool"]["eo"],
        equal_to(
            {
                "paths": ["src/robocell_sim/robocell_sim"],
                "exclude": ["src/robocell_sim/robocell_sim/environment.py"],
            },
        ),
        "The EO audit did not match the simulator package boundary",
    )


def test_the_core_cannot_import_the_external_interface() -> None:
    root = Path(__file__).resolve().parents[1]
    forbidden: list[str] = []
    audit = Imports(forbidden.append)
    for path in (root / "src").rglob("*.py"):
        if path != root / "src/robocell_sim/robocell_sim/environment.py":
            audit.visit(ast.parse(path.read_text("utf-8")))
    assert_that(forbidden, equal_to([]), "The core did not stay independent")


def test_recovery_uses_the_shared_task() -> None:
    pytest.importorskip("gymnasium")
    from robocell_bench.environment import Recovery as Task
    from robocell_sim.environment import Recovery

    with Recovery() as episode:
        assert_that(
            episode,
            instance_of(Task),
            "The simulator did not delegate Recovery-v0 to Bench",
        )


def test_the_lite_policy_uses_the_production_implementation() -> None:
    from robocell_algorithms.lite import Lite as Policy
    from robocell_sim.lite import Lite

    assert_that(Lite, equal_to(Policy), "The Sim adapter did not use Algorithms")


def test_mapped_uses_the_shared_route_decision() -> None:
    root = Path(__file__).resolve().parents[1]
    adapter = (
        root
        / "src/robocell_sim/robocell_sim/ros/implementations/pose/mapped.py"
    )
    imports = []
    for node in ast.parse(adapter.read_text("utf-8")).body:
        match node:
            case ast.ImportFrom(
                module="robocell_algorithms.following.route", names=names
            ):
                imports.extend(name.name for name in names)
    assert_that(
        imports, equal_to(["Route"]), "Mapped did not use the shared route"
    )
