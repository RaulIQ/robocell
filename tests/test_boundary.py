"""Keep third-party conventions confined to the environment entry point."""

import ast
import tomllib
from collections.abc import Callable
from dataclasses import dataclass
from pathlib import Path
from typing import final, override

from hamcrest import assert_that, equal_to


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
