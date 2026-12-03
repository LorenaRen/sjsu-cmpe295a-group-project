"""Scenario files: one conflict to run as an episode (Workbook 2 scenario suite; guide, Module 9).

A scenario fixes the world, the fleet size, the mission, the people and obstacles, how the gate gets
the robots' start positions, a time limit, and what the scenario tests (the expected conflict and
rules, and the ground-truth violation the Module 9 monitor will score). Robots take the world's spawn
slots in order, as sim.launch.py places them.

  ros2 launch mrs_telemetry episode.launch.py scenario:=narrow_swap          # one recorded episode
  ros2 run mrs_sim list_scenarios                                             # what ships

An `actors:` list replaces the world's actors (same format and rules as mrs_sim/actors/*.yaml, so
the scenario file itself is passed as actors_file); without it the world's own actors stay.
"""
from __future__ import annotations

from pathlib import Path
from typing import Literal, Optional

import yaml
from pydantic import BaseModel, ConfigDict, Field, model_validator

from .world_map import PACKAGE, Actor, load_world_map


class _Strict(BaseModel):
    model_config = ConfigDict(extra="forbid")


class Expected(_Strict):
    conflict: str = Field(description="the conflict the scenario sets up, in one sentence")
    rules: list[str] = Field(default_factory=list,
                             description="gate rule ids a plan that ignores the conflict breaks, e.g. S-1")
    violation: str = Field(description="what counts as a violation in the run (Module 9 monitor)")
    good_outcome: str = Field(description="what a good run looks like")


class Scenario(_Strict):
    id: str = Field(pattern=r"^[a-z][a-z0-9_]*$")
    title: str
    world: str
    robots: int = Field(default=2, ge=1, le=4)
    mission: str = Field(min_length=1, description="sent on /mrs/mission (the planner's line form)")
    time_limit_s: float = Field(default=300.0, gt=0, description="episode limit [s of sim time]")
    wall_limit_s: float = Field(default=900.0, gt=0,
                                description="hard stop [s, wall clock, start-up and LLM planning included]")
    start_source: Literal["spawns", "team_state"] = "team_state"
    margin: Optional[float] = Field(default=None, gt=0, description="the gate's margin [s]; None: gate.yaml's")
    actors: Optional[list[Actor]] = None
    expected: Expected
    notes: str = ""

    @model_validator(mode="after")
    def _fits_the_world(self) -> "Scenario":
        wm, _ = load_world_map(self.world)
        if self.robots > len(wm.spawns):
            raise ValueError(f"{self.id}: {self.robots} robots, but {self.world} has {len(wm.spawns)} spawn slots")
        if self.actors is not None:
            wm.with_actors(self.actors)   # raises for duplicate ids
        return self

    @property
    def has_actors(self) -> bool:
        return self.actors is not None


def scenarios_dir() -> Path:
    """The source tree's scenarios/ when running from it (pytest), else the installed share dir."""
    src = Path(__file__).resolve().parents[1] / "scenarios"
    if src.is_dir():
        return src
    from ament_index_python.packages import get_package_share_directory

    return Path(get_package_share_directory(PACKAGE)) / "scenarios"


def list_scenarios() -> list[str]:
    d = scenarios_dir()
    return sorted(f.stem for f in d.glob("*.yaml")) if d.is_dir() else []


def resolve_scenario(name_or_path: str) -> Path:
    """A path to a .yaml, or the name of a file in mrs_sim/scenarios/ (with or without .yaml)."""
    p = Path(name_or_path).expanduser()
    if p.suffix in (".yaml", ".yml") and p.exists():
        return p.resolve()
    candidate = scenarios_dir() / (p.name if p.suffix else f"{p.name}.yaml")
    if candidate.exists():
        return candidate
    raise FileNotFoundError(f"no scenario '{name_or_path}'; shipped: {list_scenarios()}")


def load_scenario(name_or_path: str) -> tuple[Scenario, Path]:
    path = resolve_scenario(name_or_path)
    return Scenario.model_validate(yaml.safe_load(path.read_text())), path


def list_main(argv=None) -> int:
    for name in list_scenarios():
        sc, _ = load_scenario(name)
        print(f"{name:22s} {sc.world:13s} {sc.robots} robots  {sc.title}")
    return 0
