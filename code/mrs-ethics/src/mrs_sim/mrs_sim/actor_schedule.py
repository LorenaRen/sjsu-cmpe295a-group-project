"""When each timed actor must be in Gazebo (Module 3 step 4). Pure Python, no ROS imports.

actor_manager.py asks due(now, spawned) at every tick and spawns / removes what it returns. The
answer depends only on the sim time and on what is in Gazebo now, so a missed tick, a failed
service call or a simulation reset (time going back) is put right at the next tick.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Iterable

from mrs_sim.world_map import Actor


@dataclass(frozen=True)
class Due:
    spawn: tuple[Actor, ...]    # should be there and are not
    remove: tuple[Actor, ...]   # are there and should not be


class ActorSchedule:
    """The timed actors of a world or scenario (untimed ones are spawned once by the launch file)."""

    def __init__(self, actors: Iterable[Actor]):
        self.actors = tuple(sorted((a for a in actors if a.timed), key=lambda a: a.id))

    def __bool__(self) -> bool:
        return bool(self.actors)

    def present(self, now: float) -> set[str]:
        return {a.id for a in self.actors if a.present(now)}

    def due(self, now: float, spawned: set[str]) -> Due:
        return Due(spawn=tuple(a for a in self.actors if a.present(now) and a.id not in spawned),
                   remove=tuple(a for a in self.actors if not a.present(now) and a.id in spawned))
