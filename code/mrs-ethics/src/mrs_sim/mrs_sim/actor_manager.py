"""actor_manager (Module 3 step 4): spawns and removes the timed actors in Gazebo at their sim times.

  ros2 run mrs_sim actor_manager --ros-args -p world:=aisle_bypass -p actors_file:=s2_popin_aisle_bypass \\
      -p use_sim_time:=true

sim.launch.py starts it when the world or its actors_file has actors with `appear` or `disappear`
times; actors without times are spawned once by the launch file, as before. It calls Gazebo's
create and remove services, which mrs_sim's bridge exposes in ROS as
  /world/<world>/create  ros_gz_interfaces/srv/SpawnEntity
  /world/<world>/remove  ros_gz_interfaces/srv/DeleteEntity

The timer runs on the node clock, so with use_sim_time the schedule follows the simulation and
stops while it is paused (Module 4 pauses it while the agents plan). The world state node reads the
same times from the same file, so what the LiDAR sees and what WorldState reports agree.
"""
from __future__ import annotations

import math
import signal

import rclpy
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from ros_gz_interfaces.msg import Entity, EntityFactory
from ros_gz_interfaces.srv import DeleteEntity, SpawnEntity

from mrs_sim.actor_model import actor_sdf
from mrs_sim.actor_schedule import ActorSchedule
from mrs_sim.bridge import create_service, remove_service
from mrs_sim.world_map import Actor, load_world_and_actors

PARAMETERS = {
    "world": ("narrow_aisle", "a world name in mrs_sim/worlds, or a path to a .sdf with its .yaml beside it"),
    "actors_file": ("", "a YAML with an `actors:` list that replaces the world's (a name in mrs_sim/actors or a path)"),
    "rate": (10.0, "schedule checks per second of sim time [Hz]"),
}


def describe(a: Actor) -> str:
    """e.g. 'obstacle_1 from 20 s to 80 s'."""
    start = f"{a.appear:g} s" if a.appear is not None else "the start"
    end = f"{a.disappear:g} s" if a.disappear is not None else "the end"
    return f"{a.id} from {start} to {end}"


def spawn_request(a: Actor) -> SpawnEntity.Request:
    req = SpawnEntity.Request()
    req.entity_factory = EntityFactory(name=a.id, allow_renaming=False, sdf=actor_sdf(a), relative_to="world")
    req.entity_factory.pose.position.x = a.x
    req.entity_factory.pose.position.y = a.y
    # yaw only: q = (0, 0, sin(yaw/2), cos(yaw/2))
    req.entity_factory.pose.orientation.z = math.sin(a.yaw / 2)
    req.entity_factory.pose.orientation.w = math.cos(a.yaw / 2)
    return req


def remove_request(a: Actor) -> DeleteEntity.Request:
    req = DeleteEntity.Request()
    req.entity = Entity(name=a.id, type=Entity.MODEL)
    return req


class ActorManager(Node):
    def __init__(self, **kwargs):
        super().__init__("actor_manager", **kwargs)
        p = {}
        for name, (default, description) in PARAMETERS.items():
            self.declare_parameter(name, default, ParameterDescriptor(description=description, read_only=True))
            p[name] = self.get_parameter(name).value
        wm, _ = load_world_and_actors(p["world"], p["actors_file"])
        self.world = wm.world
        self.schedule = ActorSchedule(wm.actors)
        rate = float(p["rate"])
        if not rate > 0:
            raise ValueError(f"rate must be > 0 Hz, got {rate}")
        self.spawn_client = self.create_client(SpawnEntity, create_service(self.world))
        self.remove_client = self.create_client(DeleteEntity, remove_service(self.world))
        self.spawned: set[str] = set()
        self.pending: set[str] = set()     # actor ids with a call in flight
        self._waiting_logged = False
        self.create_timer(1.0 / rate, self._tick)
        self.get_logger().info(f"world={self.world} timed actors: "
                               + (", ".join(describe(a) for a in self.schedule.actors) or "none"))

    def now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _tick(self) -> None:
        if not (self.spawn_client.service_is_ready() and self.remove_client.service_is_ready()):
            if not self._waiting_logged:
                self._waiting_logged = True
                self.get_logger().info(f"waiting for {self.spawn_client.srv_name} and {self.remove_client.srv_name}")
            return
        due = self.schedule.due(self.now(), self.spawned)
        for a in due.spawn:
            if a.id not in self.pending:
                self._call(self.spawn_client, spawn_request(a), a, spawned=True)
        for a in due.remove:
            if a.id not in self.pending:
                self._call(self.remove_client, remove_request(a), a, spawned=False)

    def _call(self, client, request, actor: Actor, *, spawned: bool) -> None:
        self.pending.add(actor.id)
        what = "spawn" if spawned else "remove"
        t = self.now()

        def done(future):
            self.pending.discard(actor.id)
            ok = future.exception() is None and future.result() is not None and future.result().success
            if not ok:
                # Not marked: the next tick asks again.
                self.get_logger().warning(f"{what} {actor.id} failed at t={t:.2f} s; retrying")
                return
            (self.spawned.add if spawned else self.spawned.discard)(actor.id)
            self.get_logger().info(f"{what} {actor.id} ({actor.type}) at t={t:.2f} s")

        client.call_async(request).add_done_callback(done)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = None
    try:
        node = ActorManager()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
