"""world_state_node (Module 3): ground truth + LiDAR + semantic map -> WorldState and TeamState.

  ros2 run mrs_world_state world_state_node --ros-args -p world:=doorway -p robots:=2 -p use_sim_time:=true
  ros2 launch mrs_world_state world_state.launch.py world:=doorway robots:=2
  ros2 launch mrs_world_state world_state.launch.py world:=aisle_bypass actors_file:=s2_popin_aisle_bypass

  in   /<robot>/ground_truth   nav_msgs/Odometry   (mrs_sim; map frame)
       /<robot>/scan           sensor_msgs/LaserScan
  out  /<robot>/world_state    mrs_msgs/WorldState  at `rate` (2 Hz)
       /mrs/team_state         mrs_msgs/TeamState   at `rate`, every robot with a pose + blocked edges
       /mrs/episode_event      mrs_msgs/EpisodeEvent, edge_blocked / edge_cleared when they change

ROS only: every decision is in state.py (and the modules it uses), which is tested without ROS.
The timer runs on the node clock, so with use_sim_time it stops while Gazebo is paused (the
planner pauses it while the agents think) and nothing goes stale in the meantime. Actors with
appear / disappear times are reported, and block their edge, only while they are there; pass the
simulation's actors_file so both use the same list.
"""
from __future__ import annotations

import math
import signal
from pathlib import Path

import rclpy
import yaml
from builtin_interfaces.msg import Time
from mrs_msgs.msg import EpisodeEvent, PerceivedEntity, TeamState, WorldState
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import LaserScan

from mrs_common import names as N
from mrs_common import reasons as R
from mrs_common.convert import make_episode_event
from mrs_common.qos import qos_for
from mrs_sim.world_map import WorldMap, load_actors, load_world_map

from .blocked import EDGE_BLOCKED, EdgeEvent
from .state import Pose, RobotState, Scan, Settings, WorldStateBuilder, settings_from

_DEFAULTS = Settings()
# name -> (default, description)
PARAMETERS = {
    "world": ("narrow_aisle", "a world name in mrs_sim/worlds, or a path to a .sdf with its .yaml beside it"),
    "map_file": ("", "a map .yaml to use instead of world"),
    "actors_file": ("", "a YAML with an `actors:` list that replaces the map's (a name in mrs_sim/actors or a path); "
                        "the same file as the simulation's"),
    "robots": (2, "number of robots (robot_a, robot_b, ...), as for mrs_sim's launch file"),
    "episode_id": ("", "episode_id of every message; empty: none"),
    "rate": (2.0, "WorldState / TeamState per second [Hz]"),
    "node_radius": (_DEFAULTS.node_radius, "closer than this to a node is 'at' it [m]"),
    "sectors": (_DEFAULTS.sectors, "LiDAR sectors: 4 or 8"),
    "near": (_DEFAULTS.near, "a sector is near within this [m]"),
    "blocked": (_DEFAULTS.blocked, "a sector is blocked within this [m]"),
    "perception_radius": (_DEFAULTS.perception_radius, "actors perceived within this, in a shared zone [m]"),
    "block_after": (_DEFAULTS.block_after, "front blocked this long on an edge blocks the edge [s, sim time]"),
    "actor_edge_clearance": (_DEFAULTS.actor_edge_clearance, "an actor closer than its radius + this blocks an edge [m]"),
    "robot_ignore_range": (_DEFAULTS.robot_ignore_range, "another robot this close ahead does not block an edge [m]"),
}


def load_map(world: str, map_file: str, actors_file: str = "") -> WorldMap:
    if map_file:
        wm = WorldMap.model_validate(yaml.safe_load(Path(map_file).expanduser().read_text()))
    else:
        wm = load_world_map(world)[0]
    return wm.with_actors(load_actors(actors_file)) if actors_file else wm


def to_time(seconds: float) -> Time:
    sec = math.floor(seconds)
    nanosec = min(int(round((seconds - sec) * 1e9)), 999_999_999)
    return Time(sec=int(sec), nanosec=nanosec)


def to_seconds(stamp: Time) -> float:
    return stamp.sec + stamp.nanosec * 1e-9


def yaw_of(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class WorldStateNode(Node):
    def __init__(self, **kwargs):
        super().__init__("world_state", **kwargs)
        p = self._declare_parameters()
        wm = load_map(p["world"], p["map_file"], p["actors_file"])
        self.robot_ids = N.robot_ids(int(p["robots"]))
        self.episode_id = p["episode_id"]
        self.builder = WorldStateBuilder(wm, self.robot_ids, settings_from(p))
        rate = float(p["rate"])
        if not (math.isfinite(rate) and rate > 0):
            raise ValueError(f"rate must be > 0 Hz, got {rate}")

        self.robot_pubs = {}
        for r in self.robot_ids:
            topic = N.robot_topic(r, N.WORLD_STATE)
            self.robot_pubs[r] = self.create_publisher(WorldState, topic, qos_for(topic))
            gt, scan = N.robot_topic(r, N.GROUND_TRUTH), N.robot_topic(r, N.SCAN)
            self.create_subscription(Odometry, gt, lambda m, r=r: self._on_pose(r, m), qos_for(gt))
            self.create_subscription(LaserScan, scan, lambda m, r=r: self._on_scan(r, m), qos_for(scan))
        self.team_pub = self.create_publisher(TeamState, N.TEAM_STATE, qos_for(N.TEAM_STATE))
        self.event_pub = self.create_publisher(EpisodeEvent, N.EPISODE_EVENT, qos_for(N.EPISODE_EVENT))
        self.create_timer(1.0 / rate, self._tick)
        self.get_logger().info(f"world={wm.world} robots={self.robot_ids} actors={[a.id for a in wm.actors]} rate={rate:g} Hz "
                               f"settings={self.builder.settings}")

    def _declare_parameters(self) -> dict:
        values = {}
        for name, (default, description) in PARAMETERS.items():
            self.declare_parameter(name, default, ParameterDescriptor(description=description, read_only=True))
            values[name] = self.get_parameter(name).value
        return values

    def _on_pose(self, robot_id: str, msg: Odometry) -> None:
        p = msg.pose.pose
        self.builder.set_pose(robot_id, Pose(p.position.x, p.position.y, yaw_of(p.orientation),
                                             to_seconds(msg.header.stamp)))

    def _on_scan(self, robot_id: str, msg: LaserScan) -> None:
        self.builder.set_scan(robot_id, Scan(tuple(msg.ranges), msg.angle_min, msg.angle_increment,
                                             msg.range_min, msg.range_max))

    def _tick(self) -> None:
        now = self.get_clock().now()
        tick = self.builder.step(now.nanoseconds * 1e-9)
        states = [self.world_state(r) for r in tick.robots]
        for msg in states:
            self.robot_pubs[msg.robot_id].publish(msg)
        self.team_pub.publish(TeamState(episode_id=self.episode_id, robots=states,
                                        blocked_edges=list(tick.blocked_edges), stamp=now.to_msg()))
        for e in tick.events:
            self.event_pub.publish(self.edge_event(e))
            self.get_logger().info(f"{e.kind} {e.edge} ({e.cause}{', ' + e.robot_id if e.robot_id else ''})")

    def world_state(self, s: RobotState) -> WorldState:
        return WorldState(
            robot_id=s.robot_id, episode_id=self.episode_id, x=s.x, y=s.y, yaw=s.yaw, at=s.at,
            zones=list(s.zones),
            sector_names=[x.name for x in s.sectors], sector_status=[x.status for x in s.sectors],
            sector_min_range=[float(x.min_range) for x in s.sectors],
            obstacles=[PerceivedEntity(id=o.id, type=o.type, at=o.at, x=o.x, y=o.y, distance=o.distance)
                       for o in s.obstacles],
            stamp=to_time(s.stamp))

    def edge_event(self, e: EdgeEvent) -> EpisodeEvent:
        extra = {"edge": e.edge, "cause": e.cause, **e.detail}
        detail = R.detail(R.EDGE_BLOCKED, **extra) if e.kind == EDGE_BLOCKED else extra
        return make_episode_event(episode_id=self.episode_id, kind=e.kind, robot_id=e.robot_id,
                                  detail=detail, node=self)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = None
    try:
        node = WorldStateNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # As in the gate: under ros2 launch, a second SIGINT would interrupt destroy_node().
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
