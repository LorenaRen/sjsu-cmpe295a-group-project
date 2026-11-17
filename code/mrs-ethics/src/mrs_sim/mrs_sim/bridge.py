"""ros_gz_bridge config for N robots (Module 2). Pure Python, no ROS imports.

Gazebo topics already use the canonical names (see templates/mrs_bot.sdf), so each entry maps
a topic to itself. The two exceptions: every robot's /<robot>/tf goes to the shared ROS /tf, and
/clock comes from the world.

With a world name, the world's create and remove services are bridged too, for actor_manager
(timed actors, Module 3 step 4).
"""
from __future__ import annotations

from typing import Iterable

import yaml

from mrs_common import names as N

GZ_TYPES = {
    "sensor_msgs/msg/LaserScan": "gz.msgs.LaserScan",
    "nav_msgs/msg/Odometry": "gz.msgs.Odometry",
    "geometry_msgs/msg/Twist": "gz.msgs.Twist",
    "sensor_msgs/msg/Image": "gz.msgs.Image",
    "sensor_msgs/msg/CameraInfo": "gz.msgs.CameraInfo",
    "tf2_msgs/msg/TFMessage": "gz.msgs.Pose_V",
    "rosgraph_msgs/msg/Clock": "gz.msgs.Clock",
}

# Robot topics the sim publishes (GZ_TO_ROS) or listens to (ROS_TO_GZ). world_state and
# cmd_vel_nominal are ROS-only (Modules 3 and 6), so they are not bridged.
_GZ_TO_ROS = (N.SCAN, N.ODOM, N.GROUND_TRUTH)
_ROS_TO_GZ = (N.CMD_VEL,)


def _entry(ros: str, gz: str, ros_type: str, direction: str) -> dict:
    e = {"ros_topic_name": ros, "gz_topic_name": gz, "ros_type_name": ros_type,
         "gz_type_name": GZ_TYPES[ros_type], "direction": direction}
    if direction == "ROS_TO_GZ":
        e["lazy"] = False  # subscribe immediately, so the first command is never dropped
    return e


def bridge_entries(robot_ids: Iterable[str], camera: bool = True) -> list[dict]:
    out = [_entry(N.CLOCK, N.CLOCK, "rosgraph_msgs/msg/Clock", "GZ_TO_ROS")]
    for r in robot_ids:
        for name in _GZ_TO_ROS:
            t = N.robot_topic(r, name)
            out.append(_entry(t, t, N.ROBOT_TOPIC_TYPES[name], "GZ_TO_ROS"))
        for name in _ROS_TO_GZ:
            t = N.robot_topic(r, name)
            out.append(_entry(t, t, N.ROBOT_TOPIC_TYPES[name], "ROS_TO_GZ"))
        out.append(_entry("/tf", f"/{r}/tf", "tf2_msgs/msg/TFMessage", "GZ_TO_ROS"))
        if camera:
            for name, typ in N.CAMERA_TOPIC_TYPES.items():
                t = N.robot_topic(r, name)
                out.append(_entry(t, t, typ, "GZ_TO_ROS"))
    return out


def create_service(world: str) -> str:
    return f"/world/{world}/create"


def remove_service(world: str) -> str:
    return f"/world/{world}/remove"


def service_entries(world: str) -> list[dict]:
    """Gazebo's create / remove services of `world`, under the same names in ROS."""
    return [
        {"service_name": create_service(world), "ros_type_name": "ros_gz_interfaces/srv/SpawnEntity",
         "gz_req_type_name": "gz.msgs.EntityFactory", "gz_rep_type_name": "gz.msgs.Boolean"},
        {"service_name": remove_service(world), "ros_type_name": "ros_gz_interfaces/srv/DeleteEntity",
         "gz_req_type_name": "gz.msgs.Entity", "gz_rep_type_name": "gz.msgs.Boolean"},
    ]


def bridge_yaml(robot_ids: Iterable[str], camera: bool = True, world: str | None = None) -> str:
    entries = bridge_entries(robot_ids, camera) + (service_entries(world) if world else [])
    return yaml.safe_dump(entries, sort_keys=False)
