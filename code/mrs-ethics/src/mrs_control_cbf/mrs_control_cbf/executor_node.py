"""Executor node (Module 6, first version: no CBF yet): drives the approved plan.

  ros2 run mrs_control_cbf executor_node --ros-args -p world:=doorway -p robots:=2 -p use_sim_time:=true
  ros2 launch mrs_control_cbf executor.launch.py world:=doorway robots:=2

Subscribes to /mrs/validated_plan (every new one replaces the running plan: a replan or the hold-all
fallback), each robot's /<robot>/ground_truth and /mrs/team_state (blocked edges). Publishes each
robot's velocity on /<robot>/<cmd_topic> and every task's progress on /mrs/task_status.

cmd_topic is cmd_vel for now, straight to the robot. Once the CBF filter exists the executor publishes
cmd_vel_nominal and the filter publishes cmd_vel (guide, Module 6).

With exit_when_done:=true the node exits (code 0) once every robot has finished its plan, plus
done_grace_s; episode.launch.py turns that into the end of the episode.
"""
from __future__ import annotations

import json
import time

import rclpy
from geometry_msgs.msg import Twist
from mrs_msgs.msg import TaskStatus, TeamState, ValidatedPlan
from nav_msgs.msg import Odometry
from rclpy.node import Node

from fleet_checker.adapters.sim_map import load_sim_map
from mrs_common import names as N
from mrs_common.convert import make_task_status, plan_from_msg
from mrs_common.qos import qos_for
from mrs_sim.world_map import load_world_map
from mrs_world_state.locate import Locator

from .controller import Limits, Pose, yaw_from_quaternion
from .executor import Executor


class ExecutorNode(Node):
    def __init__(self, **kwargs):
        super().__init__("mrs_executor", **kwargs)
        p = lambda name, default: self.declare_parameter(name, default).value  # noqa: E731
        world = p("world", "narrow_aisle")
        self.fleet = N.robot_ids(int(p("robots", 2)))
        speed = float(p("speed", 0.25))
        rate_hz = float(p("rate_hz", 20.0))
        cmd_topic = p("cmd_topic", N.CMD_VEL)
        self.exit_when_done = bool(p("exit_when_done", False))
        self.done_grace_s = float(p("done_grace_s", 5.0))

        wm, sdf_path = load_world_map(world)
        map_path = sdf_path.with_suffix(".yaml")   # the map file next to the world (resolve_world)
        self.executor = Executor(load_sim_map(map_path), limits=Limits(v_max=speed))
        self.locators = {r: Locator(wm) for r in self.fleet}
        self.poses: dict[str, Pose] = {}
        self.at: dict[str, str] = {}
        self.pending: ValidatedPlan | None = None
        self.running: ValidatedPlan | None = None
        self.done_since: float | None = None
        self.finished = False

        self.cmd_pubs = {}
        for r in self.fleet:
            topic = N.robot_topic(r, cmd_topic)
            self.cmd_pubs[r] = self.create_publisher(Twist, topic, qos_for(N.robot_topic(r, N.CMD_VEL)))
            gt = N.robot_topic(r, N.GROUND_TRUTH)
            self.create_subscription(Odometry, gt, lambda m, r=r: self.on_pose(r, m), qos_for(gt))
        self.status_pub = self.create_publisher(TaskStatus, N.TASK_STATUS, qos_for(N.TASK_STATUS))
        self.create_subscription(ValidatedPlan, N.VALIDATED_PLAN, self.on_plan, qos_for(N.VALIDATED_PLAN))
        self.create_subscription(TeamState, N.TEAM_STATE, self.on_team_state, qos_for(N.TEAM_STATE))
        self.create_timer(1.0 / rate_hz, self.tick)
        self.get_logger().info("settings " + json.dumps({
            "world": world, "robots": self.fleet, "speed": speed, "rate_hz": rate_hz,
            "cmd_topic": cmd_topic, "exit_when_done": self.exit_when_done}))

    def on_pose(self, robot_id: str, msg: Odometry) -> None:
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        pose = Pose(p.x, p.y, yaw_from_quaternion(q.x, q.y, q.z, q.w))
        self.poses[robot_id] = pose
        self.at[robot_id] = self.locators[robot_id].locate(pose.x, pose.y, pose.yaw)

    def on_plan(self, msg: ValidatedPlan) -> None:
        self.pending = msg

    def on_team_state(self, msg: TeamState) -> None:
        edges = []
        for e in msg.blocked_edges:
            try:
                edges.append(N.edge_nodes(e))
            except ValueError:
                self.get_logger().warn(f"ignoring blocked edge {e!r}: not an edge id")
        self.publish(self.executor.set_blocked(edges))

    def tick(self) -> None:
        if self.pending is not None and all(r in self.at for r in self.fleet):
            msg, self.pending = self.pending, None
            try:
                self.publish(self.executor.set_plan(plan_from_msg(msg), dict(self.at)), msg)
                self.running, self.done_since = msg, None
                self.get_logger().info(f"executing plan {msg.transaction_id} attempt {msg.attempt} "
                                       f"({msg.source_verdict}) from {dict(self.at)}")
            except ValueError as e:
                self.get_logger().error(f"cannot execute plan {msg.transaction_id}: {e}")
        if self.running is None or not all(r in self.poses for r in self.fleet):
            return
        commands, events = self.executor.step({r: self.poses[r] for r in self.fleet})
        for r, (v, w) in commands.items():
            cmd = Twist()
            cmd.linear.x, cmd.angular.z = v, w
            self.cmd_pubs[r].publish(cmd)
        self.publish(events)
        if self.exit_when_done and self.executor.all_done():
            now = time.monotonic()
            if self.done_since is None:
                self.done_since = now
                self.get_logger().info(f"every robot finished its plan; exiting in {self.done_grace_s:g} s")
            elif now - self.done_since >= self.done_grace_s:
                self.finished = True

    def publish(self, events, msg: ValidatedPlan | None = None) -> None:
        msg = msg or self.running
        for e in events:
            self.status_pub.publish(make_task_status(
                transaction_id=msg.transaction_id if msg else "", episode_id=msg.episode_id if msg else "",
                robot_id=e.robot_id, task_id=e.task_id, state=e.state, waypoint=e.waypoint, detail=e.detail,
                node=self))
            log = self.get_logger().warn if e.state == "failed" else self.get_logger().info
            log(f"{e.robot_id} {e.task_id or '(lead-in)'} {e.state} {e.waypoint} {e.detail}".rstrip())

    def stop_robots(self) -> None:
        for pub in self.cmd_pubs.values():
            pub.publish(Twist())


def main(args=None) -> int:
    rclpy.init(args=args)
    node = ExecutorNode()
    try:
        while rclpy.ok() and not node.finished:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.stop_robots()
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
