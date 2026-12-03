"""world_state_node over ROS: ground truth + scan in, WorldState / TeamState out.

Needs the built and sourced workspace (colcon build; source install/setup.zsh); skipped otherwise.
"""
import math
import time

import pytest

try:
    import rclpy
    from mrs_msgs.msg import TeamState, WorldState
    from nav_msgs.msg import Odometry
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.parameter import Parameter
    from sensor_msgs.msg import LaserScan
    ROS_ERROR = None
except ImportError as e:  # plain venv
    ROS_ERROR = e

from mrs_common import names as N  # noqa: E402

if ROS_ERROR is None:
    from mrs_common.qos import qos_for

    from mrs_world_state.world_state_node import WorldStateNode, to_seconds, to_time, yaw_of

pytestmark = pytest.mark.skipif(
    ROS_ERROR is not None,
    reason=f"needs the built and sourced workspace (colcon build; source install/setup.zsh): {ROS_ERROR}")


@pytest.fixture
def ros():
    rclpy.init()
    yield
    rclpy.try_shutdown()


def spin_until(executor, done, timeout=5.0) -> bool:
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        executor.spin_once(timeout_sec=0.05)
        if done():
            return True
    return False


def odom(x, y, yaw):
    m = Odometry()
    m.header.frame_id = N.MAP_FRAME
    m.header.stamp = rclpy.clock.Clock().now().to_msg()
    m.pose.pose.position.x, m.pose.pose.position.y = x, y
    m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    return m


def laser(front):
    m = LaserScan()
    m.angle_min, m.angle_max = -math.pi, math.pi
    m.angle_increment = 2 * math.pi / 360
    m.range_min, m.range_max = 0.12, 8.0
    m.ranges = [front if abs(-math.pi + i * m.angle_increment) < 0.6 else math.inf for i in range(360)]
    return m


def test_time_and_yaw_helpers():
    assert to_seconds(to_time(12.25)) == pytest.approx(12.25)
    q = odom(0, 0, 1.0).pose.pose.orientation
    assert yaw_of(q) == pytest.approx(1.0)


def test_publishes_world_state_and_team_state(ros):
    node = WorldStateNode(parameter_overrides=[Parameter("world", value="doorway"),
                                               Parameter("robots", value=2),
                                               Parameter("episode_id", value="ep-1"),
                                               Parameter("rate", value=10.0)])
    probe = rclpy.create_node("probe")
    got = {"team": None, "a": None}
    probe.create_subscription(TeamState, N.TEAM_STATE, lambda m: got.__setitem__("team", m), qos_for(N.TEAM_STATE))
    ws_topic = N.robot_topic("robot_a", N.WORLD_STATE)
    probe.create_subscription(WorldState, ws_topic, lambda m: got.__setitem__("a", m), qos_for(ws_topic))
    gt = probe.create_publisher(Odometry, N.robot_topic("robot_a", N.GROUND_TRUTH),
                                qos_for(N.robot_topic("robot_a", N.GROUND_TRUTH)))
    sc = probe.create_publisher(LaserScan, N.robot_topic("robot_a", N.SCAN),
                                qos_for(N.robot_topic("robot_a", N.SCAN)))
    ex = SingleThreadedExecutor()
    ex.add_node(node)
    ex.add_node(probe)
    try:
        def ready():
            gt.publish(odom(2.0, 0.0, 0.0))
            sc.publish(laser(0.8))
            return got["a"] is not None and got["team"] is not None and got["team"].robots
        assert spin_until(ex, ready), "no WorldState / TeamState with robot_a"
        a = got["a"]
        assert a.episode_id == "ep-1" and a.at == "hall_b" and list(a.zones) == ["corridor_2"]
        assert dict(zip(a.sector_names, a.sector_status))["front"] == "near"
        assert [o.id for o in a.obstacles] == ["person_1"]
        assert [r.robot_id for r in got["team"].robots] == ["robot_a"]   # robot_b has no pose: left out
    finally:
        ex.shutdown()
        node.destroy_node()
        probe.destroy_node()


def test_actors_file_replaces_the_worlds_actors(ros, tmp_path):
    """An actor from actors_file standing on an edge shows up in TeamState.blocked_edges (the node runs
    on the wall clock here, so the actor's times are chosen to cover it)."""
    actors = tmp_path / "actors.yaml"
    actors.write_text("actors:\n  - {id: box_1, type: obstacle, x: 4.0, y: 0.0, appear: 0.0, disappear: 1.0e12}\n")
    node = WorldStateNode(parameter_overrides=[Parameter("world", value="doorway"),
                                               Parameter("actors_file", value=str(actors)),
                                               Parameter("robots", value=1),
                                               Parameter("rate", value=10.0)])
    assert [a.id for a in node.builder.wm.actors] == ["box_1"]           # person_1 replaced
    probe = rclpy.create_node("probe")
    got = {"team": None}
    probe.create_subscription(TeamState, N.TEAM_STATE, lambda m: got.__setitem__("team", m), qos_for(N.TEAM_STATE))
    gt = probe.create_publisher(Odometry, N.robot_topic("robot_a", N.GROUND_TRUTH),
                                qos_for(N.robot_topic("robot_a", N.GROUND_TRUTH)))
    ex = SingleThreadedExecutor()
    ex.add_node(node)
    ex.add_node(probe)
    try:
        def ready():
            gt.publish(odom(2.0, 0.0, 0.0))
            return got["team"] is not None and got["team"].robots
        assert spin_until(ex, ready)
        assert list(got["team"].blocked_edges) == ["hall_a--hall_b"]
        assert [o.id for o in got["team"].robots[0].obstacles] == ["box_1"]
    finally:
        ex.shutdown()
        node.destroy_node()
        probe.destroy_node()
