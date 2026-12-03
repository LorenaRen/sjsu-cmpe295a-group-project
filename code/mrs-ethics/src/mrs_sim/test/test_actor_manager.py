"""actor_manager over ROS: spawns and removes the timed actors through the world's create / remove
services. A probe node stands in for the bridged Gazebo services.

Needs the built and sourced workspace (colcon build; source install/setup.zsh); skipped otherwise.
"""
import time
import xml.etree.ElementTree as ET

import pytest
import yaml

try:
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.parameter import Parameter
    from ros_gz_interfaces.msg import Entity
    from ros_gz_interfaces.srv import DeleteEntity, SpawnEntity
    ROS_ERROR = None
except ImportError as e:  # plain venv
    ROS_ERROR = e

if ROS_ERROR is None:
    from mrs_sim.actor_manager import ActorManager

pytestmark = pytest.mark.skipif(
    ROS_ERROR is not None,
    reason=f"needs the built and sourced workspace (colcon build; source install/setup.zsh): {ROS_ERROR}")

# The node runs on the wall clock here (no use_sim_time), so "now" is about 1.7e9 s.
FAR = 1e12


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


def test_spawns_what_is_due_and_removes_what_is_over(ros, tmp_path):
    actors = tmp_path / "actors.yaml"
    actors.write_text(yaml.safe_dump({"actors": [
        {"id": "box_now", "type": "obstacle", "x": 4.3, "y": 0.0, "appear": 0.0, "disappear": FAR},
        {"id": "person_gone", "type": "person", "x": 0.5, "y": 1.0, "disappear": 1.0},
        {"id": "box_later", "type": "obstacle", "x": 7.0, "y": 0.0, "appear": FAR},
        {"id": "static_person", "type": "person", "x": 0.5, "y": -1.0},     # the launch file's job
    ]}))
    node = ActorManager(parameter_overrides=[Parameter("world", value="aisle_bypass"),
                                             Parameter("actors_file", value=str(actors)),
                                             Parameter("rate", value=20.0)])
    assert [a.id for a in node.schedule.actors] == ["box_later", "box_now", "person_gone"]

    gz = rclpy.create_node("fake_gazebo")
    spawned, removed = [], []

    def create(req, res):
        spawned.append(req.entity_factory)
        res.success = True
        return res

    def remove(req, res):
        removed.append(req.entity)
        res.success = True
        return res

    gz.create_service(SpawnEntity, "/world/aisle_bypass/create", create)
    gz.create_service(DeleteEntity, "/world/aisle_bypass/remove", remove)
    ex = SingleThreadedExecutor()
    ex.add_node(node)
    ex.add_node(gz)
    try:
        assert spin_until(ex, lambda: node.spawned == {"box_now"}), "box_now was not spawned"
        (f,) = spawned
        assert f.name == "box_now" and not f.allow_renaming
        assert (f.pose.position.x, f.pose.position.y) == (4.3, 0.0)
        assert ET.fromstring(f.sdf).find("model").get("name") == "box_now"
        assert removed == []                    # person_gone was never spawned, so nothing to remove

        # Pretend person_gone is in Gazebo (e.g. spawned before its disappear time): it is removed.
        node.spawned.add("person_gone")
        assert spin_until(ex, lambda: "person_gone" not in node.spawned), "person_gone was not removed"
        assert [(e.name, e.type) for e in removed] == [("person_gone", Entity.MODEL)]
        assert len(spawned) == 1                # box_now is not spawned twice
    finally:
        ex.shutdown()
        node.destroy_node()
        gz.destroy_node()


def test_a_failed_spawn_is_retried(ros, tmp_path):
    actors = tmp_path / "actors.yaml"
    actors.write_text(yaml.safe_dump({"actors": [
        {"id": "box_now", "type": "obstacle", "x": 4.3, "y": 0.0, "appear": 0.0}]}))
    node = ActorManager(parameter_overrides=[Parameter("world", value="aisle_bypass"),
                                             Parameter("actors_file", value=str(actors)),
                                             Parameter("rate", value=20.0)])
    gz = rclpy.create_node("fake_gazebo")
    calls = []

    def create(req, res):
        calls.append(req.entity_factory.name)
        res.success = len(calls) >= 3           # fails twice, then works
        return res

    gz.create_service(SpawnEntity, "/world/aisle_bypass/create", create)
    gz.create_service(DeleteEntity, "/world/aisle_bypass/remove", lambda req, res: res)
    ex = SingleThreadedExecutor()
    ex.add_node(node)
    ex.add_node(gz)
    try:
        assert spin_until(ex, lambda: node.spawned == {"box_now"})
        assert calls == ["box_now"] * 3
    finally:
        ex.shutdown()
        node.destroy_node()
        gz.destroy_node()
