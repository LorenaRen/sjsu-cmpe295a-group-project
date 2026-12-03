"""World state node (Module 3), next to a running simulation (mrs_sim's sim.launch.py).

  ros2 launch mrs_sim sim.launch.py world:=doorway robots:=2          # terminal 1
  ros2 launch mrs_world_state world_state.launch.py world:=doorway robots:=2   # terminal 2
  ros2 topic echo /mrs/team_state                                     # terminal 3

`world`, `robots` and `actors_file` must match the simulation's.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    arg = LaunchConfiguration
    return LaunchDescription([
        DeclareLaunchArgument("world", default_value="narrow_aisle", description="same as the simulation's"),
        DeclareLaunchArgument("map_file", default_value="", description="a map .yaml instead of world"),
        DeclareLaunchArgument("robots", default_value="2", description="same as the simulation's"),
        DeclareLaunchArgument("actors_file", default_value="",
                              description="same as the simulation's: actors that replace the world's"),
        DeclareLaunchArgument("episode_id", default_value="", description="episode_id of every message"),
        DeclareLaunchArgument("use_sim_time", default_value="true", description="use the simulator's /clock"),
        Node(package="mrs_world_state", executable="world_state_node", name="world_state", output="screen",
             parameters=[{
                 "world": arg("world"),
                 "map_file": arg("map_file"),
                 "actors_file": arg("actors_file"),
                 "robots": ParameterValue(arg("robots"), value_type=int),
                 "episode_id": arg("episode_id"),
                 "use_sim_time": ParameterValue(arg("use_sim_time"), value_type=bool),
             }]),
    ])
