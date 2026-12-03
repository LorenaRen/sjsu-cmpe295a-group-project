"""Executor (Module 6, no CBF yet), next to a running simulation, gate and planner.

  ros2 launch mrs_control_cbf executor.launch.py world:=doorway robots:=2

`world` and `robots` must match the simulation's. episode.launch.py (mrs_telemetry) starts it for you.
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
        DeclareLaunchArgument("robots", default_value="2", description="same as the simulation's"),
        DeclareLaunchArgument("speed", default_value="0.25", description="cruise speed [m/s]; the gate's is 0.25"),
        DeclareLaunchArgument("exit_when_done", default_value="false",
                              description="exit once every robot has finished its plan (ends an episode)"),
        DeclareLaunchArgument("done_grace_s", default_value="5.0", description="seconds to wait before exiting"),
        DeclareLaunchArgument("use_sim_time", default_value="true", description="use the simulator's /clock"),
        Node(package="mrs_control_cbf", executable="executor_node", name="executor", output="screen",
             parameters=[{
                 "world": ParameterValue(arg("world"), value_type=str),
                 "robots": ParameterValue(arg("robots"), value_type=int),
                 "speed": ParameterValue(arg("speed"), value_type=float),
                 "exit_when_done": ParameterValue(arg("exit_when_done"), value_type=bool),
                 "done_grace_s": ParameterValue(arg("done_grace_s"), value_type=float),
                 "use_sim_time": ParameterValue(arg("use_sim_time"), value_type=bool),
             }]),
    ])
