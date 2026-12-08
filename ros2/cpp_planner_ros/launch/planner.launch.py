"""Start the A* planner and the pure-pursuit follower with one command.

ros2 launch cpp_planner_ros planner.launch.py
ros2 launch cpp_planner_ros planner.launch.py use_sim_time:=false params_file:=/path/to/my_params.yaml
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    use_sim_time = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
    params_file = LaunchConfiguration('params_file')

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time', default_value='true',
            description='Use the simulation clock (/clock from Gazebo)'),
        DeclareLaunchArgument(
            'params_file',
            default_value=PathJoinSubstitution(
                [FindPackageShare('cpp_planner_ros'), 'config', 'params.yaml']),
            description='YAML file with the node parameters'),

        Node(
            package='cpp_planner_ros', executable='planner_node', name='planner_node',
            output='screen',
            parameters=[params_file, {'use_sim_time': use_sim_time}]),
        Node(
            package='cpp_planner_ros', executable='follower_node', name='follower_node',
            output='screen',
            parameters=[params_file, {'use_sim_time': use_sim_time}]),
    ])
