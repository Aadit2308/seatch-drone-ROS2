"""Publish the full link tree of ONE drone for RViz2:
   ros2 launch drone_description describe_drone.launch.py drone:=drone_01"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    path = os.path.join(get_package_share_directory('drone_description'), 'urdf', 'sar_drone.urdf.xacro')
    drone = LaunchConfiguration('drone')
    urdf = ParameterValue(Command(['xacro ', path, ' prefix:=', drone, '/']), value_type=str)
    return LaunchDescription([
        DeclareLaunchArgument('drone', default_value='drone_01'),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             namespace=['friendly/', drone],
             parameters=[{'robot_description': urdf, 'use_sim_time': True}]),
    ])
