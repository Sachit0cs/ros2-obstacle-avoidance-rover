"""Drive with the trained network instead of the scripted expert.

  ros2 launch mini_car drive.launch.py
  ros2 launch mini_car drive.launch.py safety:=false   # see what the net alone does

Turning safety off is worth doing once: it shows you honestly how good the
policy actually is, rather than how good the reflex layer makes it look.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    safety = LaunchConfiguration('safety')

    return LaunchDescription([
        DeclareLaunchArgument('safety', default_value='true',
                              description='enable the hard safety reflex'),

        Node(package='mini_car', executable='drive_policy', output='screen',
             parameters=[{'enable_safety': safety, 'use_sim_time': True}]),

        Node(package='mini_car', executable='depth_guard', output='screen',
             parameters=[{'use_sim_time': True}]),
    ])
