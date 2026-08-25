"""Run the scripted expert and record what it does.

  ros2 launch mini_car collect.launch.py samples:=6000

Start sim.launch.py first (headless is fine and much faster). The expert drives
itself, so you can leave this running and come back to a finished dataset.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    samples = LaunchConfiguration('samples')

    return LaunchDescription([
        DeclareLaunchArgument('samples', default_value='6000',
                              description='how many (scan, action) pairs to record'),

        Node(package='mini_car', executable='safety_wander', output='screen',
             parameters=[{'use_sim_time': True}]),

        Node(package='mini_car', executable='collect_data', output='screen',
             parameters=[{'target_samples': samples, 'use_sim_time': True}]),

        Node(package='mini_car', executable='depth_guard', output='screen',
             parameters=[{'use_sim_time': True}]),
    ])
