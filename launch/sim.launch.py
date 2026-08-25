"""Bring up Gazebo Harmonic, spawn mini_car, and bridge it to ROS 2.

  ros2 launch mini_car sim.launch.py            # with the Gazebo GUI
  ros2 launch mini_car sim.launch.py gui:=false # headless - much faster
  ros2 launch mini_car sim.launch.py rviz:=true # add RViz2

Headless is the one to use for data collection: without a GPU the Gazebo GUI is
the single most expensive thing running, and the physics/sensors do not need it.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg = get_package_share_directory('mini_car')
    world = os.path.join(pkg, 'worlds', 'obstacles.sdf')
    xacro_file = os.path.join(pkg, 'description', 'mini_car.urdf.xacro')

    gui = LaunchConfiguration('gui')
    rviz = LaunchConfiguration('rviz')

    # '-r' starts unpaused; '-s' is server-only (no render window)
    gz_args_gui = ['-r -v1 ', world]
    gz_args_headless = ['-r -s -v1 ', world]

    # ParameterValue(..., value_type=str) is required: without it launch tries to
    # parse the URDF XML as YAML and dies. Classic ROS 2 launch trap.
    robot_description = ParameterValue(Command(['xacro ', xacro_file]), value_type=str)

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true',
                              description='show the Gazebo window'),
        DeclareLaunchArgument('rviz', default_value='false',
                              description='also start RViz2'),

        # let Gazebo resolve meshes/worlds from the installed package
        SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH', pkg),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution(
                [FindPackageShare('ros_gz_sim'), 'launch', 'gz_sim.launch.py'])),
            launch_arguments={'gz_args': gz_args_gui}.items(),
            condition=IfCondition(gui),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution(
                [FindPackageShare('ros_gz_sim'), 'launch', 'gz_sim.launch.py'])),
            launch_arguments={'gz_args': gz_args_headless}.items(),
            condition=UnlessCondition(gui),
        ),

        # publishes /robot_description and the fixed-joint TF tree
        Node(
            package='robot_state_publisher', executable='robot_state_publisher',
            output='screen',
            parameters=[{'robot_description': robot_description,
                         'use_sim_time': True}],
        ),

        # spawn the robot from that same description
        Node(
            package='ros_gz_sim', executable='create', output='screen',
            arguments=['-topic', 'robot_description',
                       '-name', 'mini_car',
                       '-x', '-2.0', '-y', '-2.0', '-z', '0.05'],
        ),

        # gz <-> ros topic bridge.  '[' = gz to ros, ']' = ros to gz
        Node(
            package='ros_gz_bridge', executable='parameter_bridge', output='screen',
            arguments=[
                '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
                '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
                '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
                '/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',
                '/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model',
                '/rgbd/image@sensor_msgs/msg/Image[gz.msgs.Image',
                '/rgbd/depth_image@sensor_msgs/msg/Image[gz.msgs.Image',
                '/rgbd/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked',
                '/rgbd/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
                '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
            ],
            parameters=[{'use_sim_time': True}],
        ),

        Node(
            package='rviz2', executable='rviz2', output='screen',
            condition=IfCondition(rviz),
            arguments=['-d', os.path.join(pkg, 'config', 'mini_car.rviz')],
            parameters=[{'use_sim_time': True}],
        ),
    ])
