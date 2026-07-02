"""
odor_rig.launch.py
------------------
Launches all odor rig nodes in order:
  1. Camera driver (launches first, 5s delay before rest)
  2. Alicat MFC node
  3. NI-6501 valve node
  4. Tunnel detector node (run once, detects tunnels)
  5. Fly tracker node

Usage:
    ros2 launch odor_rig odor_rig.launch.py

To skip the tunnel detector (if tunnel_layout.json already exists):
    ros2 launch odor_rig odor_rig.launch.py run_tunnel_detector:=false
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():

    # launch arguments 
    run_tunnel_detector_arg = DeclareLaunchArgument(
        'run_tunnel_detector',
        default_value='true',
        description='Run tunnel detector on startup (false if layout already saved)')

    # camera — launches immediately 
    camera_node = Node(
        package='spinnaker_camera_driver',
        executable='camera_driver_node',
        name='camera_driver',
        output='screen',
        parameters=[
            {
                'serial_number': '22062090',
                'parameter_file': '/opt/ros/humble/share/spinnaker_camera_driver/config/blackfly_s.yaml',
            },
            '/home/fponce/work_dir/odor_rig_config_n_data/camera_settings_odor_rig.yaml',
        ],
    )

    # alicat node — starts 5s after camera 
    alicat_node = TimerAction(
        period=1.0,
        actions=[
            Node(
                package='odor_rig',
                executable='alicat_node',
                name='alicat_node',
                output='screen',
            )
        ]
    )

    # NI-6501 node — starts s after camera 
    ni6501_node = TimerAction(
        period=1.0,
        actions=[
            Node(
                package='odor_rig',
                executable='ni6501_node',
                name='ni6501_node',
                output='screen',
            )
        ]
    )

    # tunnel detector — starts 6s after camera 
    tunnel_detector = TimerAction(
        period=2.0,
        actions=[
            Node(
                package='odor_rig',
                executable='tunnel_detector_node',
                name='tunnel_detector_node',
                output='screen',
                condition=IfCondition(LaunchConfiguration('run_tunnel_detector')),
            )
        ]
    )

    # fly tracker — starts 7s after camera 
    fly_tracker = TimerAction(
        period=3.0,
        actions=[
            Node(
                package='odor_rig',
                executable='fly_tracker_node',
                name='fly_tracker_node',
                output='screen',
            )
        ]
    )

    return LaunchDescription([
        run_tunnel_detector_arg,
        camera_node,
        alicat_node,
        ni6501_node,
        tunnel_detector,
        fly_tracker,
    ])
