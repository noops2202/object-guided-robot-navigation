#!/usr/bin/env python3

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import LaunchConfigurationEquals, LaunchConfigurationNotEquals, IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from launch_xml.launch_description_sources import XMLLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():

    rosbot_bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [
                    FindPackageShare('rosbot_bringup'),
                    'launch',
                    'bringup.launch.py',
                ]
            ),
        ),
        condition=LaunchConfigurationNotEquals("simulation", "true"),
    )

    perception_bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [
                    FindPackageShare('perception_bringup'),
                    'launch',
                    'perception.launch.py',
                ]
            ),
        ),
        launch_arguments={
            # "tracker": "bytetrack.yaml",
            # "device": "cuda:0",
            # "enable": "True",
            # "threshold": "0.5",
            # "input_image_topic": (
            #     "/oak/rgb/image_raw"
            # ),
            "image_reliability": "1",
            "namespace": "",
            "simulation": LaunchConfiguration("simulation"),
        }.items(),
    )

    robot_controller_node = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [
                    FindPackageShare('robot_controller'),
                    'launch',
                    'robot_controller.launch.py',
                ]
            ),
        ),
        launch_arguments={
            "detection_topic": "/filtered_detections",
            "depth_topic": "/oak/stereo/image_raw",
            "distance_topic": "/detections/distance",
            "go_topic": "/go",
            "cmd_vel_topic": "/cmd_vel",
        }.items(),
    )

    launch_gazebo_simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [
                    FindPackageShare("rosbot_gazebo"),
                    "launch",
                    "simulation.launch.py",
                ]
            ),
        ),
        condition=LaunchConfigurationEquals("simulation", "true"),
    )

    launch_foxglove_bridge = IncludeLaunchDescription(
        XMLLaunchDescriptionSource(
            PathJoinSubstitution(
                [
                    FindPackageShare("foxglove_bridge"),
                    "launch",
                    "foxglove_bridge_launch.xml",
                ]
            ),
        ),
        launch_arguments={
            "port": "2000",
        }.items(),
        condition=IfCondition(LaunchConfiguration("visualize")),
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "visualize",
                default_value="true",
                description="Run foxglove bridge to visualize with tf tree",
            ),
            DeclareLaunchArgument(
                "simulation",
                default_value="false",
                description="Run in simulation mode in Gazebo",
            ),
            rosbot_bringup,
            # launch_gazebo_simulation,
            perception_bringup,
            robot_controller_node,
            launch_foxglove_bridge,
        ]
    )