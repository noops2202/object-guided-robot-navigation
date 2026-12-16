#!/usr/bin/env python3

from launch import LaunchDescription, LaunchContext
from launch.actions import (
    DeclareLaunchArgument,
    OpaqueFunction,
)
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_setup(context: LaunchContext, *args, **kwargs):

    safety_stop_node = Node(
        package="safety_stop",
        executable="safety_stop",
        name="safety_stop_node",
        namespace="",
        remappings=[
            ("/scan", LaunchConfiguration("lidar_topic")),
            ("/safety_stop", LaunchConfiguration("safety_stop_topic")),
        ],
    )

    return [safety_stop_node]


def generate_launch_description():

    declared_arguments = [
        DeclareLaunchArgument(
            "lidar_topic",
            default_value="/scan",
            description="Input LiDAR scan topic",
        ),
        DeclareLaunchArgument(
            "safety_stop_topic",
            default_value="/safety_stop",
            description="Output safety stop topic",
        ),
    ]

    return LaunchDescription(
        declared_arguments + [
            OpaqueFunction(function=launch_setup)
        ]
    )
