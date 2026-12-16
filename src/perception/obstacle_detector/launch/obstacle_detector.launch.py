#!/usr/bin/env python3

from launch import LaunchDescription, LaunchContext
from launch.actions import (
    DeclareLaunchArgument,
    OpaqueFunction,
)
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_setup(context: LaunchContext, *args, **kwargs):

    obstacle_detector_node = Node(
        package="obstacle_detector",
        executable="obstacle_detector",
        name="obstacle_detector_node",
        namespace="",
        remappings=[
            ("/scan", LaunchConfiguration("lidar_topic")),
            ("/obstacle_detected", LaunchConfiguration("obstacle_topic")),
        ],
    )

    return [obstacle_detector_node]


def generate_launch_description():

    declared_arguments = [
        DeclareLaunchArgument(
            "lidar_topic",
            default_value="/scan",
            description="Input LiDAR scan topic",
        ),
        DeclareLaunchArgument(
            "obstacle_topic",
            default_value="/obstacle_detected",
            description="Output obstacle detection topic",
        ),
    ]

    return LaunchDescription(
        declared_arguments + [
            OpaqueFunction(function=launch_setup)
        ]
    )                                           