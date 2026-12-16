#!/usr/bin/env python3

from launch import LaunchDescription, LaunchContext
from launch.actions import (
    DeclareLaunchArgument,
    OpaqueFunction,
)
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_setup(context: LaunchContext, *args, **kwargs):

    robot_controller_node = Node(
        package="robot_controller",
        executable="robot_controller_node",
        name="robot_controller_node",
        namespace="",
        remappings=[
            ("/detections", LaunchConfiguration("detection_topic")),
            ("/detections/distance", LaunchConfiguration("distance_topic")),
            ('/cmd_vel', LaunchConfiguration("cmd_vel_topic")),
            ('/depth_image', LaunchConfiguration("depth_topic")),
            ('/go', LaunchConfiguration("go_topic")),
            ('/obstacle_detected', LaunchConfiguration("obstacle_detected_topic")),

        ],
    )

    return [robot_controller_node]


def generate_launch_description():

    declared_arguments = [
        DeclareLaunchArgument(
            "detection_topic",
            default_value="/yolo/detections",
            description="Input 2D detection topic",
        ),
        DeclareLaunchArgument(
            "depth_topic",
            default_value="/oak/stereo/image_raw",
            description="Input stereo depth image topic",
        ),
        DeclareLaunchArgument(
            "distance_topic",
            default_value="/detections/distance",
            description="Output object distance topic",
        ),
        DeclareLaunchArgument(
            "go_topic",
            default_value="/go",
            description="Output go signal topic",
        ),
        DeclareLaunchArgument(
            "cmd_vel_topic",
            default_value="/cmd_vel",
            description="Output command velocity topic",
        ),
         DeclareLaunchArgument(
            "obstacle_detected_topic",
            default_value="/obstacle_detected",
            description="Input obstacle detection",
        ),
    ]

    return LaunchDescription(
        declared_arguments + [
            OpaqueFunction(function=launch_setup)
        ]
    )