#!/usr/bin/env python3

from launch import LaunchDescription, LaunchContext
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
)
from launch.conditions import (
    IfCondition,
    LaunchConfigurationNotEquals,
    LaunchConfigurationEquals,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    LaunchConfiguration,
    PathJoinSubstitution,
)
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch_xml.launch_description_sources import XMLLaunchDescriptionSource


def launch_setup(context: LaunchContext):

    class_filter_bringup = Node(
        package="yolo_class_filter",
        executable="class_filter_node",
        name="class_filter_node",
        output="screen",
        remappings=[
            ("detections", "detections"),
            ("filtered/detections", "filtered_detections"),
            ("class_filter", "class_filter"),
        ]
    )

    return [
        class_filter_bringup,
    ]

def generate_launch_description():
    return LaunchDescription([OpaqueFunction(function=launch_setup)])
