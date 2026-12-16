#!/usr/bin/env python3

from launch import LaunchDescription, LaunchContext
from launch.actions import (
    DeclareLaunchArgument,
    OpaqueFunction,
)
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_setup(context: LaunchContext, *args, **kwargs):

    distance_estimator_node = Node(
        package="distance_estimator",
        executable="distance_estimator_node",
        name="distance_estimator_node",
        namespace="",
        parameters=[
            {
                "detection_topic":       LaunchConfiguration("detection_topic"),
                "depth_topic":           LaunchConfiguration("depth_topic"),
                "camera_info_topic":     LaunchConfiguration("camera_info_topic"),
                "output_distance_topic": LaunchConfiguration("output_distance_topic"),
                "output_debug_topic":    LaunchConfiguration("output_debug_topic"),
                "publish_debug_image":   LaunchConfiguration("publish_debug_image"),

                "queue_size":            LaunchConfiguration("queue_size"),
                "sync_slop":             LaunchConfiguration("sync_slop"),

                "min_depth_m":           LaunchConfiguration("min_depth_m"),
                "max_depth_m":           LaunchConfiguration("max_depth_m"),
                "inner_roi_scale":       LaunchConfiguration("inner_roi_scale"),
                "min_valid_pixels":      LaunchConfiguration("min_valid_pixels"),
                "depth_percentile":      LaunchConfiguration("depth_percentile"),
                "target_classes":        LaunchConfiguration("target_classes"),
                "robot_base_frame":      LaunchConfiguration("robot_base_frame"),
            }
        ],
        remappings=[
            ("/detections", LaunchConfiguration("detection_topic")),
            ("/stereo/image_raw", LaunchConfiguration("depth_topic")),
        ],
    )

    return [distance_estimator_node]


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
            "camera_info_topic",
            default_value="/oak/stereo/camera_info",
            description="CameraInfo topic for depth camera intrinsics",
        ),
        DeclareLaunchArgument(
            "output_distance_topic",
            default_value="/detection/distance",
            description="Output ground-plane distance topic",
        ),
        DeclareLaunchArgument(
            "output_debug_topic",
            default_value="/detection/debug_image",
            description="Output debug image topic",
        ),
        DeclareLaunchArgument(
            "publish_debug_image",
            default_value="false",
            description="Enable publishing debug image",
        ),

        DeclareLaunchArgument(
            "queue_size",
            default_value="10",
            description="Message filter queue size",
        ),
        DeclareLaunchArgument(
            "sync_slop",
            default_value="0.05",
            description="Approximate time synchronization slop in seconds",
        ),

        DeclareLaunchArgument(
            "min_depth_m",
            default_value="1.0",
            description="Minimum valid depth in meters",
        ),
        DeclareLaunchArgument(
            "max_depth_m",
            default_value="6.0",
            description="Maximum valid depth in meters",
        ),
        DeclareLaunchArgument(
            "inner_roi_scale",
            default_value="0.6",
            description="Fraction of the bbox (centred) used as the depth-sampling ROI",
        ),
        DeclareLaunchArgument(
            "min_valid_pixels",
            default_value="10",
            description="Minimum number of valid depth pixels required",
        ),
        DeclareLaunchArgument(
            "depth_percentile",
            default_value="30.0",
            description="Percentile of valid ROI depth values used as distance estimate",
        ),
        DeclareLaunchArgument(
            "target_classes",
            default_value="['']",
            description="Target classes to process. Empty string means all classes.",
        ),
        DeclareLaunchArgument(
            "robot_base_frame",
            default_value="base_link",
            description="Robot base frame for ground-plane distance transform",
        ),
    ]

    return LaunchDescription(
        declared_arguments + [
            OpaqueFunction(function=launch_setup)
        ]
    )
