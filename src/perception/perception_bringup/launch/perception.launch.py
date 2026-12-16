#!/usr/bin/env python3

from launch import LaunchDescription, LaunchContext
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
)
from launch.conditions import (
    LaunchConfigurationEquals,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    LaunchConfiguration,
    PathJoinSubstitution,
)
from launch_ros.substitutions import FindPackageShare


def launch_setup(context: LaunchContext):

    launch_oak_d_pro_bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [
                    FindPackageShare("perception_bringup"),
                    "launch",
                    "camera_driver.launch.py",
                ]
            ),
        ),
        launch_arguments={
            "enable_infra1": LaunchConfiguration("enable_infra1", default="true"),
            "enable_infra2": LaunchConfiguration("enable_infra2", default="true"),
            "parent_frame": LaunchConfiguration(
                "parent_frame", default="camera_mount_link"
            ),
            "name": LaunchConfiguration("name", default="oak"),
        }.items(),
        condition=LaunchConfigurationEquals("simulation", "false"),
    )

    launch_rplidar_s3_bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [
                    FindPackageShare("rplidar_ros"),
                    "launch",
                    "rplidar_s3_launch.py",
                ]
            ),
        ),
        launch_arguments={
            "channel_type": LaunchConfiguration("lidar_channel_type", default="serial"),
            "serial_port": LaunchConfiguration(
                "lidar_serial_port", default="/dev/ttyUSB0"
            ),
            "serial_baudrate": LaunchConfiguration(
                "lidar_serial_baudrate", default="1000000"
            ),
            "frame_id": LaunchConfiguration("lidar_frame_id", default="laser"),
            "inverted": LaunchConfiguration("lidar_inverted", default="false"),
            "angle_compensate": LaunchConfiguration(
                "lidar_angle_compensate", default="true"
            ),
            "scan_mode": LaunchConfiguration("lidar_scan_mode", default="DenseBoost"),
        }.items(),
        condition=LaunchConfigurationEquals("simulation", "false"),
    )

    tracker_config_path = PathJoinSubstitution(
        [
            FindPackageShare("perception_bringup"),
            "config",
            "bytetrack.yaml",
        ]
    )

    onnx_model_path = PathJoinSubstitution(
        [
            FindPackageShare("perception_bringup"),
            "weights",
            "yolo11s_best.pt",
        ]
    )

    launch_yolo26_detection_node = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [
                    FindPackageShare("yolo_bringup"),
                    "launch",
                    "yolo.launch.py",
                ]
            ),
        ),
        launch_arguments={
            "model": LaunchConfiguration("model", default=onnx_model_path),
            "tracker": LaunchConfiguration("tracker", default=tracker_config_path),
            "device": LaunchConfiguration("device", default="cuda:0"),
            "enable": LaunchConfiguration("enable", default="True"),
            "threshold": LaunchConfiguration("threshold", default="0.5"),
            "input_image_topic": LaunchConfiguration(
                "input_image_topic", default="/oak/rgb/image_raw"
            ),
            "image_reliability": LaunchConfiguration("image_reliability", default="1"),
            "namespace": LaunchConfiguration("namespace", default=""),
            "use_tracking": LaunchConfiguration("use_tracking", default="False"),
        }.items(),
    )

    launch_class_filter_node = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [
                    FindPackageShare("yolo_class_filter"),
                    "launch",
                    "class_filter.launch.py",
                ]
            ),
        ),
    )

    launch_distance_estimator_node = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [
                    FindPackageShare("distance_estimator"),
                    "launch",
                    "distance_estimator.launch.py",
                ]
            ),
        ),
        launch_arguments={
            "detection_topic": LaunchConfiguration(
                "detection_topic", default="filtered_detections"
            ),
            "depth_topic": LaunchConfiguration(
                "depth_topic", default="/oak/stereo/image_raw"
            ),
            "camera_info_topic": LaunchConfiguration(
                "camera_info_topic", default="/oak/stereo/camera_info"
            ),
            "output_distance_topic": LaunchConfiguration(
                "output_distance_topic", default="/detections/distance"
            ),
            "output_debug_topic": LaunchConfiguration(
                "output_debug_topic", default="/object_distance_debug"
            ),
            "publish_debug_image": LaunchConfiguration(
                "publish_debug_image", default="True"
            ),
            "queue_size": LaunchConfiguration("queue_size", default="10"),
            "sync_slop": LaunchConfiguration("sync_slop", default="1.0"),
            "min_depth_m": LaunchConfiguration("min_depth_m", default="0.1"),
            "max_depth_m": LaunchConfiguration("max_depth_m", default="10.0"),
            "inner_roi_scale": LaunchConfiguration("inner_roi_scale", default="0.8"),
            "min_valid_pixels": LaunchConfiguration("min_valid_pixels", default="50"),
            "depth_percentile": LaunchConfiguration("depth_percentile", default="50.0"),
            "target_classes": LaunchConfiguration("target_classes", default="['']"),
            "robot_base_frame": LaunchConfiguration(
                "robot_base_frame", default="base_link"
            ),
        }.items(),
    )

    launch_obstacle_detector_node = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [
                    FindPackageShare("obstacle_detector"),
                    "launch",
                    "obstacle_detector.launch.py",
                ]
            ),
        ),
    )

    launch_safety_stop_node = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [
                    FindPackageShare("safety_stop"),
                    "launch",
                    "safety_stop.launch.py",
                ]
            ),
        ),
    )

    return [
        launch_oak_d_pro_bringup,
        launch_rplidar_s3_bringup,
        launch_yolo26_detection_node,
        launch_class_filter_node,
        launch_obstacle_detector_node,
        launch_safety_stop_node,
        launch_distance_estimator_node,
    ]


def generate_launch_description():
    launch_args = [
        DeclareLaunchArgument(
            "simulation",
            default_value="true",
            description="Run in simulation mode in Gazebo (true/false)",
        ),
    ]

    return LaunchDescription(launch_args + [OpaqueFunction(function=launch_setup)])
