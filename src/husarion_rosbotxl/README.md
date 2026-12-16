# husarion_rosbotxl — Dependencies

This directory contains the third-party/dependency ROS 2 packages required by the Husarion ROSbot XL project. Each subfolder is an independent repository with its own README, linked below.

## Dependencies

| Package | Description | README |
|---|---|---|
| `dynamixel_hardware_interface` | `ros2_control` hardware interface plugin for controlling Dynamixel servos (used by the OpenManipulator-X arm). Includes the `dynamixel_interfaces` message definitions. | [README](dynamixel_hardware_interface/README.md) |
| `husarion_components_description` | URDF/xacro models for sensors and hardware components offered with Husarion robots (cameras, LiDARs, manipulators, frames, mounts, etc.), for use in robot descriptions and simulation. | [README](husarion_components_description/README.md) |
| `husarion_controllers` | Custom `ros2_control` controllers for Husarion robots, including the `mecanum_drive_controller` used to drive the ROSbot XL's mecanum wheelbase. | [README](husarion_controllers/README.md) |
| `husarion_gz_worlds` | Sample Gazebo worlds (`husarion_office`, `husarion_world`, `empty_with_plugins`) and launch files for simulating Husarion robots. | [README](husarion_gz_worlds/README.md) |
| `micro-ROS-agent` | ROS 2 wrapper around the Micro XRCE-DDS Agent; bridges microcontroller-side micro-ROS nodes (e.g. the ROSbot XL's motor controller firmware) to the ROS 2 DDS network. | [README](micro-ROS-agent/README.md) |
| `open_manipulator_x` | `ros2_control` integration of the OpenManipulator-X robotic arm (description, MoveIt config, joystick teleop), for attaching a manipulator to the robot. | [README](open_manipulator_x/README.md) |

## Usage

These packages are expected to live under `src/` in the ROS 2 workspace alongside the main project packages, and are built together via:

```bash
colcon build --symlink-install
```

See each package's README for package-specific setup, prerequisites, and launch instructions.