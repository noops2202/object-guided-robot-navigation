# rosbotxl_project_bringup

Top-level ROS 2 (Humble) bringup package that launches the entire project stack on the Husarion ROSbot XL: robot base drivers (or Gazebo simulation), perception (`perception_bringup`), the motion controller (`robot_controller`), and Foxglove visualization.

## Run

```bash
ros2 launch rosbotxl_project_bringup master_project.launch.py
```

**Launch arguments:**
| Argument | Default | Description |
|---|---|---|
| `simulation` | `false` | `true` = launch Gazebo simulation instead of real robot bringup (`rosbot_bringup`) |
| `visualize` | `true` | Launch `foxglove_bridge` on port `2000` for remote visualization |

### What it starts

- **`rosbot_bringup`** — real robot drivers (skipped if `simulation:=true`)
- **`perception_bringup`** (`perception.launch.py`) — camera, LiDAR, YOLO detection, obstacle/safety sensing, distance estimation; `simulation` is forwarded to it
- **`robot_controller`** (`robot_controller.launch.py`) — motion state machine, with `detection_topic:=detections`, `depth_topic:=/oak/stereo/image_raw`, `distance_topic:=/detections/distance`, `go_topic:=/go`, `cmd_vel_topic:=/cmd_vel`
- **`foxglove_bridge`** on port `2000` (if `visualize:=true`)

Note: Gazebo simulation launch (`rosbot_gazebo`) is included in the file but currently commented out.

## Examples

Real robot, with visualization:
```bash
ros2 launch rosbotxl_project_bringup master_project.launch.py
```

Simulation, no Foxglove:
```bash
ros2 launch rosbotxl_project_bringup master_project.launch.py simulation:=true visualize:=false
```

## Build

```bash
colcon build --packages-select rosbotxl_project_bringup
source install/setup.bash
```