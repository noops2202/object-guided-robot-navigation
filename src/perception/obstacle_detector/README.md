# obstacle_detector

ROS 2 Python package for detecting obstacles around the robot from LiDAR data.

The node checks incoming `/scan` points inside a custom obstacle zone around the robot. If an obstacle is found, it publishes whether the obstacle is on the left or right side.

## Node

| Node | Executable |
|---|---|
| `obstacle_detector_node` | `obstacle_detector` |

## Topics

| Direction | Topic | Type | Purpose |
|---|---|---|---|
| Subscribed | `/scan` | `sensor_msgs/LaserScan` | Input LiDAR scan. |
| Published | `/obstacle_detected` | `std_msgs/String` | Publishes `left`, `right`, or `false`. |
| Published | `/obstacle_detection_zone` | `geometry_msgs/PolygonStamped` | Visualization polygon for the obstacle zone. |

## Run

```bash
ros2 launch obstacle_detector obstacle_detector.launch.py
```

With remapping:

```bash
ros2 launch obstacle_detector obstacle_detector.launch.py \
  lidar_topic:=/scan \
  obstacle_topic:=/obstacle_detected
```
