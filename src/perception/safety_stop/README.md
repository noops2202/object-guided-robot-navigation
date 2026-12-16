# safety_stop

ROS 2 Python package for LiDAR-based emergency stopping.

The node checks LiDAR points inside a close safety zone around the robot. If any valid scan point enters the zone, it publishes `/safety_stop=true`.

## Node

| Node | Executable |
|---|---|
| `safety_stop_node` | `safety_stop` |

## Topics

| Direction | Topic | Type | Purpose |
|---|---|---|---|
| Subscribed | `/scan` | `sensor_msgs/LaserScan` | Input LiDAR scan. |
| Published | `/safety_stop` | `std_msgs/Bool` | Emergency stop signal. |
| Published | `/safety_stop_zone` | `geometry_msgs/PolygonStamped` | Visualization polygon for the stop zone. |

## Run

```bash
ros2 launch safety_stop safety_stop.launch.py
```

With remapping:

```bash
ros2 launch safety_stop safety_stop.launch.py \
  lidar_topic:=/scan \
  safety_stop_topic:=/safety_stop
```
