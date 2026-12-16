# yolo_class_filter

ROS 2 C++ package for filtering YOLO detections by class name.

The node subscribes to YOLO detection messages, receives the selected class name on `class_filter`, and republishes only detections whose `class_name` matches the selected class.

## Node

| Node | Executable |
|---|---|
| `class_filter_node` | `class_filter_node` |

## Topics

| Direction | Topic | Type | Purpose |
|---|---|---|---|
| Subscribed | `detections` | `yolo_msgs/DetectionArray` | Input YOLO detections. |
| Subscribed | `class_filter` | `std_msgs/String` | Selected class name. |
| Published | `filtered/detections` | `yolo_msgs/DetectionArray` | Detections matching the selected class. |

## Run

```bash
ros2 launch yolo_class_filter class_filter.launch.py
```

Example class selection:

```bash
ros2 topic pub /class_filter std_msgs/msg/String "{data: 'person'}" --once
```

Example check:

```bash
ros2 topic echo /filtered_detections
```
