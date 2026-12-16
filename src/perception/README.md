# perception

ROS 2 (Humble) package group providing object detection, distance estimation, and obstacle/safety sensing for the robot. Built on top of `yolo_ros` (YOLO object detection) and `rplidar_ros` (LiDAR driver), both external dependencies expected as sibling packages in the workspace.

## Packages

### perception_bringup

Top-level launch package that starts the full perception stack: OAK-D depth camera driver, RPLiDAR, YOLO detector, class filter, distance estimator, obstacle detector, and safety stop.

**Run:**
```bash
ros2 launch perception_bringup perception.launch.py
```

**Key launch arguments:**
| Argument | Default | Description |
|---|---|---|
| `simulation` | `true` | If `true`, skips real camera/LiDAR drivers |
| `model` | `weights/yolo11m_90epc_best.pt` | YOLO weights path |
| `tracker` | `config/bytetrack.yaml` | ByteTrack tracker config |
| `device` | `cuda:0` | Inference device |
| `threshold` | `0.5` | Detection confidence threshold |
| `input_image_topic` | `/oak/rgb/image_raw` | Camera image topic for YOLO |
| `use_tracking` | `False` | Enable ByteTrack |
| `lidar_serial_port` | `/dev/ttyUSB0` | RPLiDAR serial port |
| `lidar_channel_type` | `serial` | RPLiDAR connection type |

Also includes `camera_driver.launch.py` (OAK-D depthai driver + URDF/TF) and `camera_urdf.launch.py` (camera description publisher), which are normally launched automatically as part of `perception.launch.py` and not run standalone.

---

### yolo_class_filter

C++ node (`class_filter_node`) that removes detections of one specified class from a `yolo_msgs/DetectionArray` stream.

**Run:**
```bash
ros2 run yolo_class_filter class_filter_node --ros-args -p class_to_filter:=person
```

Or via launch:
```bash
ros2 launch yolo_class_filter class_filter.launch.py
```

**Topics:**
| Topic | Type | Direction |
|---|---|---|
| `detections` | `yolo_msgs/DetectionArray` | subscribed |
| `class_filter` | `std_msgs/String` | subscribed (runtime update of filter class) |
| `filtered/detections` | `yolo_msgs/DetectionArray` | published |

---

### distance_estimator

Fuses YOLO 2D detections with the depth image to estimate ground-plane distance to the nearest matching object, transforming through TF into `base_link`.

**Run:**
```bash
ros2 run distance_estimator distance_estimator_node
```

Or via launch:
```bash
ros2 launch distance_estimator distance_estimator.launch.py
```

**Key launch arguments:**
| Argument | Default | Description |
|---|---|---|
| `detection_topic` | `/yolo/detections` | Input detections |
| `depth_topic` | `/oak/stereo/image_raw` | Input depth image |
| `camera_info_topic` | `/oak/stereo/camera_info` | Depth camera intrinsics |
| `output_distance_topic` | `/detection/distance` | Output distance (m) |
| `output_debug_topic` | `/detection/debug_image` | Debug overlay image |
| `publish_debug_image` | `false` | Enable debug image publishing |
| `min_depth_m` / `max_depth_m` | `1.0` / `6.0` | Valid depth range |
| `inner_roi_scale` | `0.6` | Fraction of bbox used for depth sampling |
| `min_valid_pixels` | `10` | Min valid depth pixels required |
| `depth_percentile` | `30.0` | Percentile of ROI depth used as estimate |
| `target_classes` | `['']` | Restrict to specific class names (empty = all) |
| `robot_base_frame` | `base_link` | Frame to report ground-plane distance in |

---

### obstacle_detector

Scans `/scan` (LiDAR) for obstacles inside a rectangle+triangle safety zone in front/around the robot and reports which side (`left`/`right`/`false`) an obstacle is on, for reactive avoidance.

**Run:**
```bash
ros2 run obstacle_detector obstacle_detector
```

Or via launch:
```bash
ros2 launch obstacle_detector obstacle_detector.launch.py
```

**Launch arguments:**
| Argument | Default |
|---|---|
| `lidar_topic` | `/scan` |
| `obstacle_topic` | `/obstacle_detected` |

**Published:** `/obstacle_detected` (`std_msgs/String`), `/obstacle_detection_zone` (`geometry_msgs/PolygonStamped`, visualization of the zone).

---

### safety_stop

Scans `/scan` for any obstacle inside a close-range circular safety zone around the robot and publishes a hard stop signal.

**Run:**
```bash
ros2 run safety_stop safety_stop
```

Or via launch:
```bash
ros2 launch safety_stop safety_stop.launch.py
```

**Launch arguments:**
| Argument | Default |
|---|---|
| `lidar_topic` | `/scan` |
| `safety_stop_topic` | `/safety_stop` |

**Published:** `/safety_stop` (`std_msgs/Bool`), `/safety_stop_zone` (`geometry_msgs/PolygonStamped`, visualization of the zone).

---

### rplidar_ros / yolo_ros

External/vendored dependencies (empty in this archive — expected to be populated as git submodules or cloned separately) providing the RPLiDAR driver and YOLO ROS wrapper respectively.

## Build (whole stack)

```bash
colcon build --packages-select perception_bringup yolo_class_filter distance_estimator obstacle_detector safety_stop
source install/setup.bash
```