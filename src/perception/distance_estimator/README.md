# distance_estimator

ROS 2 Python package for estimating the distance to detected objects using YOLO detections and the OAK depth image.

The node samples valid depth pixels inside each detection bounding box, estimates the object distance, transforms it to the robot base frame when TF is available, and publishes the closest valid object distance.

## Node

| Node | Executable |
|---|---|
| `distance_estimator_node` | `distance_estimator_node` |

## Main topics

### Subscribed

| Topic | Type | Purpose |
|---|---|---|
| `/detections` | `yolo_msgs/DetectionArray` | Input detections. Usually remapped to `/filtered_detections`. |
| `/stereo/image_raw` | `sensor_msgs/Image` | Depth image. Usually remapped to `/oak/stereo/image_raw`. |
| `/oak/stereo/camera_info` | `sensor_msgs/CameraInfo` | Depth camera intrinsics. |

### Published

| Topic | Type | Purpose |
|---|---|---|
| `/detections/distance` | `std_msgs/Float32` | Estimated ground-plane distance to the closest valid target. |
| `/object_distance_debug` | `sensor_msgs/Image` | Optional debug image. |

## Important parameters

| Parameter | Default in bringup | Purpose |
|---|---:|---|
| `min_depth_m` | `0.1` | Minimum accepted depth. |
| `max_depth_m` | `10.0` | Maximum accepted depth. |
| `inner_roi_scale` | `0.6` | Uses the inner part of the bounding box for stable depth. |
| `min_valid_pixels` | `50` | Minimum valid depth pixels required. |
| `depth_percentile` | `10.0` | Percentile used for robust distance estimation. |
| `robot_base_frame` | `base_link` | Target frame for ground-plane distance. |

## Run

```bash
ros2 launch distance_estimator distance_estimator.launch.py \
  detection_topic:=/filtered_detections \
  depth_topic:=/oak/stereo/image_raw \
  output_distance_topic:=/detections/distance
```
