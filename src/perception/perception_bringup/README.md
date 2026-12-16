# perception_bringup

ROS 2 bringup package for the complete perception pipeline.

It launches the OAK camera, RPLidar S3, YOLO detector, class filter, distance estimator, obstacle detector, and safety stop nodes.

## Launch file

| Launch file | Purpose |
|---|---|
| `perception.launch.py` | Main perception pipeline. |
| `camera_driver.launch.py` | OAK camera driver launch. |
| `camera_urdf.launch.py` | Camera TF/URDF launch. |

## Main pipeline

```text
OAK RGB image -> YOLO -> yolo_class_filter -> distance_estimator
OAK depth image ----------------------------^ LiDAR -> obstacle_detector + safety_stop
```

## Important topics

| Topic | Purpose |
|---|---|
| `/oak/rgb/image_raw` | RGB image input for YOLO. |
| `/oak/stereo/image_raw` | Depth image input for distance estimation. |
| `/oak/stereo/camera_info` | Camera intrinsics. |
| `/filtered_detections` | Class-filtered YOLO detections. |
| `/detections/distance` | Estimated target distance. |
| `/obstacle_detected` | Obstacle side signal. |
| `/safety_stop` | Emergency stop signal. |

## Run

Real robot:

```bash
ros2 launch perception_bringup perception.launch.py simulation:=false
```

Simulation mode:

```bash
ros2 launch perception_bringup perception.launch.py simulation:=true
```
