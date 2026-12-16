# control

ROS 2 (Humble) package group containing the high-level motion controller for the robot.

## Packages

### robot_controller

A finite-state-machine controller that drives the robot toward a target object detected by YOLO, using distance and obstacle information from the perception stack.

**States:** `SEARCH → FOUND → REACHED`, with `AVOID_STRAFE`, `REACQUIRE`, `STOP`, `ESTOP` as interrupts.

- Rotates/advances to search for a target when none is visible.
- Uses PD control on detection pixel-x (angular) and estimated distance (linear) to approach the target.
- Strafes around obstacles reported by `obstacle_detector`, then reacquires the target.
- Immediately halts and holds `ESTOP` while `/safety_stop` is `true`; resumes on `/user_button`.

**Subscribed topics** (defaults, remappable via launch args):
| Topic | Type | Purpose |
|---|---|---|
| `/go` | `std_msgs/Bool` | Enable/disable motion |
| `/detections` | `yolo_msgs/DetectionArray` | Target pixel position |
| `/detections/distance` | `std_msgs/Float32` | Target distance |
| `/obstacle_detected` | `std_msgs/String` | `"left"`/`"right"`/`"false"` |
| `/safety_stop` | `std_msgs/Bool` | Emergency stop |
| `/target_id` | `std_msgs/Int32` | Track a specific detection ID (`-1` = first match) |
| `/user_button` | `std_msgs/Bool` | Clears ESTOP |

**Published topics:**
| Topic | Type |
|---|---|
| `/cmd_vel` | `geometry_msgs/Twist` |
| `/robot_controller_debug` | `yolo_msgs/Point2D` |
| `/robot_controller/state` | `std_msgs/String` |

## Build

```bash
colcon build --packages-select robot_controller
source install/setup.bash
```

## Run

```bash
ros2 run robot_controller robot_controller_node
```

Or via launch file:

```bash
ros2 launch robot_controller robot_controller.launch.py
```

**Launch arguments** (all remap the corresponding I/O topic):
| Argument | Default |
|---|---|
| `detection_topic` | `/yolo/detections` |
| `depth_topic` | `/oak/stereo/image_raw` |
| `distance_topic` | `/detections/distance` |
| `go_topic` | `/go` |
| `cmd_vel_topic` | `/cmd_vel` |
| `obstacle_detected_topic` | `/obstacle_detected` |

Example:

```bash
ros2 launch robot_controller robot_controller.launch.py detection_topic:=/filtered_detections cmd_vel_topic:=/cmd_vel_nav
```