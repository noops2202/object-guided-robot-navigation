# Foxglove Layout

Foxglove Studio layout for visualizing and debugging the ROSbot XL project (camera, LiDAR, detections, TF, robot state).

## File

| File                         | Purpose                                                |
| ---------------------------- | ------------------------------------------------------ |
| `MasterProjectLayout.json` | Foxglove layout for robot visualization and debugging. |

## Prerequisites

- [Foxglove Studio](https://foxglove.dev/download) installed on your machine
- Machine is on the same network as the robot (or connected via the Jetson's network interface)

## 1. Start the Foxglove bridge

Launch the main stack with visualization enabled (default):

```bash
ros2 launch rosbotxl_project_bringup master_project.launch.py visualize:=true
```

This starts `foxglove_bridge` on port `2000`.

## 2. Connect Foxglove Studio to the robot

1. Open Foxglove Studio.
2. Choose **Open connection → Foxglove WebSocket**.
3. Enter the bridge URL, replacing `<ROBOT_IP>` with the robot's IP address on your network:

   ```text
   ws://192.168.77.2:2000
   ```

## 3. Import the layout

1. In Foxglove, open the **Layout** panel.
2. Click **Import from file**.
3. Select `foxglove/MasterProjectLayout.json` from this workspace.
4. Click **Save to personal layouts** if you want to reuse it later.

## Notes

- Panels in the layout are wired to the default topic names produced by `master_project.launch.py`. If you remap topics (`detection_topic`, `cmd_vel_topic`, etc.), update the corresponding panel subscriptions in Foxglove.
- If panels show "No data", confirm `ros2 topic list` shows the expected topics on the robot before checking the connection.
