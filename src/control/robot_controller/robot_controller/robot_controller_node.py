import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor

from geometry_msgs.msg import Twist
from std_msgs.msg import Bool, Float32, String, Int32
from yolo_msgs.msg import DetectionArray
from yolo_msgs.msg import Point2D

import numpy as np


class RobotController(Node):
    def __init__(self):
        super().__init__("robot_controller")

        # Publishers
        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.debug_values = self.create_publisher(
            Point2D, "/robot_controller_debug", 10
        )
        self.state_pub = self.create_publisher(String, "/robot_controller/state", 10)

        # Subscribers
        self.create_subscription(Bool, "/go", self.go_callback, 10)
        self.create_subscription(
            DetectionArray, "/detections", self.pixel_x_callback, 10
        )
        self.create_subscription(
            Float32, "/detections/distance", self.depth_callback, 10
        )
        self.create_subscription(
            String, "/obstacle_detected", self.obstacle_callback, 10
        )
        self.create_subscription(Bool, "/safety_stop", self.safety_stop_callback, 10)
        self.create_subscription(Int32, "/target_id", self.target_id_callback, 10)
        # placeholder
        self.create_subscription(Bool, "/user_button", self.user_button_callback, 10)
        self.create_subscription(
            String, "/target_class", self.target_class_callback, 10
        )

        # Timer
        self.dt = 0.1
        self.timer = self.create_timer(self.dt, self.update)

        # Initial state
        self._state = "SEARCH"

        # Data
        self.go_signal = False
        self.pixel_x = None
        self.depth = None
        self.obstacle_side = "false"
        self.safety_stop = False
        self.user_button = False

        # Target selection
        # -1 means no ID filter: always use the first matching detection
        self.target_id = -1

        # Camera width
        self.image_width = 640

        # Angular PD
        self.kp_ang = 0.008
        self.kd_ang = 0.003

        # Angular dead zone
        self.angular_deadzone = 30.0

        # Linear PD
        self.kp_lin = 0.5
        self.kd_lin = 0.2

        # Linear speed limits
        self.max_linear_speed = 0.5
        self.min_linear_speed = 0.02

        # Previous errors
        self.prev_error_x = 0.0
        self.prev_dist_error = 0.0

        # Distances
        self.target_distance = 1.0
        self.hysteresis_margin = 0.2

        # Target class filter (None = accept all classes)
        self.target_class = None

        # Search
        self.search_angular_speed = 1 * np.pi / 7.0
        self.search_rotation_ticks = int(7.0 / self.dt)
        self.search_forward_ticks = int(1.0 / self.dt)
        self.search_forward_speed = 0.4
        self.search_counter = 0
        self.search_moving_forward = False

        # Strafe
        self.strafe_speed_y = 0.2
        self.strafe_speed_x = 0.1

        # Reacquire
        self.last_object_direction = 1.0
        self.reacquire_counter = 0
        self.reacquire_max_ticks = int(5.0 / self.dt)
        self.reacquire_angular_speed = 0.4

    @property
    def state(self):
        return self._state

    @state.setter
    def state(self, new_state):
        if new_state != self._state:
            self.get_logger().info(f"State: {self._state} -> {new_state}")
            self._state = new_state
            msg = String()
            msg.data = new_state
            self.state_pub.publish(msg)

    def go_callback(self, msg):
        self.go_signal = msg.data

    def pixel_x_callback(self, msg: DetectionArray):
        candidates = msg.detections
        if self.target_class is not None:
            candidates = [d for d in candidates if d.class_name == self.target_class]
        if not candidates:
            self.pixel_x = None
            self.depth = None
            return

        if self.target_id == -1:
            self.pixel_x = candidates[0].bbox.center.position.x
        else:
            match = next((d for d in candidates if d.id == self.target_id), None)
            self.pixel_x = match.bbox.center.position.x if match else None
            if self.pixel_x is None:
                self.depth = None

    def depth_callback(self, msg):
        self.depth = msg.data

    def obstacle_callback(self, msg):
        self.obstacle_side = msg.data

    def safety_stop_callback(self, msg):
        self.safety_stop = msg.data
        if self.safety_stop and self.state != "ESTOP":
            self.get_logger().warn("Safety stop triggered -> ESTOP")
            self.state = "ESTOP"

    def target_id_callback(self, msg: Int32):
        if msg.data != self.target_id:
            self.target_id = msg.data
            self.pixel_x = None
            self.depth = None

            if msg.data == -1:
                self.get_logger().info("Target ID cleared — tracking first detection")
            else:
                self.get_logger().info(f"Target ID set to {msg.data}")

            if self.state in ("FOUND", "REACHED", "REACQUIRE", "AVOID_STRAFE"):
                self.get_logger().info("Target ID changed while tracking -> SEARCH")
                self.state = "SEARCH"

    def user_button_callback(self, msg):
        self.user_button = msg.data

    def target_class_callback(self, msg: String):
        if msg.data != self.target_class:
            self.target_class = msg.data
            self.target_id = -1
            self.pixel_x = None
            self.depth = None
            self.get_logger().info(
                f'Target class changed to "{msg.data}", target_id reset'
            )
            if self.state in ("FOUND", "REACHED", "REACQUIRE", "AVOID_STRAFE"):
                self.get_logger().info("Class changed while tracking -> SEARCH")
                self.state = "SEARCH"

    def save_object_direction(self):
        if self.prev_error_x != 0.0:
            self.last_object_direction = np.sign(self.prev_error_x)

    def update(self):
        twist = Twist()
        debug_msg = Point2D()

        if self.safety_stop and self.state != "ESTOP":
            self.get_logger().warn("Safety stop active -> ESTOP")
            self.state = "ESTOP"

        elif not self.go_signal and self.state != "ESTOP":
            self.state = "STOP"

        elif self.obstacle_side != "false" and self.state not in (
            "AVOID_STRAFE",
            "STOP",
            "ESTOP",
        ):
            self.save_object_direction()
            self.get_logger().warn(f"Obstacle {self.obstacle_side} -> AVOID_STRAFE")
            self.state = "AVOID_STRAFE"

        if self.state == "ESTOP":
            twist.linear.x = 0.0
            twist.linear.y = 0.0
            twist.angular.z = 0.0
            if self.user_button and not self.safety_stop:
                self.get_logger().info("User button pressed + safety clear -> SEARCH")
                self.user_button = False
                self.state = "SEARCH"

        elif self.state == "STOP":
            twist.linear.x = 0.0
            twist.linear.y = 0.0
            twist.angular.z = 0.0
            if self.go_signal and self.obstacle_side == "false":
                self.get_logger().info("Go signal received -> SEARCH")
                self.state = "SEARCH"

        elif self.state == "AVOID_STRAFE":
            if self.obstacle_side == "left":
                twist.linear.y = -self.strafe_speed_y
            elif self.obstacle_side == "right":
                twist.linear.y = self.strafe_speed_y
            else:
                twist.linear.y = 0.0

            twist.linear.x = self.strafe_speed_x
            twist.angular.z = 0.0

            self.get_logger().info(
                f'Strafing {"right" if twist.linear.y < 0 else "left"} + forward'
                f" | obstacle={self.obstacle_side}"
                f" | pixel_x={self.pixel_x}"
            )

            if self.obstacle_side == "false":
                if self.pixel_x is not None:
                    self.get_logger().info("Obstacle clear + object visible -> FOUND")
                    self.state = "FOUND"
                else:
                    self.get_logger().info(
                        "Obstacle clear, object not visible -> REACQUIRE"
                    )
                    self.reacquire_counter = 0
                    self.state = "REACQUIRE"

        elif self.state == "REACQUIRE":
            self.reacquire_counter += 1
            twist.linear.x = 0.0
            twist.linear.y = 0.0
            twist.angular.z = self.last_object_direction * self.reacquire_angular_speed

            if self.pixel_x is not None:
                self.get_logger().info("Object reacquired -> FOUND")
                self.reacquire_counter = 0
                self.state = "FOUND"
            elif self.reacquire_counter > self.reacquire_max_ticks:
                self.get_logger().warn("Reacquire timeout -> SEARCH")
                self.reacquire_counter = 0
                self.state = "SEARCH"

        elif self.state == "SEARCH":
            self.search_counter += 1
            twist.linear.y = 0.0

            if self.search_moving_forward:
                twist.linear.x = self.search_forward_speed
                twist.angular.z = 0.0
                if self.search_counter > self.search_forward_ticks:
                    self.search_counter = 0
                    self.search_moving_forward = False
                    self.get_logger().info("Search: forward done, resuming rotation")
            else:
                twist.linear.x = 0.0
                twist.angular.z = self.search_angular_speed
                if self.search_counter > self.search_rotation_ticks:
                    self.search_counter = 0
                    self.search_moving_forward = True
                    self.get_logger().info("Search: rotation done, moving forward")

            if self.pixel_x is not None:
                self.get_logger().info("Object found -> FOUND")
                self.search_counter = 0
                self.search_moving_forward = False
                self.state = "FOUND"

        elif self.state == "FOUND":
            if self.pixel_x is None:
                self.get_logger().info("Object lost -> SEARCH")
                self.state = "SEARCH"
                return

            error_x = self.pixel_x - (self.image_width / 2)
            debug_msg.x = self.pixel_x
            debug_msg.y = error_x

            derivative_x = (error_x - self.prev_error_x) / self.dt
            angular_z = -(self.kp_ang * error_x + self.kd_ang * derivative_x)
            self.prev_error_x = error_x

            if abs(error_x) < self.angular_deadzone:
                angular_z = 0.0

            twist.linear.y = 0.0

            if self.depth is None:
                twist.linear.x = 0.0
                twist.angular.z = float(np.clip(angular_z, -0.3, 0.3))
            else:
                dist_error = self.depth - self.target_distance
                derivative_dist = (dist_error - self.prev_dist_error) / self.dt
                linear_x = self.kp_lin * dist_error + self.kd_lin * derivative_dist
                self.prev_dist_error = dist_error

                if abs(error_x) < 100 and self.depth > self.target_distance:
                    twist.linear.x = float(
                        np.clip(linear_x, self.min_linear_speed, self.max_linear_speed)
                    )
                else:
                    twist.linear.x = 0.0

                twist.angular.z = float(np.clip(angular_z, -0.3, 0.3))

                if self.depth <= self.target_distance and abs(error_x) < 100:
                    self.get_logger().info("Target reached -> REACHED")
                    self.state = "REACHED"

        elif self.state == "REACHED":
            twist.linear.x = 0.0
            twist.linear.y = 0.0
            twist.angular.z = 0.0

            if self.pixel_x is None:
                self.get_logger().info("Object lost -> SEARCH")
                self.state = "SEARCH"
            elif self.depth is not None and self.depth > (
                self.target_distance + self.hysteresis_margin
            ):
                self.get_logger().info("Object moved away -> FOUND")
                self.state = "FOUND"

        # Publish
        self.debug_values.publish(debug_msg)
        self.cmd_pub.publish(twist)


def main(args=None):
    rclpy.init(args=args)
    node = RobotController()
    executor = MultiThreadedExecutor()
    executor.add_node(node)

    try:
        node.get_logger().info("Starting node with MultiThreadedExecutor...")
        executor.spin()
    except KeyboardInterrupt:
        node.get_logger().info("Keyboard interrupt received. Shutting down...")
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
