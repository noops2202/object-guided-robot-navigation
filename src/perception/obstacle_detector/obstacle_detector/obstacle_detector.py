import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor

from std_msgs.msg import String
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import PolygonStamped, Point32

import math

class ObstacleDetector(Node):
    def __init__(self):
        super().__init__('obstacle_detector_node')

        self.x_rear  = -0.3   # rear edge of rectangle
        self.x_front =  0.6    # front edge of rectangle / base of triangle
        self.x_tip   =  0.8    # tip of triangle
        self.width   =  0.7   # full width of rectangle (±width/2 in y)

        self.camera_cutout = {
            'x_min': self.x_rear,   # from rear edge inward
            'x_max': 0.0,           # up to robot center
            'y_min': -0.09,
            'y_max':  0.09,
        }

        self.subscription = self.create_subscription(
            LaserScan, '/scan', self.scan_callback, 10)
        self.publisher = self.create_publisher(String, '/obstacle_detected', 10)
        self.safety_zone_publisher = self.create_publisher(PolygonStamped, '/obstacle_detection_zone', 10)
        self.safety_zone_timer = self.create_timer(1.0, self.publish_safety_zone)
        self.get_logger().info('Obstacle detector started')

    def polar_to_cartesian(self, angle_rad, distance):
        x = distance * math.cos(angle_rad)
        y = distance * math.sin(angle_rad)
        return x, y

    def point_in_camera_cutout(self, x, y):
        c = self.camera_cutout
        return c['x_min'] <= x <= c['x_max'] and c['y_min'] <= y <= c['y_max']

    def point_in_safety_zone(self, x, y):
        half = self.width / 2.0

        # Rectangular section
        if self.x_rear <= x <= self.x_front:
            if self.point_in_camera_cutout(x, y):
                return False
            return abs(y) <= half

        # Triangle section
        if self.x_front < x <= self.x_tip:
            t = (x - self.x_front) / (self.x_tip - self.x_front)
            return abs(y) <= half * (1.0 - t)

        return False

    def scan_callback(self, msg):
        result = 'false'

        for i, distance in enumerate(msg.ranges):
            if distance == 0.0 or math.isnan(distance) or math.isinf(distance):
                continue

            angle_rad = msg.angle_min + i * msg.angle_increment + math.pi
            x, y = self.polar_to_cartesian(angle_rad, distance)

            if self.point_in_safety_zone(x, y):
                result = 'left' if y > 0 else 'right'
                break

        out = String()
        out.data = result
        self.publisher.publish(out)

    def publish_safety_zone(self):
        msg = PolygonStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'

        half = self.width / 2.0
        c = self.camera_cutout

        points = [
            # Rear-right corner → up right side
            (self.x_rear, -half),
            (self.x_rear,  c['y_min']),   # rear edge, right of cutout

            # Trace around cutout (clockwise: right → front → left)
            (c['x_min'], c['y_min']),     # cutout rear-right
            (c['x_max'], c['y_min']),     # cutout front-right
            (c['x_max'], c['y_max']),     # cutout front-left
            (c['x_min'], c['y_max']),     # cutout rear-left

            # Continue up rear edge, left side  
            (self.x_rear,  c['y_max']),
            (self.x_rear,  half),

            # Left side up to triangle
            (self.x_front,  half),

            # Triangle tip
            (self.x_tip,    0.0),

            # Right side back down
            (self.x_front, -half),
        ]

        msg.polygon.points = [Point32(x=float(x), y=float(y), z=0.0) for x, y in points]
        self.safety_zone_publisher.publish(msg)


def main(args=None):
    rclpy.init(args=args)

    node = ObstacleDetector()

    executor = MultiThreadedExecutor()
    executor.add_node(node)

    try:
        executor.spin()
    except KeyboardInterrupt:
        node.get_logger().info("Keyboard interrupt received. Shutting down...")
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
