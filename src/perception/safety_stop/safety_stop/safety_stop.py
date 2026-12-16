import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor

from std_msgs.msg import Bool
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import PolygonStamped, Point32

import math


class SafetyStop(Node):
    def __init__(self):
        super().__init__('safety_stop_node')

        # Safety zone dimensions
        self.front_radius  = 0.3    # arc radius in front
        self.rear_radius   = 0.32   # arc radius in rear
        self.half_width    = 0.22   # straight side boundary (±y)

        # Rectangular cutout for rear camera (centered at y=0, behind robot)
        self.camera_cutout = {
            'x_min': -self.rear_radius,
            'x_max':  0.0,
            'y_min': -0.09,
            'y_max':  0.09,
        }

        self.subscription = self.create_subscription(
            LaserScan, '/scan', self.scan_callback, 10)
        self.publisher = self.create_publisher(Bool, '/safety_stop', 10)
        self.safety_zone_publisher = self.create_publisher(PolygonStamped, '/safety_stop_zone', 10)
        self.safety_zone_timer = self.create_timer(1.0, self.publish_safety_zone)
        self.get_logger().info('Safety stop started')

    def polar_to_cartesian(self, angle_rad, distance):
        x = distance * math.cos(angle_rad)
        y = distance * math.sin(angle_rad)
        return x, y

    def point_in_camera_cutout(self, x, y):
        c = self.camera_cutout
        return c['x_min'] <= x <= c['x_max'] and c['y_min'] <= y <= c['y_max']

    def point_in_safety_zone(self, x, y):
        # Reject points outside the straight side boundaries
        if abs(y) > self.half_width:
            return False

        # Front half: circular arc
        if x >= 0:
            return (x**2 + y**2) < self.front_radius**2

        # Rear half: circular arc, but exclude camera cutout
        else:
            if self.point_in_camera_cutout(x, y):
                return False
            return (x**2 + y**2) < self.rear_radius**2

    def scan_callback(self, msg):
        obstacle = False

        for i, distance in enumerate(msg.ranges):
            if distance == 0.0 or math.isnan(distance) or math.isinf(distance):
                continue

            angle_rad = msg.angle_min + i * msg.angle_increment + math.pi
            x, y = self.polar_to_cartesian(angle_rad, distance)

            if self.point_in_safety_zone(x, y):
                obstacle = True
                break

        out = Bool()
        out.data = obstacle
        self.publisher.publish(out)

    def publish_safety_zone(self):
        msg = PolygonStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'

        c = self.camera_cutout
        x_front_corner = math.sqrt(self.front_radius**2 - self.half_width**2)
        x_rear_corner  = math.sqrt(self.rear_radius**2  - self.half_width**2)

        points = []

        # 1) Front arc: left (+y) to right (-y)
        for deg in range(90, -91, -1):
            angle = math.radians(deg)
            x = self.front_radius * math.cos(angle)
            y = self.front_radius * math.sin(angle)
            if abs(y) <= self.half_width:
                points.append((x, y))

        # 2) Right straight edge
        points.append(( x_front_corner, -self.half_width))
        points.append((-x_rear_corner,  -self.half_width))

        # 3) Rear arc right side up to camera cutout entry (y = c['y_min'])
        for deg in range(-90, 91, 1):
            angle = math.radians(deg)
            x = -self.rear_radius * math.cos(angle)
            y =  self.rear_radius * math.sin(angle)
            if abs(y) > self.half_width:
                continue
            if y >= c['y_min']:
                break
            points.append((x, y))

        # 4) Trace around camera cutout rectangle (clockwise, right to left)
        points.append((c['x_min'], c['y_min']))  # rear-right corner
        points.append((c['x_max'], c['y_min']))  # front-right corner
        points.append((c['x_max'], c['y_max']))  # front-left corner
        points.append((c['x_min'], c['y_max']))  # rear-left corner

        # 5) Rear arc left side from camera cutout exit (y = c['y_max'])
        for deg in range(-90, 91, 1):
            angle = math.radians(deg)
            x = -self.rear_radius * math.cos(angle)
            y =  self.rear_radius * math.sin(angle)
            if abs(y) > self.half_width:
                continue
            if y > c['y_max']:
                points.append((x, y))

        # 6) Left straight edge
        points.append((-x_rear_corner, self.half_width))
        points.append(( x_front_corner, self.half_width))

        msg.polygon.points = [Point32(x=float(x), y=float(y), z=0.0) for x, y in points]
        self.safety_zone_publisher.publish(msg)


def main(args=None):
    rclpy.init(args=args)

    node = SafetyStop()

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
