import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan


class LidarNode(Node):
    """Mock 2D LiDAR publisher at 20 Hz on /scan."""

    def __init__(self) -> None:
        super().__init__('lidar_node')
        self.publisher_ = self.create_publisher(LaserScan, '/scan', 10)
        self.timer = self.create_timer(0.05, self.timer_callback)  # 20 Hz
        self.num_readings = 36
        self.angle_min = -math.pi
        self.angle_increment = (2.0 * math.pi) / self.num_readings
        self.angle_max = self.angle_min + (self.num_readings - 1) * self.angle_increment
        self.obstacle_index = round(-self.angle_min / self.angle_increment)

    def timer_callback(self) -> None:
        msg = LaserScan()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'laser_link'
        msg.angle_min = self.angle_min
        msg.angle_max = self.angle_max
        msg.angle_increment = self.angle_increment
        msg.time_increment = 0.0
        msg.scan_time = 0.05
        msg.range_min = 0.15
        msg.range_max = 12.0
        msg.ranges = [5.0] * self.num_readings
        msg.ranges[self.obstacle_index] = 1.5
        msg.intensities = [100.0] * self.num_readings
        self.publisher_.publish(msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = LidarNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
