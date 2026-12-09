from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node


class WheelEncodersNode(Node):
    """Mock wheel odometry publisher at 30 Hz on /odom."""

    def __init__(self) -> None:
        super().__init__('wheel_encoders_node')
        self.publisher_ = self.create_publisher(Odometry, '/odom', 10)
        self.timer = self.create_timer(1.0 / 30.0, self.timer_callback)  # 30 Hz
        self.x = 0.0

    def timer_callback(self) -> None:
        self.x += 0.01
        msg = Odometry()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'odom'
        msg.child_frame_id = 'base_link'
        msg.pose.pose.position.x = self.x
        msg.pose.pose.orientation.w = 1.0
        msg.twist.twist.linear.x = 0.3
        self.publisher_.publish(msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = WheelEncodersNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
