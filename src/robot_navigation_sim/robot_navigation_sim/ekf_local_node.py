from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu
from tf2_ros import TransformBroadcaster


class EkfLocalNode(Node):
    """Publish continuous local odometry and the odom-to-base_link transform."""

    def __init__(self) -> None:
        super().__init__('ekf_local_node')
        self.latest_odom = None
        self.latest_imu = None

        self.odom_sub = self.create_subscription(
            Odometry, '/odom', self.odom_callback, 10
        )
        self.imu_sub = self.create_subscription(
            Imu, '/imu/data', self.imu_callback, 10
        )
        self.filtered_pub = self.create_publisher(
            Odometry, '/odometry/filtered', 10
        )
        self.tf_broadcaster = TransformBroadcaster(self)
        self.timer = self.create_timer(1.0 / 30.0, self.timer_callback)

    def odom_callback(self, msg: Odometry) -> None:
        self.latest_odom = msg

    def imu_callback(self, msg: Imu) -> None:
        self.latest_imu = msg

    def timer_callback(self) -> None:
        if self.latest_odom is None:
            return

        now = self.get_clock().now().to_msg()
        odom_to_base = TransformStamped()
        odom_to_base.header.stamp = now
        odom_to_base.header.frame_id = 'odom'
        odom_to_base.child_frame_id = 'base_link'
        position = self.latest_odom.pose.pose.position
        odom_to_base.transform.translation.x = position.x
        odom_to_base.transform.translation.y = position.y
        odom_to_base.transform.translation.z = position.z
        odom_to_base.transform.rotation = self.latest_odom.pose.pose.orientation

        filtered = Odometry()
        filtered.header.stamp = now
        filtered.header.frame_id = 'odom'
        filtered.child_frame_id = 'base_link'
        filtered.pose = self.latest_odom.pose
        filtered.twist = self.latest_odom.twist
        if self.latest_imu is not None:
            odom_to_base.transform.rotation = self.latest_imu.orientation
            filtered.pose.pose.orientation = self.latest_imu.orientation
            filtered.twist.twist.angular = self.latest_imu.angular_velocity

        self.tf_broadcaster.sendTransform(odom_to_base)
        self.filtered_pub.publish(filtered)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = EkfLocalNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
