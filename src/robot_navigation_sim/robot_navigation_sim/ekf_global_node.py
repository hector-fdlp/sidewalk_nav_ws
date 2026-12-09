from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu
from tf2_ros import TransformBroadcaster


class EkfGlobalNode(Node):
    """Publish a global odometry estimate and the map-to-odom transform."""

    def __init__(self) -> None:
        super().__init__('ekf_global_node')
        self.latest_odom = None
        self.latest_imu = None
        self.latest_gps_odom = None
        self.map_correction_x = 0.0
        self.map_correction_y = 0.0

        self.odom_sub = self.create_subscription(
            Odometry, '/odom', self.odom_callback, 10
        )
        self.imu_sub = self.create_subscription(
            Imu, '/imu/data', self.imu_callback, 10
        )
        self.gps_odom_sub = self.create_subscription(
            Odometry, '/odometry/gps', self.gps_odom_callback, 10
        )
        self.global_pub = self.create_publisher(
            Odometry, '/odometry/global', 10
        )
        self.tf_broadcaster = TransformBroadcaster(self)
        self.timer = self.create_timer(1.0 / 30.0, self.timer_callback)

    def odom_callback(self, msg: Odometry) -> None:
        self.latest_odom = msg

    def imu_callback(self, msg: Imu) -> None:
        self.latest_imu = msg

    def gps_odom_callback(self, msg: Odometry) -> None:
        self.latest_gps_odom = msg

    def timer_callback(self) -> None:
        if self.latest_odom is None:
            return

        now = self.get_clock().now().to_msg()
        position = self.latest_odom.pose.pose.position
        if self.latest_gps_odom is not None:
            gps_position = self.latest_gps_odom.pose.pose.position
            gps_covariance = self.latest_gps_odom.pose.covariance
            variance = max(0.0, max(gps_covariance[0], gps_covariance[7]))
            correction_gain = 0.1 / (1.0 + variance)
            self.map_correction_x += correction_gain * (
                gps_position.x - position.x - self.map_correction_x
            )
            self.map_correction_y += correction_gain * (
                gps_position.y - position.y - self.map_correction_y
            )

        map_to_odom = TransformStamped()
        map_to_odom.header.stamp = now
        map_to_odom.header.frame_id = 'map'
        map_to_odom.child_frame_id = 'odom'
        map_to_odom.transform.translation.x = self.map_correction_x
        map_to_odom.transform.translation.y = self.map_correction_y
        map_to_odom.transform.rotation.w = 1.0
        self.tf_broadcaster.sendTransform(map_to_odom)

        global_odom = Odometry()
        global_odom.header.stamp = now
        global_odom.header.frame_id = 'map'
        global_odom.child_frame_id = 'base_link'
        global_odom.pose = self.latest_odom.pose
        global_odom.pose.pose.position.x = position.x + self.map_correction_x
        global_odom.pose.pose.position.y = position.y + self.map_correction_y
        global_odom.twist = self.latest_odom.twist
        if self.latest_imu is not None:
            global_odom.pose.pose.orientation = self.latest_imu.orientation
            global_odom.twist.twist.angular = self.latest_imu.angular_velocity
        self.global_pub.publish(global_odom)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = EkfGlobalNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
