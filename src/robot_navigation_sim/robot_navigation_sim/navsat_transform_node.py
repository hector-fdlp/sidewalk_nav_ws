import math

from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu, NavSatFix, NavSatStatus


class NavsatTransformNode(Node):
    """Convert GNSS fixes to odometry using the local filtered pose and IMU."""

    def __init__(self) -> None:
        super().__init__('navsat_transform_node')
        self.latest_imu = None
        self.latest_filtered_odom = None
        self.datum = None
        self.datum_yaw = 0.0
        self.initial_odom_position = (0.0, 0.0, 0.0)
        self.wgs84_radius_m = 6378137.0

        self.gps_sub = self.create_subscription(
            NavSatFix, '/gps/fix', self.gps_callback, 10
        )
        self.imu_sub = self.create_subscription(
            Imu, '/imu/data', self.imu_callback, 10
        )
        self.filtered_odom_sub = self.create_subscription(
            Odometry, '/odometry/filtered', self.filtered_odom_callback, 10
        )
        self.gps_odom_pub = self.create_publisher(
            Odometry, '/odometry/gps', 10
        )

    def imu_callback(self, msg: Imu) -> None:
        self.latest_imu = msg

    def filtered_odom_callback(self, msg: Odometry) -> None:
        self.latest_filtered_odom = msg

    def gps_callback(self, msg: NavSatFix) -> None:
        if (
            msg.status.status < NavSatStatus.STATUS_FIX
            or self.latest_imu is None
            or self.latest_filtered_odom is None
        ):
            return

        if self.datum is None:
            self.datum = (msg.latitude, msg.longitude, msg.altitude)
            q = self.latest_imu.orientation
            sin_yaw = 2.0 * (q.w * q.z + q.x * q.y)
            cos_yaw = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
            self.datum_yaw = math.atan2(sin_yaw, cos_yaw)
            position = self.latest_filtered_odom.pose.pose.position
            self.initial_odom_position = (position.x, position.y, position.z)

        datum_lat, datum_lon, datum_alt = self.datum
        east = self.wgs84_radius_m * math.cos(math.radians(datum_lat)) * math.radians(
            msg.longitude - datum_lon
        )
        north = self.wgs84_radius_m * math.radians(msg.latitude - datum_lat)
        up = msg.altitude - datum_alt
        cosine = math.cos(self.datum_yaw)
        sine = math.sin(self.datum_yaw)
        local_x = self.initial_odom_position[0] + cosine * east + sine * north
        local_y = self.initial_odom_position[1] - sine * east + cosine * north

        out_msg = Odometry()
        out_msg.header.stamp = msg.header.stamp
        out_msg.header.frame_id = 'map'
        out_msg.child_frame_id = 'base_link'
        out_msg.pose.pose.position.x = local_x
        out_msg.pose.pose.position.y = local_y
        out_msg.pose.pose.position.z = self.initial_odom_position[2] + up
        out_msg.pose.pose.orientation = self.latest_imu.orientation
        out_msg.twist.twist = self.latest_filtered_odom.twist.twist
        for row in range(3):
            for column in range(3):
                out_msg.pose.covariance[row * 6 + column] = (
                    msg.position_covariance[row * 3 + column]
                )
        self.gps_odom_pub.publish(out_msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = NavsatTransformNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
