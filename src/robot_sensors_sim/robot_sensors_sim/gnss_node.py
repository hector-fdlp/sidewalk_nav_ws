import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix, NavSatStatus


class GnssNode(Node):
    """Mock GNSS publisher at 5 Hz on /gps/fix."""

    WGS84_RADIUS_M = 6378137.0
    BASE_LATITUDE = 40.416775
    BASE_LONGITUDE = -3.703790

    def __init__(self) -> None:
        super().__init__('gnss_node')
        self.publisher_ = self.create_publisher(NavSatFix, '/gps/fix', 10)
        self.timer = self.create_timer(0.2, self.timer_callback)  # 5 Hz
        self.tick = 0

    def timer_callback(self) -> None:
        self.tick += 1
        east_m = 0.06 * self.tick + 0.02 * math.sin(0.4 * self.tick)
        longitude_offset = east_m / (
            self.WGS84_RADIUS_M * math.cos(math.radians(self.BASE_LATITUDE))
        )

        msg = NavSatFix()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'gps_link'
        msg.status.status = NavSatStatus.STATUS_FIX
        msg.status.service = NavSatStatus.SERVICE_GPS
        msg.latitude = self.BASE_LATITUDE
        msg.longitude = self.BASE_LONGITUDE + math.degrees(longitude_offset)
        msg.altitude = 667.0
        msg.position_covariance = [
            0.5, 0.0, 0.0,
            0.0, 0.5, 0.0,
            0.0, 0.0, 1.0,
        ]
        msg.position_covariance_type = NavSatFix.COVARIANCE_TYPE_DIAGONAL_KNOWN
        self.publisher_.publish(msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = GnssNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
