import math
import struct

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry, Path
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan, PointCloud2


class ControllerServer(Node):
    """Follow planned waypoints while slowing for scan and semantic hazards."""

    def __init__(self) -> None:
        super().__init__('controller_server')
        self.latest_plan = None
        self.latest_odom = None
        self.latest_scan = None
        self.latest_semantic_points = None

        self.plan_sub = self.create_subscription(
            Path, '/plan', self.plan_callback, 10
        )
        self.odom_sub = self.create_subscription(
            Odometry, '/odometry/filtered', self.odom_callback, 10
        )
        self.scan_sub = self.create_subscription(
            LaserScan, '/scan', self.scan_callback, 10
        )
        # Represents SemanticCostmapLayer in local_costmap
        self.semantic_sub = self.create_subscription(
            PointCloud2, '/perception/semantic_points', self.semantic_callback, 10
        )
        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.timer = self.create_timer(0.1, self.timer_callback)  # 10 Hz

    def plan_callback(self, msg: Path) -> None:
        self.latest_plan = msg

    def odom_callback(self, msg: Odometry) -> None:
        self.latest_odom = msg

    def scan_callback(self, msg: LaserScan) -> None:
        self.latest_scan = msg

    def semantic_callback(self, msg: PointCloud2) -> None:
        self.latest_semantic_points = msg

    def timer_callback(self) -> None:
        cmd = Twist()
        if (
            self.latest_plan is None
            or not self.latest_plan.poses
            or self.latest_odom is None
        ):
            self.cmd_vel_pub.publish(cmd)
            return

        position = self.latest_odom.pose.pose.position
        q = self.latest_odom.pose.pose.orientation
        yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z),
        )
        waypoints = self.latest_plan.poses
        target_index = len(waypoints) - 1
        for index, waypoint in enumerate(waypoints):
            dx = waypoint.pose.position.x - position.x
            dy = waypoint.pose.position.y - position.y
            if math.hypot(dx, dy) > 0.2:
                target_index = index
                break

        target = waypoints[target_index].pose.position
        dx = target.x - position.x
        dy = target.y - position.y
        distance = math.hypot(dx, dy)
        if target_index == len(waypoints) - 1 and distance <= 0.25:
            self.cmd_vel_pub.publish(cmd)
            return

        desired_yaw = math.atan2(dy, dx)
        heading_error = math.atan2(
            math.sin(desired_yaw - yaw), math.cos(desired_yaw - yaw)
        )
        cmd.angular.z = max(-1.2, min(1.2, 1.8 * heading_error))
        cmd.linear.x = min(0.5, 0.5 * distance) * max(0.0, math.cos(heading_error))

        if self.latest_scan is not None:
            scan = self.latest_scan
            frontal_ranges = [
                distance
                for index, distance in enumerate(scan.ranges)
                if abs(scan.angle_min + index * scan.angle_increment) <= 0.5
                and math.isfinite(distance)
                and scan.range_min <= distance <= scan.range_max
            ]
            if frontal_ranges:
                minimum_front = min(frontal_ranges)
                cmd.linear.x *= max(0.0, min(1.0, (minimum_front - 0.35) / 1.8))

        if self.latest_semantic_points is not None:
            cloud = self.latest_semantic_points
            fields = {field.name: field.offset for field in cloud.fields}
            if all(name in fields for name in ('x', 'z', 'label', 'confidence')):
                hazards = []
                for offset in range(0, len(cloud.data), cloud.point_step):
                    if offset + cloud.point_step > len(cloud.data):
                        break
                    x = struct.unpack_from('<f', cloud.data, offset + fields['x'])[0]
                    z = struct.unpack_from('<f', cloud.data, offset + fields['z'])[0]
                    class_id = struct.unpack_from(
                        '<B', cloud.data, offset + fields['label']
                    )[0]
                    confidence = struct.unpack_from(
                        '<f', cloud.data, offset + fields['confidence']
                    )[0]
                    if not math.isfinite(confidence) or confidence <= 0.0:
                        continue
                    if class_id in (2.0, 3.0) and z < 1.5 and abs(x) < 0.7:
                        hazards.append((x, class_id))
                if hazards:
                    mean_x = sum(item[0] for item in hazards) / len(hazards)
                    cmd.angular.z += 0.35 if mean_x > 0.0 else -0.35
                    cmd.angular.z = max(-1.2, min(1.2, cmd.angular.z))
                    cmd.linear.x *= 0.35

        self.cmd_vel_pub.publish(cmd)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ControllerServer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
