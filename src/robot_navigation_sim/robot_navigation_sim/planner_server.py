import math
import struct

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan, PointCloud2


class PlannerServer(Node):
    """Plan intermediate waypoints using the current pose, scan, and semantic cloud."""

    def __init__(self) -> None:
        super().__init__('planner_server')
        self.latest_odom = None
        self.latest_scan = None
        self.latest_semantic_points = None

        self.goal_sub = self.create_subscription(
            PoseStamped, '/goal_pose', self.goal_callback, 10
        )
        self.odom_sub = self.create_subscription(
            Odometry, '/odometry/filtered', self.odom_callback, 10
        )
        self.scan_sub = self.create_subscription(
            LaserScan, '/scan', self.scan_callback, 10
        )
        # Represents SemanticCostmapLayer in global_costmap
        self.semantic_sub = self.create_subscription(
            PointCloud2, '/perception/semantic_points', self.semantic_callback, 10
        )
        self.plan_pub = self.create_publisher(Path, '/plan', 10)

    def odom_callback(self, msg: Odometry) -> None:
        self.latest_odom = msg

    def scan_callback(self, msg: LaserScan) -> None:
        self.latest_scan = msg

    def semantic_callback(self, msg: PointCloud2) -> None:
        self.latest_semantic_points = msg

    def goal_callback(self, goal_msg: PoseStamped) -> None:
        if self.latest_odom is None:
            return

        path = Path()
        path.header.stamp = self.get_clock().now().to_msg()
        path.header.frame_id = 'map'

        position = self.latest_odom.pose.pose.position
        start_x = position.x
        start_y = position.y
        q = self.latest_odom.pose.pose.orientation
        yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z),
        )
        goal_dx = goal_msg.pose.position.x - start_x
        goal_dy = goal_msg.pose.position.y - start_y
        goal_bearing = math.atan2(goal_dy, goal_dx)
        sidewalk_side = 1.0
        road_or_curb_nearby = False

        if self.latest_semantic_points is not None:
            cloud = self.latest_semantic_points
            fields = {field.name: field.offset for field in cloud.fields}
            if all(name in fields for name in ('x', 'z', 'label', 'confidence')):
                sidewalk_x = []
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
                    if class_id == 1.0:
                        sidewalk_x.append(x)
                    elif class_id in (2.0, 3.0) and z < 3.0:
                        road_or_curb_nearby = True
                if sidewalk_x and sum(sidewalk_x) / len(sidewalk_x) < 0.0:
                    sidewalk_side = 1.0
                elif sidewalk_x:
                    sidewalk_side = -1.0

        hazard_side = 0.0
        if self.latest_scan is not None:
            scan = self.latest_scan
            relative_bearing = math.atan2(
                math.sin(goal_bearing - yaw), math.cos(goal_bearing - yaw)
            )
            closest = float('inf')
            closest_angle = 0.0
            for index, distance in enumerate(scan.ranges):
                angle = scan.angle_min + index * scan.angle_increment
                angular_difference = math.atan2(
                    math.sin(angle - relative_bearing),
                    math.cos(angle - relative_bearing),
                )
                if abs(angular_difference) > 0.4:
                    continue
                if math.isfinite(distance) and scan.range_min <= distance < closest:
                    closest = distance
                    closest_angle = angle
            if closest < 2.0:
                hazard_relative = math.atan2(
                    math.sin(closest_angle - relative_bearing),
                    math.cos(closest_angle - relative_bearing),
                )
                hazard_side = -1.0 if hazard_relative > 0.0 else 1.0

        steps = 5
        for i in range(steps + 1):
            t = i / float(steps)
            wp = PoseStamped()
            wp.header = path.header
            wp.pose.position.x = start_x + t * (goal_msg.pose.position.x - start_x)
            wp.pose.position.y = start_y + t * (goal_msg.pose.position.y - start_y)
            if 0 < i < steps:
                side = hazard_side if hazard_side else sidewalk_side
                offset = 0.25 + (0.15 if road_or_curb_nearby else 0.0)
                wp.pose.position.x -= math.sin(goal_bearing) * side * offset
                wp.pose.position.y += math.cos(goal_bearing) * side * offset
            wp.pose.orientation.w = 1.0
            path.poses.append(wp)

        self.plan_pub.publish(path)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = PlannerServer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
