import struct

import message_filters
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image, PointCloud2, PointField


class SemanticPointcloudNode(Node):
    """Back-project synchronized semantic masks and depth, validating 3D curbs."""

    def __init__(self) -> None:
        super().__init__('semantic_pointcloud_node')
        self.min_range_m = 0.5
        self.max_range_m = 4.5

        # 3D geometric curb thresholds (report spec: ~10-15 cm vertical step
        # with steep vertical-to-horizontal ratio)
        self.min_curb_height_m = 0.08
        self.max_curb_height_m = 0.25
        self.min_curb_slope = 0.30

        self.latest_camera_info = None
        self.info_sub = self.create_subscription(
            CameraInfo, '/camera/color/camera_info', self.info_callback, 10
        )

        self.mask_sub = message_filters.Subscriber(
            self, Image, '/perception/semantic_mask'
        )
        self.depth_sub = message_filters.Subscriber(
            self, Image, '/camera/depth/image_rect_raw'
        )
        self.sync = message_filters.ApproximateTimeSynchronizer(
            [self.mask_sub, self.depth_sub], queue_size=10, slop=0.05
        )
        self.sync.registerCallback(self.sync_callback)

        self.points_pub = self.create_publisher(
            PointCloud2, '/perception/semantic_points', 10
        )

    def info_callback(self, msg: CameraInfo) -> None:
        self.latest_camera_info = msg

    def sync_callback(self, mask_msg: Image, depth_msg: Image) -> None:
        if self.latest_camera_info is None:
            return

        fx, fy = self.latest_camera_info.k[0], self.latest_camera_info.k[4]
        cx, cy = self.latest_camera_info.k[2], self.latest_camera_info.k[5]
        if fx <= 0.0 or fy <= 0.0:
            return

        points = []
        width = min(mask_msg.width, depth_msg.width)
        height = min(mask_msg.height, depth_msg.height)
        mask_data = memoryview(mask_msg.data)
        depth_data = memoryview(depth_msg.data)
        step = 4

        for v in range(0, height, step):
            # Track previous valid 3D point along the scanline to detect vertical steps
            prev_point = None
            for u in range(0, width, step):
                mask_offset = v * mask_msg.step + u
                depth_offset = v * depth_msg.step + u * 2
                if mask_offset >= len(mask_data) or depth_offset + 1 >= len(depth_data):
                    prev_point = None
                    continue

                class_id = mask_data[mask_offset]
                if class_id == 0:
                    prev_point = None
                    continue

                depth_mm = struct.unpack_from('<H', depth_data, depth_offset)[0]
                z = depth_mm / 1000.0
                if not self.min_range_m <= z <= self.max_range_m:
                    prev_point = None
                    continue

                # Back-project into camera_optical_frame (+X right, +Y down, +Z forward)
                x = (u - cx) * z / fx
                y = (v - cy) * z / fy
                point_class = class_id

                # Geometric curb validation along the scanline:
                # In REP-103 camera_optical_frame, +Y points downward (smaller Y = higher surface).
                # - delta_y > 0 (step down, e.g. sidewalk -> road): previous point is the upper curb edge.
                # - delta_y < 0 (step up, e.g. road -> sidewalk): current point is the upper curb edge.
                # Note: Comparing adjacent subsampled pixels captures abrupt drops directly; on a real
                # high-resolution camera facing an ascending curb wall, a sliding window or local
                # plane-fitting step is typically used to accumulate height across vertical-face pixels.
                if prev_point is not None:
                    prev_x, prev_y, prev_z = prev_point
                    delta_y = y - prev_y
                    vertical_step = abs(delta_y)
                    lateral_span = abs(x - prev_x)
                    if (
                        self.min_curb_height_m <= vertical_step <= self.max_curb_height_m
                        and lateral_span > 1e-3
                        and (vertical_step / lateral_span) >= self.min_curb_slope
                    ):
                        if delta_y > 0.0:
                            points[-1] = (prev_x, prev_y, prev_z, 3, 1.0)
                        else:
                            point_class = 3

                points.append((x, y, z, point_class, 1.0))
                prev_point = (x, y, z)

        cloud = PointCloud2()
        cloud.header.stamp = depth_msg.header.stamp
        cloud.header.frame_id = 'camera_optical_frame'
        cloud.height = 1
        cloud.width = len(points)
        cloud.fields = [
            PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
            PointField(name='label', offset=12, datatype=PointField.UINT8, count=1),
            PointField(name='confidence', offset=16, datatype=PointField.FLOAT32, count=1),
        ]
        cloud.is_bigendian = False
        cloud.point_step = 20
        cloud.row_step = cloud.point_step * len(points)
        cloud.is_dense = True
        cloud.data = b''.join(
            struct.pack('<fffB3xf', *point) for point in points
        )
        self.points_pub.publish(cloud)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = SemanticPointcloudNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()