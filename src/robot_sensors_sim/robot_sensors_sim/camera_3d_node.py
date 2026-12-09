import struct

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image, PointCloud2, PointField


class Camera3dNode(Node):
    """Mock 3D RGB-D camera publisher at 15 Hz with synchronized timestamps."""

    def __init__(self) -> None:
        super().__init__('camera_3d_node')
        self.declare_parameter('publish_raw_pointcloud', False)
        self.publish_raw_pointcloud = bool(
            self.get_parameter('publish_raw_pointcloud').value
        )

        self.width = 64
        self.height = 48

        self.color_pub = self.create_publisher(Image, '/camera/color/image_raw', 10)
        self.depth_pub = self.create_publisher(Image, '/camera/depth/image_rect_raw', 10)
        self.color_info_pub = self.create_publisher(CameraInfo, '/camera/color/camera_info', 10)
        self.depth_info_pub = self.create_publisher(CameraInfo, '/camera/depth/camera_info', 10)

        self.points_pub = None
        if self.publish_raw_pointcloud:
            self.points_pub = self.create_publisher(
                PointCloud2, '/camera/depth/color/points', 10
            )

        self._color_data, self._depth_data = self._build_scene()

        self.timer = self.create_timer(1.0 / 15.0, self.timer_callback)  # 15 Hz

    def _build_scene(self) -> tuple[bytes, bytes]:
        # Synthetic pinhole RGB-D scene in camera_optical_frame (+X right, +Y down, +Z forward):
        # Robot drives on the sidewalk (y = 0.25 m); at x = +0.34 m to the right,
        # a 15 cm vertical drop transitions to the road plane (y = 0.40 m).
        fx = 60.0
        fy = 60.0
        cx = self.width / 2.0
        cy = self.height / 2.0
        camera_height_m = 0.25
        curb_drop_m = 0.15
        curb_x_m = 0.34

        color = bytearray()
        depth = bytearray()

        for v in range(self.height):
            for u in range(self.width):
                if v <= cy:
                    rgb = (135, 165, 200)  # Sky / background
                    depth_mm = 0
                else:
                    # Intersect camera ray with sidewalk plane to determine which side of the curb it hits
                    z_sidewalk = fy * camera_height_m / (v - cy)
                    x_sidewalk = (u - cx) * z_sidewalk / fx
                    if x_sidewalk <= curb_x_m:
                        rgb = (180, 180, 175)  # Sidewalk concrete
                        plane_y = camera_height_m
                    else:
                        rgb = (60, 65, 70)  # Road asphalt
                        plane_y = camera_height_m + curb_drop_m
                    depth_m = fy * plane_y / (v - cy)
                    depth_mm = min(65535, round(depth_m * 1000.0))

                color.extend(rgb)
                depth.extend(struct.pack('<H', depth_mm))

        return bytes(color), bytes(depth)

    def _build_camera_info(self, stamp) -> CameraInfo:
        info = CameraInfo()
        info.header.stamp = stamp
        info.header.frame_id = 'camera_optical_frame'
        info.width = self.width
        info.height = self.height
        info.distortion_model = 'plumb_bob'
        info.d = [0.0, 0.0, 0.0, 0.0, 0.0]
        info.k = [
            60.0, 0.0, self.width / 2.0,
            0.0, 60.0, self.height / 2.0,
            0.0, 0.0, 1.0,
        ]
        info.r = [
            1.0, 0.0, 0.0,
            0.0, 1.0, 0.0,
            0.0, 0.0, 1.0,
        ]
        info.p = [
            60.0, 0.0, self.width / 2.0, 0.0,
            0.0, 60.0, self.height / 2.0, 0.0,
            0.0, 0.0, 1.0, 0.0,
        ]
        return info

    def timer_callback(self) -> None:
        now = self.get_clock().now().to_msg()
        frame_id = 'camera_optical_frame'

        color_msg = Image()
        color_msg.header.stamp = now
        color_msg.header.frame_id = frame_id
        color_msg.height = self.height
        color_msg.width = self.width
        color_msg.encoding = 'rgb8'
        color_msg.is_bigendian = 0
        color_msg.step = self.width * 3
        color_msg.data = self._color_data

        depth_msg = Image()
        depth_msg.header.stamp = now
        depth_msg.header.frame_id = frame_id
        depth_msg.height = self.height
        depth_msg.width = self.width
        depth_msg.encoding = '16UC1'
        depth_msg.is_bigendian = 0
        depth_msg.step = self.width * 2
        depth_msg.data = self._depth_data

        color_info = self._build_camera_info(now)
        depth_info = self._build_camera_info(now)

        self.color_pub.publish(color_msg)
        self.depth_pub.publish(depth_msg)
        self.color_info_pub.publish(color_info)
        self.depth_info_pub.publish(depth_info)

        if self.points_pub is not None:
            cloud = PointCloud2()
            cloud.header.stamp = now
            cloud.header.frame_id = frame_id
            cloud.height = 1
            cloud.width = 1
            cloud.fields = [
                PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
                PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
                PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
            ]
            cloud.is_bigendian = False
            cloud.point_step = 12
            cloud.row_step = 12
            cloud.is_dense = True
            cloud.data = struct.pack('<fff', 0.0, 0.0, 2.0)
            self.points_pub.publish(cloud)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = Camera3dNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()