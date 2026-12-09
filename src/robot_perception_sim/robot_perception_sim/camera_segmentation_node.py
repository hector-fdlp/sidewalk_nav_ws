import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image


class CameraSegmentationNode(Node):
    """Stub simulating a Deep Learning semantic segmentation model on RGB frames.

    In a production deployment, this node would convert /camera/color/image_raw
    via cv_bridge (vision_opencv) and run neural-network inference to classify
    surfaces (sidewalk, road, crosswalk, grass, obstacles). Here it emits a
    lightweight synthetic mask aligned with the simulated camera scene while
    preserving the exact input header for downstream ApproximateTimeSynchronizer.
    Curb identification (class 3) is intentionally left to 3D height-discontinuity
    validation in semantic_pointcloud_node rather than 2D color heuristics.
    """

    def __init__(self) -> None:
        super().__init__('camera_segmentation_node')
        self._mask_cache: dict[tuple[int, int], bytes] = {}
        self.subscription = self.create_subscription(
            Image, '/camera/color/image_raw', self.image_callback, 10
        )
        self.publisher_ = self.create_publisher(
            Image, '/perception/semantic_mask', 10
        )

    def _build_mock_nn_mask(self, width: int, height: int) -> bytes:
        # Mock neural-network output aligned with the simulated sidewalk/road scene:
        # 0 = background/sky, 1 = sidewalk, 2 = road
        cx = width / 2.0
        cy = height / 2.0
        curb_slope_ratio = 0.34 / 0.25  # curb_x_m / camera_height_m

        classes = bytearray(width * height)
        for v in range(height):
            row_offset = v * width
            if v <= cy:
                continue  # Background / sky remains 0
            boundary_u = cx + curb_slope_ratio * (v - cy)
            for u in range(width):
                classes[row_offset + u] = 1 if u <= boundary_u else 2
        return bytes(classes)

    def image_callback(self, msg: Image) -> None:
        # NOTE: Placeholder for cv_bridge + Deep Learning semantic segmentation inference
        key = (msg.width, msg.height)
        if key not in self._mask_cache:
            self._mask_cache[key] = self._build_mock_nn_mask(msg.width, msg.height)

        out_msg = Image()
        # Preserve exact original timestamp and frame_id for ApproximateTimeSynchronizer
        out_msg.header = msg.header
        out_msg.height = msg.height
        out_msg.width = msg.width
        out_msg.encoding = 'mono8'
        out_msg.is_bigendian = 0
        out_msg.step = msg.width
        out_msg.data = self._mask_cache[key]
        self.publisher_.publish(out_msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = CameraSegmentationNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()