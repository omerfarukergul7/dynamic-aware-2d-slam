"""ROS2 node: removes LiDAR returns that fall inside a detected person's bbox.

Pipeline (filled in during Phase 5):
    vision_msgs/Detection2DArray + sensor_msgs/LaserScan
        --> project bbox into LiDAR angular range (via camera/LiDAR extrinsics)
        --> blank out matching scan ranges
        --> sensor_msgs/LaserScan on /scan_filtered
"""
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from vision_msgs.msg import Detection2DArray


class ScanFusionNode(Node):
    def __init__(self) -> None:
        super().__init__('dynamic_scan_filter')

        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('detections_topic', '/person_detector/detections')
        self.declare_parameter('filtered_scan_topic', '/scan_filtered')
        self.declare_parameter('camera_hfov_deg', 90.0)

        scan_topic = self.get_parameter('scan_topic').value
        detections_topic = self.get_parameter('detections_topic').value
        filtered_scan_topic = self.get_parameter('filtered_scan_topic').value

        self._latest_detections: Detection2DArray | None = None

        self._filtered_pub = self.create_publisher(
            LaserScan, filtered_scan_topic, 10
        )
        self._scan_sub = self.create_subscription(
            LaserScan, scan_topic, self._on_scan, 10
        )
        self._det_sub = self.create_subscription(
            Detection2DArray, detections_topic, self._on_detections, 10
        )

        self.get_logger().info(
            f'dynamic_scan_filter: "{scan_topic}" + "{detections_topic}" '
            f'-> "{filtered_scan_topic}"'
        )

    def _on_detections(self, msg: Detection2DArray) -> None:
        self._latest_detections = msg

    def _on_scan(self, msg: LaserScan) -> None:
        # Bbox-to-angle projection and range blanking implemented in Phase 5.
        raise NotImplementedError


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ScanFusionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
