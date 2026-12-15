"""ROS2 node: detects people in camera frames and publishes their bounding boxes.

Pipeline (filled in during Phase 4):
    sensor_msgs/Image --> YOLO (ONNX Runtime) --> vision_msgs/Detection2DArray
"""
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from vision_msgs.msg import Detection2DArray


class PersonDetectorNode(Node):
    def __init__(self) -> None:
        super().__init__('person_detector')

        self.declare_parameter('camera_topic', '/camera/image_raw')
        self.declare_parameter('detections_topic', '/person_detector/detections')
        self.declare_parameter('model_path', '')
        self.declare_parameter('confidence_threshold', 0.5)

        camera_topic = self.get_parameter('camera_topic').value
        detections_topic = self.get_parameter('detections_topic').value

        self._detections_pub = self.create_publisher(
            Detection2DArray, detections_topic, 10
        )
        self._image_sub = self.create_subscription(
            Image, camera_topic, self._on_image, 10
        )

        self.get_logger().info(
            f'person_detector listening on "{camera_topic}", '
            f'publishing to "{detections_topic}"'
        )

    def _on_image(self, msg: Image) -> None:
        # YOLO-ONNX inference is implemented in Phase 4.
        raise NotImplementedError


def main(args=None) -> None:
    rclpy.init(args=args)
    node = PersonDetectorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
