"""ROS2 node: detects people in camera frames and publishes their bounding boxes.

Pipeline:
    sensor_msgs/Image --> YOLOv8n (ONNX Runtime) --> vision_msgs/Detection2DArray

Image decoding is done by hand instead of via cv_bridge, because cv_bridge's
compiled extension on this machine is built against NumPy 1.x and crashes
under the installed NumPy 2.x. Manual decoding of a ROS Image into a numpy
array is a handful of lines and avoids the dependency entirely.
"""
import cv2
import numpy as np
import onnxruntime as ort
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy
from sensor_msgs.msg import Image
from vision_msgs.msg import (
    BoundingBox2D,
    Detection2D,
    Detection2DArray,
    ObjectHypothesis,
    ObjectHypothesisWithPose,
)

# COCO class 0 is "person" -- the only class this project cares about.
PERSON_CLASS_INDEX = 0
MODEL_INPUT_SIZE = 320


def decode_image_msg(msg: Image) -> np.ndarray:
    """Converts a sensor_msgs/Image into an HxWx3 RGB uint8 array."""
    arr = np.frombuffer(msg.data, dtype=np.uint8)
    if msg.encoding == 'rgb8':
        return arr.reshape(msg.height, msg.width, 3)
    if msg.encoding == 'bgr8':
        bgr = arr.reshape(msg.height, msg.width, 3)
        return cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
    raise ValueError(f'Unsupported image encoding: {msg.encoding}')


def preprocess(image_rgb: np.ndarray) -> np.ndarray:
    """Resizes to the model's input size and returns an NCHW float32 tensor."""
    resized = cv2.resize(image_rgb, (MODEL_INPUT_SIZE, MODEL_INPUT_SIZE))
    normalized = resized.astype(np.float32) / 255.0
    chw = normalized.transpose(2, 0, 1)
    return chw[np.newaxis, ...]


def postprocess(output: np.ndarray, orig_width: int, orig_height: int,
                 confidence_threshold: float):
    """Parses YOLOv8's [1, 84, N] output into person boxes in original-image pixels.

    Returns a list of (cx, cy, w, h, score), scores already filtered and
    boxes already de-duplicated via NMS.
    """
    predictions = output[0].T  # (N, 84): columns 0:4 = box, 4:84 = class scores

    person_scores = predictions[:, 4 + PERSON_CLASS_INDEX]
    keep = person_scores > confidence_threshold
    if not np.any(keep):
        return []

    boxes_model_space = predictions[keep, :4]  # cx, cy, w, h in model (320x320) pixels
    scores = person_scores[keep]

    scale_x = orig_width / MODEL_INPUT_SIZE
    scale_y = orig_height / MODEL_INPUT_SIZE

    # cv2.dnn.NMSBoxes expects [x_top_left, y_top_left, w, h].
    nms_boxes = []
    for cx, cy, w, h in boxes_model_space:
        nms_boxes.append([
            (cx - w / 2) * scale_x,
            (cy - h / 2) * scale_y,
            w * scale_x,
            h * scale_y,
        ])

    indices = cv2.dnn.NMSBoxes(nms_boxes, scores.tolist(), confidence_threshold, 0.45)
    results = []
    for i in np.array(indices).flatten():
        x, y, w, h = nms_boxes[i]
        results.append((float(x + w / 2), float(y + h / 2), float(w), float(h), float(scores[i])))
    return results


class PersonDetectorNode(Node):
    def __init__(self) -> None:
        super().__init__('person_detector')

        self.declare_parameter('camera_topic', '/camera/image_raw')
        self.declare_parameter('detections_topic', '/person_detector/detections')
        self.declare_parameter('model_path', '')
        self.declare_parameter('confidence_threshold', 0.5)

        camera_topic = self.get_parameter('camera_topic').value
        detections_topic = self.get_parameter('detections_topic').value
        model_path = self.get_parameter('model_path').value
        self._confidence_threshold = self.get_parameter('confidence_threshold').value

        if not model_path:
            raise ValueError('The "model_path" parameter is required (path to yolov8n.onnx).')

        self._session = ort.InferenceSession(model_path, providers=['CPUExecutionProvider'])
        self._input_name = self._session.get_inputs()[0].name

        self._detections_pub = self.create_publisher(
            Detection2DArray, detections_topic, 10
        )
        # Inference is slower than the camera's publish rate. Keep only the
        # newest frame (depth=1, best effort) instead of queuing a growing
        # backlog of stale images -- we always want the most recent frame,
        # never an ever-increasing delay.
        image_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self._image_sub = self.create_subscription(
            Image, camera_topic, self._on_image, image_qos
        )

        self.get_logger().info(
            f'person_detector listening on "{camera_topic}", '
            f'publishing to "{detections_topic}", model "{model_path}"'
        )

    def _on_image(self, msg: Image) -> None:
        image_rgb = decode_image_msg(msg)
        tensor = preprocess(image_rgb)
        output = self._session.run(None, {self._input_name: tensor})[0]
        people = postprocess(output, msg.width, msg.height, self._confidence_threshold)

        detections = Detection2DArray()
        detections.header = msg.header
        for cx, cy, w, h, score in people:
            detection = Detection2D()
            detection.header = msg.header
            detection.bbox = BoundingBox2D()
            detection.bbox.center.position.x = cx
            detection.bbox.center.position.y = cy
            detection.bbox.size_x = w
            detection.bbox.size_y = h
            hypothesis = ObjectHypothesisWithPose()
            hypothesis.hypothesis = ObjectHypothesis(class_id='person', score=score)
            detection.results.append(hypothesis)
            detections.detections.append(detection)

        self._detections_pub.publish(detections)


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
