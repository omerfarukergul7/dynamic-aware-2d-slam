"""ROS2 node: removes LiDAR returns that fall inside a detected person's bbox.

Pipeline:
    vision_msgs/Detection2DArray + sensor_msgs/LaserScan
        --> project each bbox edge into a ray in the camera's optical frame
        --> transform that ray into the laser frame via TF (base_link's
            static camera_link/laser offsets, from atlas_robot_description)
        --> blank out scan ranges whose angle falls inside the resulting wedge
        --> sensor_msgs/LaserScan on /scan_filtered

Detections and scans arrive asynchronously at different rates (camera
~4-8 Hz after inference, LiDAR ~12.5 Hz). Rather than a hard synchronizer,
this node keeps the latest detections message and applies it to each new
scan as long as it isn't older than `max_detection_age_sec` -- simple and
good enough for this project's approximate, best-effort fusion.
"""
import math

import rclpy
import tf2_geometry_msgs  # noqa: F401  registers Vector3Stamped transform support
import tf2_ros
import yaml
from geometry_msgs.msg import Vector3Stamped
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from vision_msgs.msg import Detection2DArray


def normalize_angle(angle: float) -> float:
    """Wraps an angle into (-pi, pi]."""
    while angle > math.pi:
        angle -= 2 * math.pi
    while angle <= -math.pi:
        angle += 2 * math.pi
    return angle


def angle_within_wedge(angle: float, center: float, half_width: float) -> bool:
    """True if `angle` is within `half_width` of `center`, mod 2*pi.

    Expressing a wedge as (center, half_width) and comparing via the
    circular distance to `center` -- rather than a (lo, hi) pair compared
    with a plain `lo <= angle <= hi` -- sidesteps the +-pi wraparound
    entirely: there is no "which side is lo/hi" ambiguity to get backwards.
    """
    return abs(normalize_angle(angle - center)) <= half_width


def stamp_to_sec(stamp) -> float:
    return stamp.sec + stamp.nanosec * 1e-9


class ScanFusionNode(Node):
    def __init__(self) -> None:
        super().__init__('dynamic_scan_filter')

        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('detections_topic', '/person_detector/detections')
        self.declare_parameter('filtered_scan_topic', '/scan_filtered')
        self.declare_parameter('camera_info_path', '')
        self.declare_parameter('laser_frame', 'laser')
        self.declare_parameter('max_detection_age_sec', 0.5)
        self.declare_parameter('angle_margin_deg', 2.0)

        scan_topic = self.get_parameter('scan_topic').value
        detections_topic = self.get_parameter('detections_topic').value
        filtered_scan_topic = self.get_parameter('filtered_scan_topic').value
        camera_info_path = self.get_parameter('camera_info_path').value
        self._laser_frame = self.get_parameter('laser_frame').value
        self._max_detection_age = self.get_parameter('max_detection_age_sec').value
        self._angle_margin = math.radians(self.get_parameter('angle_margin_deg').value)

        if not camera_info_path:
            raise ValueError('The "camera_info_path" parameter is required.')
        with open(camera_info_path) as f:
            cam = yaml.safe_load(f)
        self._fx = cam['fx']
        self._cx = cam['cx']

        self._tf_buffer = tf2_ros.Buffer()
        self._tf_listener = tf2_ros.TransformListener(self._tf_buffer, self)

        self._latest_detections: Detection2DArray | None = None

        self._filtered_pub = self.create_publisher(LaserScan, filtered_scan_topic, 10)
        self._scan_sub = self.create_subscription(LaserScan, scan_topic, self._on_scan, 10)
        self._det_sub = self.create_subscription(
            Detection2DArray, detections_topic, self._on_detections, 10
        )

        self.get_logger().info(
            f'dynamic_scan_filter: "{scan_topic}" + "{detections_topic}" '
            f'-> "{filtered_scan_topic}" (fx={self._fx:.1f}, cx={self._cx:.1f})'
        )

    def _on_detections(self, msg: Detection2DArray) -> None:
        self._latest_detections = msg

    def _pixel_u_to_laser_angle(self, u: float, source_frame: str):
        """Projects a horizontal pixel column into an azimuth angle in the laser frame.

        Returns None if the TF lookup fails (e.g. frames not yet available).
        """
        ray = Vector3Stamped()
        ray.header.frame_id = source_frame
        ray.header.stamp = Time().to_msg()  # Time(0) -> "use latest available transform"
        ray.vector.x = (u - self._cx) / self._fx
        ray.vector.y = 0.0
        ray.vector.z = 1.0
        try:
            transformed = self._tf_buffer.transform(
                ray, self._laser_frame, timeout=Duration(seconds=0.1)
            )
        except tf2_ros.TransformException as exc:
            self.get_logger().warning(
                f'TF transform {source_frame} -> {self._laser_frame} failed: {exc}',
                throttle_duration_sec=5.0,
            )
            return None
        return math.atan2(transformed.vector.y, transformed.vector.x)

    def _blocked_angle_ranges(self, detections: Detection2DArray):
        """Returns a list of (center, half_width) wedges to blank out of the scan.

        angle_left/angle_right are the laser-frame azimuths of the bbox's two
        edges; the *true* bbox width is whichever of the two arcs between
        them is shorter (a person never spans more than ~180 degrees), found
        via the signed, wraparound-aware difference rather than plain min/max
        (which silently picks the wrong, long arc whenever the bbox straddles
        the +-pi boundary -- as it does here, since the laser's own zero
        heading points at the robot's rear while the camera points forward).
        """
        wedges = []
        source_frame = detections.header.frame_id
        for det in detections.detections:
            is_person = any(r.hypothesis.class_id == 'person' for r in det.results)
            if not is_person:
                continue
            u_left = det.bbox.center.position.x - det.bbox.size_x / 2
            u_right = det.bbox.center.position.x + det.bbox.size_x / 2
            angle_left = self._pixel_u_to_laser_angle(u_left, source_frame)
            angle_right = self._pixel_u_to_laser_angle(u_right, source_frame)
            if angle_left is None or angle_right is None:
                continue
            diff = normalize_angle(angle_right - angle_left)
            center = normalize_angle(angle_left + diff / 2)
            half_width = abs(diff) / 2 + self._angle_margin
            wedges.append((center, half_width))
        return wedges

    def _on_scan(self, msg: LaserScan) -> None:
        filtered = LaserScan()
        filtered.header = msg.header
        filtered.angle_min = msg.angle_min
        filtered.angle_max = msg.angle_max
        filtered.angle_increment = msg.angle_increment
        filtered.time_increment = msg.time_increment
        filtered.scan_time = msg.scan_time
        filtered.range_min = msg.range_min
        filtered.range_max = msg.range_max
        filtered.intensities = msg.intensities

        ranges = list(msg.ranges)

        detections = self._latest_detections
        detection_is_fresh = (
            detections is not None
            and abs(stamp_to_sec(msg.header.stamp) - stamp_to_sec(detections.header.stamp))
            <= self._max_detection_age
        )
        if detection_is_fresh:
            wedges = self._blocked_angle_ranges(detections)
            for i in range(len(ranges)):
                angle = msg.angle_min + i * msg.angle_increment
                if any(angle_within_wedge(angle, c, hw) for c, hw in wedges):
                    ranges[i] = math.inf

        filtered.ranges = ranges
        self._filtered_pub.publish(filtered)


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
