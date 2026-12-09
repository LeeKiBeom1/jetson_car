import math
from pathlib import Path

import cv2
import message_filters
import numpy as np
import rclpy
import torch
from cv_bridge import CvBridge, CvBridgeError
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image
from ultralytics import YOLO
from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose


def sample_depth_m(
    depth_image: np.ndarray, encoding: str, center_x: float, center_y: float
) -> float | None:
    if encoding not in ("16UC1", "32FC1"):
        raise ValueError(f"Unsupported depth encoding: {encoding}")

    x = int(round(center_x))
    y = int(round(center_y))
    height, width = depth_image.shape[:2]
    x_min = max(0, x - 2)
    x_max = min(width, x + 3)
    y_min = max(0, y - 2)
    y_max = min(height, y + 3)
    region = depth_image[y_min:y_max, x_min:x_max]

    if encoding == "16UC1":
        valid_depths = region[region > 0].astype(np.float32) / 1000.0
    else:
        values = region.astype(np.float32, copy=False)
        valid_depths = values[np.isfinite(values) & (values > 0)]

    if valid_depths.size == 0:
        return None
    return float(np.median(valid_depths))


class YoloPerceptionNode(Node):
    def __init__(self) -> None:
        super().__init__("yolo_perception")

        self.declare_parameter("image_topic", "/camera/camera/color/image_raw")
        self.declare_parameter(
            "depth_topic", "/camera/camera/aligned_depth_to_color/image_raw"
        )
        self.declare_parameter(
            "camera_info_topic", "/camera/camera/aligned_depth_to_color/camera_info"
        )
        self.declare_parameter(
            "model_path", str(Path.home() / "yolo_venv" / "yolo11n.pt")
        )
        self.declare_parameter("confidence_threshold", 0.25)
        self.declare_parameter("device", "0")
        self.declare_parameter("sync_slop", 0.1)
        self.declare_parameter("annotated_image_topic", "/perception/annotated_image")
        self.declare_parameter("detections_topic", "/perception/detections")

        image_topic = str(self.get_parameter("image_topic").value)
        depth_topic = str(self.get_parameter("depth_topic").value)
        camera_info_topic = str(self.get_parameter("camera_info_topic").value)
        model_path = Path(str(self.get_parameter("model_path").value)).expanduser()
        self.confidence_threshold = float(
            self.get_parameter("confidence_threshold").value
        )
        self.device = str(self.get_parameter("device").value)
        sync_slop = float(self.get_parameter("sync_slop").value)
        annotated_image_topic = str(
            self.get_parameter("annotated_image_topic").value
        )
        detections_topic = str(self.get_parameter("detections_topic").value)

        if not 0.0 <= self.confidence_threshold <= 1.0:
            raise ValueError("confidence_threshold must be between 0.0 and 1.0")
        if sync_slop <= 0.0:
            raise ValueError("sync_slop must be greater than 0.0")
        if not model_path.is_file():
            raise FileNotFoundError(f"YOLO model file does not exist: {model_path}")
        if self.device != "cpu" and not torch.cuda.is_available():
            raise RuntimeError(
                "CUDA was requested, but torch.cuda.is_available() is false"
            )

        self.bridge = CvBridge()
        self.model = YOLO(str(model_path))
        self.intrinsics: tuple[float, float, float, float] | None = None
        self._warned_missing_camera_info = False
        self._reported_depth_encodings: set[str] = set()

        image_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.image_publisher = self.create_publisher(
            Image, annotated_image_topic, image_qos
        )
        self.detections_publisher = self.create_publisher(
            Detection2DArray, detections_topic, 10
        )
        self.camera_info_subscription = self.create_subscription(
            CameraInfo, camera_info_topic, self.camera_info_callback, 10
        )
        self.color_subscriber = message_filters.Subscriber(
            self, Image, image_topic, qos_profile=image_qos
        )
        self.depth_subscriber = message_filters.Subscriber(
            self, Image, depth_topic, qos_profile=image_qos
        )
        self.image_synchronizer = message_filters.ApproximateTimeSynchronizer(
            [self.color_subscriber, self.depth_subscriber],
            queue_size=5,
            slop=sync_slop,
        )
        self.image_synchronizer.registerCallback(self.image_callback)

        self.get_logger().info(
            f"Loaded {model_path} on {self.device}; synchronizing "
            f"{image_topic} with {depth_topic} and publishing "
            f"{annotated_image_topic}, {detections_topic}"
        )

    def camera_info_callback(self, message: CameraInfo) -> None:
        fx = float(message.k[0])
        fy = float(message.k[4])
        if fx <= 0.0 or fy <= 0.0:
            self.get_logger().error("Camera info contains invalid focal lengths")
            return
        self.intrinsics = (fx, fy, float(message.k[2]), float(message.k[5]))

    def image_callback(self, image_message: Image, depth_message: Image) -> None:
        try:
            image = self.bridge.imgmsg_to_cv2(
                image_message, desired_encoding="bgr8"
            )
            depth_image = self.bridge.imgmsg_to_cv2(
                depth_message, desired_encoding="passthrough"
            )
        except CvBridgeError as error:
            self.get_logger().error(f"Could not convert camera frame: {error}")
            return

        if depth_message.encoding not in ("16UC1", "32FC1"):
            if depth_message.encoding not in self._reported_depth_encodings:
                self.get_logger().error(
                    f"Unsupported depth encoding: {depth_message.encoding}"
                )
                self._reported_depth_encodings.add(depth_message.encoding)
            return
        if depth_image.shape[:2] != image.shape[:2]:
            self.get_logger().error(
                "Color and aligned depth image dimensions do not match"
            )
            return
        if self.intrinsics is None and not self._warned_missing_camera_info:
            self.get_logger().warning(
                "Waiting for aligned depth camera info; 3D positions are unavailable"
            )
            self._warned_missing_camera_info = True

        results = self.model.predict(
            source=image,
            conf=self.confidence_threshold,
            device=self.device,
            verbose=False,
        )
        result = results[0]

        detections_message = Detection2DArray()
        detections_message.header = image_message.header
        annotated = result.plot(labels=False)
        if result.boxes is not None:
            for box in result.boxes:
                coordinates = box.xyxy[0].tolist()
                x_min, y_min, x_max, y_max = coordinates
                class_index = int(box.cls[0].item())
                confidence = float(box.conf[0].item())
                class_name = str(result.names[class_index])
                center_x = (x_min + x_max) / 2.0
                center_y = (y_min + y_max) / 2.0
                depth_m = sample_depth_m(
                    depth_image, depth_message.encoding, center_x, center_y
                )

                detection = Detection2D()
                detection.header = image_message.header
                detection.bbox.center.position.x = center_x
                detection.bbox.center.position.y = center_y
                detection.bbox.size_x = x_max - x_min
                detection.bbox.size_y = y_max - y_min

                hypothesis = ObjectHypothesisWithPose()
                hypothesis.hypothesis.class_id = class_name
                hypothesis.hypothesis.score = confidence
                distance_label = ""
                if depth_m is not None and self.intrinsics is not None:
                    fx, fy, cx, cy = self.intrinsics
                    position_x = (center_x - cx) * depth_m / fx
                    position_y = (center_y - cy) * depth_m / fy
                    hypothesis.pose.pose.position.x = position_x
                    hypothesis.pose.pose.position.y = position_y
                    hypothesis.pose.pose.position.z = depth_m
                    distance_m = math.sqrt(
                        position_x**2 + position_y**2 + depth_m**2
                    )
                    distance_label = f" {distance_m:.2f}m"

                detection.results.append(hypothesis)
                detections_message.detections.append(detection)
                cv2.putText(
                    annotated,
                    f"{class_name} {confidence:.2f}{distance_label}",
                    (max(0, int(x_min)), max(18, int(y_min) - 6)),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.5,
                    (255, 255, 255),
                    2,
                    cv2.LINE_AA,
                )

        annotated_image = self.bridge.cv2_to_imgmsg(annotated, encoding="bgr8")
        annotated_image.header = image_message.header

        self.detections_publisher.publish(detections_message)
        self.image_publisher.publish(annotated_image)


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = YoloPerceptionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
