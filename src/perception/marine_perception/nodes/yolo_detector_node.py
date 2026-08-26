# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Optional Ultralytics detector wrapped by standard ROS messages."""

from pathlib import Path

from cv_bridge import CvBridge
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from vision_msgs.msg import Detection2D
from vision_msgs.msg import Detection2DArray
from vision_msgs.msg import ObjectHypothesisWithPose


class YoloDetectorNode(Node):
    """Publish image detections while keeping YOLO an optional dependency."""

    def __init__(self) -> None:
        super().__init__('yolo_detector')
        self.declare_parameter('image_topic', 'camera/image_raw')
        self.declare_parameter('detections_topic', 'detections')
        self.declare_parameter('annotated_topic', 'debug/yolo_image')
        self.declare_parameter('model_path', '')
        self.declare_parameter('device', 'auto')
        self.declare_parameter('confidence', 0.25)
        self.declare_parameter('image_size', 640)

        self.image_topic = str(self.get_parameter('image_topic').value)
        detections_topic = str(
            self.get_parameter('detections_topic').value
        )
        annotated_topic = str(self.get_parameter('annotated_topic').value)
        self.confidence = float(self.get_parameter('confidence').value)
        self.image_size = int(self.get_parameter('image_size').value)
        self.bridge = CvBridge()
        self.model, self.device = self._load_model()

        self.detections_publisher = self.create_publisher(
            Detection2DArray,
            detections_topic,
            10,
        )
        self.annotated_publisher = self.create_publisher(
            Image,
            annotated_topic,
            qos_profile_sensor_data,
        )
        self.subscription = self.create_subscription(
            Image,
            self.image_topic,
            self._image_callback,
            qos_profile_sensor_data,
        )
        self.frame_count = 0
        self.get_logger().info(
            f'YOLO input={self.image_topic}, output={detections_topic}'
        )

    def _load_model(self):
        try:
            import torch
            from ultralytics import YOLO
        except ImportError as error:
            raise RuntimeError(
                'YOLO requires optional torch and ultralytics packages'
            ) from error

        model_path = Path(
            str(self.get_parameter('model_path').value)
        ).expanduser()
        if not model_path.is_file():
            raise RuntimeError(
                f'YOLO model_path does not exist: {model_path}'
            )
        requested = str(self.get_parameter('device').value).strip().lower()
        if requested == 'auto':
            device = 0 if torch.cuda.is_available() else 'cpu'
        elif requested in ('cuda', 'cuda:0', '0'):
            device = 0 if torch.cuda.is_available() else 'cpu'
        else:
            device = requested
        self.get_logger().info(f'Loading {model_path} on {device}')
        return YOLO(str(model_path)), device

    def _image_callback(self, image_message: Image) -> None:
        try:
            image = self.bridge.imgmsg_to_cv2(
                image_message,
                desired_encoding='bgr8',
            )
            result = self.model.predict(
                source=image,
                imgsz=self.image_size,
                conf=self.confidence,
                device=self.device,
                verbose=False,
            )[0]
            detections = Detection2DArray()
            detections.header = image_message.header
            for index, box in enumerate(result.boxes):
                x1, y1, x2, y2 = box.xyxy[0].cpu().tolist()
                class_number = int(box.cls[0].item())
                detection = Detection2D()
                detection.header = image_message.header
                detection.id = str(index)
                detection.bbox.center.position.x = (x1 + x2) * 0.5
                detection.bbox.center.position.y = (y1 + y2) * 0.5
                detection.bbox.size_x = x2 - x1
                detection.bbox.size_y = y2 - y1
                hypothesis = ObjectHypothesisWithPose()
                hypothesis.hypothesis.class_id = str(
                    result.names[class_number]
                )
                hypothesis.hypothesis.score = float(box.conf[0].item())
                hypothesis.pose.pose.orientation.w = 1.0
                detection.results.append(hypothesis)
                detections.detections.append(detection)
            self.detections_publisher.publish(detections)

            annotated = self.bridge.cv2_to_imgmsg(
                result.plot(),
                encoding='bgr8',
            )
            annotated.header = image_message.header
            self.annotated_publisher.publish(annotated)
            self.frame_count += 1
            if self.frame_count == 1 or self.frame_count % 30 == 0:
                self.get_logger().info(
                    f'frame={self.frame_count}, '
                    f'detections={len(detections.detections)}'
                )
        except Exception as error:
            self.get_logger().error(f'YOLO inference failed: {error}')


def main(args=None) -> None:
    """Run the YOLO detector node."""
    rclpy.init(args=args)
    node = YoloDetectorNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
