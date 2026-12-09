import json
import threading

import cv2
from cv_bridge import CvBridge
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import String
from std_srvs.srv import SetBool
from ultralytics import YOLO

# =====================================================================
# YOLO Detector Node Configuration (edit values directly here)
# =====================================================================
CONFIG = {
    'node_name': 'yolo_detector_node',
    'input_topic': '/camera/image_raw',
    'annotated_topic': '/yolo/image_annotated',
    'detections_topic': '/yolo/detections_json',
    'enable_service': '~/set_enabled',
    'enabled': True,                              # Enabled by default; toggle via SetBool service
    'model_path': '/home/robotai/AI_Models/yolov8n.pt',                   # Default YOLOv8n; swap to custom .pt later
    'device': 'cuda:0',                           # 'cuda:0' or 'cpu'
    'imgsz': 640,                                 # Inference resolution (multiple of 32)
    'conf': 0.45,                                 # Confidence threshold
    'iou': 0.45,                                  # NMS IoU threshold
    'classes': None,                              # e.g. [0, 2] or None for all classes
    'publish_annotated': True,
    'publish_detections_json': True,
    'show_preview': False,
    'qos_depth': 1,
    'qos_best_effort': True,
}
# =====================================================================


class YoloDetectorNode(Node):
    def __init__(self, cfg: dict):
        super().__init__(cfg['node_name'])

        self.cfg = cfg
        self.show_preview = bool(cfg['show_preview'])
        self.publish_annotated = bool(cfg['publish_annotated'])
        self.publish_detections_json = bool(cfg['publish_detections_json'])

        self.get_logger().info(f"Loading YOLO model from: {cfg['model_path']}")
        self.model = YOLO(str(cfg['model_path']))
        self.bridge = CvBridge()

        self._lock = threading.Lock()
        self._enabled = bool(cfg.get('enabled', True))
        self._latest_msg: Image | None = None
        self._stop_event = threading.Event()
        self._preview_open = False

        reliability = (
            ReliabilityPolicy.BEST_EFFORT
            if cfg['qos_best_effort']
            else ReliabilityPolicy.RELIABLE
        )
        qos_profile = QoSProfile(
            reliability=reliability,
            history=HistoryPolicy.KEEP_LAST,
            depth=max(1, int(cfg['qos_depth'])),
        )

        self.subscription = self.create_subscription(
            Image,
            str(cfg['input_topic']),
            self._on_image,
            qos_profile,
        )

        self.annotated_pub = (
            self.create_publisher(Image, str(cfg['annotated_topic']), qos_profile)
            if self.publish_annotated
            else None
        )
        self.detections_pub = (
            self.create_publisher(String, str(cfg['detections_topic']), qos_profile)
            if self.publish_detections_json
            else None
        )

        self.enable_srv = self.create_service(
            SetBool,
            str(cfg['enable_service']),
            self._on_set_enabled,
        )

        self._worker = threading.Thread(target=self._inference_loop, daemon=True)
        self._worker.start()

        self.get_logger().info(
            f"YOLO node listening on \"{cfg['input_topic']}\" using {cfg['device']} "
            f"(enabled={self._enabled}, service={self.enable_srv.srv_name})"
        )

    def _is_enabled(self) -> bool:
        with self._lock:
            return self._enabled

    def _on_set_enabled(self, request: SetBool.Request, response: SetBool.Response):
        target_state = bool(request.data)
        with self._lock:
            self._enabled = target_state
            if not target_state:
                # Drop any buffered frame so stale detections aren't emitted later
                self._latest_msg = None

        if not target_state and self.show_preview and self._preview_open:
            cv2.destroyAllWindows()
            self._preview_open = False

        state_label = 'ENABLED' if target_state else 'DISABLED'
        self.get_logger().info(f'YOLO detection {state_label} via service.')
        response.success = True
        response.message = f'YOLO detection {state_label.lower()}.'
        return response

    def _on_image(self, msg: Image):
        with self._lock:
            if not self._enabled:
                return
            self._latest_msg = msg

    def _inference_loop(self):
        while not self._stop_event.is_set():
            if not self._is_enabled():
                self._stop_event.wait(timeout=0.05)
                continue

            msg = None
            with self._lock:
                if self._enabled and self._latest_msg is not None:
                    msg = self._latest_msg
                    self._latest_msg = None

            if msg is None:
                self._stop_event.wait(timeout=0.005)
                continue

            frame_bgr = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')

            results = self.model.predict(
                source=frame_bgr,
                device=self.cfg['device'],
                imgsz=int(self.cfg['imgsz']),
                conf=float(self.cfg['conf']),
                iou=float(self.cfg['iou']),
                classes=self.cfg['classes'],
                verbose=False,
            )
            result = results[0]

            # Re-check enabled state in case it was turned off while predict() ran
            if not self._is_enabled():
                continue

            if self.detections_pub is not None:
                detections = []
                names = result.names or self.model.names
                if result.boxes is not None:
                    for box in result.boxes:
                        cls_id = int(box.cls[0].item())
                        x1, y1, x2, y2 = [float(v) for v in box.xyxy[0].tolist()]
                        detections.append({
                            'class_id': cls_id,
                            'class_name': names.get(cls_id, str(cls_id)),
                            'confidence': round(float(box.conf[0].item()), 4),
                            'bbox_xyxy': [x1, y1, x2, y2],
                        })

                det_msg = String()
                det_msg.data = json.dumps({
                    'stamp': {
                        'sec': int(msg.header.stamp.sec),
                        'nanosec': int(msg.header.stamp.nanosec),
                    },
                    'frame_id': msg.header.frame_id,
                    'detections': detections,
                })
                self.detections_pub.publish(det_msg)

            annotated_frame = None
            if self.annotated_pub is not None or self.show_preview:
                annotated_frame = result.plot()

            if self.annotated_pub is not None and annotated_frame is not None:
                out_msg = self.bridge.cv2_to_imgmsg(annotated_frame, encoding='bgr8')
                out_msg.header = msg.header
                self.annotated_pub.publish(out_msg)

            if self.show_preview and annotated_frame is not None:
                self._preview_open = True
                cv2.imshow('Jetson CSI Camera + YOLO', annotated_frame)
                if cv2.waitKey(1) & 0xFF == ord('q'):
                    self.get_logger().info('Preview closed by user ("q" pressed).')
                    rclpy.shutdown()
                    break

    def cleanup(self):
        self._stop_event.set()
        if hasattr(self, '_worker') and self._worker.is_alive():
            self._worker.join(timeout=2.0)
        if self.show_preview:
            cv2.destroyAllWindows()


def main(args=None):
    rclpy.init(args=args)
    node = YoloDetectorNode(CONFIG)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.cleanup()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()