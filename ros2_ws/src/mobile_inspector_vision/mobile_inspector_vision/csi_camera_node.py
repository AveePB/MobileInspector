import queue
import threading

import cv2
import gi
import numpy as np

gi.require_version('Gst', '1.0')
gi.require_version('GstApp', '1.0')
from gi.repository import Gst  # noqa: E402

from cv_bridge import CvBridge
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image

# =====================================================================
# Camera Node Configuration (edit values directly here)
# =====================================================================
CONFIG = {
    'node_name': 'arducam_csi_node',
    'sensor_id': 0,
    'width': 1920,
    'height': 1080,
    'fps': 30,
    'topic_name': '/camera/image_raw',
    'frame_id': 'camera_optical_frame',
    'show_preview': False,
    'queue_size': 2,
    'qos_depth': 1,
    'qos_best_effort': True,
    'gstreamer_pipeline': (
        'nvarguscamerasrc sensor_id={sensor_id} ! '
        'video/x-raw(memory:NVMM), width={width}, height={height}, framerate={fps}/1 ! '
        'nvvidconv ! '
        'video/x-raw, format=BGRx ! '
        'appsink name=sink emit-signals=true max-buffers=1 drop=true'
    ),
}
# =====================================================================


class ArducamCsiNode(Node):
    def __init__(self, cfg: dict):
        super().__init__(cfg['node_name'])

        self.cfg = cfg
        self.frame_id = str(cfg['frame_id'])
        self.show_preview = bool(cfg['show_preview'])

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
        self.publisher_ = self.create_publisher(
            Image, str(cfg['topic_name']), qos_profile
        )
        self.bridge = CvBridge()

        self._stop_event = threading.Event()
        self.frame_queue: queue.Queue[np.ndarray] = queue.Queue(
            maxsize=max(1, int(cfg['queue_size']))
        )

        Gst.init(None)
        pipeline_str = cfg['gstreamer_pipeline'].format(
            sensor_id=int(cfg['sensor_id']),
            width=int(cfg['width']),
            height=int(cfg['height']),
            fps=int(cfg['fps']),
        )
        self.get_logger().info(f'Starting GStreamer pipeline: {pipeline_str}')

        self.pipeline = Gst.parse_launch(pipeline_str)
        appsink = self.pipeline.get_by_name('sink')
        if appsink is None:
            raise RuntimeError('Failed to retrieve GStreamer appsink element')

        appsink.connect('new-sample', self._on_new_sample)

        ret = self.pipeline.set_state(Gst.State.PLAYING)
        if ret == Gst.StateChangeReturn.FAILURE:
            raise RuntimeError('Failed to set GStreamer pipeline state to PLAYING')

        timer_period = 1.0 / max(int(cfg['fps']), 1)
        self.timer = self.create_timer(timer_period, self._publish_loop)
        self.get_logger().info(
            f"Arducam CSI node streaming {cfg['width']}x{cfg['height']}@{cfg['fps']}fps "
            f"on \"{cfg['topic_name']}\""
        )

    def _on_new_sample(self, sink):
        if self._stop_event.is_set():
            return Gst.FlowReturn.EOS

        sample = sink.emit('pull-sample')
        if not sample:
            return Gst.FlowReturn.ERROR

        buf = sample.get_buffer()
        caps = sample.get_caps()
        structure = caps.get_structure(0)
        width = structure.get_value('width')
        height = structure.get_value('height')

        success, map_info = buf.map(Gst.MapFlags.READ)
        if not success:
            return Gst.FlowReturn.ERROR

        try:
            frame_bgra = np.frombuffer(
                map_info.data, dtype=np.uint8
            ).reshape((height, width, 4)).copy()

            if not self.frame_queue.full():
                self.frame_queue.put_nowait(frame_bgra)
        except queue.Full:
            pass
        finally:
            buf.unmap(map_info)

        return Gst.FlowReturn.OK

    def _publish_loop(self):
        if self._stop_event.is_set():
            return

        try:
            frame_bgra = self.frame_queue.get_nowait()
        except queue.Empty:
            return

        frame_bgr = cv2.cvtColor(frame_bgra, cv2.COLOR_BGRA2BGR)

        msg = self.bridge.cv2_to_imgmsg(frame_bgr, encoding='bgr8')
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id
        self.publisher_.publish(msg)

        if self.show_preview:
            cv2.imshow('Jetson CSI Camera', frame_bgr)
            if cv2.waitKey(1) & 0xFF == ord('q'):
                self.get_logger().info('Preview closed by user ("q" pressed).')
                rclpy.shutdown()

    def cleanup(self):
        self._stop_event.set()
        if hasattr(self, 'timer') and self.timer is not None:
            self.timer.cancel()
        if hasattr(self, 'pipeline') and self.pipeline is not None:
            self.pipeline.set_state(Gst.State.NULL)
        if self.show_preview:
            cv2.destroyAllWindows()


def main(args=None):
    rclpy.init(args=args)
    node = ArducamCsiNode(CONFIG)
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