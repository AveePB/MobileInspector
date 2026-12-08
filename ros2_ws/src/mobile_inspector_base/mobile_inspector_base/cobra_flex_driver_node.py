"""Lean ROS 2 driver for the Cobra Flex base.

Subscribes:
    cmd_vel                       geometry_msgs/Twist     velocity command
    base/front_light              std_msgs/UInt8          IO1 brightness 0-255
    base/aux_light                std_msgs/UInt8          IO2 brightness 0-255
    base/display/line_0..3        std_msgs/String         OLED text lines
Publishes:
    wheel/odometry                nav_msgs/Odometry       encoder odometry, input for the fusion node
    battery_state                 sensor_msgs/BatteryState
    TF  odom -> base_footprint    (optional, `publish_tf`; turn off when the fusion node publishes it)

wheel/odometry contract (for the node that fuses encoders + IMU + LiDAR):
    * stamps are smoothed (alpha-beta filter) and never in the future
    * twist is expressed in the base frame: vx forward, vy = 0 (non-holonomic), wz yaw rate
    * velocities are windowed estimates; exactly 0 with a tiny covariance when standing still
    * covariances model skid-steer slip: vx is trustworthy, wz and vy are not (use the IMU gyro),
      pose covariance grows with distance and rotation
"""
import math
import socket
import time
from dataclasses import fields

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from geometry_msgs.msg import Twist, TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import BatteryState
from std_msgs.msg import String, UInt8
from tf2_ros import TransformBroadcaster

from . import protocol
from .odometry import NoiseModel, WheelOdometry
from .serial_link import SerialLink
from .timing import StampFilter


def primary_ip() -> str:
    """IP of the default route interface (no packet is actually sent)."""
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.connect(('10.255.255.255', 1))
        return s.getsockname()[0]
    except OSError:
        return 'N/A'
    finally:
        s.close()


class CobraFlexDriver(Node):
    def __init__(self):
        super().__init__('cobra_flex_driver')

        # --- parameters -----------------------------------------------------
        self.declare_parameter('serial_port', '/dev/serial/by-id/usb-1a86_USB_Single_Serial_5971081767-if00')
        self.declare_parameter('baud_rate', 115200)
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_footprint')
        self.declare_parameter('publish_tf', True)
        # encoder processing
        self.declare_parameter('track_width', 0.178)        # [m] calibrate by turning 360 deg
        self.declare_parameter('odom_unit_to_m', 0.01)      # odl/odr unit -> m
        self.declare_parameter('odom_cumulative', True)     # False if odl/odr are per-frame deltas
        self.declare_parameter('scale_left', 1.0)           # per-wheel distance calibration
        self.declare_parameter('scale_right', 1.0)
        self.declare_parameter('filter_stamps', True)       # smooth frame arrival times
        self.declare_parameter('velocity_window', 0.25)     # [s] velocity estimation window
        self.declare_parameter('stationary_window', 0.30)   # [s] no wheel motion -> standing still
        for f in fields(NoiseModel):
            self.declare_parameter(f'noise.{f.name}', f.default)
        # velocity command
        self.declare_parameter('max_linear', 1.0)           # [m/s]  safety clamp
        self.declare_parameter('max_angular', 3.0)          # [rad/s]
        self.declare_parameter('min_angular', 0.0)          # official driver uses 0.2 for in-place turns
        self.declare_parameter('cmd_timeout', 0.5)          # [s] no cmd_vel -> stop
        self.declare_parameter('control_rate', 20.0)        # [Hz]
        self.declare_parameter('zero_repeats', 5)           # zero commands sent after motion stops
        # battery
        self.declare_parameter('battery_full_v', 16.8)
        self.declare_parameter('battery_empty_v', 12.0)
        self.declare_parameter('battery_warn_v', 13.2)
        # display (-1 disables the automatic line)
        self.declare_parameter('display_ip_line', 0)
        self.declare_parameter('display_battery_line', 2)

        gp = self.get_parameter
        self.odom_frame = gp('odom_frame').value
        self.base_frame = gp('base_frame').value
        self.publish_tf = gp('publish_tf').value
        self.filter_stamps = gp('filter_stamps').value
        self.max_lin = gp('max_linear').value
        self.max_ang = gp('max_angular').value
        self.min_ang = gp('min_angular').value
        self.cmd_timeout = gp('cmd_timeout').value
        self.zero_limit = gp('zero_repeats').value
        self.v_full = gp('battery_full_v').value
        self.v_empty = gp('battery_empty_v').value
        self.v_warn = gp('battery_warn_v').value
        self.ip_line = gp('display_ip_line').value
        self.batt_line = gp('display_battery_line').value

        # --- state ------------------------------------------------------------
        noise = NoiseModel(**{f.name: gp(f'noise.{f.name}').value for f in fields(NoiseModel)})
        self.odom = WheelOdometry(
            track_width=gp('track_width').value,
            unit_to_m=gp('odom_unit_to_m').value,
            scale_left=gp('scale_left').value,
            scale_right=gp('scale_right').value,
            cumulative=gp('odom_cumulative').value,
            velocity_window=gp('velocity_window').value,
            stationary_window=gp('stationary_window').value,
            noise=noise)
        self.stamper = StampFilter()
        self.frames = 0
        self._first_frame_t = None
        self._logged_rate = False
        self._logged_resolution = False

        self.target = (0.0, 0.0)
        self.last_cmd = 0.0                 # monotonic time of the last cmd_vel
        self.zero_count = 0
        self.lights = [0, 0]
        self.display = {}                   # line -> desired text
        self.display_sent = {}              # line -> text last written to the OLED
        self.voltage = 0.0
        self._last_batt_pub = 0.0

        # --- ROS interfaces ----------------------------------------------------
        self.odom_pub = self.create_publisher(Odometry, 'wheel/odometry', 20)
        self.batt_pub = self.create_publisher(BatteryState, 'battery_state', 5)
        self.tf_br = TransformBroadcaster(self)

        self.create_subscription(Twist, 'cmd_vel', self.cmd_vel_cb, 10)
        self.create_subscription(UInt8, 'base/front_light', lambda m: self.set_light(0, m.data), 10)
        self.create_subscription(UInt8, 'base/aux_light', lambda m: self.set_light(1, m.data), 10)
        for line in range(protocol.OLED_LINES):
            self.create_subscription(String, f'base/display/line_{line}',
                                     lambda m, i=line: self.set_display(i, m.data), 10)

        self.link = SerialLink(gp('serial_port').value, gp('baud_rate').value,
                               on_frame=self.on_frame, on_open=self.on_open, log=self.get_logger())
        self.create_timer(1.0 / gp('control_rate').value, self.control_tick)
        self.create_timer(0.5, self.status_tick)
        self.link.start()

    # ---- serial events ------------------------------------------------------
    def on_open(self):
        """Called by the link thread after every (re)connect."""
        self.link.send(protocol.cmd_feedback_stream(True))
        self.link.send(protocol.cmd_lights(*self.lights))   # restore light state
        self.display_sent.clear()                            # force OLED refresh
        self.zero_count = 0

    def on_frame(self, d: dict):
        """Feedback frame (link thread): update odometry and battery."""
        arrival = time.monotonic()
        if self._first_frame_t is None:
            self._first_frame_t = arrival
        self.frames += 1

        t = self.stamper.update(arrival) if self.filter_stamps else arrival
        if self.odom.update(float(d['odl']), float(d['odr']), t):
            self.publish_odom(age=arrival - t)

        self.voltage = float(d['v']) / 100.0
        if arrival - self._last_batt_pub >= 1.0:
            self._last_batt_pub = arrival
            self.publish_battery()

    # ---- ROS callbacks ------------------------------------------------------
    def cmd_vel_cb(self, msg: Twist):
        x = max(-self.max_lin, min(self.max_lin, msg.linear.x))
        z = max(-self.max_ang, min(self.max_ang, msg.angular.z))
        if x == 0.0 and 0.0 < abs(z) < self.min_ang:        # overcome skid-steer friction
            z = math.copysign(self.min_ang, z)
        self.target = (x, z)
        self.last_cmd = time.monotonic()

    def set_light(self, index: int, value: int):
        self.lights[index] = max(0, min(255, int(value)))
        self.link.send(protocol.cmd_lights(*self.lights))

    def set_display(self, line: int, text: str):
        self.display[line] = text

    # ---- periodic ------------------------------------------------------------
    def control_tick(self):
        """Stream the velocity command; stop if cmd_vel goes silent."""
        x, z = self.target
        if time.monotonic() - self.last_cmd > self.cmd_timeout:
            x, z = 0.0, 0.0
        if x == 0.0 and z == 0.0:
            if self.zero_count >= self.zero_limit:
                return
            self.zero_count += 1
        else:
            self.zero_count = 0
        self.link.send(protocol.cmd_velocity(x, z))

    def status_tick(self):
        # automatic OLED lines
        if self.ip_line >= 0:
            self.display[self.ip_line] = f'IP:{primary_ip()}'
        if self.batt_line >= 0 and self.voltage > 0.0:
            self.display[self.batt_line] = f'V:{self.voltage:.2f}'
        for line, text in self.display.items():
            if self.display_sent.get(line) != text and self.link.send(protocol.cmd_display(line, text)):
                self.display_sent[line] = text

        # link health
        if not self.link.connected:
            self.get_logger().warning('no serial connection to the base', throttle_duration_sec=5.0)
        elif time.monotonic() - self.link.last_rx > 1.0:
            self.get_logger().warning('no feedback from the base for >1 s', throttle_duration_sec=5.0)
        if 0.1 < self.voltage < self.v_warn:
            self.get_logger().warning(f'low battery: {self.voltage:.2f} V', throttle_duration_sec=30.0)

        # one-shot diagnostics that help to tune the odometry
        if not self._logged_rate and self.frames >= 100:
            self._logged_rate = True
            elapsed = time.monotonic() - self._first_frame_t
            self.get_logger().info(f'feedback rate ~ {(self.frames - 1) / elapsed:.1f} Hz')
        if not self._logged_resolution and self.odom.min_step_m != math.inf:
            self._logged_resolution = True
            self.get_logger().info(f'encoder resolution ~ {self.odom.min_step_m * 1000.0:.1f} mm '
                                   f'(velocity window {self.odom.vwin:.2f} s)')

    # ---- publishing -----------------------------------------------------------
    def stamp_msg(self, age: float):
        """ROS time of `age` seconds ago (the filtered stamp lags the arrival time)."""
        now = self.get_clock().now()
        age_ns = int(max(age, 0.0) * 1e9)
        if age_ns > now.nanoseconds:
            age_ns = 0
        return Time(nanoseconds=now.nanoseconds - age_ns, clock_type=now.clock_type).to_msg()

    def publish_odom(self, age: float):
        stamp = self.stamp_msg(age)
        o = self.odom
        qz, qw = math.sin(o.yaw / 2.0), math.cos(o.yaw / 2.0)

        msg = Odometry()
        msg.header.stamp = stamp
        msg.header.frame_id = self.odom_frame
        msg.child_frame_id = self.base_frame
        msg.pose.pose.position.x = o.x
        msg.pose.pose.position.y = o.y
        msg.pose.pose.orientation.z = qz
        msg.pose.pose.orientation.w = qw
        msg.pose.covariance = o.pose_covariance()
        msg.twist.twist.linear.x = o.v
        msg.twist.twist.linear.y = 0.0
        msg.twist.twist.angular.z = o.w
        msg.twist.covariance = o.twist_covariance()
        self.odom_pub.publish(msg)

        if self.publish_tf:
            t = TransformStamped()
            t.header.stamp = stamp
            t.header.frame_id = self.odom_frame
            t.child_frame_id = self.base_frame
            t.transform.translation.x = o.x
            t.transform.translation.y = o.y
            t.transform.rotation.z = qz
            t.transform.rotation.w = qw
            self.tf_br.sendTransform(t)

    def publish_battery(self):
        msg = BatteryState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.voltage = self.voltage
        span = self.v_full - self.v_empty
        msg.percentage = max(0.0, min(1.0, (self.voltage - self.v_empty) / span)) if span > 0 else math.nan
        msg.present = True
        msg.power_supply_status = BatteryState.POWER_SUPPLY_STATUS_UNKNOWN
        msg.power_supply_technology = BatteryState.POWER_SUPPLY_TECHNOLOGY_UNKNOWN
        self.batt_pub.publish(msg)

    # ---- shutdown ---------------------------------------------------------------
    def shutdown(self):
        for _ in range(3):
            self.link.send(protocol.cmd_velocity(0.0, 0.0))
        self.link.stop()


def main(args=None):
    rclpy.init(args=args)
    node = CobraFlexDriver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
