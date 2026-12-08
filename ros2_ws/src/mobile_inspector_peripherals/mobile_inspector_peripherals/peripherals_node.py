"""ROS 2 node for the peripherals controller (ESP32-S3: IMU, ToF, Geiger, gripper servos).

Nothing is polled by default: every measurement or movement happens only when a service is called.

Services (relative to the node namespace, node name `peripherals`):
    peripherals/status             std_srvs/Trigger        controller state as JSON
    peripherals/imu_read           mobile_inspector_msgs/ImuRead
    peripherals/imu_calibrate      std_srvs/Trigger        robot must stand still
    peripherals/imu_stream         std_srvs/SetBool        opt-in: poll the IMU and publish imu/data_raw
    peripherals/tof_read           mobile_inspector_msgs/TofRead        (upper half of the zones by default)
    peripherals/tof_reinit         std_srvs/Trigger
    peripherals/geiger_measure     mobile_inspector_msgs/GeigerMeasure  (returns when the counting is over)
    peripherals/gripper_angle      mobile_inspector_msgs/GripperAngle
    peripherals/gripper_tightness  mobile_inspector_msgs/GripperTightness
    peripherals/gripper_release    mobile_inspector_msgs/GripperRelease
Publishes (only while imu_stream is on):
    imu/data_raw                   sensor_msgs/Imu
"""
import json
import math

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Imu
from std_srvs.srv import SetBool, Trigger

from mobile_inspector_msgs.srv import (GeigerMeasure, GripperAngle, GripperRelease,
                                       GripperTightness, ImuRead, TofRead)

from .link import DeviceError, LinkError, PeripheralsLink
from .processing import DEFAULT_VALID_STATUSES, describe_error, geiger_uncertainty, process_tof

# --- node configuration (edit here instead of launch/YAML) -------------------
SERIAL_PORT = '/dev/serial/by-id/usb-Espressif_USB_JTAG_serial_debug_unit_D0:CF:13:2F:68:EC-if00'
BAUD_RATE = 115200
REQUEST_TIMEOUT_S = 2.0        # default wait for a reply [s]

IMU_FRAME = 'peripherals_imu_link'
IMU_GYRO_STDDEV = 0.005        # [rad/s] per reading (placeholder)
IMU_ACCEL_STDDEV = 0.05        # [m/s^2] per reading (placeholder)
IMU_STREAM_HZ = 50.0
IMU_STREAM_DEFAULT = True      # start streaming imu/data_raw automatically once ready
IMU_PERIOD_S = 0.005           # the controller samples the IMU at 200 Hz

TOF_FRAME = 'tof_link'
TOF_ROWS = 'all'             # 'upper' | 'lower' | 'all'
TOF_VALID_STATUSES = list(DEFAULT_VALID_STATUSES)

GEIGER_CPM_PER_USVH = 153.8    # same constant as in the firmware
# -----------------------------------------------------------------------------


class PeripheralsNode(Node):
    def __init__(self):
        super().__init__('peripherals')

        if TOF_ROWS not in ('upper', 'lower', 'all'):
            raise ValueError("TOF_ROWS must be 'upper', 'lower' or 'all'")
        if IMU_STREAM_HZ <= 0.0:
            raise ValueError('IMU_STREAM_HZ must be positive')

        self.timeout = float(REQUEST_TIMEOUT_S)
        self.imu_frame = IMU_FRAME
        self.gyro_std = float(IMU_GYRO_STDDEV)
        self.accel_std = float(IMU_ACCEL_STDDEV)
        self.tof_frame = TOF_FRAME
        self.tof_rows = TOF_ROWS
        self.tof_valid = [int(s) for s in TOF_VALID_STATUSES]
        self.cpm_per_usvh = float(GEIGER_CPM_PER_USVH)

        self.ready = False
        self._announced_ready = False
        self._streaming = False

        self.link = PeripheralsLink(SERIAL_PORT, BAUD_RATE,
                                    on_event=self.on_event, on_open=self.on_open,
                                    on_close=self.on_close, log=self.get_logger())

        # blocking handlers + MultiThreadedExecutor: a 60 s Geiger count must not freeze the rest
        cbg = ReentrantCallbackGroup()
        srv = lambda t, n, cb: self.create_service(t, n, cb, callback_group=cbg)  # noqa: E731
        srv(Trigger, 'peripherals/status', self.status_cb)
        srv(ImuRead, 'peripherals/imu_read', self.imu_read_cb)
        srv(Trigger, 'peripherals/imu_calibrate', self.imu_calibrate_cb)
        srv(SetBool, 'peripherals/imu_stream', self.imu_stream_cb)
        srv(TofRead, 'peripherals/tof_read', self.tof_read_cb)
        srv(Trigger, 'peripherals/tof_reinit', self.tof_reinit_cb)
        srv(GeigerMeasure, 'peripherals/geiger_measure', self.geiger_cb)
        srv(GripperAngle, 'peripherals/gripper_angle', self.gripper_angle_cb)
        srv(GripperTightness, 'peripherals/gripper_tightness', self.gripper_tightness_cb)
        srv(GripperRelease, 'peripherals/gripper_release', self.gripper_release_cb)

        self.imu_pub = self.create_publisher(Imu, 'imu/data_raw', qos_profile_sensor_data)
        self.create_timer(1.0, self.probe_tick, callback_group=cbg)
        self.imu_timer = self.create_timer(1.0 / float(IMU_STREAM_HZ),
                                           self.imu_stream_tick, callback_group=cbg)
        self.imu_timer.cancel()                                # started once controller is ready
        self.link.start()

    # ---- link events ----------------------------------------------------------
    def on_open(self):
        self.ready = False
        self._announced_ready = False

    def on_close(self):
        self.ready = False
        self._announced_ready = False
        self._streaming = False
        self.imu_timer.cancel()

    def on_event(self, ev: dict):
        name = ev.get('event')
        if name == 'boot':
            self.ready = False
            self._announced_ready = False
            self.get_logger().info('controller is booting (ToF firmware upload and IMU calibration take a while)')
        elif name == 'init':
            if ev.get('ok') is False:
                self.get_logger().warning(f"controller init step failed: {ev.get('step')}")
        elif name == 'ready':
            self._set_ready(f"sensors: {ev.get('sensors')}")
        elif name == 'gripper_released':
            self.get_logger().info(f"gripper released: {ev.get('part')}")

    def _set_ready(self, detail=''):
        self.ready = True
        if not self._announced_ready:
            self._announced_ready = True
            self.get_logger().info(f'peripherals controller ready {detail}'.strip())
            if IMU_STREAM_DEFAULT and not self._streaming:
                self._streaming = True
                self.imu_timer.reset()

    def probe_tick(self):
        """While not ready, ping the controller (covers 'node started after the controller booted')."""
        if self.ready or not self.link.connected:
            return
        doc, _ = self._call('ping', timeout=1.0, need_ready=False)
        if doc is not None:
            self._set_ready(f"(uptime {doc.get('t_ms')} ms)")

    # ---- helpers ------------------------------------------------------------------
    def _call(self, cmd, timeout=None, need_ready=True, **params):
        """Returns (reply_dict, None) or (None, human readable error)."""
        if need_ready and not self.ready:
            return None, ('the peripherals controller is not ready: it is still booting '
                          'or this is not the right serial port')
        try:
            return self.link.request(cmd, timeout or self.timeout, **params), None
        except DeviceError as exc:
            return None, describe_error(exc.code, exc.doc)
        except LinkError as exc:
            return None, str(exc)

    def stamp_msg(self, age: float = 0.0):
        """ROS time `age` seconds ago, as a builtin_interfaces/Time message."""
        now = self.get_clock().now()
        age_ns = int(max(age, 0.0) * 1e9)
        if age_ns > now.nanoseconds:
            age_ns = 0
        return Time(nanoseconds=now.nanoseconds - age_ns, clock_type=now.clock_type).to_msg()

    @staticmethod
    def _fail(res, message):
        res.success = False
        res.message = message
        return res

    @staticmethod
    def _finite(*values):
        return all(math.isfinite(float(v)) for v in values)

    # ---- status / calibration -------------------------------------------------------
    def status_cb(self, req, res):
        doc, err = self._call('status', need_ready=False)
        if err:
            return self._fail(res, err)
        info = {k: v for k, v in doc.items() if k not in ('id', 'cmd', 'ok')}
        info['ready'] = self.ready
        res.success = True
        res.message = json.dumps(info, separators=(',', ':'))
        return res

    def imu_calibrate_cb(self, req, res):
        doc, err = self._call('imu_calibrate', timeout=20.0)
        if err:
            return self._fail(res, err)
        res.success = True
        res.message = 'IMU offsets recalibrated (the robot has to stand still while this runs)'
        return res

    def tof_reinit_cb(self, req, res):
        doc, err = self._call('tof_reinit', timeout=30.0)
        if err:
            return self._fail(res, err)
        res.success = True
        res.message = f"ToF sensor re-initialised in {doc.get('ms')} ms"
        return res

    # ---- IMU ---------------------------------------------------------------------------
    def _imu_msg(self, doc: dict, n: int, stamp) -> Imu:
        gyro_var = (self.gyro_std / math.sqrt(n)) ** 2        # averaging n readings shrinks white noise
        accel_var = (self.accel_std / math.sqrt(n)) ** 2
        msg = Imu()
        msg.header.stamp = stamp
        msg.header.frame_id = self.imu_frame
        msg.orientation_covariance = [-1.0] + [0.0] * 8       # no orientation estimate available
        msg.angular_velocity.x = float(doc['gx'])
        msg.angular_velocity.y = float(doc['gy'])
        msg.angular_velocity.z = float(doc['gz'])
        msg.angular_velocity_covariance = [gyro_var, 0.0, 0.0, 0.0, gyro_var, 0.0, 0.0, 0.0, gyro_var]
        msg.linear_acceleration.x = float(doc['ax'])
        msg.linear_acceleration.y = float(doc['ay'])
        msg.linear_acceleration.z = float(doc['az'])
        msg.linear_acceleration_covariance = [accel_var, 0.0, 0.0, 0.0, accel_var, 0.0, 0.0, 0.0, accel_var]
        return msg

    def imu_read_cb(self, req, res):
        n = int(req.samples) or 1
        if not 1 <= n <= 200:
            return self._fail(res, 'samples must be 1 .. 200')
        doc, err = self._call('imu', timeout=self.timeout + n * IMU_PERIOD_S, samples=n)
        if err:
            return self._fail(res, err)
        # the average covers the n readings that ended just before the reply: stamp their midpoint
        res.imu = self._imu_msg(doc, n, self.stamp_msg(age=0.5 * (n - 1) * IMU_PERIOD_S))
        res.temperature_c = float(doc.get('temp_c', math.nan))
        res.success = True
        res.message = f'average of {n} reading(s)'
        return res

    def imu_stream_cb(self, req, res):
        if req.data and not self.ready:
            return self._fail(res, 'the peripherals controller is not ready')
        self._streaming = bool(req.data)
        if self._streaming:
            self.imu_timer.reset()
        else:
            self.imu_timer.cancel()
        res.success = True
        res.message = 'IMU streaming on (imu/data_raw)' if self._streaming else 'IMU streaming off'
        return res

    def imu_stream_tick(self):
        if not self._streaming or not self.ready:
            return
        doc, err = self._call('imu', timeout=0.5, samples=1)
        if err:
            self.get_logger().warning(f'IMU stream: {err}', throttle_duration_sec=5.0)
            return
        self.imu_pub.publish(self._imu_msg(doc, 1, self.stamp_msg()))

    # ---- ToF -----------------------------------------------------------------------------
    def tof_read_cb(self, req, res):
        resolution = int(req.resolution)
        if resolution not in (0, 16, 64):
            return self._fail(res, 'resolution must be 0 (keep), 16 or 64')
        timeout_s = float(req.timeout_s)
        if timeout_s == 0.0:
            timeout_s = 1.0
        if not math.isfinite(timeout_s) or not 0.05 <= timeout_s <= 30.0:
            return self._fail(res, 'timeout_s must be 0.05 .. 30 s (0 = default)')

        params = {'status': True, 'timeout_ms': int(timeout_s * 1000)}   # status is always needed to mask bad zones
        if resolution:
            params['resolution'] = resolution
        doc, err = self._call('tof', timeout=2.0 * timeout_s + 2.0, **params)
        if err:
            return self._fail(res, err)
        try:
            block = process_tof(doc['distance_mm'], doc['target_status'], int(doc['width']),
                                self.tof_rows, self.tof_valid)
        except (KeyError, ValueError, TypeError) as exc:
            return self._fail(res, f'unexpected ToF reply: {exc}')

        res.header.stamp = self.stamp_msg()
        res.header.frame_id = self.tof_frame
        res.sensor_resolution = int(doc.get('resolution', len(doc['distance_mm'])))
        res.width = block['width']
        res.height = block['height']
        res.first_row = block['first_row']
        res.rows = self.tof_rows
        res.distance_m = block['distance_m']
        res.target_status = block['target_status'] if req.include_status else []
        res.success = True
        res.message = f"{block['width']}x{block['height']} zones ({self.tof_rows} rows)"
        return res

    # ---- Geiger -------------------------------------------------------------------------------
    def geiger_cb(self, req, res):
        duration_s = float(req.duration_s)
        if duration_s == 0.0:
            duration_s = 1.0
        if not math.isfinite(duration_s) or not 0.1 - 1e-6 <= duration_s <= 60.0 + 1e-6:
            return self._fail(res, 'duration_s must be 0.1 .. 60 s (0 = default 1 s)')

        doc, err = self._call('geiger', timeout=duration_s + 5.0, duration_ms=int(round(duration_s * 1000)))
        if err:
            return self._fail(res, err)
        try:
            counts = int(doc['counts'])
            measured_s = float(doc['duration_ms']) / 1000.0
            cpm_sigma, usv_sigma = geiger_uncertainty(counts, measured_s, self.cpm_per_usvh)
            res.stamp = self.stamp_msg()
            res.counts = counts
            res.measured_duration_s = measured_s
            res.cpm = float(doc['cpm'])
            res.cpm_stddev = cpm_sigma
            res.usv_h = float(doc['usv_h'])
            res.usv_h_stddev = usv_sigma
        except (KeyError, ValueError, TypeError) as exc:
            return self._fail(res, f'unexpected Geiger reply: {exc}')
        res.success = True
        res.message = f'{counts} counts in {measured_s:.2f} s'
        return res

    # ---- gripper ---------------------------------------------------------------------------------
    def gripper_angle_cb(self, req, res):
        if not self._finite(req.angle_deg):
            return self._fail(res, 'angle_deg must be a finite number')
        doc, err = self._call('gripper_angle', angle=float(req.angle_deg))
        if err:
            return self._fail(res, err)
        res.angle_deg = float(doc.get('angle', req.angle_deg))
        res.success = True
        res.message = 'ok'
        return res

    def gripper_tightness_cb(self, req, res):
        if not self._finite(req.percent):
            return self._fail(res, 'percent must be a finite number')
        doc, err = self._call('gripper_tightness', value=float(req.percent))
        if err:
            return self._fail(res, err)
        res.percent = float(doc.get('value', req.percent))
        res.servo_angle_deg = float(doc.get('angle', math.nan))
        res.success = True
        res.message = 'ok'
        return res

    def gripper_release_cb(self, req, res):
        part = req.part or 'all'
        if part not in ('all', 'angle', 'tightness'):
            return self._fail(res, "part must be 'all', 'angle' or 'tightness'")
        doc, err = self._call('gripper_release', part=part)
        if err:
            return self._fail(res, err)
        res.release_after_s = float(doc.get('release_after_ms', 0)) / 1000.0
        res.success = True
        res.message = f'{part}: moving to the initial position, PWM off in {res.release_after_s:.1f} s'
        return res

    def shutdown(self):
        self.link.stop()


def main(args=None):
    rclpy.init(args=args)
    node = PeripheralsNode()
    executor = MultiThreadedExecutor(num_threads=6)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown()
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()