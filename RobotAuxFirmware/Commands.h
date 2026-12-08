/**
 * @file Commands.h
 * @brief JSON command protocol: serial line reader, dispatcher and handlers.
 *
 * Protocol: newline-delimited JSON over USB serial (115200). One request per
 * line, one response per line. An optional "id" in a request is echoed back.
 *
 * | Request                                              | Meaning |
 * |------------------------------------------------------|---------|
 * | `{"cmd":"ping"}`                                     | Liveness check |
 * | `{"cmd":"status"}`                                   | Sensor/servo state |
 * | `{"cmd":"help"}`                                     | List commands |
 * | `{"cmd":"geiger"}`                                   | Count pulses for 1 s, then reply (other commands keep working) |
 * | `{"cmd":"geiger","duration_ms":5000}`                | ...or a chosen time, 100..60000 ms |
 * | `{"cmd":"imu"}`                                      | Single sample |
 * | `{"cmd":"imu","samples":50}`                         | Average of N samples (1..200, 200 Hz) |
 * | `{"cmd":"imu_calibrate"}`                            | Recalibrate offsets (keep the robot still!) |
 * | `{"cmd":"tof"}`                                      | One frame |
 * | `{"cmd":"tof","resolution":16,"status":true,"timeout_ms":500}` | Frame with options |
 * | `{"cmd":"tof_reinit"}`                               | Re-initialise the ToF sensor |
 * | `{"cmd":"gripper_angle","angle":30}`                 | Gripper angle in degrees (0..30) |
 * | `{"cmd":"gripper_tightness","value":50}`             | Gripper tightness in % (0..100) |
 * | `{"cmd":"gripper_tightness","angle":60}`             | ...or raw tightness-servo degrees (0..120) |
 * | `{"cmd":"gripper_release"}`                          | Go to initial position, then PWM off (`"part":"angle"\|"tightness"\|"all"`) |
 *
 * Success: `{"id":..,"cmd":"..","ok":true, ...data}`
 *
 * Failure: `{"id":..,"cmd":"..","ok":false,"error":"reason"}`
 */
#pragma once

/**
 * @brief Read available serial bytes, assemble lines and dispatch complete requests.
 *
 * Call from loop(). Lines longer than #RX_BUF_SIZE are answered with
 * `line_too_long`.
 */
void pollSerial();
