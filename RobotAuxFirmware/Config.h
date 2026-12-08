/**
 * @file Config.h
 * @brief Compile-time configuration: pins, I2C addresses, limits and timing.
 *
 * All tunable constants of the firmware live here. Values marked as
 * "mechanical limits" protect the hardware - exceeding them can physically
 * damage the robot.
 */
#pragma once

#include <Arduino.h>

/** @defgroup cfg_serial Serial / protocol configuration
 *  @{ */
static constexpr uint32_t SERIAL_BAUD = 115200;  ///< USB serial baud rate.
static constexpr size_t   RX_BUF_SIZE = 512;     ///< Max length of one request line (bytes, incl. terminator).
/** @} */

/** @defgroup cfg_i2c I2C bus configuration (shared bus)
 *  @{ */
static constexpr int      I2C_SDA = 8;           ///< I2C SDA pin.
static constexpr int      I2C_SCL = 9;           ///< I2C SCL pin.
static constexpr uint32_t I2C_CLOCK_SLOW = 400000;   ///< Bus clock for MPU-6500 and PCA9685 [Hz].
static constexpr uint32_t I2C_CLOCK_FAST = 1000000;  ///< Bus clock for VL53L5CX [Hz]. Same as the working standalone test (fall back to 400000 if flaky).
static constexpr uint8_t  TOF_ADDR = 0x29;       ///< VL53L5CX default I2C address.
/** @} */

/** @defgroup cfg_geiger Geiger counter configuration
 *  Own pulse counter; the module output idles high and pulls low per detected particle.
 *  @{ */
static constexpr int      GEIGER_PIN = 7;                ///< Geiger pulse input pin.
static constexpr uint32_t GEIGER_MEASURE_MS = 1000;      ///< Default counting time after a "geiger" command [ms].
static constexpr uint32_t GEIGER_MIN_MS = 100;           ///< Minimum accepted "duration_ms" [ms].
static constexpr uint32_t GEIGER_MAX_MS = 60000;         ///< Maximum accepted "duration_ms" [ms].
static constexpr double   GEIGER_CPM_PER_USVH = 153.8;   ///< M4011 tube conversion factor (CPM per uSv/h), from the DFRobot SEN0463 specs.
/** @} */

/** @defgroup cfg_imu IMU configuration
 *  @{ */
static constexpr uint8_t  MPU_ADDR = 0x68;               ///< MPU-6500 I2C address.
static constexpr uint32_t IMU_SAMPLE_PERIOD_US = 5000;   ///< Sample period [us] (200 Hz).
static constexpr int      IMU_MAX_SAMPLES = 200;         ///< Max number of samples averaged in one request.
static constexpr float    GRAVITY_MPS2 = 9.80665f;       ///< Standard gravity [m/s^2], converts g to m/s^2.
static constexpr float    DEG2RAD_F = 0.017453292519943295f; ///< Degrees to radians factor.
/** @} */

/** @defgroup cfg_servo Servo (PCA9685) configuration
 *  @{ */
static constexpr uint8_t PCA_ADDR = 0x40;        ///< PCA9685 I2C address.
static constexpr int     SERVO_MIN_TICK = 102;   ///< PWM tick for 0 deg (SG92R @ 50 Hz).
static constexpr int     SERVO_MAX_TICK = 470;   ///< PWM tick for 180 deg (SG92R @ 50 Hz).
static constexpr uint8_t SERVO_CH_0 = 0;         ///< Channel of the gripper tightness servo.
static constexpr uint8_t SERVO_CH_1 = 1;         ///< Channel of the first gripper angle servo.
static constexpr uint8_t SERVO_CH_2 = 2;         ///< Channel of the second gripper angle servo.
static constexpr float   START_ANGLE_CH1 = 80.0f; ///< Initial (home) angle of CH1 [deg].
static constexpr float   START_ANGLE_CH2 = 77.0f; ///< Initial (home) angle of CH2 [deg].
static constexpr bool    CH1_INCREASES_TOWARD_YOU = true;   ///< true if increasing CH1 angle moves "toward you".
static constexpr bool    CH2_INCREASES_TOWARD_YOU = false;  ///< true if increasing CH2 angle moves "toward you".

/** @name Mechanical limits (exceeding them can physically damage the robot)
 *  @{ */
/// Gripper tightness (CH0): 0..100 % is mapped onto the CH0 angle range.
/// Set to false if 0 % should correspond to #CH0_MAX_ANGLE instead of #CH0_MIN_ANGLE.
static constexpr bool  TIGHTNESS_ZERO_IS_MIN_ANGLE = true;
static constexpr float CH0_MIN_ANGLE = 0.0f;     ///< Lowest absolute angle of CH0 [deg].
static constexpr float CH0_MAX_ANGLE = 120.0f;   ///< Highest absolute angle of CH0 [deg].
/** @} */

/** @name Initial positions used by gripper_release (same as at power-up)
 *  Gripper angle -> 0 (CH1/CH2 at START_ANGLE_CH1/CH2); tightness servo -> #CH0_HOME_ANGLE.
 *  @{ */
static constexpr float    CH0_HOME_ANGLE = 0.0f;       ///< Home angle of the tightness servo [deg].
static constexpr uint32_t RELEASE_SETTLE_MS = 1500;    ///< Time allowed to reach the initial position before PWM is cut [ms].
/** @} */

/** @name Gripper angle limits
 *  CH1+CH2 move together: degrees "toward you" from their start angles.
 *  @{ */
static constexpr float GRIPPER_ANGLE_MIN = 0.0f;   ///< Minimum gripper angle [deg].
static constexpr float GRIPPER_ANGLE_MAX = 30.0f;  ///< Maximum gripper angle [deg].
/** @} */
/** @} */

/** @defgroup cfg_tof ToF configuration
 *  @{ */
static constexpr int TOF_DEFAULT_TIMEOUT_MS = 1000;  ///< Default wait for a ranging frame [ms].

/**
 * Sensor mounting correction, applied to the frame BEFORE it is sent, so that
 * in the output array row 0 = top of the robot's view and the last row = bottom
 * (where the gripper is).
 *
 * TOF_ROTATE_CW_STEPS: rotate the frame clockwise by N * 90 deg (0..3).
 * TOF_MIRROR_HORIZONTAL: mirror the frame left<->right after rotating.
 *
 * Current mounting: the gripper appeared in the RIGHT columns instead of the
 * bottom rows, so the frame is rotated 90 deg clockwise. If the bottom rows are
 * right but left/right are swapped, set TOF_MIRROR_HORIZONTAL to true.
 */
static constexpr int  TOF_ROTATE_CW_STEPS   = 1;
static constexpr bool TOF_MIRROR_HORIZONTAL = false;
/** @} */
