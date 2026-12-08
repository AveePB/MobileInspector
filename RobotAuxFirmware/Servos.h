/**
 * @file Servos.h
 * @brief PCA9685 servo driver module: gripper angle, tightness and release.
 *
 * Every servo move goes through setServoAngle(), which clamps the angle to the
 * channel's mechanical limits. Channels without a limit entry cannot move.
 */
#pragma once

#include <Arduino.h>
#include <Adafruit_PWMServoDriver.h>

/** @brief Allowed angle range of one servo channel. */
struct ServoLimit {
  bool  allowed;  ///< true if this channel may be moved at all.
  float minA;     ///< Minimum absolute angle [deg].
  float maxA;     ///< Maximum absolute angle [deg].
};

extern Adafruit_PWMServoDriver pwm;   ///< PCA9685 driver instance.
extern bool        servoOk;           ///< true if the PCA9685 was found and initialised.
extern ServoLimit  servoLimit[16];    ///< Per-channel mechanical limits (see initServoLimits()).
extern float       servoAngle[16];    ///< Last commanded angle per channel [deg].
extern bool        servoKnown[16];    ///< true if servoAngle[] is valid (false after release).
extern bool        relAnglePending;   ///< Gripper-angle release waiting for its settle time.
extern bool        relTightPending;   ///< Tightness release waiting for its settle time.

/**
 * @brief Fill #servoLimit: only CH0, CH1 and CH2 are allowed to move.
 */
void initServoLimits();

/**
 * @brief Initialise limits and the PCA9685 and move servos to their initial positions.
 *
 * Sets #servoOk if the driver answered on the I2C bus.
 */
void servoBegin();

/**
 * @brief Move one servo, clamped to its mechanical limits.
 * @param ch       Channel 0..15.
 * @param angle    Target absolute angle [deg] (clamped).
 * @param pulseOut Optional: receives the PWM tick value that was written.
 * @return false if the channel is invalid or not allowed to move.
 */
bool setServoAngle(uint8_t ch, float angle, uint16_t* pulseOut = nullptr);

/**
 * @brief Convert tightness in percent to the CH0 servo angle.
 * @param pct Tightness 0..100 %.
 * @return Angle [deg].
 */
float tightnessToAngle(float pct);

/**
 * @brief Convert a CH0 servo angle to tightness in percent.
 * @param angle Angle [deg].
 * @return Tightness 0..100 %.
 */
float angleToTightness(float angle);

/**
 * @brief Move CH1 and CH2 together, relative to their start angles.
 * @param delta Degrees "toward you" (0 = initial position).
 */
void moveDualServosRelative(float delta);

/**
 * @brief Home the selected servos now and schedule their PWM cut-off.
 *
 * The PWM is switched off by serviceRelease() after #RELEASE_SETTLE_MS.
 *
 * @param doAngle Release the gripper angle servos (CH1, CH2).
 * @param doTight Release the tightness servo (CH0).
 */
void servoScheduleRelease(bool doAngle, bool doTight);

/**
 * @brief Cut the PWM of servos whose homing time has elapsed.
 *
 * Call from loop(). Emits `{"event":"gripper_released",...}` per released part.
 */
void serviceRelease();
