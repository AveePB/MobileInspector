/**
 * @file Servos.cpp
 * @brief Implementation of the servo module.
 */
#include "Servos.h"
#include "Config.h"
#include "Utils.h"

Adafruit_PWMServoDriver pwm(PCA_ADDR);
bool       servoOk = false;
ServoLimit servoLimit[16];
float      servoAngle[16];
bool       servoKnown[16] = {false};
bool       relAnglePending = false;
bool       relTightPending = false;

/// Time at which the gripper-angle PWM may be cut (millis()).
static uint32_t relAngleAt = 0;
/// Time at which the tightness PWM may be cut (millis()).
static uint32_t relTightAt = 0;

/**
 * @brief Compute an absolute pair-servo angle from its start angle and a delta.
 * @param start              Start angle [deg].
 * @param delta              Movement toward you [deg].
 * @param increasesTowardYou Direction convention of the servo.
 * @return Absolute angle [deg].
 */
static float pairAngle(float start, float delta, bool increasesTowardYou) {
  return start + (increasesTowardYou ? delta : -delta);
}

/**
 * @brief Move one channel relative to its start angle.
 * @param ch                 Channel.
 * @param start              Start angle [deg].
 * @param deltaTowardYou     Movement toward you [deg].
 * @param increasesTowardYou Direction convention of the servo.
 */
static void moveChannelRelative(uint8_t ch, float start, float deltaTowardYou, bool increasesTowardYou) {
  float signedDelta = increasesTowardYou ? deltaTowardYou : -deltaTowardYou;
  setServoAngle(ch, start + signedDelta);
}

void initServoLimits() {
  for (int i = 0; i < 16; i++) servoLimit[i] = {false, 0.0f, 0.0f};
  servoLimit[SERVO_CH_0] = {true, CH0_MIN_ANGLE, CH0_MAX_ANGLE};

  float a1 = pairAngle(START_ANGLE_CH1, GRIPPER_ANGLE_MIN, CH1_INCREASES_TOWARD_YOU);
  float b1 = pairAngle(START_ANGLE_CH1, GRIPPER_ANGLE_MAX, CH1_INCREASES_TOWARD_YOU);
  servoLimit[SERVO_CH_1] = {true, fminf(a1, b1), fmaxf(a1, b1)};

  float a2 = pairAngle(START_ANGLE_CH2, GRIPPER_ANGLE_MIN, CH2_INCREASES_TOWARD_YOU);
  float b2 = pairAngle(START_ANGLE_CH2, GRIPPER_ANGLE_MAX, CH2_INCREASES_TOWARD_YOU);
  servoLimit[SERVO_CH_2] = {true, fminf(a2, b2), fmaxf(a2, b2)};
}

void servoBegin() {
  initServoLimits();
  useBus(I2C_CLOCK_SLOW);
  if (i2cPresent(PCA_ADDR)) {
    pwm.begin();
    pwm.setOscillatorFrequency(27000000);
    pwm.setPWMFreq(50);
    moveDualServosRelative(0.0f);
    setServoAngle(SERVO_CH_0, 0.0f);
    servoOk = true;
  }
}

// Last line of defence: every servo move goes through here and is clamped to the
// channel's mechanical limits. Channels without a limit entry cannot move.
bool setServoAngle(uint8_t ch, float angle, uint16_t* pulseOut) {
  if (ch > 15 || !servoLimit[ch].allowed) return false;
  if (angle < servoLimit[ch].minA) angle = servoLimit[ch].minA;
  if (angle > servoLimit[ch].maxA) angle = servoLimit[ch].maxA;
  uint16_t pulse = map((long)(angle * 100.0f), 0, 18000, SERVO_MIN_TICK, SERVO_MAX_TICK);
  useBus(I2C_CLOCK_SLOW);
  pwm.setPWM(ch, 0, pulse);
  servoAngle[ch] = angle;
  servoKnown[ch] = true;
  if (pulseOut) *pulseOut = pulse;
  return true;
}

float tightnessToAngle(float pct) {
  float f = pct / 100.0f;
  if (!TIGHTNESS_ZERO_IS_MIN_ANGLE) f = 1.0f - f;
  return CH0_MIN_ANGLE + f * (CH0_MAX_ANGLE - CH0_MIN_ANGLE);
}

float angleToTightness(float angle) {
  float f = (angle - CH0_MIN_ANGLE) / (CH0_MAX_ANGLE - CH0_MIN_ANGLE);
  if (!TIGHTNESS_ZERO_IS_MIN_ANGLE) f = 1.0f - f;
  return f * 100.0f;
}

void moveDualServosRelative(float delta) {
  moveChannelRelative(SERVO_CH_1, START_ANGLE_CH1, delta, CH1_INCREASES_TOWARD_YOU);
  moveChannelRelative(SERVO_CH_2, START_ANGLE_CH2, delta, CH2_INCREASES_TOWARD_YOU);
}

void servoScheduleRelease(bool doAngle, bool doTight) {
  if (doAngle) {
    moveDualServosRelative(0.0f);
    relAnglePending = true;
    relAngleAt = millis() + RELEASE_SETTLE_MS;
  }
  if (doTight) {
    setServoAngle(SERVO_CH_0, CH0_HOME_ANGLE);
    relTightPending = true;
    relTightAt = millis() + RELEASE_SETTLE_MS;
  }
}

void serviceRelease() {
  uint32_t now = millis();
  if (relAnglePending && (int32_t)(now - relAngleAt) >= 0) {
    useBus(I2C_CLOCK_SLOW);
    pwm.setPWM(SERVO_CH_1, 0, 4096);   // full OFF
    pwm.setPWM(SERVO_CH_2, 0, 4096);
    servoKnown[SERVO_CH_1] = servoKnown[SERVO_CH_2] = false;
    relAnglePending = false;
    JsonDocument d;
    d["event"] = "gripper_released";
    d["part"] = "angle";
    sendDoc(d);
  }
  if (relTightPending && (int32_t)(now - relTightAt) >= 0) {
    useBus(I2C_CLOCK_SLOW);
    pwm.setPWM(SERVO_CH_0, 0, 4096);
    servoKnown[SERVO_CH_0] = false;
    relTightPending = false;
    JsonDocument d;
    d["event"] = "gripper_released";
    d["part"] = "tightness";
    sendDoc(d);
  }
}
