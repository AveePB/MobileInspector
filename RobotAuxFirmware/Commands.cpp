/**
 * @file Commands.cpp
 * @brief Implementation of the command protocol (see Commands.h).
 *
 * Each command handler fills the response document `res` and returns
 * `nullptr` on success or an error string.
 */
#include "Commands.h"
#include "Config.h"
#include "Utils.h"
#include "Geiger.h"
#include "Imu.h"
#include "Servos.h"
#include "Tof.h"

#include <Arduino.h>
#include <ArduinoJson.h>

/// Handler result meaning "the reply is sent later" (used by geiger).
static const char DEFERRED[] = "deferred";

/// Receive line buffer.
static char   rxBuf[RX_BUF_SIZE];
/// Number of bytes currently in #rxBuf.
static size_t rxLen = 0;
/// true if the current line exceeded the buffer and is being discarded.
static bool   rxOverflow = false;

// -------------------------------------------------------------- handlers ---

/** @brief `ping`: replies with the uptime in `t_ms`. */
static const char* cmdPing(JsonVariantConst, JsonDocument& res) {
  res["t_ms"] = millis();
  return nullptr;
}

/** @brief `status`: sensor availability, servo limits and gripper state. */
static const char* cmdStatus(JsonVariantConst, JsonDocument& res) {
  res["t_ms"] = millis();
  JsonObject s = res["sensors"].to<JsonObject>();
  s["geiger"] = geigerOk;
  s["imu"] = imuOk;
  s["servo"] = servoOk;
  s["tof"] = tofOk;
  res["tof_init_done"] = tofInitDone;
  if (tofOk) res["tof_resolution"] = tofResolution;
  JsonObject lim = res["servo_limits"].to<JsonObject>();
  for (int i = 0; i < 16; i++) {
    if (servoLimit[i].allowed) {
      JsonObject o = lim[String(i)].to<JsonObject>();
      o["min"] = rnd(servoLimit[i].minA, 2);
      o["max"] = rnd(servoLimit[i].maxA, 2);
    }
  }
  JsonObject pl = res["gripper_angle_limits"].to<JsonObject>();
  pl["min"] = GRIPPER_ANGLE_MIN;
  pl["max"] = GRIPPER_ANGLE_MAX;
  JsonObject gr = res["gripper"].to<JsonObject>();
  if (servoKnown[SERVO_CH_1]) gr["angle"] = rnd(fabsf(servoAngle[SERVO_CH_1] - START_ANGLE_CH1), 1);
  if (servoKnown[SERVO_CH_0]) gr["tightness"] = rnd(angleToTightness(servoAngle[SERVO_CH_0]), 1);
  gr["release_pending"] = relAnglePending || relTightPending;
  JsonObject sv = res["servos"].to<JsonObject>();
  for (int i = 0; i < 16; i++) {
    if (servoKnown[i]) sv[String(i)] = rnd(servoAngle[i], 1);
  }
  return nullptr;
}

/** @brief `help`: lists all command names. */
static const char* cmdHelp(JsonVariantConst, JsonDocument& res) {
  JsonArray a = res["commands"].to<JsonArray>();
  for (const char* c : {"ping", "status", "help", "geiger", "imu", "imu_calibrate",
                        "tof", "tof_reinit", "gripper_angle", "gripper_tightness", "gripper_release"}) {
    a.add(c);
  }
  return nullptr;
}

/**
 * @brief `geiger`: start an asynchronous pulse count.
 *
 * Optional `duration_ms` (#GEIGER_MIN_MS..#GEIGER_MAX_MS). The reply is sent
 * later by serviceGeiger(), so this returns #DEFERRED on success.
 */
static const char* cmdGeiger(JsonVariantConst req, JsonDocument& res) {
  if (!geigerOk) return "geiger_unavailable";
  if (geigerMeasuring) return "geiger_busy";   // a measurement is already running
  uint32_t durationMs = GEIGER_MEASURE_MS;
  if (!req["duration_ms"].isNull()) {
    if (!req["duration_ms"].is<uint32_t>()) return "bad_duration";
    durationMs = req["duration_ms"];
    if (durationMs < GEIGER_MIN_MS || durationMs > GEIGER_MAX_MS) {
      res["min"] = GEIGER_MIN_MS;
      res["max"] = GEIGER_MAX_MS;
      return "duration_out_of_range";
    }
  }
  geigerStart(durationMs, req["id"]);
  return DEFERRED;   // the reply comes from serviceGeiger() after durationMs
}

/**
 * @brief `imu`: average of `samples` readings (default 1) at 200 Hz.
 *
 * Acceleration in m/s^2, angular rate in rad/s, temperature in deg C.
 */
static const char* cmdImu(JsonVariantConst req, JsonDocument& res) {
  if (!imuOk) return "imu_unavailable";
  int n = req["samples"] | 1;
  if (n < 1 || n > IMU_MAX_SAMPLES) return "samples_out_of_range";

  useBus(I2C_CLOCK_SLOW);
  double ax = 0, ay = 0, az = 0, gx = 0, gy = 0, gz = 0;
  uint32_t last = micros() - IMU_SAMPLE_PERIOD_US;
  for (int i = 0; i < n; i++) {
    while ((uint32_t)(micros() - last) < IMU_SAMPLE_PERIOD_US) { /* pace to 200 Hz */ }
    last = micros();
    const xyzFloat g = mpu.getGValues();
    const xyzFloat w = mpu.getGyrValues();
    ax += g.x * GRAVITY_MPS2; ay += g.y * GRAVITY_MPS2; az += g.z * GRAVITY_MPS2;
    gx += w.x * DEG2RAD_F;    gy += w.y * DEG2RAD_F;    gz += w.z * DEG2RAD_F;
  }
  res["t_us"] = micros();
  res["samples"] = n;
  res["ax"] = rnd(ax / n, 4);  res["ay"] = rnd(ay / n, 4);  res["az"] = rnd(az / n, 4);   // m/s^2
  res["gx"] = rnd(gx / n, 5);  res["gy"] = rnd(gy / n, 5);  res["gz"] = rnd(gz / n, 5);   // rad/s
  res["temp_c"] = rnd(mpu.getTemperature(), 1);
  return nullptr;
}

/** @brief `imu_calibrate`: recompute the IMU offsets (robot must be still). */
static const char* cmdImuCalibrate(JsonVariantConst, JsonDocument& res) {
  if (!imuOk) return "imu_unavailable";
  useBus(I2C_CLOCK_SLOW);
  mpu.autoOffsets();
  res["note"] = "offsets recalibrated";
  return nullptr;
}

/**
 * @brief `tof`: return one ranging frame.
 *
 * Options: `resolution` (16 or 64), `status` (include target status),
 * `timeout_ms`. If no frame arrives in time, ranging is restarted once
 * automatically before giving up with `tof_timeout`.
 */
static const char* cmdTof(JsonVariantConst req, JsonDocument& res) {
  if (!tofInitDone) return "tof_initializing";
  if (!tofOk) return "tof_unavailable";

  if (!req["resolution"].isNull()) {
    int r = req["resolution"] | 0;
    if (r != 16 && r != 64) return "resolution_must_be_16_or_64";
    if (r != tofResolution && !tofConfigure(r, true)) return "tof_reconfigure_failed";
  }

  int timeoutMs = req["timeout_ms"] | TOF_DEFAULT_TIMEOUT_MS;
  bool wantStatus = req["status"] | false;

  useBus(I2C_CLOCK_FAST);
  uint32_t start = millis();
  uint32_t polls = 0;
  bool restarted = false;
  while (!imager.isDataReady()) {
    polls++;
    if ((int32_t)(millis() - start) > timeoutMs) {
      if (!restarted) {
        // one automatic recovery attempt: restart ranging and wait again
        restarted = true;
        imager.stopRanging();
        imager.startRanging();
        start = millis();
        continue;
      }
      res["polls"] = polls;
      res["restarted"] = true;
      res["sensor_answers"] = i2cPresent(TOF_ADDR);   // false => sensor lost power/reset or bus problem
      return "tof_timeout";
    }
    delay(2);
  }
  if (!imager.getRangingData(&tofData)) return "tof_read_failed";
  if (restarted) res["recovered"] = true;

  res["t_ms"] = millis();
  res["resolution"] = tofResolution;
  res["width"] = tofWidth;
  // row-major, idx = x + y*width, already corrected for sensor mounting (see Config.h)
  JsonArray d = res["distance_mm"].to<JsonArray>();
  for (int i = 0; i < tofResolution; i++) d.add(tofData.distance_mm[tofSrcIndex(i)]);
  if (wantStatus) {
    JsonArray st = res["target_status"].to<JsonArray>();
    for (int i = 0; i < tofResolution; i++) st.add(tofData.target_status[tofSrcIndex(i)]);
  }
  return nullptr;
}

/** @brief `tof_reinit`: restart the ToF sensor (begin + 8x8 ranging). */
static const char* cmdTofReinit(JsonVariantConst, JsonDocument& res) {
  useBus(I2C_CLOCK_FAST);
  uint32_t t0 = millis();
  tofOk = false;
  if (!imager.begin()) return "tof_begin_failed";
  tofOk = tofConfigure(64, false);
  res["ms"] = millis() - t0;
  return tofOk ? nullptr : "tof_configure_failed";
}

/**
 * @brief `gripper_angle`: set the gripper angle (`angle`, #GRIPPER_ANGLE_MIN..#GRIPPER_ANGLE_MAX).
 *
 * Cancels a pending angle release.
 */
static const char* cmdGripperAngle(JsonVariantConst req, JsonDocument& res) {
  if (!servoOk) return "servo_unavailable";
  if (!req["angle"].is<float>()) return "need_angle";
  float angle = req["angle"];
  if (angle < GRIPPER_ANGLE_MIN || angle > GRIPPER_ANGLE_MAX) {
    res["min"] = GRIPPER_ANGLE_MIN;
    res["max"] = GRIPPER_ANGLE_MAX;
    return "angle_out_of_range";
  }
  relAnglePending = false;   // new command cancels a pending release
  moveDualServosRelative(angle);
  res["angle"] = rnd(angle, 2);
  res["ch1_angle"] = rnd(servoAngle[SERVO_CH_1], 2);   // raw servo angles, for debugging
  res["ch2_angle"] = rnd(servoAngle[SERVO_CH_2], 2);
  return nullptr;
}

/**
 * @brief `gripper_tightness`: set tightness as `value` (0..100 %) or raw `angle` (degrees).
 *
 * Cancels a pending tightness release.
 */
static const char* cmdGripperTightness(JsonVariantConst req, JsonDocument& res) {
  if (!servoOk) return "servo_unavailable";
  float angle;
  if (req["value"].is<float>()) {            // percent, 0..100
    float v = req["value"];
    if (v < 0.0f || v > 100.0f) {
      res["min"] = 0;
      res["max"] = 100;
      return "value_out_of_range";
    }
    angle = tightnessToAngle(v);
  } else if (req["angle"].is<float>()) {     // raw degrees of the tightness servo
    angle = req["angle"];
    if (angle < CH0_MIN_ANGLE || angle > CH0_MAX_ANGLE) {
      res["min"] = CH0_MIN_ANGLE;
      res["max"] = CH0_MAX_ANGLE;
      return "angle_out_of_range";
    }
  } else {
    return "need_value";
  }
  relTightPending = false;   // new command cancels a pending release
  setServoAngle(SERVO_CH_0, angle);
  res["value"] = rnd(angleToTightness(angle), 1);
  res["angle"] = rnd(angle, 2);
  return nullptr;
}

/**
 * @brief `gripper_release`: go to the initial position, then cut the PWM.
 *
 * Optional `part`: "angle", "tightness" or "all" (default). The PWM is cut
 * later by serviceRelease().
 */
static const char* cmdGripperRelease(JsonVariantConst req, JsonDocument& res) {
  if (!servoOk) return "servo_unavailable";
  const char* part = req["part"] | "all";
  bool doAngle = !strcmp(part, "all") || !strcmp(part, "angle");
  bool doTight = !strcmp(part, "all") || !strcmp(part, "tightness");
  if (!doAngle && !doTight) return "part_must_be_angle_tightness_or_all";

  servoScheduleRelease(doAngle, doTight);   // 1. go home now, 2. PWM off after the settle time
  res["part"] = part;
  res["release_after_ms"] = RELEASE_SETTLE_MS;
  return nullptr;
}

// -------------------------------------------------------------- dispatch ---

/**
 * @brief Parse one request line, run the matching handler and send the reply.
 * @param line Null-terminated JSON request.
 */
static void handleLine(char* line) {
  JsonDocument req;
  DeserializationError err = deserializeJson(req, line);

  JsonDocument res;
  if (err) {
    res["ok"] = false;
    res["error"] = "bad_json";
    sendDoc(res);
    return;
  }

  if (!req["id"].isNull()) res["id"] = req["id"];
  const char* cmd = req["cmd"] | "";
  res["cmd"] = cmd;
  res["ok"] = true;

  const char* error = nullptr;
  if      (!strcmp(cmd, "ping"))          error = cmdPing(req, res);
  else if (!strcmp(cmd, "status"))        error = cmdStatus(req, res);
  else if (!strcmp(cmd, "help"))          error = cmdHelp(req, res);
  else if (!strcmp(cmd, "geiger"))        error = cmdGeiger(req, res);
  else if (!strcmp(cmd, "imu"))           error = cmdImu(req, res);
  else if (!strcmp(cmd, "imu_calibrate")) error = cmdImuCalibrate(req, res);
  else if (!strcmp(cmd, "tof"))           error = cmdTof(req, res);
  else if (!strcmp(cmd, "tof_reinit"))    error = cmdTofReinit(req, res);
  else if (!strcmp(cmd, "gripper_angle"))     error = cmdGripperAngle(req, res);
  else if (!strcmp(cmd, "gripper_tightness")) error = cmdGripperTightness(req, res);
  else if (!strcmp(cmd, "gripper_release"))   error = cmdGripperRelease(req, res);
  else                                    error = "unknown_cmd";

  if (error == DEFERRED) return;   // reply is sent later (geiger)

  if (error) {
    res["ok"] = false;
    res["error"] = error;
  }
  sendDoc(res);
}

void pollSerial() {
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (rxOverflow) {
        JsonDocument res;
        res["ok"] = false;
        res["error"] = "line_too_long";
        sendDoc(res);
      } else if (rxLen > 0) {
        rxBuf[rxLen] = '\0';
        handleLine(rxBuf);
      }
      rxLen = 0;
      rxOverflow = false;
    } else if (rxLen < RX_BUF_SIZE - 1) {
      rxBuf[rxLen++] = c;
    } else {
      rxOverflow = true;
    }
  }
}
