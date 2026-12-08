/**
 * @file RobotAuxFirmware.ino
 * @brief Entry point: setup() and loop() of the auxiliary MCU firmware.
 *
 * @mainpage RobotAuxFirmware
 *
 * Auxiliary MCU firmware (ESP32-S3 Super Mini). Merges a DFRobot Geiger
 * counter, an MPU-6500 IMU, a PCA9685 servo driver (gripper) and a VL53L5CX
 * time-of-flight sensor behind a newline-delimited JSON protocol over USB
 * serial (see Commands.h).
 *
 * @section modules Modules
 * - Config.h        - pins, addresses, limits
 * - Utils.h         - rounding, I2C and JSON helpers
 * - Geiger.h        - Geiger counter
 * - Imu.h           - MPU-6500 IMU
 * - Servos.h        - PCA9685 servos / gripper
 * - Tof.h           - VL53L5CX ToF sensor
 * - Commands.h      - JSON command protocol
 *
 * @section deps Dependencies
 * - ArduinoJson (7.x)
 * - MPU6500_WE
 * - Adafruit PWM Servo Driver
 * - SparkFun VL53L5CX
 *
 * @section board Board
 * ESP32-S3 with "USB CDC On Boot: Enabled".
 */

#include <Arduino.h>
#include <Wire.h>
#include <ArduinoJson.h>

#include "Config.h"
#include "Utils.h"
#include "Geiger.h"
#include "Imu.h"
#include "Servos.h"
#include "Tof.h"
#include "Commands.h"

/**
 * @brief Arduino setup: initialise all sensors in a fixed order.
 *
 * Order matters: the ToF sensor is initialised FIRST, before servos/Geiger/IMU,
 * exactly like the standalone VL53L5CXTest sketch (nothing else has touched the
 * bus or attached interrupts yet). Progress is reported as `{"event":"init"}`
 * messages and the end of setup as `{"event":"ready"}`.
 */
void setup() {
  Serial.begin(SERIAL_BAUD);
  delay(1000);
  Serial.print("{\"event\":\"boot\"}\n");

  Wire.begin(I2C_SDA, I2C_SCL);

  // 1. ToF first (firmware upload, takes several seconds)
  tofInit();

  // 2. Servos
  servoBegin();
  progress("servo", servoOk);

  // 3. Geiger
  geigerBegin();
  progress("geiger", geigerOk);

  // 4. IMU (keep robot still during startup calibration)
  imuBegin();
  progress("imu", imuOk);

  JsonDocument ready;
  ready["event"] = "ready";
  JsonObject s = ready["sensors"].to<JsonObject>();
  s["geiger"] = geigerOk;
  s["imu"] = imuOk;
  s["servo"] = servoOk;
  s["tof"] = tofOk;
  sendDoc(ready);
}

/**
 * @brief Arduino main loop: serve serial requests and background tasks.
 */
void loop() {
  pollSerial();
  serviceRelease();
  serviceGeiger();
}
