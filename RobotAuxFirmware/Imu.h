/**
 * @file Imu.h
 * @brief MPU-6500 IMU module (accelerometer + gyroscope).
 */
#pragma once

#include <Arduino.h>
#include <MPU6500_WE.h>

extern MPU6500_WE mpu;  ///< MPU-6500 driver instance.
extern bool imuOk;      ///< true if the IMU was initialised successfully.

/**
 * @brief Initialise, calibrate and configure the IMU.
 *
 * Keep the robot still during this call (auto offset calibration).
 * Sets #imuOk.
 */
void imuBegin();

/**
 * @brief Apply filter, sample rate and range settings (200 Hz, +-500 dps, +-4 g).
 */
void imuConfigure();
