/**
 * @file Imu.cpp
 * @brief Implementation of the IMU module.
 */
#include "Imu.h"
#include "Config.h"
#include "Utils.h"

MPU6500_WE mpu(MPU_ADDR);
bool imuOk = false;

void imuConfigure() {
  mpu.enableGyrDLPF();
  mpu.setGyrDLPF(MPU6500_DLPF_4);
  mpu.setSampleRateDivider(4);  // 200 Hz
  mpu.setGyrRange(MPU6500_GYRO_RANGE_500);
  mpu.enableAccDLPF(true);
  mpu.setAccDLPF(MPU6500_DLPF_4);
  mpu.setAccRange(MPU6500_ACC_RANGE_4G);
}

void imuBegin() {
  useBus(I2C_CLOCK_SLOW);
  if (mpu.init()) {
    delay(1000);
    mpu.autoOffsets();
    imuConfigure();
    imuOk = true;
  }
}
