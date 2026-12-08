/**
 * @file Tof.h
 * @brief VL53L5CX time-of-flight multizone sensor module.
 */
#pragma once

#include <Arduino.h>
#include <SparkFun_VL53L5CX_Library.h>

extern SparkFun_VL53L5CX    imager;       ///< VL53L5CX driver instance.
extern VL53L5CX_ResultsData tofData;      ///< Buffer for the latest ranging frame.
extern bool tofOk;                        ///< true if the sensor is initialised and ranging.
extern bool tofInitDone;                  ///< true once tofInit() has been started/finished.
extern int  tofResolution;                ///< Current resolution: 16 or 64 zones.
extern int  tofWidth;                     ///< Zones per row: 4 or 8.

/**
 * @brief (Re)configure resolution and ranging frequency, then start ranging.
 *
 * @param resolution 16 or 64.
 * @param wasRanging false at startup (no stopRanging before ranging has ever
 *                   been started, it can block inside the library); true when
 *                   reconfiguring a running sensor.
 * @return true on success.
 */
bool tofConfigure(int resolution, bool wasRanging);

/**
 * @brief Initialise the sensor (firmware upload, takes several seconds).
 *
 * Must run FIRST in setup(), before servos/Geiger/IMU, like the standalone
 * VL53L5CXTest sketch. imager.begin() runs in its own task so a heartbeat
 * (`{"event":"init","step":"tof_waiting"}`) can be printed meanwhile.
 * Sets #tofOk and #tofInitDone.
 */
void tofInit();

/**
 * @brief Map an output zone index to the raw sensor zone index.
 *
 * Applies the mounting correction (TOF_ROTATE_CW_STEPS, TOF_MIRROR_HORIZONTAL
 * from Config.h) for the current tofWidth. Output index = x + y*width.
 *
 * @param outIdx Index in the corrected (sent) frame.
 * @return Index into tofData.distance_mm / tofData.target_status.
 */
int tofSrcIndex(int outIdx);
