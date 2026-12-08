/**
 * @file Tof.cpp
 * @brief Implementation of the ToF module.
 */
#include "Tof.h"
#include "Config.h"
#include "Utils.h"
#include <Wire.h>

SparkFun_VL53L5CX    imager;
VL53L5CX_ResultsData tofData;
bool tofOk = false;
bool tofInitDone = false;
int  tofResolution = 0;
int  tofWidth = 0;

/// Set by #tofBeginTask when imager.begin() has returned.
static volatile bool tofBeginDone = false;
/// Result of imager.begin().
static volatile bool tofBeginResult = false;

/**
 * @brief FreeRTOS task running imager.begin() (slow firmware upload).
 * @param unused Unused task parameter.
 */
static void tofBeginTask(void* unused) {
  (void)unused;
  tofBeginResult = imager.begin();
  tofBeginDone = true;
  vTaskDelete(nullptr);
}

int tofSrcIndex(int outIdx) {
  const int n = tofWidth;
  int r = outIdx / n;
  int c = outIdx % n;
  if (TOF_MIRROR_HORIZONTAL) c = n - 1 - c;
  int sr, sc;
  switch (TOF_ROTATE_CW_STEPS & 3) {
    case 1:  sr = n - 1 - c; sc = r;         break;  // 90 deg CW
    case 2:  sr = n - 1 - r; sc = n - 1 - c; break;  // 180 deg
    case 3:  sr = c;         sc = n - 1 - r; break;  // 90 deg CCW
    default: sr = r;         sc = c;         break;  // none
  }
  return sc + sr * n;
}

bool tofConfigure(int resolution, bool wasRanging) {
  useBus(I2C_CLOCK_FAST);
  if (wasRanging) imager.stopRanging();
  if (!imager.setResolution(resolution)) return false;
  tofResolution = imager.getResolution();
  tofWidth = (int)sqrt((double)tofResolution);
  imager.setRangingFrequency(tofResolution == 64 ? 15 : 30);
  return imager.startRanging();
}

void tofInit() {
  tofInitDone = true;
  Wire.setClock(I2C_CLOCK_FAST);        // same as the standalone test
  progress("tof_begin", true);          // printed BEFORE the slow upload starts
  uint32_t t0 = millis();
  xTaskCreate(tofBeginTask, "tof_begin", 16384, nullptr, 1, nullptr);

  uint32_t lastBeat = t0;
  while (!tofBeginDone) {
    delay(50);
    if (millis() - lastBeat >= 1000) {
      lastBeat += 1000;
      JsonDocument d;
      d["event"] = "init";
      d["step"] = "tof_waiting";
      d["s"] = (millis() - t0) / 1000;
      sendDoc(d);
    }
  }
  {
    JsonDocument d;
    d["event"] = "init";
    d["step"] = "tof_begin_returned";
    d["ok"] = (bool)tofBeginResult;
    d["ms"] = millis() - t0;
    sendDoc(d);
  }
  if (tofBeginResult) tofOk = tofConfigure(64, false);
  progress("tof", tofOk);
}
