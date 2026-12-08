/**
 * @file Geiger.cpp
 * @brief Implementation of the Geiger counter module.
 */
#include "Geiger.h"
#include "Config.h"
#include "Utils.h"

bool geigerOk = false;
bool geigerMeasuring = false;

/// Pulses counted by the ISR since the measurement started.
static volatile uint32_t geigerPulses = 0;
/// Start time of the current measurement [us].
static uint32_t geigerStartUs = 0;
/// Requested duration of the current measurement [ms].
static uint32_t geigerDurationMs = GEIGER_MEASURE_MS;
/// Holds the request "id" to echo in the delayed reply.
static JsonDocument geigerPendingId;

/** @brief Interrupt service routine: counts one falling edge. */
static void IRAM_ATTR geigerIsr() { geigerPulses++; }

void geigerBegin() {
  pinMode(GEIGER_PIN, INPUT_PULLUP);
  geigerOk = true;
}

void geigerStart(uint32_t durationMs, JsonVariantConst id) {
  geigerDurationMs = durationMs;
  geigerPendingId.clear();
  if (!id.isNull()) geigerPendingId["id"] = id;
  geigerPulses = 0;
  geigerStartUs = micros();
  geigerMeasuring = true;
  attachInterrupt(digitalPinToInterrupt(GEIGER_PIN), geigerIsr, FALLING);
}

void serviceGeiger() {
  if (!geigerMeasuring) return;
  uint32_t elapsedUs = micros() - geigerStartUs;
  if (elapsedUs < geigerDurationMs * 1000UL) return;

  detachInterrupt(digitalPinToInterrupt(GEIGER_PIN));
  uint32_t counts = geigerPulses;
  geigerMeasuring = false;

  double seconds = elapsedUs / 1e6;
  double cpm = counts * 60.0 / seconds;
  double usv = cpm / GEIGER_CPM_PER_USVH;

  JsonDocument res;
  if (!geigerPendingId["id"].isNull()) res["id"] = geigerPendingId["id"];
  res["cmd"] = "geiger";
  res["ok"] = true;
  res["counts"] = counts;
  res["duration_ms"] = (uint32_t)(elapsedUs / 1000);
  res["cpm"] = rnd(cpm, 1);
  res["usv_h"] = rnd(usv, 3);
  res["nsv_h"] = rnd(usv * 1000.0, 1);
  sendDoc(res);
}
