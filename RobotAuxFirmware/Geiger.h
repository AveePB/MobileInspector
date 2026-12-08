/**
 * @file Geiger.h
 * @brief Geiger counter module (interrupt-driven pulse counting).
 *
 * A measurement is started with geigerStart() and finished asynchronously by
 * serviceGeiger(), which must be called regularly from loop(). The reply is
 * sent from there, so other commands keep working during the measurement.
 */
#pragma once

#include <Arduino.h>
#include <ArduinoJson.h>

extern bool geigerOk;         ///< true if the Geiger module is available.
extern bool geigerMeasuring;  ///< true while a measurement is running.

/**
 * @brief Configure the Geiger input pin.
 *
 * The interrupt is attached only while measuring.
 */
void geigerBegin();

/**
 * @brief Start an asynchronous counting run.
 * @param durationMs Counting time in ms (must already be validated).
 * @param id         Request "id" to echo in the delayed reply (may be null).
 */
void geigerStart(uint32_t durationMs, JsonVariantConst id);

/**
 * @brief Finish a running measurement when its time is over and send the reply.
 *
 * Call from loop(). Does nothing if no measurement is running.
 */
void serviceGeiger();
