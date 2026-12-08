/**
 * @file Utils.h
 * @brief Small helpers shared by all modules (rounding, I2C, JSON output).
 */
#pragma once

#include <Arduino.h>
#include <ArduinoJson.h>

/**
 * @brief Round a value to a number of decimal places.
 * @param v        Value to round.
 * @param decimals Number of decimals to keep.
 * @return The rounded value.
 */
double rnd(double v, int decimals);

/**
 * @brief Set the shared I2C bus clock.
 * @param hz Clock frequency in Hz (see #I2C_CLOCK_SLOW / #I2C_CLOCK_FAST).
 */
void useBus(uint32_t hz);

/**
 * @brief Check whether a device acknowledges on the I2C bus.
 * @param addr 7-bit I2C address.
 * @return true if the device answered.
 */
bool i2cPresent(uint8_t addr);

/**
 * @brief Serialize a JSON document to the serial port as one line.
 * @param doc Document to send (terminated with '\n').
 */
void sendDoc(JsonDocument& doc);

/**
 * @brief Emit an `{"event":"init"}` progress message during startup.
 * @param step Name of the init step.
 * @param ok   Whether the step succeeded.
 */
void progress(const char* step, bool ok);
