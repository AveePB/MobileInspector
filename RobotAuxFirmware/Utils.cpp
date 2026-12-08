/**
 * @file Utils.cpp
 * @brief Implementation of the shared helpers declared in Utils.h.
 */
#include "Utils.h"
#include "Config.h"
#include <Wire.h>

double rnd(double v, int decimals) {
  double p = pow(10.0, decimals);
  return round(v * p) / p;
}

void useBus(uint32_t hz) { Wire.setClock(hz); }

bool i2cPresent(uint8_t addr) {
  Wire.beginTransmission(addr);
  return Wire.endTransmission() == 0;
}

void sendDoc(JsonDocument& doc) {
  serializeJson(doc, Serial);
  Serial.print('\n');
}

void progress(const char* step, bool ok) {
  JsonDocument d;
  d["event"] = "init";
  d["step"] = step;
  d["ok"] = ok;
  sendDoc(d);
}
