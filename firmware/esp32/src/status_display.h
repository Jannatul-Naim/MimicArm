// RoboMimic — OLED status screen (SSD1306, 128x64, I2C). Owner: M5.
#pragma once
#include <Arduino.h>

struct DisplayStatus {
  const char* agent;   // "WAITING", "CONNECTED", ...
  const char* motion;  // "MOVING", "HOLD", "DISABLED"
  int command_hz;      // joint commands received in the last second
  const char* grip;    // e.g. "Grip:  0.31 HOLD"
  const char* sensors; // e.g. "Lvl on P+0 D123"
};

class StatusDisplay {
 public:
  // Returns false if no OLED answers at ADDR_OLED; the arm still works.
  bool begin();
  // Redraws only when something changed (a full redraw blocks I2C ~25 ms).
  void show(const DisplayStatus& s);

 private:
  bool present_ = false;
  String last_;
};
