#include "status_display.h"

#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <Wire.h>

#include "pins.h"

namespace {
Adafruit_SSD1306 oled(128, 64, &Wire, -1);
}

bool StatusDisplay::begin() {
  present_ = oled.begin(SSD1306_SWITCHCAPVCC, ADDR_OLED);
  if (!present_) return false;
  oled.clearDisplay();
  oled.setTextColor(SSD1306_WHITE);
  oled.setTextSize(2);
  oled.setCursor(0, 0);
  oled.println("RoboMimic");
  oled.setTextSize(1);
  oled.println();
  oled.println("booting...");
  oled.display();
  return true;
}

void StatusDisplay::show(const DisplayStatus& s) {
  if (!present_) return;
  String text = String("Agent: ") + s.agent + "\nArm:   " + s.motion +
                "\nCmd:   " + s.command_hz + " Hz\n" + s.grip + "\n" + s.sensors;
  if (text == last_) return;
  last_ = text;

  oled.clearDisplay();
  oled.setTextSize(2);
  oled.setCursor(0, 0);
  oled.println("RoboMimic");
  oled.setTextSize(1);
  oled.setCursor(0, 24);
  oled.print(text);
  oled.display();
}
