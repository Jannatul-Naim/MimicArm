// RoboMimic — servo calibration tool (no ROS).
//
// Use it to find each joint's safe pulse range before running the arm.
// Open the serial monitor at 115200 baud and type one command per line:
//
//   <ch> <us>     set channel ch (0-5) to an absolute pulse, e.g.  1 1500
//   <ch> +<n>     move channel ch up by n microseconds,    e.g.  1 +20
//   <ch> -<n>     move channel ch down by n microseconds,  e.g.  1 -20
//   c             centre every channel at 1500 us (do this BEFORE fitting horns)
//   o             turn all outputs off (servos go limp)
//   p             print the current pulse of every channel
//   h             help
//
// Procedure per joint: centre, then step in +/-20 us until the joint is just
// short of its mechanical limit or the servo starts to strain/buzz. Write
// the min and max you found into firmware/esp32/include/config.h.

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include "pins.h"

namespace {

constexpr int PULSE_MIN_US = 500;
constexpr int PULSE_MAX_US = 2500;
constexpr int PULSE_CENTER_US = 1500;
constexpr int SERVO_FREQ_HZ = 50;

const char* const JOINT_NAMES[NUM_JOINTS] = {
    "base", "shoulder", "elbow", "wrist_pitch", "wrist_roll", "gripper"};

Adafruit_PWMServoDriver pwm(ADDR_PCA9685);
int pulse_us[NUM_JOINTS];  // 0 = output off
String line;

void setPulse(int ch, int us) {
  us = constrain(us, PULSE_MIN_US, PULSE_MAX_US);
  pulse_us[ch] = us;
  pwm.writeMicroseconds(ch, us);
  Serial.printf("ch%d %-12s -> %d us\n", ch, JOINT_NAMES[ch], us);
}

void allOff() {
  for (int ch = 0; ch < NUM_JOINTS; ++ch) {
    pwm.setPWM(ch, 0, 4096);  // full off: no pulses, servo goes limp
    pulse_us[ch] = 0;
  }
  Serial.println("all outputs off");
}

void printAll() {
  for (int ch = 0; ch < NUM_JOINTS; ++ch) {
    Serial.printf("ch%d %-12s %s%d\n", ch, JOINT_NAMES[ch],
                  pulse_us[ch] ? "" : "(off) ", pulse_us[ch]);
  }
}

void printHelp() {
  Serial.println(
      "commands:  <ch> <us> | <ch> +<n> | <ch> -<n> | c (centre all) | "
      "o (all off) | p (print) | h (help)");
}

void handleLine(String cmd) {
  cmd.trim();
  if (cmd.isEmpty()) return;

  if (cmd == "c") {
    for (int ch = 0; ch < NUM_JOINTS; ++ch) setPulse(ch, PULSE_CENTER_US);
    return;
  }
  if (cmd == "o") return allOff();
  if (cmd == "p") return printAll();
  if (cmd == "h") return printHelp();

  int space = cmd.indexOf(' ');
  if (space < 0) return printHelp();
  int ch = cmd.substring(0, space).toInt();
  String value = cmd.substring(space + 1);
  value.trim();
  if (ch < 0 || ch >= NUM_JOINTS || value.isEmpty()) return printHelp();

  if (value[0] == '+' || value[0] == '-') {
    int base = pulse_us[ch] ? pulse_us[ch] : PULSE_CENTER_US;
    setPulse(ch, base + value.toInt());  // toInt() keeps the sign
  } else {
    setPulse(ch, value.toInt());
  }
}

}  // namespace

void setup() {
  Serial.begin(115200);
  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL, I2C_CLOCK_HZ);
  pwm.begin();
  pwm.setOscillatorFrequency(27000000);  // typical PCA9685 board; tune if pulses are off
  pwm.setPWMFreq(SERVO_FREQ_HZ);
  delay(10);
  allOff();
  Serial.println("\nRoboMimic servo calibration");
  printHelp();
}

void loop() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      handleLine(line);
      line = "";
    } else {
      line += c;
    }
  }
}
