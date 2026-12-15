// RoboMimic — servo calibration tool (no ROS).
//
// Use it to find each joint's safe pulse range before running the arm.
// Open the serial monitor at 115200 baud and type one command per line:
//
//   <ch> <us>     set channel ch (0-5) to an absolute pulse, e.g.  1 1500
//   <ch> +<n>     move channel ch up by n microseconds,    e.g.  1 +20
//   <ch> -<n>     move channel ch down by n microseconds,  e.g.  1 -20
//   c             centre every channel at 1500 us, one joint at a time
//   c <ch>        centre one channel
//   x <ch>        turn one channel off (that joint goes limp)
//   o             turn all outputs off (servos go limp)
//   s             scan the I2C bus and name the devices found
//   p             print the current pulse of every channel
//   f             print the raw ADC of every feedback wire and the FSR
//   k <ch>        calibrate channel ch's potentiometer feedback (see below)
//   h             help
//
// Procedure per joint: centre, then step in +/-20 us until the joint is just
// short of its mechanical limit or the servo starts to strain/buzz. Write
// the min and max you found into firmware/esp32/include/config.h.
//
// On an assembled arm: a channel that is off has no known position, so the
// FIRST pulse it gets makes the servo jump there at full speed. Before that
// first command, move the joint by hand to roughly the middle of its travel
// (servos are limp while off) and give it 1500 us (c <ch>). Once a channel is
// on, every move ramps in 10 us steps, so nothing jumps after that.
//
// Feedback calibration ('k'), after the limits are in config.h and the
// potentiometer wire is fitted (docs/wiring-and-pinmap.md, section 11):
// the joint moves slowly to two angles inside its safe range, the ADC is
// read at each, and the tool prints adc_at_0 / adc_at_180 to paste into
// that joint's line in config.h (and set its fb column to true).

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include "config.h"
#include "pins.h"

namespace {

constexpr int PULSE_MIN_US = 500;
constexpr int PULSE_MAX_US = 2500;
constexpr int PULSE_CENTER_US = 1500;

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

void channelOff(int ch) {
  pwm.setPWM(ch, 0, 4096);
  pulse_us[ch] = 0;
  Serial.printf("ch%d %-12s off\n", ch, JOINT_NAMES[ch]);
}

const char* i2cName(uint8_t addr) {
  switch (addr) {
    case ADDR_PCA9685: return "PCA9685 servo driver";
    case ADDR_VL53L0X: return "VL53L0X distance";
    case ADDR_MPU6050: return "MPU6050 IMU";
    case 0x69:         return "MPU6050 with AD0 high (expected 0x68)";
    case ADDR_OLED:    return "SSD1306 OLED";
    case 0x3D:         return "SSD1306 OLED at 0x3D (expected 0x3C)";
    case 0x70:         return "PCA9685 all-call address";
    default:           return "unknown";
  }
}

void scanI2c() {
  int found = 0;
  for (uint8_t addr = 1; addr < 127; ++addr) {
    Wire.beginTransmission(addr);
    if (Wire.endTransmission() == 0) {
      Serial.printf("  0x%02X  %s\n", addr, i2cName(addr));
      ++found;
    }
  }
  Serial.printf("I2C scan: %d device(s)\n", found);
}

void printAll() {
  for (int ch = 0; ch < NUM_JOINTS; ++ch) {
    Serial.printf("ch%d %-12s %s%d\n", ch, JOINT_NAMES[ch],
                  pulse_us[ch] ? "" : "(off) ", pulse_us[ch]);
  }
}

void printHelp() {
  Serial.println(
      "commands:  <ch> <us> | <ch> +<n> | <ch> -<n> | c (centre all) | c <ch> | "
      "x <ch> (one off) | o (all off) | s (I2C scan) | p (print) | f (feedback ADC) | "
      "k <ch> (calibrate feedback) | h (help)");
}

int readAdc(int pin) {
  long sum = 0;
  for (int i = 0; i < 32; ++i) {
    sum += analogRead(pin);
    delay(1);
  }
  return static_cast<int>(sum / 32);
}

void printFeedback() {
  for (int ch = 0; ch < NUM_JOINTS; ++ch) {
    Serial.printf("ch%d %-12s GPIO%-2d ADC %4d\n", ch, JOINT_NAMES[ch], PIN_FEEDBACK[ch],
                  readAdc(PIN_FEEDBACK[ch]));
  }
  Serial.printf("FSR             GPIO%-2d ADC %4d  (%.2f)\n", PIN_FSR, readAdc(PIN_FSR),
                readAdc(PIN_FSR) / 4095.0f);
}

int degToUs(int ch, float deg) {
  const JointConfig& j = JOINTS[ch];
  return static_cast<int>(lroundf(j.us_at_0 + deg / 180.0f * (j.us_at_180 - j.us_at_0)));
}

// Move in 10 us steps so the joint never jumps.
void rampTo(int ch, int us) {
  int now = pulse_us[ch] ? pulse_us[ch] : PULSE_CENTER_US;
  while (now != us) {
    now += constrain(us - now, -10, 10);
    pulse_us[ch] = now;
    pwm.writeMicroseconds(ch, now);
    delay(30);
  }
}

// A channel that is on ramps to the new pulse. A channel that is off has no
// known position, so its first pulse is a jump (see the note at the top).
void moveTo(int ch, int us) {
  us = constrain(us, PULSE_MIN_US, PULSE_MAX_US);
  if (pulse_us[ch] == 0) {
    Serial.printf("ch%d was off: first pulse, the servo jumps to it\n", ch);
    setPulse(ch, us);
    return;
  }
  rampTo(ch, us);
  Serial.printf("ch%d %-12s -> %d us\n", ch, JOINT_NAMES[ch], us);
}

void calibrateFeedback(int ch) {
  const JointConfig& j = JOINTS[ch];
  // Two angles a quarter of the way in from each limit, so the joint never
  // reaches the ends of its safe range.
  const float span = j.max_deg - j.min_deg;
  const float deg[2] = {j.min_deg + 0.25f * span, j.max_deg - 0.25f * span};
  int adc[2];
  Serial.printf("calibrating ch%d %s feedback on GPIO%d: moving to %.0f and %.0f deg\n", ch,
                j.name, PIN_FEEDBACK[ch], deg[0], deg[1]);
  for (int k = 0; k < 2; ++k) {
    rampTo(ch, degToUs(ch, deg[k]));
    delay(1500);  // let the servo settle
    adc[k] = readAdc(PIN_FEEDBACK[ch]);
    Serial.printf("  %.0f deg -> ADC %d\n", deg[k], adc[k]);
  }
  rampTo(ch, degToUs(ch, j.home_deg));
  if (abs(adc[1] - adc[0]) < 100) {
    Serial.println("  ADC barely changed: check the feedback wire and the pin. Not calibrated.");
    return;
  }
  // Straight line through the two points, extended to 0 and 180 deg.
  const float per_deg = (adc[1] - adc[0]) / (deg[1] - deg[0]);
  const int at_0 = static_cast<int>(lroundf(adc[0] - per_deg * deg[0]));
  const int at_180 = static_cast<int>(lroundf(adc[0] + per_deg * (180.0f - deg[0])));
  Serial.printf("  paste into config.h, %s line:  fb = true, adc@0 = %d, adc@180 = %d\n", j.name,
                at_0, at_180);
}

void handleLine(String cmd) {
  cmd.trim();
  if (cmd.isEmpty()) return;

  if (cmd == "c") {
    // One joint at a time, so six servos never start together (current spike).
    for (int ch = 0; ch < NUM_JOINTS; ++ch) {
      moveTo(ch, PULSE_CENTER_US);
      delay(500);
    }
    return;
  }
  if (cmd.startsWith("c ") || cmd.startsWith("x ")) {
    const int ch = cmd.substring(2).toInt();
    if (ch < 0 || ch >= NUM_JOINTS) return printHelp();
    if (cmd[0] == 'c') return moveTo(ch, PULSE_CENTER_US);
    return channelOff(ch);
  }
  if (cmd == "o") return allOff();
  if (cmd == "s") return scanI2c();
  if (cmd == "p") return printAll();
  if (cmd == "h") return printHelp();
  if (cmd == "f") return printFeedback();
  if (cmd.startsWith("k ")) {
    const int ch = cmd.substring(2).toInt();
    if (ch < 0 || ch >= NUM_JOINTS) return printHelp();
    return calibrateFeedback(ch);
  }

  int space = cmd.indexOf(' ');
  if (space < 0) return printHelp();
  int ch = cmd.substring(0, space).toInt();
  String value = cmd.substring(space + 1);
  value.trim();
  if (ch < 0 || ch >= NUM_JOINTS || value.isEmpty()) return printHelp();

  if (value[0] == '+' || value[0] == '-') {
    int base = pulse_us[ch] ? pulse_us[ch] : PULSE_CENTER_US;
    moveTo(ch, base + value.toInt());  // toInt() keeps the sign
  } else {
    moveTo(ch, value.toInt());
  }
}

}  // namespace

void setup() {
  Serial.begin(115200);
  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL, I2C_CLOCK_HZ);
  analogReadResolution(12);
  pwm.begin();
  pwm.setOscillatorFrequency(27000000);  // typical PCA9685 board; tune if pulses are off
  pwm.setPWMFreq(SERVO_FREQ_HZ);
  delay(10);
  allOff();
  Serial.println("\nRoboMimic servo calibration");
  scanI2c();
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
