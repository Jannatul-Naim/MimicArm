// RoboMimic — ESP32 pin map and I2C addresses.
// Must match docs/wiring-and-pinmap.md. Change both together.
#pragma once
#include <stdint.h>

// I2C bus (PCA9685, VL53L0X, MPU6050, OLED)
constexpr int PIN_I2C_SDA = 21;
constexpr int PIN_I2C_SCL = 22;
constexpr uint32_t I2C_CLOCK_HZ = 400000;

// UART2 to Raspberry Pi 5 (micro-ROS serial transport)
constexpr int PIN_UART_RX = 16;  // <- Pi pin 8  (GPIO14, TXD)
constexpr int PIN_UART_TX = 17;  // -> Pi pin 10 (GPIO15, RXD)
constexpr long UART_BAUD = 115200;

// Sensors and safety (used from Update 2)
constexpr int PIN_FSR = 34;           // ADC1, input only
constexpr int PIN_LIMIT_BASE = 25;    // switch to GND, INPUT_PULLUP
constexpr int PIN_LIMIT_SHOULDER = 26;
constexpr int PIN_LIMIT_ELBOW = 27;
constexpr int PIN_ESTOP = 32;         // NC contact to GND: pressed = HIGH

// Servo position feedback: a wire soldered to each servo's internal
// potentiometer wiper (see docs/wiring-and-pinmap.md, section 11), in joint
// order. 33/35/36/39 are ADC1; 4 and 13 are ADC2, which works because the
// ESP32 does not use Wi-Fi (micro-ROS runs over UART). The gripper's
// feedback is only measured, never position-corrected (the force loop owns it).
constexpr int PIN_FEEDBACK[6] = {36, 39, 35, 33, 4, 13};

// I2C addresses
constexpr uint8_t ADDR_PCA9685 = 0x40;
constexpr uint8_t ADDR_VL53L0X = 0x29;
constexpr uint8_t ADDR_MPU6050 = 0x68;
constexpr uint8_t ADDR_OLED = 0x3C;

// PCA9685 servo channels, in joint order
constexpr int NUM_JOINTS = 6;
enum Joint : int { BASE = 0, SHOULDER, ELBOW, WRIST_PITCH, WRIST_ROLL, GRIPPER };
