# RoboMimic — Wiring and Pin Map

Reference for assembling the hardware. Board assumed: **ESP32 DevKit V1 (ESP32-WROOM-32, 38-pin)** and **Raspberry Pi 5**.
If your ESP32 board is different, check the notes at the end before wiring.

To build it on breadboards step by step, with a full schematic and a hole-by-hole layout, follow [breadboard-build-guide.md](breadboard-build-guide.md).

## 1. Overview

```mermaid
flowchart LR
    CAM["USB webcam"] -- USB --> PI["Raspberry Pi 5"]
    PI <-- "UART · micro-ROS (GPIO14/15 ↔ GPIO16/17)" --> ESP["ESP32"]
    PI <-- "Wi-Fi / rosbridge WebSocket" --> WEB["Web dashboard (phone / laptop)"]
    PI -- "USB (5 V power + flashing)" --> ESP
    ESP -- "I²C bus (GPIO21 SDA, GPIO22 SCL)" --> BUS(("I²C"))
    BUS --> PCA["PCA9685 0x40"]
    BUS --> TOF["VL53L0X 0x29"]
    BUS --> IMU["MPU6050 0x68"]
    BUS --> OLED["OLED SSD1306 0x3C"]
    FSR["FSR 402 + 10 kΩ divider"] -- "ADC GPIO34" --> ESP
    LIM["Limit switches ×3"] -- "GPIO25/26/27" --> ESP
    POT["Servo pot wipers ×6 (optional)"] -- "ADC GPIO36/39/35/33/4/13" --> ESP
    ESTOP["E-stop (NC contact 2)"] -- GPIO32 --> ESP
    PCA -- "PWM CH0–CH5" --> SERVO["6× MG996R"]
    PSU["6 V 15–20 A PSU"] -- "fuse → E-stop contact 1" --> PCA
```

## 2. Communication protocols

| Link | Protocol | Wires | Settings |
| --- | --- | --- | --- |
| Raspberry Pi 5 ↔ ESP32 | UART (micro-ROS serial transport) | TX, RX, GND | 115200 baud, 8N1, 3.3 V logic on both sides |
| ESP32 ↔ PCA9685, VL53L0X, MPU6050, OLED | I²C (one shared bus) | SDA, SCL, 3.3 V, GND | 400 kHz (drop to 100 kHz if errors appear) |
| ESP32 ← FSR 402 | Analog (ADC) | 1 signal | 12-bit, ADC1 |
| ESP32 ← limit switches, E-stop | Digital GPIO | 1 signal each | `INPUT_PULLUP` |
| PCA9685 → servos | PWM | 1 signal each | 50 Hz |
| Raspberry Pi 5 ↔ dashboard | Wi-Fi (HTTP + WebSocket) | — | rosbridge_server + web_video_server on the Pi |
| Webcam → Raspberry Pi 5 | USB | — | USB 3 port (blue) |

## 3. ESP32 pin map

| ESP32 pin | Direction | Connects to | Notes |
| --- | --- | --- | --- |
| GPIO21 | I²C SDA | SDA of PCA9685, VL53L0X, MPU6050, OLED | shared bus |
| GPIO22 | I²C SCL | SCL of PCA9685, VL53L0X, MPU6050, OLED | shared bus |
| GPIO16 | UART2 RX | Raspberry Pi 5 pin 8 (GPIO14, TXD) | Pi TX → ESP RX |
| GPIO17 | UART2 TX | Raspberry Pi 5 pin 10 (GPIO15, RXD) | ESP TX → Pi RX |
| GPIO34 | ADC input | FSR 402 divider midpoint | input-only pin, ADC1 (works with Wi-Fi on) |
| GPIO25 | Digital input | Limit switch — base | switch to GND, `INPUT_PULLUP` |
| GPIO26 | Digital input | Limit switch — shoulder | switch to GND, `INPUT_PULLUP` |
| GPIO27 | Digital input | Limit switch — elbow | switch to GND, `INPUT_PULLUP` |
| GPIO32 | Digital input | E-stop contact 2 (NC) to GND | pressed = contact opens = reads HIGH |
| GPIO36, 39, 35, 33 | ADC1 input | Potentiometer wiper of base, shoulder, elbow, wrist pitch servo | optional position feedback, section 11 |
| GPIO4, 13 | ADC2 input | Potentiometer wiper of wrist roll, gripper servo | ADC2 works because the ESP32's Wi-Fi is off |
| 3V3 | Power out | VCC of PCA9685 (logic), VL53L0X, MPU6050, OLED, FSR divider | logic only — never servo power |
| GND | Ground | Common ground (see Power) | |
| USB | Power + data | Raspberry Pi 5 USB port | powers the ESP32; also used for flashing and debug logs |

micro-ROS runs on `Serial2` (GPIO16/17) with `set_microros_serial_transports(Serial2)`. Debug logs stay on USB `Serial`, so they never corrupt the micro-ROS stream.

The same map as firmware constants is in [`firmware/esp32/include/pins.h`](../firmware/esp32/include/pins.h). Change both together.

## 4. Raspberry Pi 5 pin map

| Pi 5 header pin | Function | Connects to |
| --- | --- | --- |
| Pin 8 (GPIO14) | UART0 TXD | ESP32 GPIO16 (RX2) |
| Pin 10 (GPIO15) | UART0 RXD | ESP32 GPIO17 (TX2) |
| Pin 6 | GND | Common ground |
| USB 3 port (blue) | USB | Webcam |
| USB 2 port (black) | USB | ESP32 (power + flashing) |
| USB-C | Power in | Official 27 W (5 V 5 A) supply |

Enable the UART on the Pi with `bash scripts/setup_pi.sh`, or by hand: add `dtparam=uart0=on` to `/boot/firmware/config.txt`, remove `console=serial0,115200` from `/boot/firmware/cmdline.txt`, then reboot.
On the Pi 5, `serial0` and raspi-config's serial option refer to the separate debug UART connector (`/dev/ttyAMA10`); header pins 8/10 need `dtparam=uart0=on`.
The port is then `/dev/ttyAMA0` (check with `ls -l /dev/ttyAMA*`). The micro-ROS agent opens it:

```bash
ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyAMA0 -b 115200
```

If ROS 2 runs in Docker, pass the port and the webcam into the container with `--device /dev/ttyAMA0 --device /dev/video0`.

## 5. I²C devices

| Device | Address | VCC | Mounted on |
| --- | --- | --- | --- |
| PCA9685 servo driver | 0x40 (A0–A5 open) | 3.3 V (logic) | base, near the servo power terminal |
| VL53L0X distance sensor | 0x29 | 3.3 V | gripper, facing forward |
| MPU6050 (GY-521) | 0x68 (AD0 to GND) | 3.3 V | gripper: X axis along the jaws, Z up when level (gripper levelling loop) |
| SSD1306 OLED 0.96" | 0x3C | 3.3 V | base, visible from the front |

No two devices share an address, so no multiplexer is needed. Run `i2cdetect`-style scanning code on the ESP32 first and confirm all four addresses appear.

The VL53L0X and MPU6050 sit on the moving arm, so their I²C wires run past the servos. Twist SDA and SCL each with a GND wire, keep the run under about 50 cm, and leave slack through the rotating base.

## 6. Servo channels (PCA9685)

| Channel | Joint | Servo | Start-up pulse limits (µs) |
| --- | --- | --- | --- |
| CH0 | Base rotation | MG996R | 1000–2000 |
| CH1 | Shoulder | MG996R | 1000–2000 |
| CH2 | Elbow | MG996R | 1000–2000 |
| CH3 | Wrist pitch | MG996R | 1000–2000 |
| CH4 | Wrist roll | MG996R | 1000–2000 |
| CH5 | Gripper | MG996R | 1000–2000 |

Start every servo with the safe 1000–2000 µs range above, then widen each one during calibration (MG996R usually reaches about 500–2500 µs) until the joint reaches its mechanical limit without straining. At 50 Hz the PCA9685 counts 4096 steps per 20 ms, so 1 step ≈ 4.9 µs (1000 µs ≈ 205, 1500 µs ≈ 307, 2000 µs ≈ 410).

Plug each servo into the PCA9685 3-pin header the right way round: brown/black = GND, red = V+, orange/yellow = signal.

## 7. FSR 402 circuit

```
3.3 V ──── FSR 402 ────┬──── GPIO34
                       │
                     10 kΩ
                       │
GND ───────────────────┘
```

No pressure → FSR resistance is very high → GPIO34 reads near 0. Harder squeeze → resistance drops → reading rises. Pick the "stop closing" threshold by testing with the real objects you will grip.

## 8. Power wiring

```
6 V 15–20 A PSU (+) ── 15 A fuse ── E-stop contact 1 (NC) ── PCA9685 V+ terminal ── servos (red)
6 V PSU (−) ──────────────────────────────────────────────── PCA9685 GND terminal ── servos (brown)
                                                              │
                                              1000 µF ≥10 V capacitor across V+ and GND
```

- **Servo supply:** set the PSU's trim pot to 6.0 V with a multimeter before connecting servos. Use 16 AWG (or thicker) wire from the PSU to the PCA9685 terminal. With an adjustable PSU, the buck converter is not needed.
- **Raspberry Pi 5:** its own official 27 W USB-C supply. Never take power for the Pi from the 6 V servo supply.
- **ESP32:** powered over USB from the Pi.
- **Common ground (required):** connect 6 V PSU (−), PCA9685 GND, ESP32 GND and Pi pin 6 together. UART and I²C signals need this shared reference.
- **Never** connect the 6 V rail to the 3V3, 5V or VIN pins of the ESP32 or the Pi.

The PCA9685 board's own copper is thin. If its V+ terminal or traces get warm during long holds, move the servo red wires to a separate screw-terminal bus fed straight from the fuse, and keep only signal and GND on the PCA9685 headers.

## 9. Emergency stop

Use a latching mushroom E-stop button with **two normally-closed (NC) contacts**:

1. **Contact 1** sits in the 6 V servo supply line (section 8). Pressing it cuts all servo power. Its contacts must be rated ≥10 A; if not, let it switch the coil of a 30 A relay that carries the servo current instead.
2. **Contact 2** connects GPIO32 to GND. Pressing it opens the contact, GPIO32 reads HIGH, and the firmware stops sending motion, reports "E-STOP" on the OLED and dashboard, and refuses to move again until the button is released and a reset is sent.

When servo power is cut the arm goes limp and drops under gravity. Keep the workspace clear below the arm, and use the software stop (dashboard stop button, which freezes the arm in place) for normal stopping.

## 10. If your hardware differs

- **ESP32-WROVER board:** GPIO16 and GPIO17 are used by its PSRAM. Move UART2 to GPIO4 (RX) and GPIO13 (TX) with `Serial2.begin(115200, SERIAL_8N1, 4, 13)`.
- **MPU6050 at 0x69:** its AD0 pin is high — tie AD0 to GND, or change `ADDR_MPU6050`.
- **OLED at 0x3D:** some modules use 0x3D — check with the I²C scan.
- **Pins to avoid on the ESP32:** GPIO6–11 (flash), and the strapping pins GPIO0, 2, 5, 12, 15 for switches or sensors.

## 11. Servo position feedback

Optional. It lets the ESP32 measure each joint's real angle for the joint position loop and stall detection ([control-loops.md](control-loops.md#3-joint-position-loop-servo-potentiometer-feedback)). The arm works without it.

1. Open the servo's bottom cover. The potentiometer has three pins; the **middle one is the wiper**.
2. Solder a thin wire to the wiper and bring it out through a small notch in the case.
3. **Measure the wiper voltage first**, with servo power on: move the joint over its whole range and check the multimeter. It must stay **below 3.3 V**. Some MG996R boards feed the pot from the 6 V rail. If yours goes above 3.3 V, add a divider (10 kΩ from the wiper to the pin, 20 kΩ from the pin to GND) before connecting it to the ESP32.
4. Connect it to the ESP32 pin in the table below, and add a 100 nF capacitor from that pin to GND against PWM noise.
5. Calibrate with `servo_calibration` (`f` to check, `k <ch>` to calibrate), then set `fb = true` for that joint in `config.h`.

| Joint | ESP32 pin | ADC |
| --- | --- | --- |
| Base | GPIO36 (VP) | ADC1 |
| Shoulder | GPIO39 (VN) | ADC1 |
| Elbow | GPIO35 | ADC1 |
| Wrist pitch | GPIO33 | ADC1 |
| Wrist roll | GPIO4 | ADC2 |
| Gripper | GPIO13 | ADC2 |

ADC2 pins cannot be read while the ESP32's own Wi-Fi is on. RoboMimic talks to the Pi over UART, so Wi-Fi stays off. If that ever changes, move the wrist roll and gripper feedback to an ADS1115 I²C ADC (address 0x48).
Start with the shoulder and elbow: they carry the most load and gain the most from feedback.
