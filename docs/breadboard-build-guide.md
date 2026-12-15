# RoboMimic — Breadboard Build Guide

This guide shows how to build the RoboMimic electronics on breadboards, one wire at a time, with a check after each stage.
It uses the same pins as [wiring-and-pinmap.md](wiring-and-pinmap.md) and [`firmware/esp32/include/pins.h`](../firmware/esp32/include/pins.h).

**The breadboard carries only 3.3 V logic and signals.** The 6 V servo power (up to 15 A) never goes through a breadboard: it runs on thick wires from the power supply, through the fuse and E-stop, to the PCA9685 screw terminal (section 4, stage 7).

## Contents

1. [Diagrams](#1-diagrams)
2. [Parts list](#2-parts-list)
3. [How the breadboards are laid out](#3-how-the-breadboards-are-laid-out)
4. [Build it, stage by stage](#4-build-it-stage-by-stage)
5. [Complete wire list](#5-complete-wire-list)
6. [Power budget](#6-power-budget)
7. [Troubleshooting](#7-troubleshooting)
8. [From breadboard to a permanent board](#8-from-breadboard-to-a-permanent-board)

## Safety rules (read first)

1. **Unplug all power while you wire:** the USB cable to the ESP32, the Pi's USB-C supply and the 6 V supply's mains plug.
2. **The 6 V supply must never touch the breadboard,** the ESP32's 3V3, 5V or VIN pins, or the Pi.
3. **Mains (220–240 V AC) side of the 6 V supply:** connect L, N and earth with ring/fork terminals, close the terminal cover, and have someone experienced check it before the first switch-on. Never touch the supply's terminals while it is plugged in.
4. **Add one module at a time** and run the check for that stage before you go on. A fault is then always in the last thing you added.
5. **Check polarity twice** on the 1000 µF capacitor (stripe = −) and on every servo plug (brown = GND).
6. With servo power off, the arm goes limp and falls. Keep hands and the table under the arm clear when you test the E-stop.

---

## 1. Diagrams

### 1.1 Full electrical schematic

Every net in the robot. A net label with the same name (for example `GPIO34`) on two places is one wire.

![RoboMimic electrical schematic](images/robomimic-schematic.svg)

| Panel | What it shows |
| --- | --- |
| ESP32 (centre) | Every pin used, where it goes, and pins that stay unconnected |
| A | FSR 402 grip force divider → GPIO34 |
| B | E-stop contact 2 and three limit switches → GPIO32, 25, 26, 27 |
| C | Optional servo potentiometer feedback → GPIO36, 39, 35, 33, 4, 13 |
| D | I²C bus: PCA9685, OLED, MPU6050, VL53L0X |
| E | Raspberry Pi 5: UART, USB, webcam, its own power supply |
| F | 6 V servo power path: PSU → fuse → E-stop contact 1 → PCA9685 → 6 servos |

### 1.2 Breadboard layout (top view)

Hole by hole. Numbers in circles are wires that leave the breadboard (to modules, switches, sensors and the Pi). The list on the right of the picture, and [section 5](#5-complete-wire-list), say where each one goes.

![RoboMimic breadboard layout](images/robomimic-breadboard.svg)

Both pictures are drawn by [`images/make_wiring_diagrams.py`](images/make_wiring_diagrams.py). If a pin changes, edit that script and run `python3 docs/images/make_wiring_diagrams.py` (no extra packages needed), together with `pins.h` and both docs.

---

## 2. Parts list

### 2.1 On the breadboard

| Qty | Part | Used for |
| --- | --- | --- |
| 2 | 830-point breadboard with removable power rails | Left and right board, ESP32 across the middle |
| 1 | ESP32 DevKit V1, ESP32-WROOM-32, 38 pins | Main controller |
| 1 | 10 kΩ resistor | FSR divider |
| 4 | 100 nF ceramic capacitor (marked `104`) | Noise filter on E-stop and the 3 limit switch inputs |
| 6 | 100 nF ceramic capacitor | Optional: one per servo feedback wire |
| ~25 | Male–male jumper wires, assorted lengths | On-board jumpers |
| ~40 | Female–male jumper wires, 20 cm (and some 30–40 cm) | From module pins to the breadboard |
| 1 | USB cable for the ESP32 (micro-USB or USB-C, check your board) | ESP32 ↔ Pi 5 |

### 2.2 Modules and parts off the breadboard

| Qty | Part | Notes |
| --- | --- | --- |
| 1 | PCA9685 16-channel servo driver | I²C 0x40, on the base |
| 1 | SSD1306 OLED 0.96", I²C, 4 pins | I²C 0x3C, on the base |
| 1 | MPU6050 (GY-521) | I²C 0x68, on the gripper |
| 1 | VL53L0X distance sensor module | I²C 0x29, on the gripper |
| 1 | FSR 402 force sensor | On the gripper jaw |
| 3 | Micro limit switch with lever (COM / NO / NC) | Base, shoulder, elbow |
| 1 | Latching mushroom E-stop, **2 × NC contacts**, contacts ≥ 10 A | Cuts servo power and tells the ESP32 |
| 6 | MG996R servo | CH0–CH5 |
| 1 | Raspberry Pi 5 + official 27 W USB-C supply | |
| 1 | USB webcam | |
| 3 | Female–female jumper wires | Pi GPIO header → breadboard needs female–male; keep spares |

### 2.3 Servo power (heavy current, not on a breadboard)

| Qty | Part | Notes |
| --- | --- | --- |
| 1 | 6 V 15–20 A switching power supply (adjustable, with trim pot) | Set to 6.0 V before use |
| 1 | Inline blade fuse holder + 15 A fuse | Right after the PSU + terminal |
| 1 | 1000 µF electrolytic capacitor, ≥ 10 V (16 V or 25 V is better) | Across PCA9685 V+ and GND |
| 2 m | 16 AWG (1.5 mm²) wire, red and black | PSU → fuse → E-stop → PCA9685 |
| — | Ring/fork crimp terminals, heat shrink | For the PSU screw terminals |
| 1 | Mains cable with plug | For the PSU, earth connected |

### 2.4 Tools

Digital multimeter (with continuity beep), wire stripper, small screwdriver, soldering iron (for FSR and limit switch leads), heat shrink.

---

## 3. How the breadboards are laid out

### 3.1 Why two breadboards

A 38-pin ESP32 DevKit is too wide for one breadboard: on a single board it covers every hole on one side. So the ESP32 bridges two boards:

- **Left board:** remove its **right** power rail. Keep the left rail.
- **Right board:** remove its **left** power rail. Keep the right rail.
- Put the boards side by side and push the ESP32 in so its **left pin row goes into column j of the left board** and its **right pin row into column a of the right board**. Slide the right board until both rows drop in without bending pins, then stick both boards down on a piece of plywood or acrylic.

Every ESP32 pin now has 4 free holes next to it: f–i on the left board, b–e on the right board.

If your breadboard's rails cannot be removed, use a 38-pin ESP32 screw-terminal expansion board instead and wire each pin from its terminal. The rest of this guide stays the same.

### 3.2 Hole names

`L` or `R` = board, then the column letter, then the row number. **`Rb50`** = right board, column b, row 50. `L+`, `L−` = left board's red (+) and blue (−) rail; `R+`, `R−` the same on the right board.

Remember how a breadboard connects inside:

- In each row, holes **a–e are one strip** and **f–j are another strip**. The centre gap separates them.
- Each power rail is one long strip, top to bottom. **Many 830 boards split each rail in the middle** (around row 30–35, the red/blue line has a break). Check with the multimeter's continuity beep from row 1 to row 63 of each rail. If it is split, add a short jumper across the break.

### 3.3 ESP32 position

ESP32 **chip side up, antenna toward row 45, USB connector toward row 63** (the bottom edge, so the cable comes out cleanly). Pins occupy rows 45–63.

| Row | Left row (left board, column j) | Used for | Right row (right board, column a) | Used for |
| --- | --- | --- | --- | --- |
| 45 | **3V3** | 3.3 V for all logic | **GND** | ground |
| 46 | EN | — | IO23 | — |
| 47 | **VP / IO36** | feedback CH0 (optional) | **IO22** | I²C SCL |
| 48 | **VN / IO39** | feedback CH1 (optional) | TX0 | — (USB serial) |
| 49 | **IO34** | FSR | RX0 | — (USB serial) |
| 50 | **IO35** | feedback CH2 (optional) | **IO21** | I²C SDA |
| 51 | **IO32** | E-stop contact 2 | GND | ground |
| 52 | **IO33** | feedback CH3 (optional) | IO19 | — |
| 53 | **IO25** | limit switch base | IO18 | — |
| 54 | **IO26** | limit switch shoulder | IO5 | — |
| 55 | **IO27** | limit switch elbow | **IO17** | UART TX2 → Pi |
| 56 | IO14 | — | **IO16** | UART RX2 ← Pi |
| 57 | IO12 | — | **IO4** | feedback CH4 (optional) |
| 58 | **GND** | ground | IO0 | — (boot button) |
| 59 | **IO13** | feedback CH5 (optional) | IO2 | — |
| 60 | SD2 | — | IO15 | — |
| 61 | SD3 | — | SD1 | — |
| 62 | CMD | — | SD0 | — |
| 63 | 5V | **not connected** | CLK | — |

> **Always go by the label printed next to each pin.** Some clone boards order their pins differently, and a 30-pin board is completely different. If your board's labels don't match this table, use the same GPIO numbers on the holes next to the right pins, and the build still works.

**Never connect:** 5V, EN, IO0, IO2, IO5, IO12, IO15 (boot "strapping" pins) and SD0–SD3 / CMD / CLK (the flash chip).

### 3.4 The "extension strip" trick

The E-stop, limit switch and feedback rows need a capacitor to GND, but the ESP32's holes (f–i on the left board) are far from the GND rail. So each of those rows gets a short jumper across the centre gap, from **f** to **e**. The a–e strip of that row is then the same pin, right next to the left rails. The capacitor goes from hole **a** to the **L−** rail, and the off-board wire goes into hole **c**.

### 3.5 Wire colours

Use the same colours every time; it makes faults easy to see.

| Colour | Meaning |
| --- | --- |
| Red | 3.3 V |
| Black | GND |
| Blue | I²C SDA |
| Yellow | I²C SCL |
| Green | UART to the Pi |
| Orange | FSR signal |
| Purple | E-stop and limit switch signals |
| Grey / white | Servo feedback signals |

---

## 4. Build it, stage by stage

Every stage ends with a **Check**. Do not go on until it passes.

### Stage 1 — Boards, rails and ESP32

1. Prepare the two boards as in [3.1](#31-why-two-breadboards) and fix them down.
2. Push the ESP32 in: left pin row in **left board column j, rows 45–63**; right pin row in **right board column a, rows 45–63**; antenna toward row 45.
3. Red jumper **Lf45 → L+** (ESP32 3V3 to the left + rail).
4. Black jumper **Lf58 → L−** (ESP32 GND to the left − rail).
5. Black jumper **Re45 → R−** (ESP32 GND to the right − rail).
6. Long red jumper from the **top of L+ to the top of R+**, and long black jumper from the **top of L− to the top of R−**. Both 3.3 V rails and both GND rails are now one.
7. If a rail is split in the middle, bridge it ([3.2](#32-hole-names)).

**Check 1**

- Power still off. Multimeter on resistance between **L+ and L−**: it must not beep or read near 0 Ω. (A few hundred Ω or more is normal with the ESP32 plugged in.)
- Plug the ESP32's USB into your laptop (or the Pi). Measure **L+ to L−** and **R+ to R−**: both **3.2–3.4 V**.
- Measure **ESP32 5V pin (row 63) to GND**: about 5 V. Nothing must be plugged into that row.
- Flash the firmware and open the serial monitor (115200 baud). From `firmware/esp32`, in a terminal where ROS 2 is **not** sourced:

```bash
pio run -t upload && pio device monitor
```

  You should see `[i2c] devices:` with nothing after it yet, and `[servo] no PCA9685 at 0x40 ...`. That is expected at this stage.

Unplug USB before stage 2.

### Stage 2 — I²C bus and the four I²C modules

Build the two bus rows on the right board:

1. Blue jumper **Rb50 → Ra30** (GPIO21 to the SDA bus row).
2. Short blue jumper **Re30 → Rf30**. Row 30, holes a–j, is now the **SDA bus**.
3. Yellow jumper **Rb47 → Ra33** (GPIO22 to the SCL bus row).
4. Short yellow jumper **Re33 → Rf33**. Row 33, holes a–j, is now the **SCL bus**.

Then connect each module with 4 female–male jumpers. **Read the labels on each module's pins; the pin order differs between makers.**

| Module | VCC / VIN | GND | SDA | SCL | Other pins |
| --- | --- | --- | --- | --- | --- |
| PCA9685 (either 6-pin logic header) | ⑨ **R+20** | ⑩ **R−20** | ① **Rb30** | ⑤ **Rb33** | OE: not connected. **V+ on the logic header: not connected** (that is the servo supply) |
| SSD1306 OLED | ⑪ **R+22** | ⑫ **R−22** | ② **Rc30** | ⑥ **Rc33** | Some OLEDs label SCL as `SCK` and VCC as `VDD` |
| MPU6050 (GY-521) | ⑬ **R+24** | ⑭ **R−24** | ③ **Rd30** | ⑦ **Rd33** | AD0 → GND (any R− hole) for address 0x68. INT, XDA, XCL: not connected |
| VL53L0X | ⑮ **R+26** | ⑯ **R−26** | ④ **Rg30** | ⑧ **Rg33** | XSHUT, GPIO1: not connected |

Notes:

- All four modules run on **3.3 V** from the ESP32. Don't use 5 V: the ESP32's pins are 3.3 V only, and these modules' I²C lines are pulled up to their VCC.
- No extra pull-up resistors: every module already has its own.
- For the bench test, keep the MPU6050 and VL53L0X near the breadboard. When they move to the gripper, twist each of SDA and SCL with a GND wire, keep the run under 50 cm, and leave slack through the rotating base (see [wiring-and-pinmap.md](wiring-and-pinmap.md), section 5).

**Check 2**

- Power off: no beep between **R+ and R−**.
- Plug USB in and reset the ESP32 (EN button). The serial monitor shows:

```
[i2c] devices: 0x29 0x3C 0x40 0x68 0x70
[servo] PCA9685 found
[imu] MPU6050 found, gyro calibrated
[tof] VL53L0X found
```

  `0x70` is the PCA9685's "all-call" address; it's normal. The OLED should show the status screen.
- If one address is missing, that module's 4 wires are the fault. See [Troubleshooting](#7-troubleshooting).

Unplug USB before stage 3.

### Stage 3 — UART link to the Raspberry Pi 5

The Pi's GPIO header, seen from above with the USB ports pointing away from you: pin 1 is the corner pin nearest the SD card slot. Odd pins are on the inner row and even pins on the outer row. **Pins 2 and 4 next to pin 6 are 5 V**: don't slip.

| Wire | Pi 5 header pin | Breadboard hole | ESP32 pin |
| --- | --- | --- | --- |
| ⑰ green | **pin 8** (GPIO14, TXD) | **Rc56** | GPIO16 (RX2) |
| ⑱ green | **pin 10** (GPIO15, RXD) | **Rc55** | GPIO17 (TX2) |
| ⑲ black | **pin 6** (GND) | **R−40** | GND |

TX always goes to RX. Then plug the ESP32's USB cable into the Pi's **black USB 2 port**. The Pi now powers the ESP32.

**Check 3**

- On the Pi, the UART must be enabled once with `bash scripts/setup_pi.sh` (or by hand, see [wiring-and-pinmap.md §4](wiring-and-pinmap.md#4-raspberry-pi-5-pin-map)). Then:

```bash
ls -l /dev/ttyAMA0
ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyAMA0 -b 115200
```

- The agent prints `session established`, and the OLED's agent line changes from `WAITING` to `CONNECTED`. In another terminal, `ros2 topic list` shows the `/arm/...` topics.
- No session: swap the two green wires (TX/RX crossed the wrong way is the most common fault), then check the GND wire.

### Stage 4 — FSR 402 grip force sensor

The FSR's two leads are interchangeable. Don't solder straight onto the FSR's tabs (the plastic melts): use a crimp connector or push a 2-pin female header onto them.

1. ⑳ FSR lead 1 → **Lc20**. Red jumper **La20 → L+**. Lead 1 now gets 3.3 V.
2. ㉑ FSR lead 2 → **Lc22**. **10 kΩ** resistor from **La22** to **L−**.
3. Orange jumper **Le22 → Lf49**. Row 22 (lead 2 + resistor) is the divider midpoint; row 49 is GPIO34.

**Check 4**

- USB in. Multimeter between **Lc22 and L−**: near **0 V** with no touch, rising to about 1–3 V when you squeeze the FSR.
- In `firmware/esp32/include/config.h` set `FSR_ENABLED = true`, then flash again. Or use the calibration tool (`firmware/servo_calibration`, command `f`), which prints the raw FSR value.

### Stage 5 — E-stop contact 2 and the limit switches

These four inputs use the ESP32's internal pull-up. Each switch connects its pin to GND.

First the extension strips and filter capacitors (see [3.4](#34-the-extension-strip-trick)):

| Row | ESP32 pin | Purple jumper | 100 nF capacitor |
| --- | --- | --- | --- |
| 51 | GPIO32 (E-stop) | **Lf51 → Le51** | **La51 → L−** |
| 53 | GPIO25 (limit base) | **Lf53 → Le53** | **La53 → L−** |
| 54 | GPIO26 (limit shoulder) | **Lf54 → Le54** | **La54 → L−** |
| 55 | GPIO27 (limit elbow) | **Lf55 → Le55** | **La55 → L−** |

Then the switch wires:

| Switch | Contact used | Wire 1 | Wire 2 | Behaviour |
| --- | --- | --- | --- | --- |
| E-stop, contact 2 | **NC** (normally closed) | ㉒ **Lc51** | ㉓ **L−36** | Released: closed → pin LOW. **Pressed: opens → pin HIGH** |
| Limit switch base | **COM + NO** | ㉔ NO → **Lc53** | ㉕ COM → **L−38** | Free: pin HIGH. **Hit: pin LOW** |
| Limit switch shoulder | **COM + NO** | ㉖ NO → **Lc54** | ㉗ COM → **L−40** | same |
| Limit switch elbow | **COM + NO** | ㉘ NO → **Lc55** | ㉙ COM → **L−42** | same |

Why NC for the E-stop: if its wire breaks or falls out, the pin goes HIGH, which reads as "stop". A broken wire can never hide a pressed E-stop.

The E-stop's *other* NC contact (contact 1) is in the servo power line, stage 7. Both contacts are on the same button.

**Check 5** (power off, USB unplugged)

- Continuity beep between **Lc51 and L−**: beeps when the E-stop is released, silent when pressed.
- Continuity between **Lc53 / Lc54 / Lc55 and L−**: silent when free, beeps when you press that switch's lever.

> The current firmware does not read GPIO32, 25, 26 and 27 yet. `/arm/status` bits 0–3 (E-stop, limits) are reserved for this wiring. Wire it now, so it is ready when that code lands.

### Stage 6 — Servo position feedback (optional)

Skip this stage unless you have opened the servos and added a wire to each potentiometer wiper, as in [wiring-and-pinmap.md §11](wiring-and-pinmap.md#11-servo-position-feedback). Do the shoulder and elbow first.

**Measure each wiper first,** with servo power on and the joint moved over its whole range: it must stay **below 3.3 V**. If it goes higher, solder a 10 kΩ resistor in series in the wiper wire at the servo, and add a 20 kΩ resistor from that row's hole **b** to **L−** on the breadboard.

| Joint | ESP32 pin | Jumper across the gap | 100 nF | Wiper wire |
| --- | --- | --- | --- | --- |
| CH0 base | GPIO36 | **Lf47 → Le47** | **La47 → L−** | ㉚ **Lc47** |
| CH1 shoulder | GPIO39 | **Lf48 → Le48** | **La48 → L−** | ㉛ **Lc48** |
| CH2 elbow | GPIO35 | **Lf50 → Le50** | **La50 → L−** | ㉜ **Lc50** |
| CH3 wrist pitch | GPIO33 | **Lf52 → Le52** | **La52 → L−** | ㉝ **Lc52** |
| CH4 wrist roll | GPIO4 | **Re57 → Rf57** | **Rj57 → R−** | ㉞ **Rh57** |
| CH5 gripper | GPIO13 | **Lf59 → Le59** | **La59 → L−** | ㉟ **Lc59** |

The servo's own GND (brown wire) and the breadboard GND are already joined through the PCA9685 (stage 7), so the wiper voltage has the right reference.

**Check 6:** flash `firmware/servo_calibration`, type `f`. Each fitted wire shows a raw value that changes smoothly as the joint moves. Then calibrate each one with `k <ch>` and set `feedback = true` for that joint in `config.h`.

### Stage 7 — Servo power (off the breadboard)

Wire this with the PSU **unplugged from the mains**. Use 16 AWG wire, crimp terminals on the PSU end, and tighten all screw terminals.

```
PSU +V ──[15 A fuse]──[E-stop contact 1 (NC)]──► PCA9685 V+ screw terminal ──► servo red wires
PSU −V ──────────────────────────────────────────► PCA9685 GND screw terminal ─► servo brown wires
                                                   │
                                       1000 µF across V+ and GND (stripe/− to GND)
```

1. Set the supply: plug in the PSU with **nothing connected to its output**, measure +V to −V, and turn its trim pot (marked `V.ADJ`) until it reads **6.0 V**. Unplug it again.
2. Red 16 AWG from **PSU +V** → **fuse holder** → **E-stop contact 1** (the NC pair) → **PCA9685 V+ screw terminal**.
3. Black 16 AWG from **PSU −V** → **PCA9685 GND screw terminal**. Use the PSU's `−V` (or `COM`) terminal, never the earth (⏚) terminal.
4. **1000 µF capacitor** across the PCA9685's V+ and GND: the longer leg (+) to V+, the striped side (−) to GND. Many PCA9685 boards have a solder pad for it marked `C2`.
5. **Common ground:** the PCA9685 board joins its screw-terminal GND to its logic GND internally. So the GND wire from the PCA9685 logic header to the breadboard (⑩) is what joins the servo ground with the ESP32 and Pi ground. **Don't add a second wire from the PSU to the breadboard:** servo current would then share the thin breadboard wires.
6. Don't plug in any servos yet.

**Check 7a — no servos**

- Plug the PSU into the mains. At the PCA9685 screw terminal, V+ to GND reads **6.0 V**, with the + on V+.
- **Press the E-stop:** it must drop to **0 V**. Release it (twist the knob): back to 6.0 V.
- Breadboard **L+ to L−** still 3.2–3.4 V, and nothing on the breadboard is warm.

**Check 7b — one servo at a time**

1. Flash `firmware/servo_calibration` and open the serial monitor.
2. Unplug the PSU. Plug **one** servo into **CH0**: brown/black to the pin marked GND (or `−`), red to V+, orange/yellow to PWM. The PCA9685's header rows are usually labelled; GND is the outer row on most boards.
3. Plug the PSU in. Type `c 0` to centre it at 1500 µs. The servo should move once and hold.
4. Follow the calibration procedure in the tool's help (`h`) and in [wiring-and-pinmap.md §6](wiring-and-pinmap.md#6-servo-channels-pca9685), then add the next servo.

| Channel | Joint |
| --- | --- |
| CH0 | Base rotation |
| CH1 | Shoulder |
| CH2 | Elbow |
| CH3 | Wrist pitch |
| CH4 | Wrist roll |
| CH5 | Gripper |

### Stage 8 — Full system

1. Webcam into the Pi's **blue USB 3 port**.
2. Pi on its **own 27 W USB-C supply**.
3. Start the stack as in the [README](../README.md) and drive the arm from the dashboard.

---

## 5. Complete wire list

Tick each line off as you place it. `L±` / `R±` means any hole of that rail.

### 5.1 On-board jumpers and parts

| # | From | To | Colour / part | Purpose |
| --- | --- | --- | --- | --- |
| J1 | Lf45 | L+ | red | ESP32 3V3 → left 3.3 V rail |
| J2 | Lf58 | L− | black | ESP32 GND → left GND rail |
| J3 | Re45 | R− | black | ESP32 GND → right GND rail |
| J4 | L+ (top) | R+ (top) | red | join 3.3 V rails |
| J5 | L− (top) | R− (top) | black | join GND rails |
| J6 | Rb50 | Ra30 | blue | GPIO21 → SDA bus |
| J7 | Re30 | Rf30 | blue | SDA bus across the gap |
| J8 | Rb47 | Ra33 | yellow | GPIO22 → SCL bus |
| J9 | Re33 | Rf33 | yellow | SCL bus across the gap |
| J10 | La20 | L+ | red | 3.3 V to FSR lead 1 |
| J11 | La22 | L− | **10 kΩ** | FSR divider bottom |
| J12 | Le22 | Lf49 | orange | divider midpoint → GPIO34 |
| J13 | Lf51 | Le51 | purple | GPIO32 extension strip |
| J14 | Lf53 | Le53 | purple | GPIO25 extension strip |
| J15 | Lf54 | Le54 | purple | GPIO26 extension strip |
| J16 | Lf55 | Le55 | purple | GPIO27 extension strip |
| J17 | La51 | L− | **100 nF** | E-stop input filter |
| J18 | La53 | L− | **100 nF** | limit base filter |
| J19 | La54 | L− | **100 nF** | limit shoulder filter |
| J20 | La55 | L− | **100 nF** | limit elbow filter |
| J21 | Lf47 | Le47 | grey | GPIO36 extension (optional) |
| J22 | Lf48 | Le48 | grey | GPIO39 extension (optional) |
| J23 | Lf50 | Le50 | grey | GPIO35 extension (optional) |
| J24 | Lf52 | Le52 | grey | GPIO33 extension (optional) |
| J25 | Lf59 | Le59 | grey | GPIO13 extension (optional) |
| J26 | Re57 | Rf57 | grey | GPIO4 extension (optional) |
| J27–J31 | La47, La48, La50, La52, La59 | L− | **100 nF** each | feedback filters (optional) |
| J32 | Rj57 | R− | **100 nF** | GPIO4 feedback filter (optional) |

### 5.2 Off-board wires (the numbers in circles)

| # | Breadboard hole | Goes to | ESP32 net |
| --- | --- | --- | --- |
| 1 | Rb30 | PCA9685 SDA | GPIO21 |
| 2 | Rc30 | OLED SDA | GPIO21 |
| 3 | Rd30 | MPU6050 SDA | GPIO21 |
| 4 | Rg30 | VL53L0X SDA | GPIO21 |
| 5 | Rb33 | PCA9685 SCL | GPIO22 |
| 6 | Rc33 | OLED SCL | GPIO22 |
| 7 | Rd33 | MPU6050 SCL | GPIO22 |
| 8 | Rg33 | VL53L0X SCL | GPIO22 |
| 9 | R+20 | PCA9685 VCC | 3V3 |
| 10 | R−20 | PCA9685 GND | GND |
| 11 | R+22 | OLED VCC | 3V3 |
| 12 | R−22 | OLED GND | GND |
| 13 | R+24 | MPU6050 VCC | 3V3 |
| 14 | R−24 | MPU6050 GND (and AD0 into any R− hole) | GND |
| 15 | R+26 | VL53L0X VIN | 3V3 |
| 16 | R−26 | VL53L0X GND | GND |
| 17 | Rc56 | Pi pin 8 (GPIO14 TXD) | GPIO16 RX2 |
| 18 | Rc55 | Pi pin 10 (GPIO15 RXD) | GPIO17 TX2 |
| 19 | R−40 | Pi pin 6 (GND) | GND |
| 20 | Lc20 | FSR 402 lead 1 | 3V3 |
| 21 | Lc22 | FSR 402 lead 2 | GPIO34 |
| 22 | Lc51 | E-stop contact 2, terminal 1 | GPIO32 |
| 23 | L−36 | E-stop contact 2, terminal 2 | GND |
| 24 | Lc53 | Limit switch base, NO | GPIO25 |
| 25 | L−38 | Limit switch base, COM | GND |
| 26 | Lc54 | Limit switch shoulder, NO | GPIO26 |
| 27 | L−40 | Limit switch shoulder, COM | GND |
| 28 | Lc55 | Limit switch elbow, NO | GPIO27 |
| 29 | L−42 | Limit switch elbow, COM | GND |
| 30 | Lc47 | CH0 base pot wiper (optional) | GPIO36 |
| 31 | Lc48 | CH1 shoulder pot wiper (optional) | GPIO39 |
| 32 | Lc50 | CH2 elbow pot wiper (optional) | GPIO35 |
| 33 | Lc52 | CH3 wrist pitch pot wiper (optional) | GPIO33 |
| 34 | Rh57 | CH4 wrist roll pot wiper (optional) | GPIO4 |
| 35 | Lc59 | CH5 gripper pot wiper (optional) | GPIO13 |
| — | ESP32 USB | Pi 5 black USB 2 port | 5 V power + flashing |

### 5.3 Heavy wiring (16 AWG, not on a breadboard)

| From | To | Notes |
| --- | --- | --- |
| PSU +V | fuse holder in | 15 A fuse |
| fuse holder out | E-stop contact 1, terminal 1 | NC contact, ≥ 10 A |
| E-stop contact 1, terminal 2 | PCA9685 V+ screw terminal | |
| PSU −V | PCA9685 GND screw terminal | never the earth terminal |
| 1000 µF + | PCA9685 V+ | |
| 1000 µF − (stripe) | PCA9685 GND | |
| PCA9685 CH0–CH5 headers | 6 × MG996R | brown = GND, red = V+, orange = PWM |

---

## 6. Power budget

| Rail | Source | Loads | Typical | Worst case |
| --- | --- | --- | --- | --- |
| 3.3 V (breadboard) | ESP32's on-board regulator, fed from USB | ESP32 (Wi-Fi off) ~80 mA, PCA9685 logic ~10 mA, OLED ~20 mA, VL53L0X ~20 mA, MPU6050 ~4 mA, FSR < 1 mA | ~140 mA | ~200 mA — well inside the regulator's limit |
| 5 V USB | Pi 5 USB port | ESP32 board | ~150 mA | ~250 mA |
| 6 V servo | 6 V 15–20 A PSU | 6 × MG996R: ~0.2 A each moving, ~2.5 A each stalled | 2–5 A | 15 A (all stalled), hence the 15 A fuse |
| 5 V Pi | Official 27 W USB-C | Pi 5 + webcam | 2–3 A | 5 A |

Never draw extra 3.3 V loads (LED strips, a second servo driver's servo side) from the breadboard rails.

---

## 7. Troubleshooting

| Symptom | Likely cause | Fix |
| --- | --- | --- |
| 3.3 V rail reads 0 V | J1 missing, or ESP32 not seated in the right holes | Check Lf45 is in the 3V3 row; reseat the ESP32 |
| 3.3 V rail much lower than 3.2 V, or ESP32 hot | Short between 3.3 V and GND | Unplug, remove modules one at a time until the short goes away |
| Half of a rail dead | Rail split in the middle | Bridge the break ([3.2](#32-hole-names)) |
| `[i2c] devices:` shows nothing | SDA/SCL swapped, or bus rows not bridged, or no common GND | Check J6–J9; GPIO21 = SDA, GPIO22 = SCL |
| One I²C address missing | That module's VCC/GND/SDA/SCL wire | Re-check its 4 wires against its own pin labels |
| `0x69` instead of `0x68` | MPU6050 AD0 high | Tie AD0 to GND |
| `0x3D` instead of `0x3C` | OLED module variant | Change `ADDR_OLED` in `pins.h` |
| I²C works, then fails when servos move | Long gripper wires picking up noise | Twist SDA and SCL with GND, shorten, set `I2C_CLOCK_HZ` to 100000 |
| micro-ROS agent never connects | TX/RX not crossed, UART not enabled on the Pi, wrong port | Swap the green wires; run `scripts/setup_pi.sh`; use `/dev/ttyAMA0` |
| ESP32 resets when servos start | Servo supply sharing the USB/3.3 V path, or missing 1000 µF capacitor | Servo power only from the 6 V PSU; fit the capacitor |
| Servos jitter or don't move | 6 V not reaching the screw terminal, E-stop pressed, or no common ground | Measure 6 V at the terminal; release E-stop; check wire ⑩ |
| FSR reads full scale all the time | FSR and 10 kΩ swapped, or J12 into the wrong row | 10 kΩ goes from the GPIO34 side to GND |
| Limit switch input jumps by itself | Long switch wires near servo cables | Keep the 100 nF; if still noisy, add a 10 kΩ pull-up from the pin row's hole b to L+ |
| Fuse blows | Short in heavy wiring, servo plugged in backwards, or a joint stalled against its stop | Check polarity; narrow that joint's limits in `config.h` |

---

## 8. From breadboard to a permanent board

Breadboard contacts loosen with vibration, and the arm vibrates. Once every stage passes:

1. Rebuild the same circuit on a 7 × 9 cm (or larger) perfboard, with 2 × 19-pin female headers for the ESP32 so it can be unplugged.
2. Use JST-XH or screw terminals for every wire that leaves the board (I²C to the gripper, FSR, switches, Pi UART), so the arm can be taken apart without touching solder.
3. Keep the same pins, the same 100 nF filters, and the same rule: no servo current on the logic board.
4. Run the same checks (stages 1–7) again on the finished board before connecting the servos.
