# RoboMimic — ROS 2 Architecture

ROS 2 **Humble** runs on the Raspberry Pi 5. The ESP32 runs **micro-ROS** and joins the same ROS 2 graph through the **micro-ROS agent** over the UART link (see [wiring-and-pinmap.md](wiring-and-pinmap.md)).

## 1. Running Humble on the Raspberry Pi 5

ROS 2 Humble is built for **Ubuntu 22.04**, but Ubuntu 22.04 has no official image for the Raspberry Pi 5 (Pi 5 support starts with Ubuntu 23.10 / 24.04). Run it like this:

- **Host OS:** Raspberry Pi OS (64-bit, Bookworm).
- **ROS 2 Humble:** inside Docker, from the official `ros:humble` arm64 image.
- **Container flags:** `--network host` (DDS discovery, rosbridge and the video stream), `--device /dev/ttyAMA0` (ESP32 link), `--device /dev/video0` (webcam).

```bash
docker run -it --network host --device /dev/ttyAMA0 --device /dev/video0 -v ~/robomimic_ws:/ws ros:humble
```

Alternative with no Docker: Ubuntu 24.04 + ROS 2 **Jazzy**, which installs natively on the Pi 5. The nodes below work the same on either.

## 2. Node graph

```mermaid
flowchart LR
    subgraph PI["Raspberry Pi 5 — ROS 2 Humble"]
        TRK["arm_tracker<br/>(webcam + MediaPipe)"]
        MAP["motion_mapper<br/>(calibration, One Euro filter)"]
        REC["motion_recorder<br/>(record / replay)"]
        RSP["robot_state_publisher<br/>+ joint_state_bridge<br/>(digital twin)"]
        AUTO["autonomous_planner<br/>(scan, centring + approach PID, IK)"]
        MODE["mode_manager<br/>(teleop / manual / auto / replay)"]
        AGENT["micro_ros_agent<br/>(serial /dev/ttyAMA0)"]
        RB["rosbridge_server<br/>:9090"]
        WVS["web_video_server<br/>:8080"]
    end
    subgraph ESP["ESP32 — micro-ROS"]
        CTRL["arm_controller<br/>(motion profile, joint / force / level PID,<br/>sensors, OLED)"]
    end
    WEB["Browser dashboard<br/>(roslibjs)"]

    TRK -- /human/arm_angles --> MAP
    TRK -- /tracker/image --> WVS
    MAP -- /teleop/joint_targets --> MODE
    AUTO -- /auto/joint_targets --> MODE
    REC -- /replay/joint_targets --> MODE
    MODE -- /arm/joint_commands --> REC
    AGENT -- "/arm/joint_feedback, /arm/joint_measured, /arm/distance_mm" --> RSP
    RSP -- "TF, /tof/range" --> RVIZ["RViz on a laptop"]
    RB -- "/manual/joint_targets, /dashboard/mode" --> MODE
    MODE -- "/arm/joint_commands, /arm/enable" --> AGENT
    AGENT <-- "UART (XRCE-DDS)" --> CTRL
    AGENT -- "/arm/joint_feedback, /arm/distance_mm, /arm/grip_force, /arm/vibration, /arm/status" --> MODE
    AGENT -- sensor topics --> AUTO
    RB <-- WebSocket --> WEB
    WVS -- MJPEG --> WEB
```

## 3. Nodes

| Node | Runs on | Package / language | Job |
| --- | --- | --- | --- |
| `arm_tracker` | Pi | `robomimic_vision` (Python) | Opens the webcam, runs MediaPipe Pose + Hands on the right arm, computes human joint angles (3D, in a torso-fixed frame) including wrist roll and hand open/closed, publishes an annotated image for the dashboard |
| `motion_mapper` | Pi | `robomimic_control` (Python) | Maps human angles to robot angles with per-joint calibration, applies One Euro smoothing (or EMA) and a dead band, holds position when tracking is lost |
| `autonomous_planner` | Pi | `robomimic_control` (Python) | Feature 5: sweeps the base while reading the distance sensor, centres on the object (extremum-seeking PID), approaches it (distance PID + inverse kinematics), grips with the ESP32 force loop, places it at the drop point |
| `mode_manager` | Pi | `robomimic_control` (Python) | Picks which target stream drives the arm (teleop, manual, auto or replay), forwards it to the ESP32, publishes the current mode |
| `motion_recorder` | Pi | `robomimic_control` (Python) | Records `/arm/joint_commands` to JSON and plays recordings back in `replay` mode |
| `joint_state_bridge` + `robot_state_publisher` | Pi | `robomimic_description` (Python, URDF) | Digital twin: servo angles → `/joint_states` → TF for RViz; VL53L0X → `/tof/range` |
| `micro_ros_agent` | Pi | `micro_ros_agent` | Bridges the ESP32's micro-ROS node into ROS 2 over `/dev/ttyAMA0` at 115200 baud |
| `rosbridge_server` | Pi | `rosbridge_server` | WebSocket on port 9090 so the browser dashboard can publish and subscribe with roslibjs |
| `web_video_server` | Pi | `web_video_server` | Streams `/tracker/image` to the browser as MJPEG on port 8080 |
| `arm_controller` | ESP32 | firmware (C++, PlatformIO + micro_ros_platformio) | Drives the six servos through the PCA9685 with a trapezoidal motion profile, runs the joint position, grip force and levelling PID loops ([control-loops.md](control-loops.md)), reads all sensors, runs the safety checks locally, shows status on the OLED |

## 4. Topics

| Topic | Type | From → To | Rate | Contents |
| --- | --- | --- | --- | --- |
| `/human/arm_angles` | `std_msgs/Float32MultiArray` | arm_tracker → motion_mapper | ~20 Hz | 6 values: base, shoulder, elbow, wrist pitch, wrist roll (deg), hand closed (0–1) |
| `/tracker/image` | `sensor_msgs/Image` | arm_tracker → web_video_server | ~10 Hz | Camera image with landmarks drawn |
| `/teleop/joint_targets` | `std_msgs/Float32MultiArray` | motion_mapper → mode_manager | ~20 Hz | 6 robot joint angles (deg) |
| `/manual/joint_targets` | `std_msgs/Float32MultiArray` | dashboard → mode_manager | on change | 6 joint angles from the sliders |
| `/auto/joint_targets` | `std_msgs/Float32MultiArray` | autonomous_planner → mode_manager | ~20 Hz | 6 joint angles |
| `/replay/joint_targets` | `std_msgs/Float32MultiArray` | motion_recorder → mode_manager | 20 Hz while playing | 6 joint angles |
| `/dashboard/mode` | `std_msgs/String` | dashboard, recorder, planner → mode_manager | on change | `teleop`, `manual`, `auto` or `replay` |
| `/recorder/command`, `/recorder/state` | `std_msgs/String` | dashboard ↔ motion_recorder | on change | `record <name>`, `stop`, `play <name>`, `loop <name>`, `list` |
| `/auto/command`, `/auto/state` | `std_msgs/String` | dashboard ↔ autonomous_planner | on change | `start`, `stop` / current state or result |
| `/robomimic/mode` | `std_msgs/String` | mode_manager → dashboard | 1 Hz + on change | Current mode |
| `/arm/joint_commands` | `std_msgs/Float32MultiArray` | mode_manager → ESP32 | ~20 Hz | 6 final joint angles (deg) |
| `/arm/enable` | `std_msgs/Bool` | mode_manager → ESP32 | on change | `false` = software stop (hold position) |
| `/arm/grip_force_setpoint` | `std_msgs/Float32` | dashboard, planner → ESP32 | on change | Target grip force 0–1 (0 = force loop off) |
| `/arm/level` | `std_msgs/Float32` | dashboard → ESP32 | on change | Jaw pitch to hold (deg), NaN = levelling off |
| `/arm/joint_feedback` | `std_msgs/Float32MultiArray` | ESP32 → Pi | 10 Hz | 6 angles the ESP32 is currently commanding (after the force and level loops) |
| `/arm/joint_measured` | `std_msgs/Float32MultiArray` | ESP32 → Pi | 10 Hz | 6 angles read from the servo potentiometers (NaN = no feedback wire); only with feedback fitted |
| `/arm/gripper_pitch` | `std_msgs/Float32` | ESP32 → Pi | 10 Hz | MPU6050 jaw pitch (deg) |
| `/arm/distance_mm` | `std_msgs/Float32` | ESP32 → Pi | ~20 Hz | VL53L0X distance (+inf = nothing in range) |
| `/arm/grip_force` | `std_msgs/Float32` | ESP32 → Pi | ~20 Hz | FSR reading, 0–1 |
| `/arm/vibration` | `std_msgs/Float32` | ESP32 → Pi | 10 Hz | MPU6050 acceleration change magnitude |
| `/arm/status` | `std_msgs/UInt8` | ESP32 → Pi | 5 Hz + on change | Bit flags: 0 E-stop, 1 limit base, 2 limit shoulder, 3 limit elbow, 4 grip force limit, 5 vibration alarm, 6 command timeout, 7 joint stall |
| `/joint_states`, `/tf`, `/tof/range` | `sensor_msgs/JointState`, TF, `sensor_msgs/Range` | twin → RViz | 10 Hz | Digital twin |

Sensor topics are only published when that sensor is fitted (or enabled in `config.h`).

Why `std_msgs` on the ESP32 instead of `sensor_msgs/JointState`, `Range` or `Imu`: those carry strings and headers that need extra memory on a microcontroller. A Pi-side node can republish the data as standard types (for example `JointState` for RViz) later if needed.

micro-ROS needs the `Float32MultiArray` buffers allocated by hand in the firmware (`msg.data.data = buffer; msg.data.capacity = 6;`). Use best-effort QoS for the 20 Hz sensor topics and reliable QoS for `/arm/enable` and `/arm/status`.

## 5. Safety stays on the ESP32

The ESP32 enforces these even if the Pi, ROS 2 or the agent fails:

- **E-stop pressed** (GPIO32 HIGH): stop all motion, show "E-STOP" on the OLED, set status bit 0. The button also cuts servo power in hardware.
- **Limit switch hit:** refuse further motion of that joint in that direction.
- **Grip force over threshold:** stop closing the gripper.
- **Command timeout:** no `/arm/joint_commands` for 500 ms, or the agent stops answering `rmw_uros_ping_agent`, → hold the current position and set status bit 6.
- **Joint limits, speed and acceleration limits:** clamp every command to each servo's calibrated range; move along a trapezoidal profile.
- **Joint stall** (with potentiometer feedback): a joint that cannot reach its target for 1 s gives way and sets status bit 7.
- **Grip force:** the force loop never squeezes more than 25° past first contact.

## 6. ESP32 firmware setup (PlatformIO)

```ini
[env:esp32dev]
platform = espressif32
board = esp32dev
framework = arduino
monitor_speed = 115200
board_microros_distro = humble
board_microros_transport = serial
lib_deps =
    https://github.com/micro-ROS/micro_ros_platformio
    adafruit/Adafruit PWM Servo Driver Library
    adafruit/Adafruit SSD1306
    adafruit/Adafruit GFX Library
    pololu/VL53L0X
    ; MPU6050: read directly over I2C (sensors.cpp), no library
```

In `setup()`: `Serial2.begin(115200, SERIAL_8N1, 16, 17); set_microros_serial_transports(Serial2);`, then create the node `arm_controller` with 7 publishers and 4 subscriptions (micro_ros_platformio allows 10 and 5). The 50 Hz control loop runs in `loop()`, independent of ROS.

## 7. Workspace layout

```
MimicArm/
├── docs/                         wiring, architecture, control loops
├── firmware/esp32/               PlatformIO project (arm_controller)
├── firmware/servo_calibration/   pulse ranges and potentiometer calibration
├── ros2_ws/src/
│   ├── robomimic_vision/         arm_tracker
│   ├── robomimic_control/        motion_mapper, mode_manager, motion_recorder, autonomous_planner
│   ├── robomimic_description/    URDF, joint_state_bridge, RViz (digital twin)
│   └── robomimic_bringup/        launch files, calibration YAML
└── dashboard/                    HTML + roslibjs page (Update 3)
```
