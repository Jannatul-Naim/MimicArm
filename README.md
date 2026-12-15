# RoboMimic

A 6-DOF robotic arm that copies a person's arm movement in real time.
A webcam on a Raspberry Pi 5 tracks the right arm with MediaPipe (ROS 2 Humble);
an ESP32 running micro-ROS drives six MG996R servos through a PCA9685.

CSE 4326 Microprocessors and Microcontrollers Laboratory, UIU.

## Repository layout

| Path | What | Owner |
| --- | --- | --- |
| `firmware/servo_calibration/` | ESP32 tool to find each servo's safe pulse range and calibrate potentiometer feedback (no ROS) | M1 |
| `firmware/esp32/` | ESP32 micro-ROS node `arm_controller`: motion profile, PID loops (joint, grip force, levelling), sensors, safety | M2, M4 (sensors), M5 (OLED) |
| `ros2_ws/src/robomimic_vision/` | `arm_tracker`: webcam + MediaPipe → 3D human arm angles | M3 |
| `ros2_ws/src/robomimic_control/` | `motion_mapper` (human → robot angles), `mode_manager`, `motion_recorder`, `autonomous_planner` | M4, M5 |
| `ros2_ws/src/robomimic_description/` | URDF and digital twin for RViz | M1, M5 |
| `ros2_ws/src/robomimic_bringup/` | launch files and `calibration.yaml` | M5 |
| `docker/` | ROS 2 Humble + micro-ROS agent containers for the Pi 5 | M3 |
| `docs/` | wiring and pin map, [breadboard build guide](docs/breadboard-build-guide.md), ROS 2 architecture, [control loops](docs/control-loops.md), development plan | all |

## Data flow

```
webcam → arm_tracker → /human/arm_angles → motion_mapper → /teleop/joint_targets ─┐
                         motion_recorder → /replay/joint_targets ─────────────────┤
                      autonomous_planner → /auto/joint_targets ───────────────────┤
                                                                                   ▼
          mode_manager → /arm/joint_commands → micro-ROS agent → UART → ESP32
          ESP32: motion profile → grip force / levelling PID → joint PID → PCA9685 → servos
```

How every control loop works and how to switch it on: [docs/control-loops.md](docs/control-loops.md).

Joint order everywhere: `[base, shoulder, elbow, wrist_pitch, wrist_roll, gripper]`, in servo degrees (0–180).

## Update 1 bring-up

Do these in order. Each step must work before the next one.

### 1. Servos without ROS (M1)

Wire the arm as in [docs/wiring-and-pinmap.md](docs/wiring-and-pinmap.md). Then:

```bash
cd firmware/servo_calibration
pio run -t upload && pio device monitor
```

Type `c` to centre all servos at 1500 µs **before fitting the horns**. Then, per joint, step with `1 +20` / `1 -20` until just short of the mechanical limit. Copy the limits into `firmware/esp32/include/config.h`.

### 2. ESP32 arm controller (M2)

```bash
cd firmware/esp32
pio run -t upload        # first build compiles micro-ROS: several minutes
pio device monitor       # debug log over USB
```

Build the firmware in a terminal where ROS 2 is **not** sourced (no `source /opt/ros/humble/setup.bash`, check your `~/.bashrc`). Otherwise the micro-ROS library build fails with `No 'rosidl_typesupport_cpp' found`. If that happened, delete `.pio/libdeps/esp32dev/micro_ros_platformio/build` and build again from a clean shell, e.g. `env -i HOME=$HOME PATH=/usr/bin:/bin ~/.platformio/penv/bin/pio run`.

The OLED shows `Agent: WAITING` until the Pi's agent is running.

### 3. Raspberry Pi 5 (M3)

1. Flash Raspberry Pi OS **64-bit** (Raspberry Pi Imager: set hostname, user, Wi-Fi and enable SSH), boot, `ssh` in, and clone this repo.
2. From the repo root run `bash scripts/setup_pi.sh`. It enables UART0 on GPIO14/15 (`/dev/ttyAMA0`), removes the serial login console, installs Docker, adds you to the `docker`, `dialout` and `video` groups, and finds the USB webcam (written to `docker/.env`). Reboot when it asks, then run it once more to check the port and the webcam.
3. From the repo root:

```bash
docker compose -f docker/compose.yaml up --build
```

This starts the micro-ROS agent on `/dev/ttyAMA0` and the full system (`robomimic.launch.py`: tracker, mapper, mode manager, recorder, autonomous planner, digital twin, video). The OLED should switch to `Agent: CONNECTED`.
`update1.launch.py` still starts only the Update 1 nodes. It reads the same `calibration.yaml`; set `use_3d: false` and `filter: ema` there for the exact Update 1 behaviour.

### 4. Test the arm from the terminal

In a second shell on the Pi (`docker exec -it docker-robomimic-1 bash`, then `source /opt/ros/humble/setup.bash`) or on a laptop with ROS 2 Humble on the same Wi-Fi:

```bash
ros2 topic echo /arm/joint_feedback                       # ESP32 is alive
ros2 topic pub --once /dashboard/mode std_msgs/msg/String "{data: manual}"
ros2 topic pub -r 10 /manual/joint_targets std_msgs/msg/Float32MultiArray "{data: [90, 100, 80, 90, 90, 60]}"
ros2 topic pub --once /dashboard/mode std_msgs/msg/String "{data: teleop}"
```

### 5. Mimic

Stand 1.5–2 m from the webcam with your upper body **including your hips** in view. 3D tracking follows the right arm in every direction, including towards the camera, and measures wrist roll (`use_3d: false` goes back to the Update 1 2D tracker, which only sees movement out to the side).
Camera view with landmarks: `http://<pi-address>:8080/stream?topic=/tracker/image`.

Tune `ros2_ws/src/robomimic_bringup/config/calibration.yaml` until each joint follows naturally (swap `robot_min` and `robot_max` to reverse a joint).

Stop the arm at any time:

```bash
ros2 topic pub --once /dashboard/enable std_msgs/msg/Bool "{data: false}"
```

### 6. More features

Each loop on the ESP32 is off until its hardware is fitted. [docs/control-loops.md](docs/control-loops.md) has the switch-on and tuning steps.

```bash
# Gripper force control (FSR fitted, FSR_ENABLED = true): hold 0.3 of full force
ros2 topic pub --once /arm/grip_force_setpoint std_msgs/msg/Float32 "{data: 0.3}"
# Keep the jaws level with the MPU6050 on the gripper (.nan = off)
ros2 topic pub --once /arm/level std_msgs/msg/Float32 "{data: 0.0}"
# Record a motion and play it back
ros2 topic pub --once /recorder/command std_msgs/msg/String "{data: record wave}"
ros2 topic pub --once /recorder/command std_msgs/msg/String "{data: stop}"
ros2 topic pub --once /recorder/command std_msgs/msg/String "{data: play wave}"
# Autonomous pick-and-place (measure the arm geometry in calibration.yaml first)
ros2 topic pub --once /auto/command std_msgs/msg/String "{data: start}"
ros2 topic echo /auto/state
# Digital twin in RViz, on a laptop on the same Wi-Fi
ros2 launch robomimic_description rviz.launch.py
```

## Developing on a laptop

The Pi-side nodes run on any Ubuntu 22.04 laptop with ROS 2 Humble and a webcam:

```bash
pip3 install "numpy<2" "mediapipe==0.10.18"
cd ros2_ws
colcon build --symlink-install && source install/setup.bash
ros2 launch robomimic_bringup robomimic.launch.py video:=false twin_source:=commands
ros2 launch robomimic_description rviz.launch.py     # second terminal: the twin follows your arm, no ESP32 needed
```

Unit tests (no hardware, no MediaPipe needed):

```bash
cd ros2_ws && colcon build && source install/setup.bash
python3 -m pytest src/robomimic_vision/test src/robomimic_control/test src/robomimic_description/test
```

## Safety

- The ESP32 holds position if no command arrives for 500 ms, if the agent disconnects, or when `/arm/enable` is `false`.
- Every command is clamped to each joint's limits in `config.h`; joints never move faster than `MAX_SPEED_DEG_S` or accelerate faster than `MAX_ACCEL_DEG_S2`.
- With potentiometer feedback, a joint that is blocked for 1 s gives way instead of fighting (status bit 7). The grip force loop never squeezes more than 25° past first contact.
- At power-up the servos jump to the home pose: rest the arm near home before switching on servo power.
- Keep a hand on the E-stop while testing new code.

## License

[MIT](LICENSE)
