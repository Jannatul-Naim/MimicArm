# RoboMimic

A 6-DOF robotic arm that copies a person's arm movement in real time.
A webcam on a Raspberry Pi 5 tracks the right arm with MediaPipe (ROS 2 Humble);
an ESP32 running micro-ROS drives six MG996R servos through a PCA9685.

CSE 4326 Microprocessors and Microcontrollers Laboratory, UIU.

## Repository layout

| Path | What | Owner |
| --- | --- | --- |
| `firmware/servo_calibration/` | ESP32 tool to find each servo's safe pulse range (no ROS) | M1 |
| `firmware/esp32/` | ESP32 micro-ROS node `arm_controller`: servos, (later) sensors and safety | M2, M5 (OLED) |
| `ros2_ws/src/robomimic_vision/` | `arm_tracker`: webcam + MediaPipe → human arm angles | M3 |
| `ros2_ws/src/robomimic_control/` | `motion_mapper` (human → robot angles), `mode_manager` | M4, M5 |
| `ros2_ws/src/robomimic_bringup/` | launch files and `calibration.yaml` | M5 |
| `docker/` | ROS 2 Humble + micro-ROS agent containers for the Pi 5 | M3 |
| `docs/` | wiring and pin map, ROS 2 architecture, development plan | all |

## Data flow (Update 1)

```
webcam → arm_tracker → /human/arm_angles → motion_mapper → /teleop/joint_targets
       → mode_manager → /arm/joint_commands → micro-ROS agent → UART → ESP32 → PCA9685 → servos
```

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

1. Raspberry Pi OS 64-bit. Enable the UART: `sudo raspi-config` → Interface Options → Serial Port → login shell **No**, hardware **Yes**; reboot.
2. Install Docker: `curl -fsSL https://get.docker.com | sh`, then `sudo usermod -aG docker $USER` and log in again.
3. From the repo root:

```bash
docker compose -f docker/compose.yaml up --build
```

This starts the micro-ROS agent on `/dev/ttyAMA0` and the Update 1 launch file. The OLED should switch to `Agent: CONNECTED`.

### 4. Test the arm from the terminal

In a second shell on the Pi (`docker exec -it docker-robomimic-1 bash`, then `source /opt/ros/humble/setup.bash`) or on a laptop with ROS 2 Humble on the same Wi-Fi:

```bash
ros2 topic echo /arm/joint_feedback                       # ESP32 is alive
ros2 topic pub --once /dashboard/mode std_msgs/msg/String "{data: manual}"
ros2 topic pub -r 10 /manual/joint_targets std_msgs/msg/Float32MultiArray "{data: [90, 100, 80, 90, 90, 60]}"
ros2 topic pub --once /dashboard/mode std_msgs/msg/String "{data: teleop}"
```

### 5. Mimic

Stand 1.5–2 m from the webcam with your upper body in view, and move your right arm **out to the side** (a single camera only sees movement across the image).
Camera view with landmarks: `http://<pi-address>:8080/stream?topic=/tracker/image`.

Tune `ros2_ws/src/robomimic_bringup/config/calibration.yaml` until each joint follows naturally (swap `robot_min` and `robot_max` to reverse a joint).

Stop the arm at any time:

```bash
ros2 topic pub --once /dashboard/enable std_msgs/msg/Bool "{data: false}"
```

## Developing on a laptop

The Pi-side nodes run on any Ubuntu 22.04 laptop with ROS 2 Humble and a webcam:

```bash
pip3 install "numpy<2" "mediapipe==0.10.14"
cd ros2_ws
colcon build --symlink-install && source install/setup.bash
ros2 launch robomimic_bringup update1.launch.py video:=false
```

Unit tests (no hardware, no MediaPipe needed):

```bash
cd ros2_ws && colcon build && source install/setup.bash
python3 -m pytest src/robomimic_vision/test src/robomimic_control/test
```

## Safety

- The ESP32 holds position if no command arrives for 500 ms, if the agent disconnects, or when `/arm/enable` is `false`.
- Every command is clamped to each joint's limits in `config.h`, and joints never move faster than `MAX_SPEED_DEG_S`.
- At power-up the servos jump to the home pose: rest the arm near home before switching on servo power.
- Keep a hand on the E-stop while testing new code.

## License

[MIT](LICENSE)
