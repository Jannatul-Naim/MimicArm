# RoboMimic — Development Plan (3 updates + final)

Five features have to fit into three project updates and the final show. Each update below is a complete, working demo with both hardware and code, and **every member has their own piece in every update**, because the faculty questions each person on what they built.

| Update | Features shown | Demo in one sentence |
| --- | --- | --- |
| **Update 1** | F1 Teleoperation by arm tracking + F2 6-DOF arm control | You move your arm in front of the webcam and the robot arm follows it. |
| **Update 2** | F3 Intelligent gripping and safety | The gripper stops at the right force, obstacles and limit switches stop motion, and the E-stop cuts power. |
| **Update 3** | F4 IoT dashboard and manual control + F5 autonomous (first version) | A phone browser shows live video, joints and sensors, switches modes and moves joints; the arm finds an object by itself. |
| **Final** | All five features, F5 complete | Full pick-and-place, all three modes, video, report, GitHub. |

F1 and F2 go together in Update 1 because neither makes a convincing demo alone: tracking without an arm is just a webcam overlay, and an arm without tracking is a remote-control toy.

## Team roles

Roles stay the same across all updates so each person can answer deep questions on their own area. Each role has hardware **and** code.

| Member | Area | Hardware they own | Code they own |
| --- | --- | --- | --- |
| **M1** | Mechanics and power | Metal arm assembly, 6 V supply, fuse, capacitor, E-stop power contact, sensor mounting, cable management | Servo calibration (pulse ranges), limit-switch and E-stop handling in firmware |
| **M2** | ESP32 firmware | ESP32 ↔ PCA9685 wiring, ESP32 ↔ Pi UART wiring | micro-ROS node, servo motion (step and speed limits), safety state machine |
| **M3** | Vision | Raspberry Pi 5 setup, webcam mount | Docker + ROS 2 Humble, micro-ROS agent, `arm_tracker` (MediaPipe) |
| **M4** | Sensors and autonomy | VL53L0X, FSR divider, MPU6050, limit-switch wiring | `motion_mapper`, sensor drivers in firmware, `autonomous_planner` (scan + IK) |
| **M5** | Dashboard and integration | OLED and E-stop signal wiring | OLED status screens, `mode_manager`, launch files, web dashboard, GitHub repo |

**Group of 4:** drop M1. M2 takes servo calibration and the E-stop, M4 takes arm assembly, power and sensor mounting.

## Update 1 — F1 + F2: the arm follows your arm

**Done means:**
- [ ] The webcam image on the Pi shows shoulder, elbow, wrist and hand landmarks with live joint angles in degrees.
- [ ] All six servos move to commanded angles from ROS 2: `ros2 topic pub /arm/joint_commands std_msgs/msg/Float32MultiArray "{data: [90, 90, 90, 90, 90, 90]}"`.
- [ ] Raising your arm raises the robot's shoulder, bending your elbow bends the robot's elbow, moving your hand left and right turns the base, and opening or closing your hand opens or closes the gripper.
- [ ] Motion is smooth (EMA filter) and never goes past each joint's calibrated limits.
- [ ] If the Pi stops sending commands, the arm holds its position.

| Member | Tasks |
| --- | --- |
| M1 | Assemble the arm. **Set every servo to 1500 µs (centre) before fitting its horn**, so each joint has room both ways. Build the 6 V rail (fuse, 1000 µF capacitor, E-stop contact 1). Measure each joint's safe min/max pulse and write them to `calibration.yaml`. |
| M2 | Wire ESP32 to PCA9685 and to the Pi UART. Firmware: micro-ROS over `Serial2`, subscribe to `/arm/joint_commands`, move each servo a small step per 20 ms toward its target, publish `/arm/joint_feedback`, hold on 500 ms command timeout. |
| M3 | Raspberry Pi OS + Docker + ROS 2 Humble container, micro-ROS agent on `/dev/ttyAMA0`. Mount the webcam. `arm_tracker`: MediaPipe Pose + Hands, joint angles from vectors, hand open/closed, landmarks drawn on the image. |
| M4 | `motion_mapper`: map human angles to robot angles with calibration, clamp, EMA (α ≈ 0.25), dead zone. Bench-test each sensor alone with a simple sketch so Update 2 starts fast. |
| M5 | Create the GitHub repo and folder layout. Wire the OLED and show "booting / connected / mode" from firmware. `mode_manager` v1 (passes teleop targets through, handles `/arm/enable`). One launch file that starts agent, tracker, mapper and mode manager. |

**Build in this order** (each step works before the next starts):
1. One servo on the 6 V supply through the PCA9685, plain Arduino sketch, no ROS.
2. All six servos, plain sketch, then calibration.
3. micro-ROS "hello": ESP32 publishes a counter; `ros2 topic echo` shows it on the Pi.
4. ESP32 subscribes to `/arm/joint_commands`; move joints from the terminal.
5. `arm_tracker` prints angles (can be developed on a laptop with any webcam while the arm is being built).
6. Connect tracker → mapper → mode manager → ESP32. First runs with the arm's speed limit set low.

**Be ready to explain:** how MediaPipe gives landmarks; the angle formula (dot product and arccos); why EMA removes shaking; PWM at 50 Hz and PCA9685 counts (1500 µs ≈ 307); I²C addresses; what the micro-ROS agent does; why the servos have their own 6 V supply and a common ground.

## Update 2 — F3: intelligent gripping and safety

**Done means:**
- [ ] Closing your hand on a soft object (sponge, paper cup): the gripper stops when the FSR reaches the threshold, without crushing it.
- [ ] The VL53L0X distance shows live; the arm refuses to move forward when something is closer than the set distance.
- [ ] Pressing a limit switch stops that joint in that direction.
- [ ] Pressing the E-stop cuts servo power, the OLED shows "E-STOP", and the arm will not move again until it is released and reset.
- [ ] Walking out of the camera view makes the arm hold position instead of jumping.
- [ ] Shaking the arm by hand raises the vibration alarm from the MPU6050.

| Member | Tasks |
| --- | --- |
| M1 | Mount the VL53L0X on the gripper, FSR on a gripper jaw pad, MPU6050 on the forearm, limit switches at the base, shoulder and elbow end-stops. Route cables with slack through the base. Mount the E-stop. Firmware: limit-switch and E-stop inputs. |
| M2 | Safety state machine in firmware (RUN, HOLD, E-STOP), `/arm/status` bit flags, speed and acceleration limits, gripper stop on force limit. |
| M3 | Tracking robustness: confidence threshold, tracking-lost → hold, wrist roll from hand landmarks, measure and log frame rate and latency. |
| M4 | Firmware sensor drivers: VL53L0X, FSR (averaged ADC + threshold), MPU6050 vibration; publish `/arm/distance_mm`, `/arm/grip_force`, `/arm/vibration`. Pick the force threshold by testing real objects. |
| M5 | OLED status pages (mode, E-stop, distance, force). `mode_manager` reacts to `/arm/status` and blocks forward motion when an obstacle is too close. |

**Be ready to explain:** how the FSR divider turns pressure into voltage; time-of-flight distance measurement; accelerometer vs gyroscope; why the E-stop must cut power in hardware and not only in software; pull-up inputs; what happens to the arm when servo power is cut.

## Update 3 — F4 dashboard + F5 autonomous (first version)

**Done means:**
- [ ] A phone on the same Wi-Fi opens the dashboard and sees the live camera with landmarks, six joint angles, distance, force and status.
- [ ] Mode buttons switch between Teleoperation, Manual and Autonomous; sliders move each joint in Manual mode; a Stop button freezes the arm.
- [ ] Autonomous v1: the arm sweeps its base, finds one object on the table, and reports its direction and distance on the dashboard (reach and grip can still be rough).

| Member | Tasks |
| --- | --- |
| M1 | Tidy all wiring (labels, cable ties, a base board or enclosure). Mark the table: object area and drop point. Measure link lengths for the IK. |
| M2 | Firmware: automatic reconnect when the agent restarts, slower speed limit in Manual mode, QoS tuning. |
| M3 | Annotated image stream through `web_video_server`. Record latency and frame-rate numbers for the report. |
| M4 | `autonomous_planner` v1: base sweep with the VL53L0X, find the closest object, 2-link inverse kinematics for shoulder and elbow, approach and grip until force limit. |
| M5 | Dashboard page with roslibjs (video, joint bars, sensor panel, mode buttons, sliders, stop), `rosbridge_server` and `web_video_server` in the launch file. |

**Be ready to explain:** WebSocket vs HTTP; how rosbridge connects a browser to ROS topics; inverse kinematics for a 2-link arm (law of cosines); how the scan turns distance readings into an object position.

## Final show

- [ ] F5 complete: pick one object, place it at the drop point, return home, repeated reliably.
- [ ] All three modes demonstrated, E-stop demonstrated.
- [ ] 2–3 minute video of every feature, uploaded to YouTube.
- [ ] Final report in the UIU LaTeX template: photos with labelled parts, wiring diagram, ROS 2 node graph, test results (latency, force threshold, accuracy), GitHub and YouTube links.
- [ ] GitHub README with setup and run steps.
- [ ] Every member can explain the whole system, not only their part.

## How the team works

- **GitHub from day one.** Each member commits their own work from their own account. The commit history is evidence of individual contribution if questioned.
- **One folder per part:** `firmware/esp32/`, `ros2_ws/src/robomimic_vision/`, `ros2_ws/src/robomimic_control/`, `ros2_ws/src/robomimic_bringup/`, `dashboard/`, `docs/`.
- **Test new motion code safely:** servo power on a bench supply or with horns removed first, low speed limit, one hand on the E-stop.
- **Freeze the demo two days before each update.** After that, only bug fixes.
- **Record a video of every working demo** (course note 6): it saves you if something breaks on the day.
- **Bring everything every week:** arm, Pi, power supplies, webcam, extension board, and a laptop as backup.

## Risks and fallbacks

| Risk | Fallback |
| --- | --- |
| micro-ROS bring-up takes too long before Update 1 | Temporarily send `J,90,90,90,90,90,90\n` text lines over the same UART from a small Python node; switch back to micro-ROS for Update 2. Keep the ESP32 motion code the same so only the transport changes. |
| MediaPipe is too slow on the Pi inside Docker | 640×480 input, Pose `model_complexity=0`, run Hands every other frame; last resort, run the tracker on a laptop for the demo. |
| Shoulder servo overheats or can't lift (6 × MG996R on a metal frame) | Lower speed limits, keep objects light, avoid holding the arm straight out, add a spring or elastic band from base to upper arm, rest it between demos. |
| Docker can't open the webcam or UART | Check `--device` flags and user groups (`dialout`, `video`); `--privileged` only for debugging. |
| A sensor arrives late | Order everything now; Update 1 needs no sensors, Update 2 needs all of them. |
