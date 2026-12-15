# RoboMimic — Control Loops

How the arm is controlled, from the camera to the servo horn, and how to switch on and tune each loop.
Every closed loop is **off by default** and is switched on only once its hardware is fitted and calibrated, so an arm with only the PCA9685 and the OLED runs exactly as in Update 1.

## 1. Why PID needs a sensor

An MG996R already has a position controller inside it. The potentiometer on its output shaft is compared with the pulse width, and the motor is driven until they match. The ESP32 only sends the pulse, so it cannot know where the joint really is.
A PID loop is only useful where a sensor measures the thing being controlled. RoboMimic has five closed loops, each built on a real sensor:

| Loop | Runs on | Sensor (measurement) | Actuator (output) | Goal |
| --- | --- | --- | --- | --- |
| Joint position | ESP32, 50 Hz | Servo potentiometer wire → ADC | Correction added to the servo command | Joint really reaches its target under load |
| Gripper force | ESP32, 50 Hz | FSR 402 → ADC | Gripper angle | Hold a set grip force, never crush |
| Gripper levelling | ESP32, 50 Hz | MPU6050 pitch | Wrist pitch angle | Keep the jaws level while the arm moves |
| Object centring | Pi, 20 Hz | VL53L0X, probing left/right | Base angle | Point the gripper at the object's middle |
| Approach | Pi, 20 Hz | VL53L0X distance | Reach (via inverse kinematics) | Stop with the object between the jaws |

The same PID is written twice, with the same behaviour: in C++ in [`firmware/esp32/include/pid.h`](../firmware/esp32/include/pid.h) and in Python in [`robomimic_control/pid.py`](../ros2_ws/src/robomimic_control/robomimic_control/pid.py).

```
u = Kp·e + Ki·∫e dt + Kd·d(−measurement)/dt          e = setpoint − measurement
```

- **Derivative on measurement:** the D term uses the measurement, not the error, so a step in the setpoint does not make the output jump.
- **Filtered derivative:** a first-order low-pass on the D term, because a raw difference of a noisy ADC makes servos buzz.
- **Anti-windup:** the integral is clamped to `i_limit`. It also stops growing while the output is saturated in the direction of the error, so it doesn't overshoot when it comes off the limit.

## 2. How the ESP32 loops fit together

```mermaid
flowchart LR
    CMD["/arm/joint_commands<br/>(Pi, 20 Hz)"] --> PROF["Motion profile<br/>speed + acceleration limits"]
    PROF -- gripper --> GRIP["Force loop<br/>FSR → gripper angle"]
    PROF -- wrist pitch --> LEVEL["Level loop<br/>IMU pitch → wrist angle"]
    PROF -- other joints --> JOINT
    GRIP --> JOINT["Joint position loop<br/>pot → correction"]
    LEVEL --> JOINT
    JOINT --> PWM["PCA9685 → servos"]
    FSR(("FSR")) -.-> GRIP
    IMU(("MPU6050")) -.-> LEVEL
    POT(("servo pots")) -.-> JOINT
```

Every 20 ms ([`main.cpp`](../firmware/esp32/src/main.cpp), `controlStep`) the ESP32 does these steps:

1. Reads the sensors: FSR, IMU, ToF and the potentiometers.
2. **Motion profile** ([`servo_motion.cpp`](../firmware/esp32/src/servo_motion.cpp)): moves each joint toward its target along a trapezoidal velocity profile. It speeds up at `MAX_ACCEL_DEG_S2` to at most `MAX_SPEED_DEG_S`, then slows down early enough to stop on the target, using `v = √(2·a·d)`. In Update 1 the joints started and stopped at full speed; ramping is smoother and causes smaller current spikes on the 6 V rail.
3. **Task loops** ([`control_loops.cpp`](../firmware/esp32/src/control_loops.cpp)): the force loop takes over the gripper, and the level loop takes over the wrist pitch. While a loop is in control, the motion profile's position is kept in sync with it, so when the loop lets go the joint continues smoothly instead of jumping.
4. **Joint position loop** ([`sensors.cpp`](../firmware/esp32/src/sensors.cpp), `JointFeedback`): corrects every joint that has a feedback wire.
5. Clamps everything to the joint limits in `config.h` and writes the PWM.

The safety rules from Update 1 still apply on top of the loops: hold on a 500 ms command timeout, hold when the agent is lost, and freeze when `/arm/enable` is false.

## 3. Joint position loop (servo potentiometer feedback)

**Hardware:** solder a thin wire to the wiper (middle pin) of each servo's internal potentiometer and bring it out through the case. See [wiring section 11](wiring-and-pinmap.md#11-servo-position-feedback).

**Loop:**
```
measured = (ADC − adc_at_0) · 180 / (adc_at_180 − adc_at_0)        (low-pass 10 Hz)
command  = setpoint + PID(setpoint − measured)                       (|correction| ≤ 10°)
```
- The servo's own loop still does the fast work. The outer loop only removes what the servo leaves behind: **sag under gravity**, because the MG996R's internal loop is proportional only and needs an error to produce torque.
- **The integral only runs when the joint is settled** (profile speed < 2 °/s). While moving, the servo lags its command anyway, and integrating that lag would cause overshoot.
- **Dead band:** errors under 1° are ignored, because that is pot and ADC noise.
- **Stall detection:** an error over 15° for 1 s means the joint is blocked, by an obstacle or by a load it can't lift. The ESP32 then takes the measured angle as the new target, so the servo stops fighting, and sets `/arm/status` bit 7.
- The gripper is measured but never position-corrected, because the force loop owns it. Otherwise the integral would squeeze harder and harder against an object.

**Switch on, one joint at a time:**
1. `firmware/servo_calibration`: type `f` and check that the joint's ADC value changes when you move it by hand (servo power off).
2. Type `k <ch>`. The joint moves slowly to two angles inside its safe range, and the tool prints `adc@0` and `adc@180`.
3. Paste those into the joint's line in `config.h` and set its `fb` column to `true`. Flash `firmware/esp32`.
4. `ros2 topic echo /arm/joint_measured` should follow `/arm/joint_feedback` to within about 1–2°.

**Tuning:** start with `JOINT_PID = {0.3, 1.5, 0}`. If a joint oscillates slowly around its target, halve `ki`. If it still sags, raise `ki` in steps of 0.5. Leave `kd` at 0.

## 4. Gripper force loop (FSR 402)

**Loop** ([`GripForceLoop`](../firmware/esp32/src/control_loops.cpp)):
- **Free:** the gripper follows the profile like any joint.
- **Contact:** while closing, the filtered force passes `GRIP_CONTACT_FORCE` (0.05). The loop saves the angle at that moment as `x_contact`.
- **Holding:** `angle = x_contact + PID(force_setpoint − force)`. It never closes further than the Pi commanded, never more than `GRIP_MAX_SQUEEZE_DEG` (25°) past first contact, and moves at most `GRIP_FORCE_SPEED_DEG_S`.
- **Release:** the force drops below `GRIP_RELEASE_FORCE` and the Pi opens the hand. It also releases if the loop has squeezed as far as allowed and still feels nothing, meaning the object is gone.

The setpoint (0–1) can be changed at run time:

```bash
ros2 topic pub --once /arm/grip_force_setpoint std_msgs/msg/Float32 "{data: 0.2}"   # gentle
ros2 topic pub --once /arm/grip_force_setpoint std_msgs/msg/Float32 "{data: 0.0}"   # loop off: plain open/close
```

**Switch on:**
1. Wire the FSR divider to GPIO34 ([wiring section 7](wiring-and-pinmap.md#7-fsr-402-circuit)).
2. In `servo_calibration`, type `f` while squeezing the FSR. The FSR value should rise from about 0 to 0.5–0.9.
3. Set `FSR_ENABLED = true` in `config.h`. If a larger gripper angle opens your gripper, set `GRIP_CLOSE_DIR = -1`.
4. Close your hand on a sponge, then a paper cup, and watch `ros2 topic echo /arm/grip_force`. Pick the setpoint that holds each object without denting it.

**Tuning:** `GRIP_PID = {20, 40, 0}`, with the error in force units (0–1) and the output in degrees. If the jaws chatter on a hard object, halve `kp`. If the force creeps slowly to the setpoint, raise `ki`.

## 5. Gripper levelling loop (MPU6050)

**Hardware:** mount the MPU6050 on the gripper, with its X axis pointing out along the jaws and Z pointing up when the gripper is level.

**Pitch measurement:** a complementary filter combines the two sensors. The gyro is smooth but drifts; the accelerometer doesn't drift, but it's noisy and disturbed by motion.
```
pitch = 0.98 · (pitch + gyro_rate · dt) + 0.02 · atan2(ax, √(ay² + az²))
```
The gyro bias is measured for 0.4 s at boot, so keep the arm still while it starts.

**Loop:**
```
wrist = wrist_at_start + FF_SHOULDER·Δshoulder + FF_ELBOW·Δelbow + LEVEL_DIR · PID(target − pitch)
```
- The **feedforward** terms cancel most of the tilt the moment the shoulder or elbow moves, because the jaw pitch is roughly shoulder + elbow + wrist. The PID removes what's left (servo error, mounting angle). Leave both at 0 until the signs are checked.
- The loop overrides the wrist pitch from the camera while it's on.

```bash
ros2 topic pub --once /arm/level std_msgs/msg/Float32 "{data: 0.0}"   # keep the jaws level
ros2 topic pub --once /arm/level std_msgs/msg/Float32 "{data: .nan}"  # off
```

**Switch on:**
1. The OLED shows `Lvl off P+0`. Tilt the gripper up by hand: P should go positive. If it goes negative, set `IMU_PITCH_SIGN = -1`. Hold the gripper level and copy the reading into `IMU_PITCH_OFFSET_DEG`.
2. Turn levelling on with the arm still. If the wrist runs to a limit instead of levelling, set `LEVEL_DIR = -1`.
3. Move the shoulder about 20° and watch `/arm/gripper_pitch`. Then set `LEVEL_FF_SHOULDER = ±1.0`, whichever sign makes the tilt smaller, and repeat for the elbow.

**Vibration:** the same IMU publishes `/arm/vibration`: the fast part of the acceleration (signal minus its 2 Hz low-pass) in g. `/arm/status` bit 5 is set above `VIBRATION_ALARM_G`.

## 6. Pi side: One Euro filter

[`mapping.py`](../ros2_ws/src/robomimic_control/robomimic_control/mapping.py) smooths every joint angle before it goes to the arm. Update 1 used a fixed EMA (α = 0.25). It has one trade-off: smooth enough to hide hand jitter means slow to follow fast moves.

The **One Euro filter** (Casiez et al., 2012) changes its own cut-off frequency with speed:
```
cutoff = min_cutoff + beta · |speed|
```
When the arm is still, the cut-off is about 1 Hz, so jitter disappears. When it moves fast, the cut-off rises and the arm follows with little lag. Tune it in `calibration.yaml`:

- Shaking while still: lower `min_cutoff`.
- Lagging on fast moves: raise `beta`.

`filter: ema` gives back the Update 1 behaviour.

## 7. Pi side: 3D arm tracking

With `use_3d: true`, [`geometry.py`](../ros2_ws/src/robomimic_vision/robomimic_vision/geometry.py) uses MediaPipe's **world landmarks**: metres, with the origin between the hips. All angles are measured in a frame fixed to the torso:

- *lateral* = left shoulder → right shoulder
- *up* = mid-hip → mid-shoulder
- *forward* = up × lateral (out of the chest)

From that frame:

- **Base** is the direction of the arm seen from above, so reaching towards the camera now works. The 2D version only saw sideways motion.
- **Shoulder** and **elbow** are true 3D angles.
- **Wrist roll** is the angle of the palm normal (index knuckle × pinky knuckle) around the forearm axis, from the 3D hand landmarks.

Because the frame is fixed to the body, the angles don't change if the camera is a bit to the side.

The hips must be in view. Set `use_3d: false` for the Update 1 2D tracker.

## 8. Pi side: autonomous pick-and-place

[`planner.py`](../ros2_ws/src/robomimic_control/robomimic_control/planner.py) runs this state machine:

```
TO_SCAN → SCAN → CENTRE → APPROACH → GRIP → LIFT → CARRY → LOWER → RELEASE → RETREAT → HOME
```

Any failure goes to HOME and reports the reason on `/auto/state`.

1. **Scan:** sweep the base at 15 °/s with the sensor level at grasp height. Readings closer than the background form segments, and the closest segment that is wide enough is the object (`scan.find_object`).
2. **Centre (PID):** the VL53L0X has a single beam, so it cannot say "the object is to the left". The loop makes its own error by **probing**: it points the beam 3° to one side, then 3° to the other, and compares the two distances.
   ```
   error = d(−3°) − d(+3°)        centre += PID(error)
   ```
   For a rounded object, the side nearer its middle reads shorter, so the error drives the base to the middle and is zero when both sides match. This is a simple form of *extremum-seeking control*.
3. **Approach (PID):** the reach speed is `PID(distance − grasp_distance)` in mm/s. Inverse kinematics turns the reach into shoulder, elbow and wrist angles with the jaws level. It stops when the distance stays within ±5 mm of the grasp distance for 0.5 s.
4. **Grip:** close the gripper. The ESP32's force loop does the squeezing, and the planner sets `/arm/grip_force_setpoint` when the task starts and waits for 80 % of that force. Without an FSR, it waits a fixed time.
5. **Place:** lift, carry to the drop point, lower, open, retreat, home.

**Inverse kinematics** ([`kinematics.py`](../ros2_ws/src/robomimic_control/robomimic_control/kinematics.py)) solves a planar 3-link arm for a fixed tool pitch:
```
wrist point:  rw = r − L3·cos φ,   zw = z − h − L3·sin φ
elbow:        cos q2 = (rw² + zw² − L1² − L2²) / (2·L1·L2)       (law of cosines, elbow up: q2 < 0)
shoulder:     q1 = atan2(zw, rw) − atan2(L2·sin q2, L1 + L2·cos q2)
wrist:        q3 = φ − q1 − q2
servo angle = zero + sign · q
```

**Before the first run, M1 measures on the real arm** and enters the values under `autonomous_planner:` in `calibration.yaml`:

- The link lengths: `upper_arm_mm`, `forearm_mm`, `tool_mm` (wrist axis to sensor face) and `shoulder_height_mm`.
- For each joint, the servo angle at geometric zero (`servo_zero`) and the direction (`servo_sign`):
  - **shoulder:** the servo angle with the upper arm horizontal
  - **elbow:** the servo angle with the arm straight
  - **wrist:** the servo angle with the jaws in line with the forearm
- `servo_min`/`servo_max`, the same values as in `config.h`.

With the narrow default limits (45–135°) the arm cannot reach the table. The planner then stops safely with `failed: unreachable: …`.

```bash
ros2 topic pub --once /auto/command std_msgs/msg/String "{data: start}"
ros2 topic echo /auto/state
```

The planner switches `mode_manager` to `auto` and switches it back when it finishes.
Unit tests run the whole task against a simulated table: `test_autonomy.py`.

## 9. Pi side: record and replay

[`motion_recorder`](../ros2_ws/src/robomimic_control/robomimic_control/motion_recorder.py) records `/arm/joint_commands` (whatever mode is driving the arm) and plays recordings back through a new `replay` mode in `mode_manager`:

```bash
ros2 topic pub --once /recorder/command std_msgs/msg/String "{data: record wave}"
ros2 topic pub --once /recorder/command std_msgs/msg/String "{data: stop}"
ros2 topic pub --once /recorder/command std_msgs/msg/String "{data: play wave}"   # or: loop wave
ros2 topic echo /recorder/state
```

Playback first holds the start pose for 2 s, so the arm can get there at its own speed-limited pace. Recordings are JSON files in `ros2_ws/recordings/` on the Pi.

## 10. Digital twin (RViz)

`robomimic_description` holds a URDF of the arm. `joint_state_bridge` turns the ESP32's servo angles into `/joint_states`, using the same servo zero and sign as the planner, and prefers `/arm/joint_measured` where a joint has feedback. It also publishes the VL53L0X reading as a `Range` cone. The Pi runs `robot_state_publisher` and the bridge, and a laptop on the same Wi-Fi shows it:

```bash
ros2 launch robomimic_description rviz.launch.py                               # Pi is running
ros2 launch robomimic_description rviz.launch.py twin:=true source:=commands   # laptop only, no ESP32
```

With `source:=commands` the twin follows `/arm/joint_commands`, so the tracker, mapper and twin can all be tested on a laptop with just a webcam.

## Be ready to explain

- Why a PID needs a measurement, and what each sensor measures.
- P, I and D: what each term does. Why the integral removes steady-state error (servo sag), what windup is, and how clamping prevents it.
- Why the derivative uses the measurement and is low-pass filtered.
- Inner and outer loops (cascade control): why the outer loop is slower and only corrects what the servo leaves behind.
- The trapezoidal profile: `v = √(2·a·d)`, and why limiting acceleration reduces shaking and current spikes.
- The complementary filter: why it combines the gyro and the accelerometer.
- The One Euro filter vs. the EMA: the lag/jitter trade-off.
- Extremum-seeking centring: how probing creates an error signal from a single-beam sensor.
- Inverse kinematics with the law of cosines; elbow-up vs. elbow-down.
