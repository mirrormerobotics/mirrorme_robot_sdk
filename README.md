# MirrorMe Robot SDK

**English** | [中文](README.zh-CN.md)

MirrorMe Robot SDK provides C++ and Python interfaces for robot state queries, motion-level control, and joint-level control.

SDK version: `2.4.0`

Documentation updated: `2026-12-25`

The current BPX implementation offers three usage modes:

| Mode                 | Description                                                                                                                      |
| -------------------- | -------------------------------------------------------------------------------------------------------------------------------- |
| State Query Layer    | Subscribes to and reads robot state only; does not send control commands. Suitable for telemetry and state monitoring.           |
| Motion Control Layer | Sends high-level motion commands such as stand, sit, damping, and velocity control, while also reading robot state.              |
| Joint Control Layer  | Sends full joint targets and feedforward torques for 12-axis BPX/BPX-Pro and 16-axis BPW/BPW-Auto. |

The SDK interfaces and state fields are still in an early implementation stage. More APIs and readable robot state fields will be added over time.

## Project Scope and Product Support

MirrorMe Robot SDK is maintained for shared use across the company's robot products,
including internal development and external integration.
The current implementation is derived from BPX SDK; a shared SDK does not imply
that every model supports every API.

| Product | Identity | Current control scope |
| --- | --- | --- |
| BPX (C2) | Model and serial-number queries | Existing motion APIs and 12-joint APIs; individual actions remain model-specific. |
| BPX-Pro (C2) | Model and serial-number queries | Existing supported motion APIs and 12-joint APIs; bipedal upright/inverted stances are unavailable. |
| BPW (A2) | Model and serial-number queries | Basic state, dynamic N-axis joint/temperature feedback, and motion control: stand, sit, carry mode, damping, velocity, and walking (`Walk=0`), plus 16-axis joint control. |
| BPW-Auto (A2) | Model and serial-number queries | Same state feedback, motion commands, and 16-axis joint control as BPW. |

All BPW control instructions, limits, and firmware requirements below also apply to BPW-Auto.
When updating an application that checks for `RobotModel::BPW` in C++ or `RobotModel.BPW` in Python,
include `BPWAuto` in the same check to handle both models.

The network defaults, motion states, gaits, velocity limits, state rates, and
robot time-sync behavior below describe the current BPX-family protocol and the
firmware that implements those features. They are not universal product defaults.
Check the model and firmware support before using each API.

### BPW basic state and motion support

BPW supports `RequestRobotState` and `MotionLevelControl`. Firmware must provide the
BPW state/control service. Motion control requires the motion program's existing
`command_mode=4` (App, `[user_command].mode = 4`). In keyboard mode (`0`), state,
identity and version queries remain available, while the MotionControl handshake
is rejected with unsupported-operation error `1`; it must not report a live control session.
Readable feedback includes IMU, current/previous motion
state and gait, maximum command velocity, battery, charger inputs, hard estop,
faults, model, serial number, firmware version, Wi-Fi status and control mode. A field without
feedback remains unavailable; successful connection does not make every field valid.

Walking uses `setWalk()` / `MotionGait.Walk = 0`. Wait for `MotionGait.Walk`
feedback and a stationary robot before sending velocity.

```python
motion.setWalk()  # BPW walking gait; returns None in Python.
```

BPW accepts stand, sit, carry mode, damping, velocity and `setWalk()`.
Charging sit, pose tracking, recovery, flips, jumps and the other BPX gait actions
are unsupported.
Legacy void selectors retain their return type; rejected BPW requests leave the
active command unchanged and report an English message to stderr. Use the model
query to check support before calling them.

The legacy fixed 12-joint C++ position/velocity/torque, temperature and no-argument
array getters, leg odometry and its timestamp remain unsupported on BPW.
Those legacy APIs return `false` / `nullopt` in C++; Python odometry returns `None`.
Unsupported legacy operations print an English stderr message, including when a
caller supplies a legacy 12-joint packet. New dynamic joint getters, explicit
`Array<N>` and joint timestamps support BPW; Python
position/velocity/torque getters return the actual N-axis list as described below.
The new dynamic temperature APIs return per-joint records and never
truncate BPW's 16 joints. Python `getMotorTemperature()` / `getDriverTemperature()`
return a list of the actual joint count only when every corresponding
reading is valid; use `getJointTemperatures()` to inspect partial records. The existing `JOINT_COUNT=12`
continues to describe the BPX joint interface.

The server/client examples accept `gait walk` on BPW and report
`ERR unsupported on BPW` for unavailable actions. The state example reads
dynamic joint state and temperature feedback and skips leg odometry.

### Cross-model joint control

Use `JointLevelControl` in C++ or Python. Once ready, `getJointCount()` returns 12 for BPX and BPX-Pro, or 16 for BPW and BPW-Auto. It returns zero while disconnected or negotiating. Joint control requires a recognized identity on each connection. Firmware without identity reporting cannot establish a joint-control session.

With matching SDK and firmware versions, BPW provides 16-axis joint control by default in both App and keyboard modes. Wait for `isConnected()` and `MotionState.Developing` (C++ `MotionState::Developing`), then send the first frame with `setZeroJointCommand()`. Read feedback with `getJointStates()` and periodically call `setJointCommand(kp, position, kd, velocity, feedforward)`. All five sequences must match the active joint count. A size mismatch returns false. Success indicates local transmission. After automatic reconnection, explicitly call `recoverJointControl()`, then read measured joint positions and initialize new targets.

BPW uses front left, front right, hind left and hind right order, with hip roll, hip pitch, knee and wheel on each leg. Wheels use velocity control and require zero position target and kp. Maximum leg kp is 500 and maximum kd is 50 on all axes. Leg and wheel torque limits are 90 and 40 N·m respectively.

Both joint examples automatically select the sequence for the detected model. BPW starts from the folded resting pose, rises for 3 s, holds the standing pose for 2 s by default, then lowers for 3 s before releasing torque. All four wheels have zero target velocity throughout. BPX and BPX-Pro run a 12-axis pose sequence and hold the first, raised pose for 1 s by default. [Python example](example/joint_level_control_example.py) · [C++ example](example/joint_level_control_example.cpp)

Both examples accept `--hold-seconds SECONDS` to change that hold duration. Use a non-negative number of seconds, including fractional values. With `ROBOT_IP` set to the robot's IP address, either command holds the pose for 5 s.

```bash
./build/joint_level_control_example --robot-ip "$ROBOT_IP" --hold-seconds 5
python3 example/joint_level_control_example.py --robot-ip "$ROBOT_IP" --hold-seconds 5
```

### Dynamic N-axis joint position, velocity and torque

`getJointStates()` returns a Python snapshot with `timestamp_ms`, `age_ms`,
`sequence`, `topology_revision`, and `joints`. Each record contains `joint_id`,
`position`, `velocity`, and `torque`; a missing dimension is `None`, while zero
is valid. Rotary/wheel joints use rad, rad/s and N*m. Identify joints by ID
instead of assuming a fixed joint order. Dynamic joint feedback supports up to
512 joints. C++ exposes `getJointStates(JointStates*)` and
`getJointStatesValue()`, with public types in `include/joint_states.h`.
Only complete snapshots are available; snapshots become unavailable at
**1000 ms** of local age. The 64-bit timestamp is robot-relative monotonic time.

```python
snapshot = robot.getJointStates()
if snapshot is not None:
    for joint in snapshot["joints"]:
        print(joint["joint_id"], joint["position"], joint["velocity"], joint["torque"])
positions = robot.getJointPosition()  # actual N-axis list, or None
```

Python `getJointPosition()`, `getJointVelocity()`, and `getJointTorque()` and the
C++ `std::vector<float>&` overloads return a complete list only if every joint
has the requested dimension. C++ failure leaves the vector unchanged. A partial
snapshot remains available through `getJointStates()` even when one list is unavailable.
Explicit C++ `getJointPositionArray<N>()`, `getJointVelocityArray<N>()`, and
`getJointTorqueArray<N>()` require exactly N joints; a count mismatch or missing
value returns `std::nullopt`, without truncation or padding.

```cpp
std::vector<float> positions;
if (robot.getJointPosition(positions)) { /* positions.size() is the actual N */ }
auto positions16 = robot.getJointPositionArray<16>();
auto snapshot = robot.getJointStatesValue();
```

The six legacy C++ fixed 12-axis joint-state getters are **Deprecated**:
`getJointPosition(float[12])`, `getJointVelocity(float[12])`,
`getJointTorque(float[12])`, `getJointPositionArray()`, `getJointVelocityArray()`,
and `getJointTorqueArray()`. Their existing behavior and fixed 12-axis ABI remain
unchanged; BPW remains unsupported.

For the three `float[12]` methods, migrate to the respective same-name
`getJointPosition(std::vector<float>&)`, `getJointVelocity(std::vector<float>&)`,
and `getJointTorque(std::vector<float>&)` overloads. Replace the three no-argument
array methods with `getJointPositionArray<N>()`, `getJointVelocityArray<N>()`,
and `getJointTorqueArray<N>()`, respectively, using the expected actual axis count N.
Use `getJointStates()` / `getJointStatesValue()` when per-ID records or partial
validity are needed.

Together with the four temperature methods documented below, ten legacy C++
state/temperature getters are deprecated. Vector overloads, explicit `Array<N>`,
`getJointStates()` / `getJointStatesValue()`, `getJointStateTimestamp()` /
`getJointStateTimestampValue()`, and Python dynamic getters are not deprecated.
The joint-level fixed 12-axis `HighRate` APIs are unchanged by this deprecation.

`getJointStateTimestamp()` returns the low 32 bits of a fresh dynamic timestamp; use the snapshot for all 64 bits.
Legacy BPX/BPX-Pro without the extension retain their existing timestamp getter behavior.
Only identified BPX/BPX-Pro may fall back to legacy 12-axis joint feedback when the
firmware does not support the new joint-state extension (`topology_revision=0`).
BPW/unknown products require firmware support for dynamic joint-state feedback.
When dynamic feedback is supported, missing, incomplete, stale or invalid data
returns unavailable rather than legacy feedback. Reconnection clears cached snapshots. Leg odometry is unavailable on BPW.

### Dynamic joint temperatures

Applications read joint temperatures through the C++ or Python getters below.
Dynamic temperature feedback requires compatible robot firmware.

Python `getJointTemperatures()` returns a fresh snapshot or `None`:

```python
snapshot = robot.getJointTemperatures()
if snapshot is not None:
    print("joints", len(snapshot["joints"]))
    print(snapshot["timestamp_ms"], snapshot["age_ms"], snapshot["sequence"])
    for joint in snapshot["joints"]:
        print(joint["joint_id"], joint["motor_celsius"], joint["driver_celsius"])
```

The snapshot contains `timestamp_ms`, `age_ms`, `sequence`, `topology_revision`
and `joints`. Each record has `joint_id`, `motor_celsius`, and `driver_celsius`;
an unavailable sensor is `None`, including when the other sensor remains valid.
Zero Celsius is valid. `timestamp_ms` is robot-relative monotonic sample time,
not Unix time; `age_ms` is measured by the SDK's local steady clock. Snapshots
aged 3000 ms or more are unavailable. Identify records by joint ID instead of
assuming a fixed joint order or leg layout.
Dynamic temperature feedback supports up to 512 joints, including 16- and 64-axis
products, without truncating to 12 or 16 joints.

C++ provides `getJointTemperatures(JointTemperatures*)` and
`getJointTemperaturesValue()`. Python `getMotorTemperature()` /
`getDriverTemperature()` return dynamic lists only when every reading of that
sensor class is valid. C++ uses the new
`getMotorTemperature(std::vector<float>&)` /
`getDriverTemperature(std::vector<float>&)` overloads; failure leaves the output
vector unchanged. Detailed snapshots can still expose valid records when a
complete list is unavailable. The temperature snapshot types are `JointTemperature` and
`JointTemperatures`. The four legacy C++ methods `getMotorTemperature(float[12])`,
`getDriverTemperature(float[12])`, `getMotorTemperatureArray()`, and
`getDriverTemperatureArray()` are **Deprecated**. They remain available with the
same behavior, fixed 12-axis size, and BPW restriction. Migrate to the
`std::vector<float>&` overloads above or `getJointTemperatures()` /
`getJointTemperaturesValue()`. The vector overloads and Python's dynamic
same-name temperature getters are not deprecated. `JOINT_COUNT` remains 12 for
the legacy fixed-size interfaces.

With older firmware, a clearly identified BPX/BPX-Pro may provide legacy 12-axis
temperatures through the dynamic API (`topology_revision=0`). BPW and unknown
products require firmware support for dynamic temperature feedback; otherwise,
the getters return unavailable. When dynamic feedback is supported, missing,
incomplete, stale or invalid data returns unavailable rather than legacy feedback.
Reconnection clears cached temperature snapshots.

The dynamic APIs require matching headers, native libraries and Python bindings.
When building bindings or wheels, rebuild the native libraries from the same source
revision on each target platform.

## Before You Start

Update the SDK and ensure your robot firmware supports the features you intend to use.

## Directory Structure

The main directories and commonly used files are:

```text
mirrorme_robot_sdk/
  CMakeLists.txt
  pyproject.toml
  setup.py
  cmake/
    mirrorme_robot_sdk_extensions.cmake
  include/
    mirrorme_robot_sdk_config.h
    mirrorme_robot_sdk_version.h
    motion_types.h
    joint_states.h
    joint_temperatures.h
    wifi_status.h
    request_robot_state.h
    motion_level_control.h
    joint_level_control.h
    fault_code.h
  lib/
    libmirrorme_robot_sdk_x86_64.so
    libmirrorme_robot_sdk_aarch64.so
    libmirrorme_robot_sdk_aarch64.dylib
    mirrorme_robot_sdk_x86_64.lib
  bin/
    mirrorme_robot_sdk_x86_64.dll
  mirrorme_robot_sdk/
    __init__.py
    __init__.pyi
    py.typed
  python/
    mirrorme_robot_sdk_py.cpp
  example/
    example_options.h
    example_options.py
    example_feedback.h
    example_feedback.py
    request_robot_state_example.cpp
    request_robot_state_example.py
    motion_level_control_example.cpp
    motion_level_control_example.py
    pose_tracking_example.cpp
    pose_tracking_example.py
    joint_level_control_example.cpp
    joint_level_control_example.py
    motion_level_control_server_example.cpp
    motion_level_control_server_example.py
    motion_level_control_client_example.cpp
    motion_level_control_client_example.py
  scripts/
    build_wheels.py
    build_linux_wheels.sh
    build_macos_wheels.sh
    build_windows_wheels.ps1
    cibuildwheel-cp38.toml
    python_api_smoke_test.py
  wheelhouse/
```

## General Configuration

Public configuration is defined in `include/mirrorme_robot_sdk_config.h`.

| Name                                  | Description                                                |
| ------------------------------------- | ---------------------------------------------------------- |
| `DEFAULT_SERVER_IP`                   | Default robot IP used by the SDK.                          |
| `DEFAULT_CLIENT_ROBOT_STATE_UDP_PORT` | Local port for receiving robot state packets.              |
| `DEFAULT_CLIENT_JOINT_STATE_UDP_PORT` | Local port reserved for receiving joint state upload data. |

The SDK default robot IP is `10.21.20.1` (RJ45 direct connection). To change the default IP, edit the
configuration in `include/mirrorme_robot_sdk_config.h`, or call the `setRobotIp` API in your program to set the target
robot IP. See [Network Connection and IP](#network-connection-and-ip) for the IP to use with each connection method.

## Network Connection and IP

The SDK communicates with the BPX over Ethernet or WiFi. Choose the robot IP for your connection method and
configure it via `setRobotIp` or `DEFAULT_SERVER_IP` before connecting:

| Connection       | Description                                                                                 | Robot IP                                      |
| ---------------- | ------------------------------------------------------------------------------------------- | --------------------------------------------- |
| RJ45 direct      | Development host connected to the robot via an RJ45 cable                                   | `10.21.20.1`                                  |
| Robot AP hotspot | Development host connected to the robot's WiFi AP                                           | `10.21.40.1`                                  |
| Station WiFi     | Robot configured in Station mode and joined a WiFi network; host and robot on the same WiFi | Use the IP assigned to the robot on that WiFi |

## Motion State and Gait Types

Header: `include/motion_types.h`

The SDK provides type-safe motion state and gait enumerations for reading the current and previous motion state and gait.

Motion state `mirrorme_robot_sdk::MotionState`:

| Enum Value   | Raw Value | Description              |
| ------------ | --------- | ------------------------ |
| `LyingDown`  | `0`       | Already lying down.      |
| `StandingUp` | `1`       | Standing up.             |
| `Passive`    | `2`       | Passive mode.            |
| `SitDown`    | `3`       | Lying down in progress.  |
| `Motion`     | `6`       | In motion.               |
| `Developing` | `7` | SDK joint control active. |
| `JointLocking` | `8` | Carry mode (joint locking) active. |
| `ChargingSitDown` | `24` | Charging sit-down in progress. |

Gait `mirrorme_robot_sdk::MotionGait`:

| Enum Value     | Raw Value |
| -------------- | --------- |
| `Walk`         | `0`       |
| `Bipedal`      | `3`       |
| `Flip`         | `4`       |
| `WalkPhase`    | `6`       |
| `PoseTracking` | `7`       |
| `Running`      | `8`       |
| `Tumbler` | `11` |
| `Jump` | `12` |
| `TrotRun` | `15` |

### Gaits and Sub-gaits

For some gaits, the main gait must be interpreted together with the sub-gait returned by `getSubGait()` to identify the specific action being executed:

| Main Gait      | Main Raw Value | Sub-gait      | Sub-gait Raw Value | Description       |
| -------------- | -------------- | ------------- | ------------------ | ----------------- |
| `Walk`         | `0`            | —             | —                  | Walking           |
| `TrotRun` | `15` | — | — | BPX-Pro jogging gait |
| `Bipedal`      | `3`            | `F_HANDSTAND` | `-1`               | Inverted stance   |
| `Bipedal`      | `3`            | `B_HANDSTAND` | `1`                | Upright stance    |
| `Flip`         | `4`            | `GAIT_L_FLIP` | `-1`               | Left flip         |
| `Flip`         | `4`            | `GAIT_R_FLIP` | `-2`               | Right flip        |
| `WalkPhase`    | `6`            | `Pace`        | `2`                | Pace              |
| `WalkPhase`    | `6`            | `Bound`       | `1`                | Bound             |
| `WalkPhase`    | `6`            | `Pronk`       | `-1`               | Straight-leg jump |
| `PoseTracking` | `7`            | —             | —                  | In-place twisting |
| `Running`      | `8`            | `Run`         | `0`                | Running           |
| `Tumbler` | `11` | — | — | Self-righting recovery |
| `Jump` | `12` | `UpJump` | `0` | Upward jump |
| `Jump` | `12` | `FrontJump` | `1` | Forward jump |
| `Jump` | `12` | `BackJump` | `2` | Backward jump |
| `Jump` | `12` | `LeftJump` | `-1` | Leftward jump |
| `Jump` | `12` | `RightJump` | `-2` | Rightward jump |

An em dash indicates that the main gait does not require a sub-gait to distinguish the action. `getSubGait(uint8_t*)` and
`getSubGaitValue()` return `uint8_t`; negative raw sub-gait values must be interpreted as `int8_t`. For example,
`-1` and `-2` are transmitted as `255` and `254`, respectively:

```cpp
uint8_t raw_sub_gait = 0;
if (robot_state.getSubGait(&raw_sub_gait)) {
    const int8_t sub_gait = static_cast<int8_t>(raw_sub_gait);
}
```

Leg odometry `mirrorme_robot_sdk::LegOdom`:

| Field              | Size | Description                                   |
| ------------------ | ---- | --------------------------------------------- |
| `velocity_body`    | `3`  | Body-frame linear velocity in m/s.            |
| `position`         | `3`  | World-frame position in m.                    |
| `orientation`      | `4`  | World-frame orientation quaternion, x/y/z/w.  |
| `angular_velocity` | `3`  | Body-frame angular velocity in rad/s.         |

### Gait Velocity Limits

Velocity commands use `[x, y, yaw]`, where `x` and `y` are body-frame linear velocities in m/s and `yaw` is yaw rate in rad/s. The following values are the controller-side command limits for each gait:

| Gait           | Velocity Limit `[x, y, yaw]` |
| -------------- | ---------------------------- |
| `Walk`         | `[1.5, 0.5, 2.0]`            |
| `TrotRun` (BPX-Pro) | `[2.5, 0.5, 2.0]` |
| `Bipedal`      | `[0.8, 0.5, 1.5]`            |
| `Flip`         | `[0.0, 0.0, 0.0]`            |
| `WalkPhase`    | `[1.5, 1.0, 2.0]`            |
| `PoseTracking` | `[0.0, 0.0, 0.0]`            |
| `Running`      | `x: [-1.5, 3.0]`, `y: [-1.0, 1.0]`, `yaw: [-2.0, 2.0]` |
| `Tumbler`      | `[0.0, 0.0, 0.0]`            |

BPW and BPW-Auto firmware currently publish `Walk` limits `[2.0, 1.0, 1.5]`
(m/s, m/s, rad/s). Read `getMaxVelocity()` for the active policy
limits; the preceding table describes BPX-family policies.

`Flip` does not use walking velocity commands. `Tumbler` requests self-righting with six zero axes and does not use velocity commands. `PoseTracking` limits pose tracking commands instead of body velocity commands. For `Walk`, `Bipedal`, `WalkPhase`, and `Running`, lateral velocity and yaw rate are further reduced as `abs(x)` increases, so the table lists the per-axis base limits.

#### `Walk` Start Threshold

`MotionLevelControl::setVelocity(x, y, yaw)` always sends absolute velocity values;
no packet-flag setup is required. Select `Navigator` as described in
[Switch the velocity source](#switch-the-velocity-source) before sending SDK walking
velocity on compatible BPX/BPX-Pro firmware.

```cpp
motion.setVelocity(0.3f, 0.0f, 0.0f);
```

After velocity limiting, inter-axis constraints, and smoothing, the current
`Walk` controller tests the processed `[vx, vy, yaw]` command:

```text
sqrt(vx² + vy² + yaw²) < 0.2
```

Below this threshold, the controller zeros the periodic gait-phase input and
the robot normally stays standing. This is the Walk policy's low-speed handling;
the SDK does not discard or directly zero the velocity command.
For steady commands without limiting, the condition approximately applies to
the three `setVelocity()` arguments:

- A single-axis theoretical start boundary is the numeric value `0.2`, in m/s for
  `vx`/`vy` and rad/s for `yaw`.
- This is a combined threshold: `[0.15, 0.15, 0.0]` has magnitude about `0.212`,
  while `[0.1, 0.1, 0.1]` has magnitude about `0.173`.
- The comparison is strictly less than `0.2`; avoid relying on the exact boundary.
  Use an absolute value of `0.25`--`0.3` for single-axis start checks.
- Smoothing can keep the processed command below the threshold for the first few
  control cycles, producing a short start delay.

The formula combines the numeric linear and angular velocity values directly.
It is the current controller's threshold rule, not a speed norm with one physical unit.

## State Query Layer

Header: `include/request_robot_state.h`

Class: `mirrorme_robot_sdk::RequestRobotState`

This layer subscribes to robot state data and provides read-only state query APIs. Use it when your application only needs telemetry and does not send control commands.

Joint and IMU data from the state query layer is updated at a lower rate, suitable for monitoring and low-frequency telemetry. For high-rate joint state, use the `HighRate` APIs in the joint control layer.

Connection and setup:

```cpp
mirrorme_robot_sdk::RequestRobotState robot_state;
robot_state.setRobotIp(mirrorme_robot_sdk::DEFAULT_SERVER_IP);
robot_state.setRobotStateUploadPort(mirrorme_robot_sdk::DEFAULT_CLIENT_ROBOT_STATE_UDP_PORT);
robot_state.setTcpLocalPort(0);
robot_state.setRobotStateUploadRate(100);

if (!robot_state.connect()) {
    return 1;
}
```

`setRobotStateUploadRate()` requests an upper limit for ordinary UDP state packets sent from the robot to the SDK client; it does not control the SDK-to-robot motion command rate. Call it before `connect()`. The valid range is 1--1000 Hz, the default is 100 Hz, and the robot falls back to 100 Hz for invalid values. A change made while connected takes effect after disconnecting and reconnecting.

`connect()` starts a desired connection. If the robot is temporarily unavailable, the SDK reconnects in the background with bounded backoff from 100 ms to 2 s; use `isConnected()` for the live TCP state. The connection is reported live only after the first complete robot response. A bounded response deadline also discards a half-open socket and starts reconnection when Wi-Fi loss, power loss, or a hard robot reboot produces no TCP FIN/RST. Explicit `disconnect()`, object destruction, or process exit stops all retries. Every confirmed connection and background reconnection automatically sends one time-sync request on the active TCP session. Reconnection never restores a pre-disconnect non-zero motion or joint target.

Each new motion-control TCP session first sends a complete zero command. The application must explicitly call a new motion-control API after that baseline before a non-zero target can resume. BPX/BPX-Pro check every field before sending a full or partial joint command. Values must be finite, with Kp in [0, 500], Kd in [0, 50], position within ±4 rad, velocity within ±20 rad/s and feedforward torque within the limit for that axis. An invalid update returns false and the next partial update uses the last successfully sent frame. After an automatic reconnect, joint clients block commands. Stop the command loop, wait for `isConnected()`, then explicitly call `recoverJointControl(timeout_ms)` when ready (default 6000 ms). It waits for fresh feedback. On all supported models, a joint command timeout revokes control even if TCP stays connected. Stop the command loop and call `recoverJointControl()`. It requests a new subscription in Idle when needed. The controller requires a zero frame before accepting further targets. Success confirms Developing and local transmission of a zero frame. On failure commands remain blocked. The caller may retry after interlocks clear.

With matching firmware, the IN2 charging interlock blocks joint control on BPX, BPX-Pro, BPW, and BPW-Auto even if TCP reconnects. A joint subscription established during charging must be renewed. After unplugging and waiting for Idle, call `recoverJointControl()` to restore joint control, then read joint positions and generate new targets. If charging blocked a stand request, send a fresh `setStandUp()` after unplugging.

All three clients report the first state feedback UDP packet, an interruption and resumed feedback on standard error. During an active TCP subscription, one warning is emitted after the longer of one second or three negotiated upload periods without a valid packet. The messages include the local port and elapsed time. Joint clients also log why the joint client requests a new subscription and the outcome of each explicit recovery, including the session, axis count, last observed motion state and elapsed time.

Each ordinary state group keeps its native cap, so its effective rate is `min(requested rate, native cap)`: joints 1000 Hz, IMU 200 Hz, leg odometry 50 Hz, motion state 10 Hz, and battery, temperature and Wi-Fi status 1 Hz. The joint-control `HighRate` channel is independent of this setting. Command-line examples accept the same setting through `--state-rate 50`.

### Automatic robot time synchronization after connection

Applications only need to call `connect()`. After the first complete subscription response confirms a live connection, the SDK automatically sends the development host's current epoch on the same TCP session. Every successful background reconnection sends it again. The auxiliary request does not change the active control mode, and a time-sync policy or application failure does not turn an established control connection into a connection failure.

The robot uses one absolute-offset threshold of ten minutes. It does not step the clock at or below ten minutes; above ten minutes it applies SDK time to both Linux `CLOCK_REALTIME` and the UTC hardware RTC. NTP state is reported for diagnostics but no longer blocks an SDK correction above the threshold. Threshold skips, permission errors, and partial RTC failures are returned and logged by the robot. The SDK no longer exposes an explicit time-sync API; normal applications only need to call `connect()`.

The packaged robot configuration enables automatic time sync for a trusted robot network. The current protocol has no authentication, so untrusted networks must disable `sdk_time_sync_enabled` in robot configuration. Error code `9` means an unknown NTP state and `10` means an RTC write/readback failure. Protocol revision 2 intentionally rejects revision-1 clients because the old response cannot safely express policy skips or partial RTC application.

Automatic time synchronization requires a supporting SDK version for your platform.

Robot control timeouts and arbitration continue to use a monotonic clock. The API does not synchronize MCU, IMU, or joint-device clocks and does not replace continuous NTP/chrony service.

Main state APIs:

| API                                   | Description                       |
| ------------------------------------- | --------------------------------- |
| `getJointStates(JointStates*)` / `getJointStatesValue()` | Dynamic per-ID position/velocity/torque snapshot. |
| `getJointPosition(std::vector<float>&)` / `getJointVelocity(std::vector<float>&)` / `getJointTorque(std::vector<float>&)` | Complete dynamic N-axis lists. |
| `getJointPositionArray<N>()` / `getJointVelocityArray<N>()` / `getJointTorqueArray<N>()` | Optional arrays requiring exactly N joints. |
| `getJointPosition(float[12])` | **Deprecated**: fixed 12-axis positions; unsupported on BPW. |
| `getJointVelocity(float[12])` | **Deprecated**: fixed 12-axis velocities; unsupported on BPW. |
| `getJointTorque(float[12])` | **Deprecated**: fixed 12-axis torques; unsupported on BPW. |
| `getJointPositionArray()` | **Deprecated**: optional fixed 12-axis position array; use `getJointPositionArray<N>()`. |
| `getJointVelocityArray()` | **Deprecated**: optional fixed 12-axis velocity array; use `getJointVelocityArray<N>()`. |
| `getJointTorqueArray()` | **Deprecated**: optional fixed 12-axis torque array; use `getJointTorqueArray<N>()`. |
| `getImuRpy(float[3])`                 | Body roll, pitch, and yaw.        |
| `getImuQuat(float[4])`                | Body orientation quaternion.      |
| `getImuAcc(float[3])`                 | IMU linear acceleration.          |
| `getImuOmega(float[3])`               | IMU angular velocity.             |
| `getLegOdom(LegOdom*)`                | Leg odometry data.                |
| `getCurrentMotionState(uint8_t*)`     | Current motion state.             |
| `getCurrentGait(uint8_t*)`            | Current gait.                     |
| `getLastMotionState(uint8_t*)`        | Previous motion state.            |
| `getLastGait(uint8_t*)`               | Previous gait.                    |
| `getSubGait(uint8_t*)`                | Current sub-gait.                 |
| `getCurrentMotionState(MotionState*)` | Current motion state as an enum.  |
| `getCurrentGait(MotionGait*)`         | Current gait as an enum.          |
| `getLastMotionState(MotionState*)`    | Previous motion state as an enum. |
| `getLastGait(MotionGait*)`            | Previous gait as an enum.         |
| `getMaxVelocity(float[3])`            | Current maximum velocity limits.  |
| `getBatteryLevel(uint8_t*)`           | Battery level as a percentage.    |
| `getBatteryCurrent(float*)`           | Battery current.                  |
| `getWifiStatus(WifiStatus*)` / `getWifiStatusValue()` | Read the latest Wi-Fi snapshot for the robot’s `wlan0`. |
| `getJointTemperatures(JointTemperatures*)` | Dynamic per-ID temperature snapshot with optional sensors and age. |
| `getMotorTemperature(std::vector<float>&)` | Complete dynamic motor-temperature list. |
| `getDriverTemperature(std::vector<float>&)` | Complete dynamic driver-temperature list. |
| `getMotorTemperature(float[12])`      | **Deprecated**: fixed 12-axis motor temperatures. |
| `getDriverTemperature(float[12])`     | **Deprecated**: fixed 12-axis driver temperatures. |
| `getMotorTemperatureArray()` | **Deprecated**: optional fixed 12-axis motor-temperature array. |
| `getDriverTemperatureArray()` | **Deprecated**: optional fixed 12-axis driver-temperature array. |
| `getJointStateTimestamp(uint32_t*)`   | Dynamic: fresh snapshot low 32 bits; legacy BPX retains its prior behavior. |
| `getImuTimestamp(uint32_t*)`          | Latest IMU data timestamp.        |
| `getOdometryTimestamp(uint32_t*)`     | Latest odometry timestamp.        |
| `getMotionStateTimestamp(uint32_t*)`  | Latest motion state timestamp.    |
| `getBatteryTimestamp(uint32_t*)`      | Latest battery state timestamp.   |
| `getFaultTimestamp(uint32_t*)` | Robot-relative timestamp in the latest fault packet header. |

The SDK also provides optional helper APIs that return arrays, structs, or scalar values, such as `getJointPositionArray()`, `getImuRpyArray()`,
`getLegOdomValue()`,
`getSubGaitValue()`, and `getBatteryLevelValue()`. These return `std::optional` and let callers check read success more concisely. Motion state and gait also provide
`getCurrentMotionStateEnum()`, `getCurrentGaitEnum()`, `getLastMotionStateEnum()`, and `getLastGaitEnum()`,
which return `MotionState` or `MotionGait` directly.

Example: [C++](example/request_robot_state_example.cpp) / [Python](example/request_robot_state_example.py).

### Read the robot’s Wi-Fi status

With matching firmware, BPX, BPX-Pro, BPW and BPW-Auto update `wlan0` status automatically at 1 Hz after `connect()`.
`RequestRobotState`, `MotionLevelControl` and `JointLevelControl` all read the local snapshot immediately.
The reading is for the robot’s Wi-Fi station interface even when the SDK connects over Ethernet or the robot’s hotspot.

```cpp
if (const auto wifi = robot_state.getWifiStatusValue()) {
    if (wifi->ipv4_address) std::cout << *wifi->ipv4_address << std::endl;
    if (wifi->rssi_dbm) std::cout << *wifi->rssi_dbm << " dBm" << std::endl;
    std::cout << "monotonic_timestamp_ms=" << wifi->monotonic_timestamp_ms << std::endl;
    if (wifi->unix_timestamp_ms) std::cout << "unix_timestamp_ms=" << *wifi->unix_timestamp_ms << std::endl;
}
```

```python
wifi = robot_state.getWifiStatus()
if wifi is not None:
    if wifi["ipv4_address"] is not None:
        print(wifi["ipv4_address"])
    if wifi["rssi_dbm"] is not None:
        print(wifi["rssi_dbm"], "dBm")
    print("monotonic_timestamp_ms=", wifi["monotonic_timestamp_ms"], sep="")
    if wifi["unix_timestamp_ms"] is not None:
        print("unix_timestamp_ms=", wifi["unix_timestamp_ms"], sep="")
```

The C++ `WifiStatus` struct and Python `WifiStatus` dictionary share the same fields. All fields except `monotonic_timestamp_ms` and `age_ms` can be missing independently. Missing values are `std::nullopt` in C++ and `None` in Python.

| Field | Meaning |
| --- | --- |
| `connected` | Wi-Fi connection state. `false` means disconnected. A missing value means unknown. |
| `ssid` | Name of the currently connected network. |
| `ipv4_address` | First IPv4 address on the interface. The OS can retain it after disconnection, so use `connected` to check the link. |
| `signal_quality` | Signal quality percentage from 0 to 100, including a valid 0. |
| `rssi_dbm` | Signed RSSI in dBm reported by the wireless driver for the current connection, independent of the signal quality percentage. |
| `monotonic_timestamp_ms` | Sample time in milliseconds on the robot’s monotonic clock. |
| `age_ms` | Milliseconds since the SDK received the snapshot, measured on the SDK’s local monotonic clock. |
| `unix_timestamp_ms` | Robot system time at sampling, in milliseconds since 1970-01-01 00:00:00 UTC. Zero is valid. |

The C++ and Python `request_robot_state_example` programs display `sample_time_local` next to `unix_timestamp_ms`. This is the robot sample time in the computer’s local time zone, with milliseconds and the UTC offset. A missing or unrepresentable timestamp displays as `<unavailable>`.

Use `unix_timestamp_ms` to correlate logs. It is empty if older firmware omits it, the clock read fails or the system time predates the Unix epoch. Clock corrections can make this value go backwards. Use `monotonic_timestamp_ms` to measure intervals within the same robot boot and `age_ms` to check freshness.

If Wi-Fi is disconnected, the driver provides no RSSI, a read fails or the firmware supports only the first four fields, `rssi_dbm` is empty. The other fields remain available independently.

C++ returns `false` or `std::nullopt` and Python returns `None` on firmware without Wi-Fi status support, before the first snapshot, while the SDK is disconnected, or when the snapshot is at least 3 seconds old.
Wait for a new snapshot after reconnecting or changing the target IP. `getWifiStatus(WifiStatus*)` leaves the output unchanged on failure.

After upgrading, rebuild and relink C++ applications with matching SDK headers and native libraries so that the `WifiStatus` layout agrees across the application and library.

All SDK subscribers can read the SSID and IPv4 address. Use a trusted network because the SDK does not authenticate clients.
Each frame from `request_robot_state_example` shows the same Wi-Fi fields as `motion_level_control_client_example wifi`. Both include the SSID and IPv4 address. Redact these details before sharing logs.

### Request-state example coverage

Both examples print a state frame every 200 ms. They display the connection state,
cached identity/version when a connection is observed, actual N-axis position,
velocity, torque and independent motor/driver-temperature lists, per-ID snapshots
with validity and age, all four IMU groups, current/last motion and gait plus
signed sub-gait, maximum velocity, supported leg odometry, power/charger/estop,
and every available fault entry (up to 32, with its truncation flag).
A missing value is `<unavailable>`; BPW leg odometry and its timestamp are
`<unsupported>` and are skipped. One unavailable temperature list does not hide
the other. Dynamic joint and temperature records remain visible even when a
complete convenience list is unavailable.

`connection: connecting`, `connected`, `disconnected; retrying`, `reconnected`
and `stopped` describe changes observed by polling `isConnected()` every 200 ms;
an outage shorter than a polling interval may be missed.
Disconnected frames show only the connection flag and
`telemetry=<unavailable: disconnected>`, suppressing cached telemetry. Ctrl+C or
POSIX SIGTERM disconnects and exits cleanly. The SDK's existing reconnect behavior is unchanged.

`robot state:` is the host display time. The `timestamps_ms` line lists the
joint, IMU, odometry, motion, battery and fault packet timestamps from the robot;
the joint convenience timestamp is 32 bits, while the joint snapshot retains its
64-bit monotonic time. Fault `occurred_t_ms` is Unix epoch milliseconds. Do not
subtract timestamps from different clock domains. Raw numeric motion/gait values
are retained so newer firmware values remain visible.

These examples demonstrate business reads rather than repeating every `Value` /
`Array` wrapper or deprecated overload. Exact `Array<N>` sizing, deprecation
compiler diagnostics, stale or invalid data rejection and other API boundaries
belong to separate checks.


### Robot Serial Number and Model (C++)

`RequestRobotState` and its derived classes `MotionLevelControl` and `JointLevelControl` provide:

| API | Description |
| --- | --- |
| `getRobotSerialNumber(std::string*)` | Reads the original whole-robot SN; returns `true` on success. |
| `getRobotModel(RobotModel*)` | Reads the model identified by the SDK. |
| `getRobotSerialNumberValue()` | Returns `std::optional<std::string>`. |
| `getRobotModelValue()` | Returns `std::optional<RobotModel>`. |
| `getControlMode(ControlMode*)` | Reads the current control mode; returns `true` on success. |
| `getControlModeValue()` | Returns `std::optional<ControlMode>`. |

`RobotModel` is defined in `include/motion_types.h`:

| Enum | SDK Enum Value |
| --- | --- |
| `Unknown` | `0` |
| `BPX` | `1` |
| `BPXPro` | `2` |
| `BPW` | `3` |
| `BPWAuto` | `4` |

For a BPW robot, the SDK returns `RobotModel::BPWAuto` when the whole-robot SN starts with
`A210`. For any other BPW serial number or an empty SN, it returns `RobotModel::BPW`.
Older SDKs that support BPW report both models as `BPW`.

```cpp
// Call from the state-reading loop after connect().
auto sn = robot_state.getRobotSerialNumberValue();
auto model = robot_state.getRobotModelValue();
if (sn && model) {
    // An empty *sn means the robot could not read its SN; *model is the detected model.
}
```

`connect()` attempts to retrieve identity synchronously before returning. During automatic reconnection, the SDK queries the robot again. With current firmware, a missing identity response causes the SDK to retry before `isConnected()` becomes `true`. Older firmware without identity support can still provide state and motion sessions.
Identity getters return `false` / `std::nullopt` while identity is unavailable.
An empty SN means the serial number is unavailable; `Unknown` means the model is unknown.
Identity is printed once when successfully retrieved during connection setup or automatic reconnection:

```text
robot identity: SN=A210JS261223S00001, model=BPW-Auto
```

The current control mode updates with state feedback and is available through `getControlMode()`
or `getControlModeValue()`. `ControlMode` values are `Unknown=0`, `RemoteControl=1` (app/remote
controller), and `Navigator=2` (navigation). Missing feedback or disconnection returns
`false` / `std::nullopt`.

## Motion Control Layer

Header: `include/motion_level_control.h`

Class: `mirrorme_robot_sdk::MotionLevelControl`

This layer sends high-level robot control commands. It inherits from `RequestRobotState`, so a single object can both send motion commands and read robot state.

Connection and setup:

```cpp
mirrorme_robot_sdk::MotionLevelControl motion;
motion.setRobotIp(mirrorme_robot_sdk::DEFAULT_SERVER_IP);
motion.setRobotStateUploadPort(mirrorme_robot_sdk::DEFAULT_CLIENT_ROBOT_STATE_UDP_PORT);
motion.setTcpLocalPort(0);
motion.setRobotStateUploadRate(100);
motion.setMotionCommandRate(50);

if (!motion.connect()) {
    return 1;
}
```

Control APIs:

| API                                        | Description                                                                            |
| ------------------------------------------ | -------------------------------------------------------------------------------------- |
| `setMotionCommandRate(uint16_t rate_hz)`   | Sets the periodic command send rate.                                                   |
| `setControlMode(ControlMode mode)` | Requests `RemoteControl` or `Navigator` on the active motion connection. Returns `ControlModeSwitchResult`. |
| `setVelocityControlFlag(bool enabled)`     | Deprecated: `true` selects `Navigator`, `false` selects `RemoteControl`; returns no switch result. |
| `setZeroPositionsFlag()` | Requests zero-position preparation for BPX/BPX-Pro; rejected on an identified BPW. |
| `setWalk()`                                | Switches to normal walking gait. |
| `setTrotRun()` | Selects the existing BPX-Pro jogging gait (`TrotRun=15`); unsupported on BPW. |
| `setRunning()`                             | Switches to running gait.                                                              |
| `setTumbler()` | Requests BPX/BPX-Pro self-righting recovery while lying down; returns whether the request was sent. |
| `setLeftFlip()`                            | Requests a left flip.                                                                  |
| `setRightFlip()`                           | Requests a right flip.                                                                 |
| `setBipedal()`                             | Switches to bipedal gait.                                                              |
| `setInvBipedal()`                          | Switches to inverted bipedal gait.                                                     |
| `setUpJump()` | Requests a BPX upward jump. |
| `setFrontJump()` | Requests a BPX forward jump. |
| `setBackJump()` | Requests a BPX backward jump. |
| `setLeftJump()` | Requests a BPX leftward jump. |
| `setRightJump()` | Requests a BPX rightward jump. |
| `setPronk()`                               | Switches to Pronk jumping gait.                                                        |
| `setPace()`                                | Switches to Pace gait.                                                                 |
| `setBound()`                               | Switches to Bound gait.                                                                |
| `setVelocity(float x, float y, float yaw)` | Sends body velocity and yaw rate commands.                                             |
| `setStandUp()`                             | Requests stand mode.                                                                   |
| `setSitDown()`                             | Requests sit mode.                                                                     |
| `setChargingSitDown()` | Requests charging sit-down; returns whether the command was sent. |
| `setCarryMode(bool enabled)` | Enables or disables carry mode (joint locking) on BPX, BPX-Pro, BPW, and BPW-Auto. Returns whether the command was sent. |
| `setDamping()`                             | Requests joint damping mode.                                                           |

The unimplemented Python placeholder `setUpright()` has been removed. Use
`setStandUp()` for four-legged standing, or `setBipedal()` / `setInvBipedal()`
for BPX bipedal gaits.

Call `setChargingSitDown()` after connection is ready and the robot is in motion mode.
It sends target state `24`, Walk gait, and zero velocity; the robot still applies its
stationary-time and state-transition checks. `true` means sent, not completed.
While executing, `getCurrentMotionState()` reports `MotionState::ChargingSitDown`.
After entering damping, the current state is `Passive` and `getLastMotionState()`
reports `ChargingSitDown`. These are existing motion-state feedback fields (up to
10 Hz). Previous state is not a completion flag: a damping request or safety protection
can also interrupt the action. Charger insertion is reported separately by `getChargerIn1/2()`, and the hard estop switch state by `getHardEstop()`.

Call `setCarryMode(bool enabled)` on BPX, BPX-Pro, BPW, or BPW-Auto (requires matching firmware) to enable or disable carry mode (joint locking). On unsupported/older robot firmware, `setCarryMode()` returns `false` with a stderr diagnostic without sending a command or disrupting the active control session. On supporting firmware, `setCarryMode(true)` sends target state `8` (`MotionState::JointLocking`), Walk gait, and zero velocity; from `MotionState::LyingDown` the robot enters carry mode directly, and from motion/standing states it stops, returns to a sit-capable gait, lies down, and locks. `setCarryMode(false)` sends target state `0` (`MotionState::LyingDown`) with zero velocity to release carry mode (or cancel a pending lock during sit-down) back to lying down. `true` means sent, not entered or released; observe `MotionState::JointLocking` (`8`) via `getCurrentMotionState()` / `getLastMotionState()`. Disconnecting or reconnecting keeps an active carry-mode lock until explicitly disabled with `setCarryMode(false)`, released by App/keyboard, or interrupted by damping/safety/charging interlocks.

Call `setTumbler()` on BPX/BPX-Pro while the robot is in `MotionState::LyingDown`
to request self-righting recovery. Each call sends one recovery request with six
zero axes and sub-gait 0; the SDK's periodic resends do not retrigger the
request. `true` means the request was sent, not that recovery completed, and
robot-side safety checks still apply. During execution the gait feedback reports
`MotionGait::Tumbler` (`11`).

The five directional jump APIs are available for BPX. Call them after connection, while the robot
is in motion mode and commanded velocity is zero. Each call requests one jump.
`setPronk()` selects the Pronk gait. `setBipedal()` / `setInvBipedal()` are available for BPX;
BPX-Pro does not support upright or inverted stance.


On BPX/BPX-Pro, before calling `setZeroPositionsFlag()`, ensure the robot's feet,
shanks, and the joints between shanks and thighs are all in contact with the ground.
The C++ and Python motion demos identify the product before requesting zero-position
preparation on BPX/BPX-Pro; BPW skips this request. The SDK also rejects the request
when the connected product is identified as BPW.

### Switch the velocity source

Compatible BPX and BPX-Pro firmware provides explicit velocity-source switching.
New and reconnected motion sessions using an SDK that supports this feature start in
`RemoteControl`. Older SDKs retain the existing connection behavior.
The App and SDK can both select `RemoteControl` or `Navigator`. The robot uses the
last successful selection. Selecting `Navigator` requires an active motion session.
The robot can reject a switch to `Navigator` while a control lock, the charging
interlock, or an emergency stop is active.

With the updated motion controller, a gap of 200 ms (default) in valid SDK velocity packets returns control to `RemoteControl`, even while TCP remains connected. To resume, explicitly select `Navigator` again, wait for success, and submit a new velocity.

A new `Navigator` selection starts a new velocity generation. After the
SDK request succeeds, or after the SDK receives the App's selection in feedback,
call `setVelocity()` or `setPose()` with a fresh command. The robot holds zero motion until the SDK
sends a command for this selection. `getControlMode()` reports the current source.

C++ request on an established motion connection:

```cpp
// After motion.connect() and once motion.isConnected() is true.
const auto result = motion.setControlMode(mirrorme_robot_sdk::ControlMode::Navigator);
if (result != mirrorme_robot_sdk::ControlModeSwitchResult::Success) {
    return 1;
}
```

Python uses the same method name and returns a `ControlModeSwitchResult` value:

```python
from mirrorme_robot_sdk import ControlMode, ControlModeSwitchResult

# After motion.connect() and once motion.isConnected() is true.
result = motion.setControlMode(ControlMode.Navigator)
if result != ControlModeSwitchResult.Success:
    raise RuntimeError(f"Velocity-source request returned {result.name}")
```

| Result | Meaning |
| --- | --- |
| `Success = 0` | The robot confirmed the requested source. |
| `Unsupported = 1` | The device or firmware does not support explicit velocity-source switching. |
| `InvalidMode = 2` | The requested mode cannot be selected. |
| `NotConnected = 3` | The active SDK motion session is unavailable. |
| `Rejected = 4` | The robot declined the request, for example while a control lock is active. |
| `Timeout = 5` | The result could not be confirmed before the deadline. Read `getControlMode()` for subsequent state. |
| `Busy = 6` | A source switch is already pending. |

`setVelocityControlFlag(bool)` is deprecated in C++ and Python. It retains its
`void` / `None` return and routes `true` to `Navigator` and `false` to
`RemoteControl`; Python emits `DeprecationWarning`. It no longer controls packet
value interpretation. Use `setControlMode()` for new code so failures are visible.

### Motion demo sequence

The direct C++ and Python examples request `Navigator` before the demo.
They start the demo only after confirmation. An unsupported or rejected request ends the demo.
After the robot has sat down, the examples return control to `RemoteControl`.

[C++](example/motion_level_control_example.cpp) and
[Python](example/motion_level_control_example.py) use the same sequence:

1. Wait up to 10 seconds for a completed connection, an identified BPX/BPX-Pro/BPW/BPW-Auto,
   and motion-state/gait feedback. An unknown or unavailable model does not start motion.
2. Request zero-position preparation on BPX/BPX-Pro, skip it on BPW, then prepare for 1 second.
3. Request stand-up and wait up to 10 seconds for a new motion-feedback timestamp
   reporting `Motion` (`6`).
4. Select `Walk` with zero velocity and wait up to 10 seconds for new feedback
   reporting state `6` and gait `Walk` (`0`); this is flat gait on BPW.
5. Use SI velocity control to command `(x, y, yaw) = (0, 0, 1.0)` for 3 seconds:
   yaw is **1.0 rad/s**, not a normalized input. Then command zero velocity for 2 seconds.
6. Request sit-down, wait up to 10 seconds for new feedback reporting
   `LyingDown` (`0`), then disconnect.

The demo configures a 50 Hz command rate, runs its control loop every 20 ms, and
prints feedback every 200 ms. Stand-up, Walk and sit-down confirmations require
a new timestamp after that phase's first successful command; changing only the
state/gait under an unchanged timestamp does not advance the demo. After the initial
readiness check, a connection loss, motion timestamp that stops advancing
for 1 second, a phase timeout or a command reporting failure stops the demo;
it does not resume the sequence after an SDK reconnection.

Ctrl+C or POSIX SIGTERM requests a clean exit. Cleanup attempts zero velocity only
in the Walk/yaw/zero-velocity phases while still connected. After entering sit-down,
the example ends the motion session with `disconnect()`.
These readiness and transition waits belong to the demo. SDK `connect()` starts
a desired connection; the demo separately confirms readiness.


### Pose Tracking

BPX and BPX-Pro support `setPoseTracking()` while already in `MotionState::Motion`. The request clears all six axes so the controller can change gait. A `true` result means sent; wait for `getCurrentGait()` / `getCurrentGaitEnum()` to report `PoseTracking` before sending nonzero input.

`setPose(x, y, z, r)` accepts four finite normalized values in `[-1, 1]` in both C++ and Python; `r` is the yaw input. These are not pose values in meters or radians.

- `setPose()` always uses normalized control and does not change the selected velocity source. When explicit velocity-source switching is active on the robot, `Navigator` must be selected before sending pose commands; a fresh `setPose()` works immediately after selecting `Navigator` without a preceding `setVelocity()` call.
- It returns `false` for invalid values, an unavailable connection, inactive `Navigator` control when velocity-source switching is active, or unless pose tracking was selected in the current connection and no other gait has since been selected. Rejected input preserves the last valid command. Python raises `TypeError` for incorrect argument counts or types.
- The SDK periodically resends the latest input until replaced. `setPose()` does not wait for gait feedback. Use it for pose input and use `setVelocity()` for walking velocity.
- `setPose(0, 0, 0, 0)` requests neutral input. Leaving pose tracking with `setWalk()` or another gait selector clears all six axes; the next `setVelocity()` uses absolute velocity values. Wait for gait feedback before sending nonzero walking velocity.
- Disconnect clears all six axes. Select pose tracking again after reconnecting.

Complete examples: [C++](example/pose_tracking_example.cpp), [Python](example/pose_tracking_example.py). The bundled Linux x86_64/aarch64, Windows x86_64, and macOS arm64 libraries include these APIs.

Both examples use the shared command-line parser and defaults, supporting `--robot-ip`, `--state-port` (alias `--robot-state-port`), `--tcp-local-port`, `--state-rate`, and `-h/--help`:

After connecting, the examples request `Navigator` control, call `setStandUp()`, and wait for `Motion` feedback before entering pose tracking and sweeping `x → y → z → r` one channel at a time. Each channel first holds `-1000` for one second, then increases linearly to `1000` over three seconds, with updates every 20 ms (151 values). All other channels stay zero. Values are divided by `1000` before sending normalized SDK input; the terminal prints the original `x/y/z/r` values, where `r` is the SDK `yaw` channel. The `1000` endpoint is held for one second, followed by zero input for one second before the next channel. The final channel also pauses at zero for one second before returning to `Walk`. The examples then call `setSitDown()` to lie down, wait for `LyingDown` feedback, restore `RemoteControl`, and disconnect. Standing and lying down each have a ten-second completion timeout; a timeout or send failure stops the sequence, restores `RemoteControl`, and disconnects.

```bash
./build/pose_tracking_example --robot-ip <ROBOT_IP> --state-rate 100
python3 example/pose_tracking_example.py --robot-ip <ROBOT_IP> --state-rate 100
```

```cpp
// Request after connecting, with the robot already in Motion state.
const bool sent = motion.setPoseTracking();
// In a later state loop, wait for pose-tracking feedback before nonzero input.
if (sent && motion.getCurrentGaitEnum() == mirrorme_robot_sdk::MotionGait::PoseTracking) {
    motion.setPose(0.1f, -0.1f, 0.0f, 0.0f);
}
```

## Joint Control Layer

Header: `include/joint_level_control.h`

Class: `mirrorme_robot_sdk::JointLevelControl`

On BPX, BPX-Pro, BPW, and BPW-Auto, the updated controller defaults to 1000 ms for the first valid joint command and 200 ms between subsequent valid commands. A command timeout clears the target and switches to `JointDamping`.

This layer sends joint control commands directly. It also inherits all state query APIs from `RequestRobotState`, so applications can send joint targets and read robot state in the same loop.

A wired connection is recommended for joint-level development.

On BPX/BPX-Pro in `DevelopingState`, high-rate joint state is uploaded through the joint state channel. `JointLevelControl` receives this stream in the background and exposes the latest packets through `HighRate` APIs.

The joint control model is:

```text
torque = kp * (target_position - current_position)
       + kd * (target_velocity - current_velocity)
       + torque_feed_forward
```

With the updated controller, the magnitude limits for both feedforward and estimated total torque on BPX-Pro are 33 N·m for hip roll and pitch and 50 N·m for the knee on each leg. BPX uses 30 N·m on each axis. An over-limit target rejects the entire frame. If changing feedback makes an active target unsafe, the controller clears it and enters joint damping.

Connection and setup:

```cpp
mirrorme_robot_sdk::JointLevelControl joint;
joint.setRobotIp(mirrorme_robot_sdk::DEFAULT_SERVER_IP);
joint.setRobotStateUploadPort(mirrorme_robot_sdk::DEFAULT_CLIENT_ROBOT_STATE_UDP_PORT);
joint.setTcpLocalPort(0);
joint.setRobotStateUploadRate(100);

if (!joint.connect()) {
    return 1;
}
```

Use `getJointCount()` to size a full frame and `getJointStates()` to read feedback on all supported models. The five partial setters below apply to BPX/BPX-Pro after a full frame has been sent.

| API                                      | Description                                |
| ---------------------------------------- | ------------------------------------------ |
| `setJointCommand(kp, pos, kd, vel, tff)` | Sends a full frame of 12 or 16 joints.         |
| `setJointKp(kp)`                         | Updates and sends joint `kp`.              |
| `setJointPosition(pos)`                  | Updates and sends target joint positions.  |
| `setJointKd(kd)`                         | Updates and sends joint `kd`.              |
| `setJointVelocity(vel)`                  | Updates and sends target joint velocities. |
| `setJointTorqueFeedForward(tff)`         | Updates and sends feedforward torques.     |
| `recoverJointControl(timeout_ms = 6000)` | Explicitly recover a connected joint client. Returns a boolean. |
| `setZeroJointCommand()`                  | Sends a zeroed joint command.              |

High-rate state APIs:

| API                                      | Description                                               |
| ---------------------------------------- | --------------------------------------------------------- |
| `getJointPositionHighRate(float[12])`    | Latest high-rate joint positions from `DevelopingState`.  |
| `getJointVelocityHighRate(float[12])`    | Latest high-rate joint velocities from `DevelopingState`. |
| `getJointTorqueHighRate(float[12])`      | Latest high-rate joint torques from `DevelopingState`.    |
| `getImuRpyHighRate(float[3])`            | Latest high-rate IMU roll, pitch, and yaw.                |
| `getImuQuatHighRate(float[4])`           | Latest high-rate IMU quaternion.                          |
| `getImuAccHighRate(float[3])`            | Latest high-rate IMU acceleration.                        |
| `getImuOmegaHighRate(float[3])`          | Latest high-rate IMU angular velocity.                    |
| `getJointStateTimestampHighRate(float*)` | Timestamp carried by the latest high-rate packet.         |
| `getJointStateSeqHighRate(uint32_t*)`    | Sequence number of the latest high-rate packet.           |

On BPX/BPX-Pro, `example/joint_level_control_example.cpp` demonstrates how to send joint commands and periodically print motion state, gait, battery level, IMU RPY, and high-rate position, velocity, and torque for the first six joints.

## Naming and Migration to 2.0.0

| Item | Name |
| --- | --- |
| Project | MirrorMe Robot SDK |
| pip distribution | `mirrorme-robot-sdk` |
| Python import / C++ namespace | `mirrorme_robot_sdk` |
| Configuration / version headers | `mirrorme_robot_sdk_config.h` / `mirrorme_robot_sdk_version.h` |
| Build and configuration prefix | `MIRRORME_ROBOT_SDK_*` |
| Native library base name | `mirrorme_robot_sdk_<arch>` |

The distribution name uses hyphens; the import package and wheel filename use
underscores. Version 2.0.0 changes the former `bpx-sdk-open` distribution,
`bpx_sdk` imports/namespace, and `BPX_SDK_*` build names. Update application
imports, namespace references, configuration/version includes, and build flags;
install `mirrorme-robot-sdk`, and recompile C++ applications against matching
2.0.0 headers and libraries. The old C++ binary ABI is not preserved.
The migration keeps existing network packet layouts, enum values, and endpoints.
It does not add new model capabilities or a 16-joint control API.

This distribution contains public headers, precompiled native C++ libraries,
Python bindings, and examples. Its CMake project builds the examples; Python
source installation compiles the binding against the supplied native library.
The complete native implementation is maintained separately. Native libraries
and wheels must be rebuilt for each platform under the new names before release;
legacy BPX libraries and wheels are not renamed into 2.0.0 artifacts.

For release preparation, first build the renamed native implementation on Linux,
Windows, and macOS, then install its matching libraries/headers into this
repository. Run this repository's wheel workflow only after those artifacts
have been synchronized. A platform without its rebuilt native library cannot
produce a new-name wheel.

## Requirements and Installation

Requirements:

- Ubuntu 22.04 or later on Linux.
- macOS aarch64 when using the macOS SDK binary.
- Windows x86_64 when using the Windows SDK binaries.
- Python 3.8 or later when using the Python bindings. Windows requires 64-bit Python.

Installation:

Build the SDK examples from the source worktree (for this bare/worktree layout, `mirrorme_robot_sdk/master`):

```bash
mkdir build
cd build
cmake ..
make
```

On Windows, open the x64 Native Tools Command Prompt for VS, then build the examples from the `mirrorme_robot_sdk` directory:

```bat
cmake -S . -B build\windows_x64_examples -G "NMake Makefiles" -DCMAKE_BUILD_TYPE=Release
cmake --build build\windows_x64_examples
```

After building, the example executables are located in `build/`.

CMake automatically links the shared library for the current system architecture. Modify `CMakeLists.txt` if you have other linking or build requirements.

### Python Jump and State APIs

`RequestRobotState`, `MotionLevelControl`, and `JointLevelControl` provide
`getRobotSerialNumber()` and `getRobotModel()`. They return a string and a model integer,
respectively, or `None` when identity is unavailable. An empty string means the SN is unavailable.

```python
# Use in the state-reading loop after connecting robot.
sn = robot.getRobotSerialNumber()
model = robot.getRobotModel()
if sn is not None and model is not None:
    print(sn, mirrorme_robot_sdk.RobotModel(model).name)
```

Model values are `RobotModel.Unknown = 0`, `BPX = 1`, `BPXPro = 2`, `BPW = 3`, and `RobotModel.BPWAuto = 4`.
For BPW robots, a serial number starting with `A210` identifies BPW-Auto.
Use `model is not None` to check availability, since `Unknown` has value `0`.

All three classes also provide `getControlMode()`, returning a control-mode integer or `None`
when feedback is unavailable or the connection is lost.

```python
mode = robot.getControlMode()
if mode is not None:
    print(mirrorme_robot_sdk.ControlMode(mode).name)
```

`ControlMode` values are `Unknown=0`, `RemoteControl=1`, and `Navigator=2`.

`getChargerIn1()` and `getChargerIn2()` return `0` (removed), `1` (inserted), or `None`
when feedback is unavailable. The C++ and Python examples display both values in their state output.

`getHardEstop()` returns `1` while the hard estop switch on the robot is pressed (all
joints unpowered), `0` when released, and `None` before 1 Hz feedback arrives. It is
carried on bit 2 of the 1 Hz status flags and requires robot firmware that publishes
it. The examples include it in the same state output line.

`getFaultState()` returns the full active-fault snapshot from a dedicated 1 Hz UDP
channel (head `0x00F0`): `{'entry_count': int, 'truncated': bool, 'entries':
[{'code': int, 'occurred_t_ms': int}]}` in Python, a `RobotFaultState` struct in
C++. Up to 32 entries are sorted severity-descending, so `entries[0]` is the
top-priority fault; `entry_count=0` snapshots keep arriving as a heartbeat while
the robot is fault-free. `None`/false only means no fault packet has been received
yet (e.g. an older robot). `occurred_t_ms` is Unix epoch milliseconds; use the
bitfield helpers in `fault_code.h` (`DecodeFaultSeverity/Module/SubModule/SubCode`)
to render a code. The examples show a `faults=<count>[+truncated] top=0x…`
summary. The Request-state examples additionally print every entry and its epoch
occurrence time. Requires robot firmware that publishes the channel;
`getFaultTimestamp()` returns the robot-relative timestamp carried in the fault
packet header, separate from the epoch occurrence times.

#### Currently reported fault codes

The table below lists every fault code the current robot firmware actually
detects and reports on the fault channel (verified against the detection
code paths). Codes defined in the enums but not listed here are reserved for
future detections and never appear on the wire today. `sub_module` is the
joint index (0-11) unless noted; severity is embedded in the code
(only `1=Warning` and `2=Error` are emitted today).

| Module | Sub-code | Meaning | Sub-module | Typical severity |
| --- | --- | --- | --- | --- |
| `0x02` Joint | `0x0001` | Joint position out of range | joint index | Error |
| `0x02` Joint | `0x0002` | Joint velocity out of range | joint index | Error |
| `0x02` Joint | `0x0004` | No joint feedback data | joint index | Error |
| `0x02` Joint | `0x0005` | Motor over temperature | hottest joint | Warning (early band) / Error (protection band) |
| `0x02` Joint | `0x0007` | Invalid joint position feedback (NaN) | joint index | Error |
| `0x02` Joint | `0x0008` | Invalid joint velocity feedback (NaN) | joint index | Error |
| `0x02` Joint | `0x000A` | Joint communication lost | joint index | Error |
| `0x02` Joint | `0x000B` | Joint did not reach the commanded pose | joint index | Error (raised while standing up) |
| `0x02` Joint | `0x000C` | Knee motor model mismatch | `0xFF` | Error |
| `0x02` Joint | `0x000D` | Joint assembled in the wrong position | joint index | Error |
| `0x02` Joint | `0x000E` | Motor temperature abnormal relative to same-type joints | joint index | Warning |
| `0x02` Joint | `0x000F` | Duplicated CAN ID | joint index | Error |
| `0x02` Joint | `0x0010` | Invalid joint serial number | joint index | Error |
| `0x02` Joint | `0x0011` | All joint communications lost at once | `0xFF` | Error |
| `0x03` Driver | `0x0001` | Driver overvoltage | joint index | Warning / Error (soft-estop class) |
| `0x03` Driver | `0x0002` | Driver undervoltage | joint index | Warning / Error (soft-estop class) |
| `0x03` Driver | `0x0003` | Driver over temperature | joint index | Warning (early band) / Error (protection band) |
| `0x03` Driver | `0x0004` | Motor stall protection | joint index | Warning / Error (soft-estop class) |
| `0x03` Driver | `0x0005` | Driver temperature abnormal relative to same-type joints | joint index | Error |
| `0x03` Driver | `0x0006` | Encoder not calibrated | joint index | Warning / Error (soft-estop class) |
| `0x03` Driver | `0x0007` | ADC self-test failed | joint index | Warning / Error (soft-estop class) |
| `0x04` IMU | `0x0001` | Acceleration out of range | `0xFF` | Warning |
| `0x04` IMU | `0x0004` | No acceleration data | `0xFF` | Error |
| `0x05` Battery | `0x0004` | Battery level too low | `0xFF` | Error |

Not reported today (enum-reserved only): all `0x01` Motion codes; Joint
`0x0003/0x0006/0x0009`; IMU `0x0002/0x0003`; Battery
`0x0001/0x0002/0x0003/0x0005/0x0006`.

`MotionLevelControl` provides five jump methods, all returning `None`:

| Method | Action |
| --- | --- |
| `setUpJump()` | Upward jump |
| `setFrontJump()` | Forward jump |
| `setBackJump()` | Backward jump |
| `setLeftJump()` | Leftward jump |
| `setRightJump()` | Rightward jump |

These actions are available for BPX. Call them after connection, while the robot is in motion mode
and commanded velocity is zero. Each call requests one jump. The gait is `MotionGait.Jump = 12`.
Install the updated Python package and ensure the robot firmware supports the features you use.

### Python Bindings

The Python bindings are provided by the `mirrorme_robot_sdk` package and link directly against the C++ shared library shipped in this repository. Install them with:

```bash
python3 -m pip install .
```

The Windows Python bindings support x86_64 only. During the build, `lib/mirrorme_robot_sdk_x86_64.lib` is used to link the native extension, and `bin/mirrorme_robot_sdk_x86_64.dll` is installed into the Python package.

On Linux, the Python build selects `lib/libmirrorme_robot_sdk_<arch>.so` for the current machine architecture. On macOS, the Python build selects `lib/libmirrorme_robot_sdk_<arch>.dylib`; the repository currently ships `lib/libmirrorme_robot_sdk_aarch64.dylib` for Apple Silicon. You can override architecture detection with `MIRRORME_ROBOT_SDK_ARCH=x86_64` or `MIRRORME_ROBOT_SDK_ARCH=aarch64` when building.

Installing from source with `python3 -m pip install .` compiles the native Python extension locally, so the build machine must have a C++17 compiler and Python development headers. Windows source builds require Microsoft C++ Build Tools. Users who install a prebuilt wheel do not need the compiler toolchain.

#### Building Wheels

Build a wheel for the current OS and Python interpreter:

```bash
python3 scripts/build_wheels.py --out-dir wheelhouse
```

Build release wheels with `cibuildwheel` for all configured CPython versions on the current OS:

```bash
python3.11 scripts/build_wheels.py --cibuildwheel --out-dir wheelhouse
```

Running `cibuildwheel` requires Python 3.11 or newer as the host interpreter.

On Linux, the environment setup and release build can be run with one command:

```bash
./scripts/build_linux_wheels.sh
```

This command uses `uv` to create or reuse `.venv-cibw-linux` with Python 3.11 and
`pip`, installs or upgrades `cibuildwheel>=4.3.1,<5`, and writes the wheels to
`wheelhouse`. Pass a different output directory as the first argument if needed.

On Windows, use the equivalent PowerShell script:

```powershell
.\scripts\build_windows_wheels.ps1
```

It uses `uv` to create or reuse `.venv-cibw-win` with Python 3.11 and writes the
wheels to `wheelhouse`. Pass a different output directory as the first positional
argument:

```powershell
.\scripts\build_windows_wheels.ps1 dist\wheels
```

To ignore proxy environment variables and the Windows system proxy for this build,
use `-DisableProxy`. The original proxy settings are restored when the script exits:

```powershell
.\scripts\build_windows_wheels.ps1 -DisableProxy
```

On local macOS machines, `cibuildwheel` only uses python.org CPython framework installs.
The build script skips configured CPython versions that are not installed locally.

To install from a local wheelhouse:

```bash
pip3 install --no-index --find-links wheelhouse mirrorme-robot-sdk
```

If pip is too old to recognize newer wheel platform tags, the install may fail with:

```text
Looking in links: wheelhouse
ERROR: Could not find a version that satisfies the requirement mirrorme-robot-sdk (from versions: none)
ERROR: No matching distribution found for mirrorme-robot-sdk
```

Upgrade pip and retry:

```bash
pip3 install --upgrade pip
```

After installation, verify the package import with:

```bash
python3 -c "import mirrorme_robot_sdk; print('ok')"
```

After installation, use the same three client types exposed by the C++ SDK:

```python
import mirrorme_robot_sdk

robot_state = mirrorme_robot_sdk.RequestRobotState()
robot_state.setRobotIp(mirrorme_robot_sdk.DEFAULT_SERVER_IP)
robot_state.setRobotStateUploadPort(mirrorme_robot_sdk.DEFAULT_CLIENT_ROBOT_STATE_UDP_PORT)
robot_state.setTcpLocalPort(0)
robot_state.setRobotStateUploadRate(100)

if robot_state.connect():
    print(robot_state.getImuRpy())
    print(robot_state.getBatteryLevel())
    robot_state.disconnect()
```

Python adds `getFaultState() -> Optional[FaultState]` and
`getFaultTimestamp() -> Optional[int]` on all state classes, plus the
`FaultEntry` / `FaultState` TypedDicts. See the bundled `include/fault_code.h`
for the 64-bit fault-code bitfields. Requires robot firmware that publishes the
fault channel.

Python 1.0.10 adds `MotionLevelControl.setChargingSitDown() -> bool` and
`MotionState.ChargingSitDown = 24`. Updating the native SDK headers/libraries does
not rebuild an installed Python extension: rebuild/reinstall the package with
`python3 -m pip install --upgrade --force-reinstall .`, or install a 1.0.10 wheel.
State getters continue to return integers or `None` and can be compared with the enum.

```python
# motion is an already-connected MotionLevelControl; robot is in motion mode.
sent = motion.setChargingSitDown()
print("command sent:", sent)
# Poll feedback during subsequent control-loop iterations.
current = motion.getCurrentMotionState()
previous = motion.getLastMotionState()
if current == mirrorme_robot_sdk.MotionState.ChargingSitDown:
    print("charging sit-down in progress")
print("previous state:", previous)
```

Python 1.0.11 adds `MotionLevelControl.setTumbler() -> bool` and
`MotionGait.Tumbler = 11` for the BPX/BPX-Pro self-righting request while the
robot is in `MotionState.LyingDown`:

```python
# motion is an already-connected MotionLevelControl; robot is lying down.
sent = motion.setTumbler()
print("recovery request sent:", sent)
# Poll feedback during subsequent control-loop iterations.
if motion.getCurrentGait() == mirrorme_robot_sdk.MotionGait.Tumbler:
    print("self-righting in progress")
```

With matching firmware, use `MotionLevelControl.setCarryMode(enabled: bool) -> bool` to enable or disable
carry mode on BPX, BPX-Pro, BPW, and BPW-Auto. Check for `MotionState.JointLocking = 8` to confirm locking.

```python
# Enable carry mode (joint locking).
if motion.setCarryMode(True):
    # Poll feedback until the robot reports JointLocking (8).
    if motion.getCurrentMotionState() == mirrorme_robot_sdk.MotionState.JointLocking:
        print("carry mode active")

# Release carry mode back to LyingDown (0).
motion.setCarryMode(False)
```

Python method names match the C++ SDK. Read APIs return a
`list`, `dict`, `int`, or `float` on success, and `None` when no valid data has been received yet. `getLegOdom()` returns a dict with `velocity_body`, `position`, `orientation`, and `angular_velocity` lists. Each sequence in a full frame takes one value per joint. For a connected client in Developing state:

```python
count = joint.getJointCount()
if count and joint.setZeroJointCommand():
    zeros = [0.0] * count
    joint.setJointCommand(zeros, zeros, zeros, zeros, zeros)
```

Examples:
`example/request_robot_state_example.py`,
`example/motion_level_control_example.py`,
`example/joint_level_control_example.py`



## Running

The SDK communicates with the BPX over the network. Choose the correct robot IP per [Network Connection and IP](#network-connection-and-ip); if it differs from `DEFAULT_SERVER_IP`, call `setRobotIp` before connecting. Before running your program, `ping` that IP from the development host to verify network connectivity, then call `connect()`.

### Server/client examples

`motion_level_control_server_example` owns the SDK connection and accepts text commands from a client. C++ and Python clients and servers are interchangeable. Start one server, then run a client in another terminal:

```bash
# C++ (from the repository root)
./build/motion_level_control_server_example --robot-ip 192.168.1.143
./build/motion_level_control_client_example status
./build/motion_level_control_client_example wifi

# Python (install the Python SDK first; use instead of the C++ server above)
python3 example/motion_level_control_server_example.py --robot-ip 192.168.1.143
python3 example/motion_level_control_client_example.py status
python3 example/motion_level_control_client_example.py wifi
```

The server listens on `127.0.0.1:50051` by default. For separate machines, set the server's `--listen-ip` and the client's `--server-ip`; use `--listen-port` and `--server-port` to change the port. This example has no authentication and is intended for trusted networks. The server handles client connections sequentially; running a client without a command starts interactive mode.

Use `wifi` to request the robot’s `wlan0` connection state, SSID, IPv4 address, signal quality, RSSI (dBm) and timing. The server converts `unix_timestamp_ms` to `sample_time_local` in its own time zone, including milliseconds and the UTC offset. The response is `OK wifi=<unavailable>` when no fresh snapshot is available.

`status` reports connection status, SN, model, ControlMode, current/previous motion state, gait, maximum velocity, battery level/current, and both charger inputs. Missing fields show `<unavailable>`. The server prints status every second with a local timestamp including milliseconds, keeping `battery_level`, `battery_current`, `charger_in1`, `charger_in2`, and `hard_estop` on the same line.

The example command is now `gait run`, which calls `setRunning()` / `MotionGait.Running = 8`;
`gait running` is rejected, and BPW does not support `run`. Update and restart the server
when adopting the renamed command; SDK API and enum names are unchanged.

BPX-Pro also exposes the existing native jogging gait through
`setTrotRun()` / `MotionGait.TrotRun = 15` in Python and the `gait trotrun`
example command (limits `[2.5, 0.5, 2.0]`).

BPW and BPW-Auto support only `gait walk` among gait commands. Unsupported actions return an error.

Commands include `status`, `wifi`, `zero`, `stand`, `stand-spin`, `tumbler`, `sit`, `charging-sit`, `carry on|off`, `damping`, `stop`, `velocity X Y YAW`, `velocity-control on|off`, and `gait NAME`. For BPX, `jump up|front|back|left|right` selects the five jump directions. Available actions depend on the robot model. Use the client’s `-h`/`--help` to view all commands without connecting. While connected, use `help` to list commands and gait/jump choices; `quit` (or `shutdown`) stops the server. An `OK` response means the server handled the command, not that the robot completed the action.
`velocity-control on` requests `Navigator` and returns `OK` only after the robot accepts the request, including when `Navigator` is already selected. Send a fresh `velocity` command after each successful request. `velocity` sends absolute velocity values only when the robot reports `Navigator`. Firmware without velocity-source feedback cannot use these commands. `velocity-control off` selects `RemoteControl`. `stop` sends zero velocity before selecting `RemoteControl`.

`stand-spin` starts an asynchronous stand-up and in-place rotation sequence. It waits for fresh `Motion` and `Walk` feedback, commands yaw at `1.0 rad/s` for 3 seconds, then commands zero velocity and remains standing. While it is active, other motion commands are rejected; `status` and `wifi` remain available and `stop` cancels the sequence. The server starts the action only after the robot confirms `Navigator`, and restores `RemoteControl` afterwards. Stand-up and Walk confirmation each time out after 10 seconds; connection loss or motion feedback stalled for 1 second stops the sequence and is logged by the server.

```bash
./build/motion_level_control_client_example stand-spin
python3 example/motion_level_control_client_example.py stand-spin
```

`charging-sit` calls `setChargingSitDown()` in both server implementations.
Query `status` to read `motion_state=24(ChargingSitDown)` while executing,
or `last_motion_state=24(ChargingSitDown)` after exiting to damping.

```bash
./build/motion_level_control_client_example charging-sit
./build/motion_level_control_client_example status
python3 example/motion_level_control_client_example.py charging-sit
python3 example/motion_level_control_client_example.py status
```

`tumbler` calls `setTumbler()` in both server implementations. Send it while the
robot is lying down; `status` reports `gait=11(Tumbler)` during recovery.

`carry on` and `carry off` call `setCarryMode(true)` and `setCarryMode(false)` in both
server implementations on BPX, BPX-Pro, BPW, and BPW-Auto with matching firmware. Query `status`
to observe `motion_state=8(JointLocking)` while locked, or `last_motion_state=8(JointLocking)`
after releasing back to `LyingDown`.

```bash
./build/motion_level_control_client_example carry on
./build/motion_level_control_client_example status
./build/motion_level_control_client_example carry off
python3 example/motion_level_control_client_example.py carry on
python3 example/motion_level_control_client_example.py status
python3 example/motion_level_control_client_example.py carry off
```

## License

MirrorMe Robot SDK is licensed under the Apache License 2.0. The license covers the
source code, headers, examples, Python bindings, precompiled MirrorMe Robot SDK libraries,
and wheels distributed in this repository. See [LICENSE](LICENSE),
[NOTICE](NOTICE), and [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md).
