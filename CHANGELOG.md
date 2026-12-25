# Changelog

**English** | [中文](CHANGELOG.zh-CN.md)

All notable changes to this project will be documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [Unreleased]

## [2.4.0] - 2026-12-24

### Added

- Add `RobotModel::BPWAuto` in C++ and `RobotModel.BPWAuto` in Python (value `4`) for BPW robots with a whole-robot SN starting with `A210`. BPW-Auto uses the same motion commands and 16-axis joint control as BPW. Older SDKs with BPW support continue to report `BPW`.
- Add Wi-Fi status to the C++ and Python SDKs with `getWifiStatus` and the `wifi` example command. Matching BPX, BPX-Pro, BPW and BPW-Auto firmware reports the connection state, SSID, IPv4 address, signal quality percentage and driver RSSI (dBm) for `wlan0` at 1 Hz. The `rssi_dbm` field is empty when the reading is unavailable.
- Wi-Fi snapshots include the robot’s monotonic sample time (`monotonic_timestamp_ms`), the optional Unix sample time (`unix_timestamp_ms`) and the time since the SDK received the snapshot (`age_ms`), all in milliseconds. After upgrading, rebuild and relink C++ applications with matching SDK headers and native libraries.
- Show the same Wi-Fi fields in the same order in `request_robot_state_example` and `motion_level_control_client_example wifi`, including SSID, IPv4 address and local sample time with the UTC offset.

## [2.3.0] - 2026-12-14

### Added

- Add `--hold-seconds` to the C++ and Python joint control examples. The default hold remains 1 second at the first target pose for BPX and BPX-Pro and 2 seconds in the standing pose for BPW.

### Fixed

- Fix a connection issue that could leave the robot model unavailable after a robot restart. With current firmware, the SDK retries identity retrieval before reporting a state or motion connection as ready.

### Removed

- Remove `MotionLevelControl::setRough()` and `MotionGait::Rough` (`16`) from the C++ and Python public APIs, type stubs, smoke test, and examples. BPW now unifies walking under `setWalk()` / `MotionGait::Walk` (`0`).

### Changed

- Normalize legacy BPW gait `16` feedback to `MotionGait::Walk` (`0`) in `RequestRobotState` so clients connecting to older BPW firmware continue to observe `Walk`.
- Update BPW motion documentation and examples to reflect `Walk`-only gait control (with current BPW `Walk` velocity limits `[2.0, 1.0, 1.5]`) and refresh the bundled Linux x86_64/aarch64, Windows x86_64, and macOS arm64 SDK libraries, headers, Python bindings, type stubs, examples, and prebuilt wheels (CPython 3.8–3.15) for 2.3.0.

## 2.2.2 - 2026-12-11

### Fixed

- Fix `MotionLevelControl::setPose()` returning `false` after switching to `Navigator` without a preceding `setVelocity()` call; entering pose tracking and sending pose inputs now works directly after selecting `Navigator`.
- Update the C++ and Python `pose_tracking_example` programs to request `Navigator` control before pose sweeps and restore `RemoteControl` on exit.

### Added

- Add `MotionLevelControl::setCarryMode(bool enabled)` (C++ and Python) and `MotionState::JointLocking` (`8`) for enabling or disabling carry mode (joint locking) on BPX, BPX-Pro, and BPW (requires matching firmware; returns `false` with a stderr diagnostic on unsupported firmware without altering the active command). Disconnecting or reconnecting keeps an active carry-mode lock until explicitly disabled, released by App/keyboard, or interrupted by damping/safety/charging interlocks.
- Add the `carry on|off` command and `JointLocking` state name formatting to the C++ and Python motion server/client examples.

### Changed

- Refresh the bundled Linux x86_64/aarch64, Windows x86_64, and macOS arm64 SDK libraries, headers, Python bindings, type stubs, examples, and prebuilt wheels (CPython 3.8–3.15) for 2.2.2.

## [2.2.1] - 2026-12-03

### Fixed

- BPX/BPX-Pro joint control rejects out-of-range gains, position, velocity and per-axis feedforward torque before sending. Rejected full and partial commands preserve the last successfully sent frame.
- Direct motion examples require confirmed Navigator control before moving. The deprecated C++ velocity flag uses the same source switch as Python.
- Ordinary `velocity` commands in the C++ and Python motion servers now require confirmed Navigator control.
- The C++ and Python motion server examples confirm every `velocity-control on` request with the robot, so an active charging interlock is reported as a rejection even if Navigator was already selected.
- With matching firmware, BPX, BPX-Pro and BPW resume joint control after charging through explicit `recoverJointControl()`. A fresh stand request is accepted after unplugging.

### Added

- Joint clients require explicit `recoverJointControl()` after an automatic reconnect. On all three models, recovery also renews the joint subscription in Idle after a command timeout and sends a zero frame before further targets.
- All three clients log state feedback UDP interruptions and resumptions, and joint-control recovery outcomes.
- The joint-control examples automatically stand BPW up, hold and lower it using full 16-axis commands.
- C++ and Python clients on Linux, Windows and macOS can use `JointLevelControl` for all 12 BPX/BPX-Pro joints and all 16 BPW joints. BPW requires matching firmware.

### Changed

- Refresh the bundled Linux x86_64/aarch64, Windows x86_64, and macOS arm64 SDK libraries, Python bindings, type stubs, examples, and prebuilt wheels (CPython 3.8–3.15) for 2.2.1.

## 2.2.0 - 2026-11-25

### Added

- Add the `stand-spin` command to the C++/Python server/client examples. The
  command confirms stand-up and Walk feedback, rotates in place at 1.0 rad/s for
  3 seconds, then stops while remaining standing; `stop` can cancel the sequence.

### Changed

- Route all velocity-source selection through `setControlMode()`. Ordinary
  `setVelocity()` always sends absolute velocity values; normalized pose input
  remains independent. Update the C++/Python examples and loopback coverage.

### Deprecated

- Deprecate C++/Python `setVelocityControlFlag(bool)`. The compatibility entry
  retains its `void` / `None` return and routes `true` to `Navigator` and `false`
  to `RemoteControl`; Python also emits `DeprecationWarning`. It no longer changes
  packet value interpretation. Use `setControlMode()` to observe the switch result.

## 2.1.0 - 2026-11-20

### Added

- Add explicit velocity-source switching for BPX and BPX-Pro in C++ and Python.
  With compatible firmware, the robot honors the last successful App or SDK
  selection and requires a fresh SDK velocity command after selecting Navigator.

## [2.0.0] - 2026-11-04

### Added

- Expose the existing BPX-Pro jogging gait through Python
  `setTrotRun()` / `MotionGait.TrotRun = 15` and examples.
- Add BPW basic state subscriptions and motion control (stand, sit, damping,
  velocity, flat through `setWalk()` and obstacle crossing through
  `setRough()` / `MotionGait.Rough = 16`).
- Add matching Python bindings, type hints, C++/Python examples and hardware-free
  loopback coverage without changing SDK 2.0.0 or existing wire layouts.
- Reject BPW fixed 12-joint/temperature/leg-odometry reads and joint-level control;
  report unsupported operations without exposing partial joint data or sending commands.

- Complete the C++/Python Request-state examples with all IMU and motion feedback,
  full N-axis lists, independent temperature validity, all fault entries and six
  packet timestamps; retain per-ID dynamic snapshots.
- Run both real example CLIs against loopback BPX/BPW/future-product feedback,
  including non-first joints, partial sensors, observed reconnects and graceful SIGTERM.
- Read N-axis position/velocity/torque through `getJointStates()` / Value,
  C++ vector and explicit `Array<N>` APIs, and Python dynamic lists. Preserve joint
  IDs, per-dimension validity, 64-bit timestamps, complete snapshots and 1000 ms freshness.
- Validate 16-axis BPW and future-product snapshots, stale or invalid data
  rejection, reconnect and identified BPX legacy fallback using hardware-free peers.
- Add per-ID `getJointTemperatures()` in C++/Python for dynamic joint temperature feedback.
- Read dynamic N-axis motor/driver temperatures without truncation, preserve
  missing-sensor values and sample age, and reject stale or mismatched feedback.
- Keep legacy 12-axis fallback for identified BPX/BPX-Pro and existing fixed-size
  C++ restrictions; add hardware-free compatibility, reconnect and temperature tests.

### Changed

- Prepare MirrorMe Robot SDK 2.0.0 from the complete BPX SDK history for shared
  internal development and external integration.
- Rename the pip distribution to `mirrorme-robot-sdk`; rename Python imports,
  C++ namespaces, native libraries, headers, build options, and CI artifacts to
  `mirrorme_robot_sdk` / `MIRRORME_ROBOT_SDK_*`. C++ applications must be rebuilt;
  existing wire formats and enum values remain unchanged.
- Align the distribution's ordinary state-rate documentation and example options
  with the native implementation's 1--1000 Hz range; older firmware limits apply.
- Document per-model support, the fixed 12-joint interface, source/build scope,
  and the migration from the legacy package. Remove legacy prebuilt artifacts;
  generate new libraries and wheels from the renamed implementation.
- Compile MSVC examples and Python bindings with UTF-8 source encoding.
- Update the master-branch examples and synchronize
  the English and Chinese build instructions.

- Rename the example command `gait running` to `gait run` without an alias;
  it still calls `setRunning()` / `MotionGait.Running = 8`, while `trotrun` remains
  `TrotRun = 15` and BPW rejects `run`. Update and restart the server; SDK APIs and enums are unchanged.
- Align the C++/Python motion demos: wait for a completed connection, an identified
  BPX/BPX-Pro/BPW and motion feedback; prepare for 1 second, stand up, confirm Walk
  at zero velocity, yaw at 1.0 rad/s for 3 seconds, zero for 2 seconds, then confirm sit-down.
- Require new motion timestamps for stand/Walk/sit transitions (10 seconds each),
  abort on connection loss, 1-second feedback stalls or command failure, and stop
  on Ctrl+C/POSIX SIGTERM. Keep 50 Hz commands, a 20 ms loop and 200 ms feedback output;
  cleanup requests zero only during motion phases and only disconnects after sit-down.
- Request-state examples poll connection changes every 200 ms, refresh cached
  identity/version when connected/reconnected, and suppress cached telemetry
  while disconnected.
- Distinguish host display time, robot-relative packet/snapshot times and epoch
  fault occurrence times; remove the former 12-axis-only temperature summary.
- Python joint position/velocity/torque getters now return the actual N-axis list
  only when that dimension is complete; joint timestamp returns the fresh snapshot's
  low 32 bits. Existing fixed 12-axis C++ ABI and BPW joint-control restrictions remain.
- Request-state examples read dynamic joints on BPW; server status gets joint count
  from fresh joint states first, then temperatures.
- Python motor/driver-temperature getters return a complete dynamic list or `None`;
  state examples display joint IDs/counts and server status reports the available snapshot joint count.
- Require matching native libraries for the new APIs; Windows/macOS prebuilt
  libraries must be rebuilt before packaging the new bindings. SDK stays 2.0.0.

### Deprecated

- Mark the six legacy C++ fixed 12-axis joint-state getters as deprecated:
  `getJointPosition(float[12])`, `getJointVelocity(float[12])`,
  `getJointTorque(float[12])`, `getJointPositionArray()`, `getJointVelocityArray()`,
  and `getJointTorqueArray()`. Existing behavior remains available; migrate the
  pointer methods to their same-name `std::vector<float>&` overloads and the
  no-argument array methods to their respective explicit `Array<N>()` templates,
  or use `getJointStates()` / `getJointStatesValue()`.
- Keep the four legacy C++ fixed 12-axis temperature methods deprecated:
  `getMotorTemperature(float[12])`, `getDriverTemperature(float[12])`,
  `getMotorTemperatureArray()`, and `getDriverTemperatureArray()`.
  Their existing behavior remains available; migrate to the `std::vector<float>&`
  overloads or `getJointTemperatures()` / `getJointTemperaturesValue()`.
- Ten legacy state/temperature getters are deprecated in total. Vector overloads,
  explicit `Array<N>`, `getJointStates()` / `getJointStatesValue()`, joint timestamp
  getters and Python dynamic interfaces are not deprecated. The joint-level
  fixed 12-axis `HighRate` APIs are unchanged.

### Fixed

- Skip zero-position preparation on BPW in both motion demos and remove the
  misleading left-flip phase log; the demonstration uses Walk, without a Rough stage.
- Skip fixed 12-joint temperature queries in the C++ state example on BPW, avoiding repeated unsupported-operation messages.

## [1.0.11] - 2026-10-13

### Added

- Add `setTumbler()` to C++ and Python (with Python type hints) and
  `MotionGait.Tumbler = 11` for the BPX/BPX-Pro self-righting request from
  LyingDown; each call requests recovery, and periodic resends do not
  retrigger.
- Add `tumbler` to both C++/Python server/client examples and report the
  Tumbler gait name in the C++ status line.
- Add loopback coverage for the tumbler command encoding and for all
  C++/Python server/client combinations.
- Add CPython 3.15 wheels on Linux, Windows, and macOS. CPython 3.8 wheels
  remain available through a legacy cibuildwheel 3.4.1 pass, because
  cibuildwheel 4.x dropped Python 3.8 support.

### Removed

- Remove the unimplemented Python `setUpright()` placeholder and its type hint;
  the method previously always raised `NotImplementedError`.

### Fixed

- Fix lingering jump requests re-triggering the previous jump: after a jump
  action such as a forward jump, the next velocity command could fire the
  same jump again. Jump requests are now cleared after the jump action, so
  velocity commands no longer repeat it.
- Disable the default delvewheel repair step in Windows wheel builds. The
  wheel already bundles `bpx_sdk_x86_64.dll` under `bpx_sdk/lib` and loads it
  via `os.add_dll_directory`; the delvewheel default introduced in
  cibuildwheel 4.x fails to locate the DLL and breaks the build.

## [1.0.10] - 2026-09-11

### Added

- Add `setChargingSitDown()` to C++ and Python, including Python type hints and
  `MotionState.ChargingSitDown = 24` for motion-state feedback.
- Add `charging-sit` to both C++/Python server/client examples and show current
  and previous motion states in status queries and telemetry.
- Add loopback coverage for Python command encoding, state feedback, and all
  C++/Python server/client combinations.
- Add `setPoseTracking()` and `setPose(x, y, z, r)` to C++ and Python for
  BPX/BPX-Pro pose tracking, including Python type hints. Pose inputs are finite
  normalized values in `[-1, 1]`; `r` is yaw.
- Add C++ and Python pose-tracking examples using the shared connection options.
  Each example automatically stands up, waits for motion and gait feedback,
  sweeps `x`, `y`, `z`, and `r` in order, then lies down and waits for completion.
  Each axis holds `-1000` for one second, sweeps to `1000` over three seconds,
  holds for one second, then returns to zero for one second. Output includes
  all four values.
- Add loopback coverage for pose input validation, axis behavior,
  gait transitions, and example sequencing and timing.
- Add `getHardEstop()` / `getHardEstopValue()` to C++ state queries and
  `getHardEstop()` to all Python state classes (with type hints): 1 while the
  hard estop switch is pressed (all joints unpowered), 0 when released, and
  `None`/false before 1 Hz feedback arrives. Carried on bit 2 of the 1 Hz
  status flags; requires robot firmware that publishes it.
- Add `getFaultState()` / `getFaultStateValue()` to C++ state queries and
  `getFaultState()` to all Python state classes (with `FaultEntry` /
  `FaultState` type hints): the full active-fault snapshot from a dedicated
  1 Hz UDP channel (head `0x00F0`), up to 32 `{code, occurred_t_ms}` entries
  plus a `truncated` flag. Entries are sorted severity-descending, so
  `entries[0]` is the top-priority fault; `entry_count=0` snapshots arrive as
  a heartbeat while the robot is fault-free. `None`/false only means no fault
  packet has been received yet (e.g. an older robot).
- Add `getFaultTimestamp()` / `getFaultTimestampValue()` for the receive
  time of the latest fault snapshot (monotonic clock, not comparable with
  `occurred_t_ms`, which is Unix epoch milliseconds).
- Add the public header `fault_code.h` documenting the 64-bit fault-code
  bitfields (version / separator / severity / module / sub-module / sub-code)
  with `DecodeFault*()` helpers and `FaultSeverity` / `FaultModule` enums, so
  applications can decode and display fault codes.
- Show an active-fault summary (`faults=<count>[+truncated] top=0x…`) in the
  C++ and Python feedback examples.

### Changed

- Refresh the bundled native SDK headers and libraries to 1.0.10.
- Refresh the public header and bundled Linux x86_64/aarch64, Windows x86_64,
  and macOS arm64 SDK libraries for pose tracking.
- Document pose input limits, gait feedback requirements, and zeroing behavior
  when leaving pose tracking or disconnecting.
- Unknown UDP packet heads are now logged once per head value instead of once
  per packet, keeping logs clean as new channels appear.
- Make fault snapshot ordering deterministic: severity descending, with ties
  ordered by the smallest packed fault code.

### Compatibility

- Requires robot firmware that publishes the fault channel. Older robots keep
  working; the fault getters just stay `None`/false.
- Older SDK versions paired with new robot firmware log one
  `unknown upload head` line per second on stderr; upgrading the SDK removes
  the noise.

## [1.0.9] - 2026-09-08

### Added

- Add interoperable C++/Python server/client examples with five jump commands, robot status queries, and timestamped battery/charger feedback.

- Add upward, forward, backward, leftward, and rightward jump APIs for BPX.
- Add robot serial-number and model queries, along with the `RobotModel` enum.
- Add current control-mode queries and the `ControlMode` enum.
- Add Python charger-insertion state getters and display them in C++ and Python examples.
- Add Python bindings and type hints for these APIs.
- Synchronously query and print the serial number and model during connection
  setup, and query them again on automatic reconnection.

### Changed

- Retry temporary network failures while polling build status and job details, retaining the wait timeout and run-resume instructions.
- Build Linux x86_64 and aarch64 wheels in parallel on native runners; update progress and artifact collection for four jobs.
- Update the bundled Linux, Windows, and macOS SDK libraries and headers to 1.0.9.
- Refresh wheel build progress in place in supported terminals and highlight
  success, failure, and cancellation results; retain successive progress entries
  when output is redirected to a log.
- Update the English and Chinese API documentation and usage examples.

## [1.0.8] - 2026-07-24

### Added

- Add resilient background TCP reconnection with bounded backoff and live
  connection-state reporting through `isConnected()` in the C++ and Python
  APIs.
- Add automatic robot time synchronization after every confirmed connection
  and reconnection. The robot applies SDK time to Linux `CLOCK_REALTIME` and
  the hardware RTC only when the absolute offset exceeds ten minutes.
- Add configurable ordinary robot-state upload rates from 1 to 200 Hz while
  preserving the native rate cap of each state group.
- Add hardware-oriented tests for robot-state upload rates and TCP reconnection
  monitoring in C++ and Python.

### Changed

- Make `connect()` start a desired background connection instead of
  guaranteeing an immediately live TCP session; callers should wait for
  `isConnected()` before issuing control commands.
- Start every new motion-control session with a complete zero command and
  require a new application command before a non-zero target can resume.
- Prevent joint control from replaying the command from a disconnected session;
  a new complete joint frame or zero command is required after reconnection.
- Send a best-effort motion command with zero target values when motion control
  is explicitly disconnected.
- Update the bundled Linux x86_64 and aarch64 SDK libraries and release wheels
  to version 1.0.8 for CPython 3.8 through 3.14.
- Update the bundled Windows x86_64 SDK DLL and import library, and add
  version 1.0.8 Windows AMD64 wheels for CPython 3.8 through 3.14.
- Update the bundled macOS arm64 SDK library, and add version 1.0.8 macOS 11+ 
  arm64 wheels for CPython 3.8 through 3.14.
- Limit the motion-level Python example's yaw command to 0.2 rad/s and extend
  its demonstration interval to 30 seconds.

### Fixed

- Fix zero-position preparation requests from `setZeroPositionsFlag()` being
  silently ignored by the robot.

### Removed

- Remove the explicit C++ and Python robot time-synchronization APIs and their
  examples. Applications only need to call `connect()` because synchronization
  is performed automatically.
- Remove the checked-in 1.0.7 wheel set in favor of the 1.0.8 Linux wheels.

## [1.0.7] - 2026-07-22

### Added

- Add one-command Linux and Windows wheel build scripts that prepare reusable
  Python 3.11 environments with `uv` and run `cibuildwheel`.
- Add a Windows build option that temporarily bypasses environment and system
  proxy settings.
- Add an opt-in `BPX_SDK_BUILD_HARDWARE_TESTS` CMake option and an interactive
  real-robot test for verifying that the Bound gait remains selected across a
  forward, pause, and forward sequence.
- Add repository attributes that normalize text files to LF and explicitly
  classify prebuilt libraries and wheel packages as binary files.

### Changed

- Update the SDK version metadata and bundled Windows and Linux libraries to
  1.0.7.
- Refresh checked-in wheels for CPython 3.8 through 3.14 on Linux x86_64,
  Linux aarch64, and Windows AMD64.
- Document the Linux and Windows wheel build workflows in English and Chinese.
- Clarify main gait and sub-gait values, signed sub-gait interpretation, and
  Walk startup behavior.

### Fixed

- Fix an issue in the bundled SDK libraries where calling `setVelocity()`
  caused the selected gait setting to become ineffective.
- Fix swapped gait selection behavior in the bundled SDK libraries where
  `setPronk()` selected Bound and `setBound()` selected Pronk.

### Removed

- Remove the checked-in 1.0.6 wheel set. Version 1.0.7 wheels checked into this
  release cover Linux and Windows; macOS wheels remain available through the
  configured CI build workflow rather than the repository wheelhouse.

## [1.0.6] - 2026-07-08

### Added

- Add on-demand robot build version queries and cached version information
  after connection through the C++ API.
- Expose cached robot version information to Python and report it from the C++
  and Python examples.
- Add structured leg odometry containing body velocity, world position,
  orientation, and angular velocity in the C++ and Python APIs.
- Add CPython 3.8 through 3.14 wheel artifacts for Linux, Windows, and macOS.

### Changed

- Update the bundled SDK libraries and examples for the robot version query.

### Removed

- Remove `getCurrentVelocityBody()` and `getCurrentVelocityBodyArray()`, and
  replace the legacy velocity-only leg odometry API with structured leg
  odometry.

## 1.0.5 - 2026-07-07

### Added

- Add release wheel builds for Linux x86_64/aarch64, Windows AMD64, and macOS
  arm64, including CPython 3.14 support.
- Add velocity, leg odometry, and maximum velocity output to the examples.

### Changed

- Update bundled libraries and wheel artifacts for SDK 1.0.5.

## [1.0.4] - 2026-07-07

### Added

- Add native macOS arm64 SDK library and Python package support.
- Declare Python 3.8 and later support for the packaged bindings.

### Changed

- Extend CMake and Python packaging architecture detection to macOS arm64.
- Set the minimum macOS deployment target to macOS 11.0.

## 1.0.3 - 2026-06-18

### Added

- Add Python 3.8+ bindings, type information, and Python examples for state,
  motion-level, and joint-level control.
- Add Windows x86_64 DLL and import library packaging.
- Add configurable command-line connection options to the C++ and Python
  examples.
- Add separate English and Simplified Chinese documentation.

### Changed

- Make the CMake examples select the bundled SDK library for the current
  platform and architecture.

### Removed

- Remove the unsupported `setForwardFlip()` and `setBackFlip()` motion APIs.

## 1.0.2 - 2026-05-18

### Added

- Add explicit gait selection commands for Walk, Running, flips, Bipedal,
  inverted Bipedal, Pronk, Pace, and Bound.
- Add sub-gait feedback getters.

## 1.0.1 - 2026-05-07

### Added

- Add typed motion state, gait, and joint index definitions.
- Add typed state and gait getters alongside the raw-value APIs.
- Add `setZeroPositionsFlag()` for robot zero-position preparation.

### Changed

- Document IMU Euler-angle and quaternion component ordering.

## 1.0.0 - 2026-04-27

### Added

- Initial C++ SDK for robot state queries, motion-level control, and
  joint-level control.
- Initial Linux x86_64 and aarch64 shared libraries, CMake configuration, and
  C++ examples.

[Unreleased]: https://github.com/mirrormerobotics/mirrorme_robot_sdk/compare/v2.4.0...HEAD
[2.4.0]: https://github.com/mirrormerobotics/mirrorme_robot_sdk/compare/v2.3.0...v2.4.0
[2.3.0]: https://github.com/mirrormerobotics/mirrorme_robot_sdk/compare/v2.2.1...v2.3.0
[2.2.1]: https://github.com/mirrormerobotics/mirrorme_robot_sdk/compare/v2.0.0...v2.2.1
[2.0.0]: https://github.com/mirrormerobotics/mirrorme_robot_sdk/compare/cafa332...v2.0.0
[1.0.11]: https://github.com/mirrormerobotics/bpx_sdk_open/compare/v1.0.10...v1.0.11
[1.0.10]: https://github.com/mirrormerobotics/bpx_sdk_open/compare/v1.0.9...v1.0.10
[1.0.9]: https://github.com/mirrormerobotics/bpx_sdk_open/compare/v1.0.8...v1.0.9
[1.0.8]: https://github.com/mirrormerobotics/bpx_sdk_open/compare/v1.0.7...v1.0.8
[1.0.7]: https://github.com/mirrormerobotics/bpx_sdk_open/compare/v1.0.6...v1.0.7
[1.0.6]: https://github.com/mirrormerobotics/bpx_sdk_open/releases/tag/v1.0.6
[1.0.4]: https://github.com/mirrormerobotics/bpx_sdk_open/releases/tag/v1.0.4
