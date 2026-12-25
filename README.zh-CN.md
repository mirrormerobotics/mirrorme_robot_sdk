# MirrorMe Robot SDK

[English](README.md) | **中文**

MirrorMe Robot SDK 提供机器人状态查询、运动级控制和关节级控制的 C++ 与 Python 接口。

SDK 版本：`2.4.0`

文档更新日期：`2026-12-25`

当前 BPX 实现提供三种使用模式：

| 模式    | 说明                                       |
| ----- | ---------------------------------------- |
| 状态查询层 | 只订阅并读取机器人状态，不发送控制指令，适合遥测和状态监控场景。         |
| 运控调用层 | 发送站立、坐下、阻尼、速度控制等高层运动控制指令，同时可读取机器人状态。     |
| 关节控制层 | 直接发送关节目标和前馈力矩，支持 BPX/BPX-Pro 的 12 轴和 BPW/BPW-Auto 的 16 轴。 |

当前 SDK 接口和状态字段仍为初步实现，后续会逐步丰富可用接口和可读取的机器人状态。

## 项目定位与机型支持

MirrorMe Robot SDK 面向公司各机器人产品统一维护，服务于内部开发和对外开发者集成。
当前实现继承自 BPX SDK；统一 SDK 中的各项 API 仍需按机型确定支持范围。

| 产品 | 身份识别 | 当前控制能力范围 |
| --- | --- | --- |
| BPX（C2） | 支持机型和整机 SN 查询 | 现有运控接口及 12 关节接口；具体动作仍有机型限制。 |
| BPX-Pro（C2） | 支持机型和整机 SN 查询 | 现有适用运控接口及 12 关节接口；不支持双足正立和倒立。 |
| BPW（A2） | 机型与整机 SN 查询 | 基础状态、动态 N 轴关节/温度反馈及运动控制：站立、坐下、搬运模式、阻尼、速度、行走（`Walk=0`），支持 16 轴关节直控。 |
| BPW-Auto（A2） | 机型与整机 SN 查询 | 状态反馈、运动指令和 16 轴关节直控均与 BPW 相同。 |

下文中 BPW 的控制方式、限制和固件要求同样适用于 BPW-Auto。
升级 SDK 时，如果应用使用 C++ 的 `RobotModel::BPW` 或 Python 的 `RobotModel.BPW` 判断机型，
请在同一分支中也处理 `BPWAuto`。

下文的网络默认值、运动状态、步态、速度限制、状态频率和机器人授时行为，适用于当前
BPX 系列协议及实现对应功能的固件，并非所有产品的统一默认值。使用各项 API 前需确认
目标机型与固件支持情况。

## 使用须知

使用前请确认 SDK 与机器人固件版本匹配。

### BPW 基础状态与运动支持

BPW 支持 `RequestRobotState` 和 `MotionLevelControl`，需要配套固件提供 BPW 状态及控制服务。
运动控制要求运动程序已有的 `command_mode=4`（App，对应 `[user_command].mode = 4`）；
键盘模式 `0` 仍支持状态、身份和版本查询，但 MotionControl 握手明确返回不支持错误 `1`，
不会报告控制会话已就绪。
可读取 IMU、当前/上一运动状态与步态、最大指令速度、电池、充电口、硬急停、故障、
机型、整机 SN、固件版本、Wi-Fi 状态和控制模式；尚未收到反馈的字段仍为不可用，连接成功不代表所有字段均有效。

行走统一使用 `setWalk()` / `MotionGait.Walk = 0`。切换或起立后应等待 `MotionGait.Walk` 反馈，
并在机器人静止时再发送速度指令。

```python
motion.setWalk()  # BPW 行走步态；在 Python 中返回 None。
```

BPW 仅开放站立、坐下、搬运模式、阻尼、速度及 `setWalk()`。充电坐下、原地姿态、倒地爬起、
翻转、跳跃和其他 BPX 步态均不支持。
现有 void 选择器保持返回类型；BPW 请求不支持动作时保留当前指令，向 stderr 输出英文提示。
调用前可通过机型查询判断支持范围。

BPW 仍不支持旧 C++ 固定 12 轴的关节位置/速度/力矩、温度、无参 Array 接口，
以及腿部里程计和里程计时间戳。相关旧接口在 C++ 返回 `false` / `nullopt`；
Python 里程计接口返回 `None`，不支持的旧接口向 stderr 输出英文提示。
即使收到旧 12 轴报文，也不将 BPW 的 16 轴截取为有效状态。
新动态位置/速度/力矩、显式 `Array<N>` 和关节时间戳支持 BPW；
Python 同名关节 getter 返回实际 N 轴列表，详见下节。
新动态温度接口返回逐关节记录。Python `getMotorTemperature()` /
`getDriverTemperature()` 仅在所有对应读数均有效时返回实际 N 轴列表；
`getJointTemperatures()` 可查看包含逐项有效性的详细记录。
`JOINT_COUNT=12` 仍仅描述 BPX 关节接口。

server/client 示例支持 BPW 的 `gait walk`，其他不支持动作返回
`ERR unsupported on BPW`；状态示例读取动态关节状态、跳过腿部里程计。

### 跨机型关节直控

C++ 和 Python 调用方可统一使用 `JointLevelControl`。连接就绪后，`getJointCount()` 在 BPX、BPX-Pro 上返回 12，在 BPW 和 BPW-Auto 上返回 16，其余时间返回 0。每次连接都需识别机型，不提供身份查询的旧固件无法建立关节控制会话。

使用配套的 SDK 和运控固件时，BPW 在 App 和键盘模式下均默认提供 16 轴关节直控。等待 `isConnected()` 且状态为 `MotionState.Developing`（C++ 为 `MotionState::Developing`），再发送首个 `setZeroJointCommand()`。控制循环从 `getJointStates()` 读取反馈，周期性调用 `setJointCommand(kp, position, kd, velocity, feedforward)`。五组数据都须匹配当前轴数，长度错误返回 false。成功表示本地已发送。自动重连后显式调用 `recoverJointControl()`，成功后读取实测角度并初始化新目标。

BPW 按左前、右前、左后、右后排序，每腿依次为髋侧摆、髋俯仰、膝、轮。轮轴使用速度控制，目标位置和 kp 均为零。腿轴 kp 上限为 500，各轴 kd 上限为 50。腿轴和轮轴力矩上限分别为 90 和 40 N·m。

两个关节直控示例都会识别机型并运行对应的动作序列。BPW 从趴卧姿态开始，用 3 秒起立，默认保持站立 2 秒，再用 3 秒缓慢趴下，稳定后释放力矩。四个轮子的目标速度全程为零。BPX 和 BPX-Pro 执行 12 轴姿态序列，默认在第一个目标（撑起姿态）保持 1 秒。[Python 示例](example/joint_level_control_example.py) · [C++ 示例](example/joint_level_control_example.cpp)

两个示例都可用 `--hold-seconds SECONDS` 配置上述保持时长，单位为秒，支持非负整数和小数。将 `ROBOT_IP` 设为机器人 IP 后，任选一条命令将保持时长设为 5 秒。

```bash
./build/joint_level_control_example --robot-ip "$ROBOT_IP" --hold-seconds 5
python3 example/joint_level_control_example.py --robot-ip "$ROBOT_IP" --hold-seconds 5
```

### 动态 N 轴关节位置、速度与力矩

Python `getJointStates()` 返回包含 `timestamp_ms`、`age_ms`、`sequence`、
`topology_revision`、`joints` 的快照。每条记录包含 `joint_id`、`position`、
`velocity`、`torque`；缺失的某一维为 `None`，0 是有效值。旋转/轮式关节单位依次为
rad、rad/s、N*m。应按 ID 识别关节，不假定固定顺序；动态关节反馈最多支持 512 轴。
C++ 提供 `getJointStates(JointStates*)` 和 `getJointStatesValue()`，公开类型位于
`include/joint_states.h`。仅完整快照可用，本地年龄达到 **1000 ms** 时失效。
64 位时间戳是机器人单调时间，不是 Unix 时间。

```python
snapshot = robot.getJointStates()
if snapshot is not None:
    for joint in snapshot["joints"]:
        print(joint["joint_id"], joint["position"], joint["velocity"], joint["torque"])
positions = robot.getJointPosition()  # 实际 N 轴列表，不可用时为 None
```

Python `getJointPosition()`、`getJointVelocity()`、`getJointTorque()` 与 C++
`std::vector<float>&` 重载仅在每个关节的对应维均有效时返回完整列表。
C++ 失败时保留原 vector；某列表不可用时，`getJointStates()` 仍可查看逐维缺项的快照。
显式 C++ `getJointPositionArray<N>()`、`getJointVelocityArray<N>()`、
`getJointTorqueArray<N>()` 要求轴数精确等于 N；数量不符或该维有缺项时返回
`std::nullopt`，不截断或补齐。

```cpp
std::vector<float> positions;
if (robot.getJointPosition(positions)) { /* positions.size() 是实际 N */ }
auto positions16 = robot.getJointPositionArray<16>();
auto snapshot = robot.getJointStatesValue();
```

六个旧 C++ 固定 12 轴关节状态 getter 标记为 **Deprecated（已弃用）**：
`getJointPosition(float[12])`、`getJointVelocity(float[12])`、
`getJointTorque(float[12])`、`getJointPositionArray()`、`getJointVelocityArray()`、
`getJointTorqueArray()`。仍保留原有行为、固定 12 轴 ABI 及 BPW 拒绝行为。

三个 `float[12]` 方法分别迁移到同名的 `getJointPosition(std::vector<float>&)`、
`getJointVelocity(std::vector<float>&)`、`getJointTorque(std::vector<float>&)` 重载。
三个无参 Array 方法分别替换为 `getJointPositionArray<N>()`、`getJointVelocityArray<N>()`、
`getJointTorqueArray<N>()`，N 取预期的实际轴数。需要按 ID 读取或保留逐维缺项时，
使用 `getJointStates()` / `getJointStatesValue()`。

加上下节四个温度方法，共十个旧 C++ 状态/温度读取接口已弃用。vector 重载、显式
`Array<N>`、`getJointStates()` / `getJointStatesValue()`、`getJointStateTimestamp()` /
`getJointStateTimestampValue()` 以及 Python 动态 getter 不弃用。
关节层固定 12 轴 `HighRate` 接口本轮未变更。

`getJointStateTimestamp()` 返回新鲜动态快照时间戳
低 32 位，完整 64 位请读快照；未支持扩展的旧 BPX/BPX-Pro 保持原时间戳 getter 行为。
仅明确识别为 BPX/BPX-Pro 且固件不支持新关节状态扩展时，
可回退旧 12 轴反馈（`topology_revision=0`）；BPW/未知产品需要固件支持动态关节状态反馈。
支持动态反馈时，数据缺失、不完整、过期或无效均返回不可用，不以旧反馈替代。
重连清空缓存快照。BPW 的腿部里程计仍不可用。

### 动态 N 轴关节温度

应用通过下述 C++ 或 Python getter 读取关节温度，动态温度反馈需要机器人固件支持。

Python `getJointTemperatures()` 返回新鲜快照，不可用时返回 `None`：

```python
snapshot = robot.getJointTemperatures()
if snapshot is not None:
    print("joints", len(snapshot["joints"]))
    print(snapshot["timestamp_ms"], snapshot["age_ms"], snapshot["sequence"])
    for joint in snapshot["joints"]:
        print(joint["joint_id"], joint["motor_celsius"], joint["driver_celsius"])
```

快照包含 `timestamp_ms`、`age_ms`、`sequence`、`topology_revision`、`joints`；
每条记录包含 `joint_id`、`motor_celsius`、`driver_celsius`。缺失的单个传感器为
`None`，另一个仍可有效；0 摄氏度是有效值。`timestamp_ms` 是机器人单调采样时间，
不是 Unix 时间；`age_ms` 由 SDK 本地单调时钟计算，达到 3000 ms 的快照不可用。
通过关节 ID 识别记录，不能假定固定关节顺序或腿部布局。
动态温度反馈最多支持 512 轴，包括 16/64 轴产品，不会截断为 12 或 16 轴。

C++ 提供 `getJointTemperatures(JointTemperatures*)` 和 `getJointTemperaturesValue()`。
Python `getMotorTemperature()` / `getDriverTemperature()` 仅在该类传感器全部有效时
返回动态 N 轴列表。C++ 使用新增的 `getMotorTemperature(std::vector<float>&)` /
`getDriverTemperature(std::vector<float>&)` 重载；失败时保留原输出 vector。
完整列表不可用时，详细快照仍可提供其他有效记录。温度快照类型为
`JointTemperature`、`JointTemperatures`。四个旧 C++ 方法
`getMotorTemperature(float[12])`、`getDriverTemperature(float[12])`、
`getMotorTemperatureArray()`、`getDriverTemperatureArray()` 标记为 **Deprecated（已弃用）**，
仍保留原有行为、固定 12 轴大小及 BPW 不支持的限制。请迁移到上述 `std::vector<float>&`
重载或 `getJointTemperatures()` / `getJointTemperaturesValue()`。
vector 重载和 Python 同名动态温度接口不弃用；`JOINT_COUNT` 仍为旧固定大小接口的 12。

使用旧固件且明确识别为 BPX/BPX-Pro 时，动态接口可读取旧 12 轴温度
（`topology_revision=0`）。BPW 或未知产品需要固件支持动态温度反馈，否则 getter 返回不可用。
支持动态反馈时，数据缺失、不完整、过期或无效均返回不可用，不以旧反馈替代。
重连清空缓存温度快照。

动态 API 需要匹配的头文件、原生库和 Python 绑定。构建绑定或 wheel 时，
须在各目标平台从同一源码修订构建原生库。

## 目录结构

主要目录与常用文件如下：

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

## 通用配置

公开配置定义在 `include/mirrorme_robot_sdk_config.h` 中。

| 名称                                    | 含义                   |
| ------------------------------------- | -------------------- |
| `DEFAULT_SERVER_IP`                   | SDK 默认使用的机器人 IP。     |
| `DEFAULT_CLIENT_ROBOT_STATE_UDP_PORT` | 本机端口，用于接收机器人状态数据包。   |
| `DEFAULT_CLIENT_JOINT_STATE_UDP_PORT` | 本机端口，预留用于接收关节状态上传数据。 |

SDK 默认机器人 IP 为 `10.21.20.1`（对应 RJ45 网口直连）。如需修改默认 IP，可以直接修改
`include/mirrorme_robot_sdk_config.h` 中的配置，也可以在程序中调用 `setRobotIp` 接口设置目标机器人 IP。不同网络连接方式下应使用的 IP 见下文「网络连接与 IP」。

## 网络连接与 IP

SDK 通过以太网或 WiFi 与 BPX 通信。请根据实际连接方式选择对应的机器人 IP，并在连接前通过 `setRobotIp` 或
`DEFAULT_SERVER_IP` 进行配置：

| 连接方式         | 说明                                            | 机器人 IP               |
| ------------ | --------------------------------------------- | -------------------- |
| RJ45 网口直连    | 开发主机通过 RJ45 网线与机器人直连                          | `10.21.20.1`         |
| 机器人 AP 热点    | 开发主机连接机器人开启的 AP 热点                            | `10.21.40.1`         |
| Station WiFi | 机器人已配置 Station 模式并接入 WiFi，且开发主机与机器人在同一 WiFi 下 | 使用机器人连上 WiFi 后获得的 IP |

## 运动状态与步态类型

头文件：`include/motion_types.h`

SDK 提供类型安全的运动状态和步态枚举，可用于读取当前/上一次运动状态和步态。

运动状态 `mirrorme_robot_sdk::MotionState`：

| 枚举值          | 原始值 | 说明    |
| ------------ | --- | ----- |
| `LyingDown`  | `0` | 趴下状态。 |
| `StandingUp` | `1` | 起立状态。 |
| `Passive`    | `2` | 被动状态。 |
| `SitDown`    | `3` | 趴下中状态。 |
| `Motion`     | `6` | 运动状态。 |
| `Developing` | `7` | SDK 关节直控状态。 |
| `JointLocking` | `8` | 搬运模式（关节锁定）生效中。 |
| `ChargingSitDown` | `24` | 充电坐下动作执行中。 |

步态 `mirrorme_robot_sdk::MotionGait`：

| 枚举值            | 原始值 |
| -------------- | --- |
| `Walk`         | `0` |
| `Bipedal`      | `3` |
| `Flip`         | `4` |
| `WalkPhase`    | `6` |
| `PoseTracking` | `7` |
| `Running`      | `8` |
| `Tumbler` | `11` |
| `Jump` | `12` |
| `TrotRun` | `15` |

### 主步态与子步态

部分主步态需要结合 `getSubGait()` 返回的子步态值，才能确定机器人当前执行的具体动作：

| 主步态            | 主步态原始值 | 子步态          | 子步态原始值 | 说明   |
| -------------- | ------ | ------------ | ------- | ---- |
| `Walk`         | `0`    | —            | —       | 行走   |
| `TrotRun` | `15` | — | — | BPX-Pro 慢跑步态 |
| `Bipedal`      | `3`    | `F_HANDSTAND` | `-1`    | 倒立   |
| `Bipedal`      | `3`    | `B_HANDSTAND` | `1`     | 正立   |
| `Flip`         | `4`    | `GAIT_L_FLIP` | `-1`    | 左侧翻  |
| `Flip`         | `4`    | `GAIT_R_FLIP` | `-2`    | 右侧翻  |
| `WalkPhase`    | `6`    | `Pace`        | `2`     | 遛步   |
| `WalkPhase`    | `6`    | `Bound`       | `1`     | 跳跃   |
| `WalkPhase`    | `6`    | `Pronk`       | `-1`    | 直腿跳  |
| `PoseTracking` | `7`    | —            | —       | 原地扭动 |
| `Running`      | `8`    | `Run`         | `0`     | 奔跑   |
| `Tumbler` | `11` | — | — | 倒地爬起 |
| `Jump` | `12` | `UpJump` | `0` | 向上跳 |
| `Jump` | `12` | `FrontJump` | `1` | 向前跳 |
| `Jump` | `12` | `BackJump` | `2` | 向后跳 |
| `Jump` | `12` | `LeftJump` | `-1` | 向左跳 |
| `Jump` | `12` | `RightJump` | `-2` | 向右跳 |

表中的“—”表示该主步态不需要通过子步态进一步区分。`getSubGait(uint8_t*)` 和
`getSubGaitValue()` 返回的是 `uint8_t`；子步态原始值为负数时，应按 `int8_t` 解释，例如
`-1` 和 `-2` 在线上传输后分别对应 `255` 和 `254`：

```cpp
uint8_t raw_sub_gait = 0;
if (robot_state.getSubGait(&raw_sub_gait)) {
    const int8_t sub_gait = static_cast<int8_t>(raw_sub_gait);
}
```

腿部里程计 `mirrorme_robot_sdk::LegOdom`：

| 字段                 | 长度  | 说明                         |
| ------------------ | --- | -------------------------- |
| `velocity_body`    | `3` | 机身坐标系线速度，单位 m/s。          |
| `position`         | `3` | 世界坐标系位置，单位 m。             |
| `orientation`      | `4` | 世界坐标系姿态四元数，顺序为 x/y/z/w。   |
| `angular_velocity` | `3` | 机身坐标系角速度，单位 rad/s。        |

### 步态速度限制

速度指令使用 `[x, y, yaw]`，其中 `x`、`y` 为机身坐标系线速度，单位 m/s；`yaw` 为偏航角速度，单位 rad/s。各步态的速度指令限制如下：

| 步态             | 速度限制 `[x, y, yaw]`                                   |
| -------------- | ---------------------------------------------------- |
| `Walk`         | `[1.5, 0.5, 2.0]`                                    |
| `TrotRun`（BPX-Pro） | `[2.5, 0.5, 2.0]` |
| `Bipedal`      | `[0.8, 0.5, 1.5]`                                    |
| `Flip`         | `[0.0, 0.0, 0.0]`                                    |
| `WalkPhase`    | `[1.5, 1.0, 2.0]`                                    |
| `PoseTracking` | `[0.0, 0.0, 0.0]`                                    |
| `Running`      | `x: [-1.5, 3.0]`，`y: [-1.0, 1.0]`，`yaw: [-2.0, 2.0]` |
| `Tumbler` | `[0.0, 0.0, 0.0]` |

BPW 和 BPW-Auto 当前固件的 `Walk` 速度上限为 `[2.0, 1.0, 1.5]`
（m/s、m/s、rad/s）。实际策略上限以 `getMaxVelocity()` 反馈为准；上表为 BPX 系列策略。

`Flip` 不使用行走速度指令。`Tumbler` 以六轴全零请求倒地爬起，不使用速度指令。`PoseTracking` 限制的是原地扭动指令，不是机身移动速度。对于 `Walk`、`Bipedal`、`WalkPhase` 和 `Running`，横向速度和偏航角速度会随着 `abs(x)` 增大进一步收缩，因此表中列出的是各轴基础限幅。

#### `Walk` 步态起步阈值

`MotionLevelControl::setVelocity(x, y, yaw)` 始终发送绝对速度值，无需设置报文标志。
在配套的 BPX/BPX-Pro 固件上发送 SDK 行走速度前，应按[切换速度源](#切换速度源)一节选择
`Navigator`。

```cpp
motion.setVelocity(0.3f, 0.0f, 0.0f);
```

`Walk` 控制器会先对速度指令进行限幅、轴间约束和平滑处理，然后对处理后的速度
`[vx, vy, yaw]` 进行以下判断：

```text
sqrt(vx² + vy² + yaw²) < 0.2
```

满足该条件时，控制器会将周期步态相位输入置零，机器人通常保持站立而不会起步。这不是 SDK 丢弃指令或将速度直接清零，而是 `Walk` 策略的低速静止处理。

当指令未触发限幅且速度平滑过程已稳定时，上述判断可近似理解为直接作用于 `setVelocity(vx, vy, yaw)` 的三个参数：

- 仅使用单轴指令时，`vx`、`vy` 或 `yaw` 的理论起步边界均为数值 `0.2`。`vx`、`vy` 的单位为 m/s，`yaw` 的单位为 rad/s。
- 这是三轴合成阈值，不是要求每个轴都达到 `0.2`。例如 `[0.15, 0.15, 0.0]` 的计算结果约为 `0.212`，已超过阈值；`[0.1, 0.1, 0.1]` 的计算结果约为 `0.173`，仍处于低速静止范围。
- 判断条件是严格的小于 `0.2`，但不建议依赖恰好 `0.2` 的边界值。单轴起步测试建议使用绝对值 `0.25`～`0.3`。
- 由于存在速度平滑，发送指令后的前几个控制周期中，处理后的速度可能仍小于 `0.2`，起步会有短暂延迟。

注意：上述公式按数值直接合成单位为 m/s 的线速度与单位为 rad/s 的角速度，它是当前控制器的阈值规则，不是具有统一物理单位的速度模长。

## 状态查询层

头文件：`include/request_robot_state.h`

类：`mirrorme_robot_sdk::RequestRobotState`

该层订阅机器人状态数据，并提供只读状态查询接口。当程序只需要遥测数据、不需要发送控制指令时使用该层。

状态查询层获得的关节数据和 IMU 数据频率较低，适合状态监控和低频遥测；如果需要高频关节状态，请使用关节控制层的 `HighRate` 接口。

连接与设置：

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

`setRobotStateUploadRate()` 设置机器人端向 SDK 客户端发送普通 UDP 状态的请求频率上限，不是 SDK 向机器人发送运动指令的频率。请在 `connect()` 前调用；合法范围为 1--1000 Hz，默认 100 Hz，非法值由机器人端回退为 100 Hz。连接期间修改只在断开并重新连接后生效。

`connect()` 表示启动“期望连接”：机器人暂时不可达时 SDK 会以100 ms至2 s的有界退避在后台自动重连，实时 TCP 状态请用 `isConnected()` 判断。只有收到机器人首个完整订阅响应才会报告已连接；即使断 Wi-Fi、断电或整机硬重启没有产生 TCP FIN/RST，持续收不到响应也会在有界时间内主动废弃半开连接并进入重连。显式 `disconnect()`、对象析构或进程退出会停止重试。每次真实连接及后台重连成功后，SDK 都会在当前 TCP 会话自动发起一次授时；重连仍不会恢复断线前的非零运动或关节目标。

运动控制的新 TCP 会话会先周期发送完整零命令；零基线完成后，业务代码必须显式调用新的运动控制 API 才能恢复非零目标。BPX/BPX-Pro 关节控制会在发送完整或局部关节指令之前逐项校验。所有值须为有限值，Kp 范围为 0–500，Kd 为 0–50，位置为 ±4 rad，速度为 ±20 rad/s，前馈力矩须在对应轴的限位内。越界时返回 false，后续局部更新沿用上次成功发送的完整帧。关节会话自动重连后会拒绝下发指令。暂停命令循环，等待 `isConnected()`，确认需要恢复后调用 `recoverJointControl(timeout_ms)`（默认 6000 ms）。对于所有受支持的机型，关节指令超时后，即使 TCP 仍在线，原订阅也会失去控制权。停止发包并调用 `recoverJointControl()`，SDK 将根据新的状态反馈按需在 Idle 重新订阅。运控收到零帧后才接受后续目标。确认 Developing 且本地零帧发送成功时返回 true。失败返回 false，继续保持禁止下发，可在解除联锁后显式重试。

使用配套固件时，BPX、BPX-Pro、BPW 和 BPW-Auto 在 IN2 充电联锁期间都会禁止关节直控，即使 TCP 已重连。充电期间建立的关节订阅需要重新申请。拔出充电器并等待机器人回到 Idle 后，调用 `recoverJointControl()` 恢复关节控制，再读取实测关节位置并生成新目标。如果充电期间的起立请求被拦截，拔出后请重新调用 `setStandUp()`。

三层客户端均将状态反馈 UDP 的首包、断流和恢复写入标准错误。TCP 订阅有效时，连续未收到有效包达到 1 秒或三个协商上传周期（取较长者）会打印一次提示。日志包含本地端口和等待时长。关节客户端还记录关节客户端主动重新订阅的原因及每次显式恢复的结果，包括会话、轴数、最近运动状态和实际耗时。

普通状态按数据组保留原生上限，因此每组实际频率为 `min(请求频率, 原生上限)`：关节 1000 Hz、IMU 200 Hz、腿部里程计 50 Hz、运动状态 10 Hz、电池、温度与 Wi-Fi 状态 1 Hz。关节控制层的独立 `HighRate` 状态通道不受该接口影响。命令行示例可使用 `--state-rate 50` 设置同一参数。

### 连接后自动同步机器人时间

用户只需正常调用 `connect()`。SDK 在每次收到首个完整订阅响应、确认真实连接成功时，将开发机当前 epoch 通过同一 TCP 会话自动发送给机器人；后台自动重连建立的新会话也会再次发送。该请求不会改变当前控制模式，失败也不会把已建立的控制连接改判为失败。

机器人使用单一10分钟绝对偏差阈值：偏差不大于10分钟时不拨钟，超过10分钟时采用SDK时间，并同时更新Linux `CLOCK_REALTIME` 和使用UTC的硬件RTC。NTP状态只用于响应和诊断，不再阻止超过10分钟的SDK授时。阈值跳过、权限错误和RTC部分失败均由机器人返回并记录。SDK 不再提供显式授时接口，普通用户只需要调用 `connect()`。

机器人随包配置在受信网络中默认启用自动授时。现有协议没有身份认证，非受信网络必须在机器人配置中关闭 `sdk_time_sync_enabled`。错误码 `9` 表示 NTP 状态未知，`10` 表示 RTC 写入或回读失败；第二版协议会明确拒绝第一版客户端，因为旧响应无法安全表达策略跳过和 RTC 部分应用。

自动授时需要所用平台的 SDK 版本支持。

自动授时连接示例：
控制超时和仲裁继续使用单调时钟；该接口不会同步 MCU、IMU 或关节设备时钟，也不能替代 NTP/chrony 持续授时。

主要状态接口：

| 接口                                    | 说明              |
| ------------------------------------- | --------------- |
| `getJointStates(JointStates*)` / `getJointStatesValue()` | 按 ID 的动态位置/速度/力矩快照。 |
| `getJointPosition(std::vector<float>&)` / `getJointVelocity(std::vector<float>&)` / `getJointTorque(std::vector<float>&)` | 对应维完整的动态 N 轴列表。 |
| `getJointPositionArray<N>()` / `getJointVelocityArray<N>()` / `getJointTorqueArray<N>()` | 轴数精确为 N 时返回可选数组。 |
| `getJointPosition(float[12])` | **Deprecated（已弃用）**：固定 12 轴位置；BPW 不支持。 |
| `getJointVelocity(float[12])` | **Deprecated（已弃用）**：固定 12 轴速度；BPW 不支持。 |
| `getJointTorque(float[12])` | **Deprecated（已弃用）**：固定 12 轴力矩；BPW 不支持。 |
| `getJointPositionArray()` | **Deprecated（已弃用）**：可选固定 12 轴位置数组；迁移到 `getJointPositionArray<N>()`。 |
| `getJointVelocityArray()` | **Deprecated（已弃用）**：可选固定 12 轴速度数组；迁移到 `getJointVelocityArray<N>()`。 |
| `getJointTorqueArray()` | **Deprecated（已弃用）**：可选固定 12 轴力矩数组；迁移到 `getJointTorqueArray<N>()`。 |
| `getImuRpy(float[3])`                 | 机身横滚、俯仰、偏航角。    |
| `getImuQuat(float[4])`                | 机身四元数。          |
| `getImuAcc(float[3])`                 | IMU 线加速度。       |
| `getImuOmega(float[3])`               | IMU 角速度。        |
| `getLegOdom(LegOdom*)`                | 腿部里程计数据。        |
| `getCurrentMotionState(uint8_t*)`     | 当前运动状态。         |
| `getCurrentGait(uint8_t*)`            | 当前步态。           |
| `getLastMotionState(uint8_t*)`        | 上一次运动状态。        |
| `getLastGait(uint8_t*)`               | 上一次步态。          |
| `getSubGait(uint8_t*)`                | 当前子步态。          |
| `getCurrentMotionState(MotionState*)` | 当前运动状态，返回枚举类型。  |
| `getCurrentGait(MotionGait*)`         | 当前步态，返回枚举类型。    |
| `getLastMotionState(MotionState*)`    | 上一次运动状态，返回枚举类型。 |
| `getLastGait(MotionGait*)`            | 上一次步态，返回枚举类型。   |
| `getMaxVelocity(float[3])`            | 当前最大速度限制。       |
| `getBatteryLevel(uint8_t*)`           | 电池电量百分比。        |
| `getBatteryCurrent(float*)`           | 电池电流。           |
| `getWifiStatus(WifiStatus*)` / `getWifiStatusValue()` | 读取机器人 `wlan0` 的最新 Wi-Fi 快照。 |
| `getJointTemperatures(JointTemperatures*)` | 按关节 ID 的动态温度快照，保留单项可用性与年龄。 |
| `getMotorTemperature(std::vector<float>&)` | 完整动态电机温度列表。 |
| `getDriverTemperature(std::vector<float>&)` | 完整动态驱动器温度列表。 |
| `getMotorTemperature(float[12])`      | **Deprecated（已弃用）**：固定 12 轴电机温度。 |
| `getDriverTemperature(float[12])`     | **Deprecated（已弃用）**：固定 12 轴驱动器温度。 |
| `getMotorTemperatureArray()` | **Deprecated（已弃用）**：可选的固定 12 轴电机温度数组。 |
| `getDriverTemperatureArray()` | **Deprecated（已弃用）**：可选的固定 12 轴驱动器温度数组。 |
| `getJointStateTimestamp(uint32_t*)` | 动态反馈取新鲜快照低 32 位；旧 BPX 保留原行为。 |
| `getImuTimestamp(uint32_t*)`          | 最新 IMU 数据时间戳。   |
| `getOdometryTimestamp(uint32_t*)`     | 最新里程计数据时间戳。     |
| `getMotionStateTimestamp(uint32_t*)`  | 最新运动状态时间戳。      |
| `getBatteryTimestamp(uint32_t*)`      | 最新电池状态时间戳。      |
| `getFaultTimestamp(uint32_t*)` | 最新故障报文头中的机器人相对时间戳。 |

SDK 也提供返回数组、结构体或数值的可选辅助接口，例如 `getJointPositionArray()`、`getImuRpyArray()`、
`getLegOdomValue()`、
`getSubGaitValue()` 和 `getBatteryLevelValue()`。这些接口返回 `std::optional`，适合调用方用更紧凑的方式判断读取是否成功。运动状态和步态也提供
`getCurrentMotionStateEnum()`、`getCurrentGaitEnum()`、`getLastMotionStateEnum()` 和 `getLastGaitEnum()`，
可直接返回 `MotionState` 或 `MotionGait`。

示例：[C++](example/request_robot_state_example.cpp) / [Python](example/request_robot_state_example.py)。

### 查询机器人 Wi-Fi 状态

BPX、BPX-Pro、BPW 和 BPW-Auto 配套固件在 `connect()` 后自动以 1 Hz 更新 `wlan0` 状态。
`RequestRobotState`、`MotionLevelControl` 和 `JointLevelControl` 都可以立即读取本地快照。
即使 SDK 通过网线或机器人热点连接，读取的仍是机器人连接路由器的无线网卡。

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

C++ 的 `WifiStatus` 和 Python 的 `WifiStatus` 字典具有相同字段。除 `monotonic_timestamp_ms` 和 `age_ms` 外，其余字段可独立缺失，缺失时为 `std::nullopt` 或 `None`。

| 字段 | 含义 |
| --- | --- |
| `connected` | Wi-Fi 是否已连接。`false` 表示已断开，空值表示状态未知。 |
| `ssid` | 当前已连接的网络名称。 |
| `ipv4_address` | 网卡的首个 IPv4 地址。断开后系统可能仍保留地址，请用 `connected` 判断连接状态。 |
| `signal_quality` | 信号质量百分比，范围 0–100，0 是有效值。 |
| `rssi_dbm` | 无线驱动报告的当前连接 RSSI，单位 dBm，保留正负号。此值独立于信号质量百分比。 |
| `monotonic_timestamp_ms` | 机器人单调时钟上的采样时间，单位毫秒。 |
| `age_ms` | SDK 本地单调时钟自收到快照起经过的毫秒数。 |
| `unix_timestamp_ms` | 机器人采样时的系统时间，单位为自 1970-01-01 00:00:00 UTC 起经过的毫秒数。0 是有效值。 |

C++ 和 Python 的 `request_robot_state_example` 在 `unix_timestamp_ms` 旁显示 `sample_time_local`，按运行示例的电脑时区显示机器人采样时间，精确到毫秒并标明 UTC 偏移量。时间戳缺失或无法转换时显示 `<unavailable>`。

`unix_timestamp_ms` 可用于对齐日志。旧固件未提供该字段、读取失败或系统时间早于 Unix 纪元时，此字段为空。系统校时可能导致该值回退。计算采样间隔请使用同一次开机期间的 `monotonic_timestamp_ms`，判断快照新鲜度请使用 `age_ms`。

未连接 Wi-Fi、驱动未提供 RSSI、读取失败或固件只支持前四项时，`rssi_dbm` 为空，其他字段仍可读取。

固件不支持 Wi-Fi 状态查询、尚未收到快照、SDK 断开或距上次接收快照已满 3 秒时，C++ 返回 `false` 或 `std::nullopt`，Python 返回 `None`。
重连或切换目标 IP 后需等待新快照。`getWifiStatus(WifiStatus*)` 失败时保留原输出值。

升级后，请使用同一版 SDK 的头文件和原生库重新编译并链接 C++ 应用，确保 `WifiStatus` 的结构布局一致。

所有 SDK 订阅者都可读取 SSID 和 IPv4 地址。当前 SDK 不验证客户端身份，请在可信网络中使用。
`request_robot_state_example` 每帧显示的 Wi-Fi 字段与 `motion_level_control_client_example wifi` 一致。两者都会输出 SSID 和 IPv4 地址，分享日志前请注意隐去这些网络信息。

### 状态查询示例覆盖范围

两种示例每 200 ms 打印一帧，展示连接状态、观察到连接时的身份/缓存版本、实际 N 轴
位置/速度/力矩与分别读取的电机/驱动器温度列表、带逐项有效性和年龄的 ID 快照、
四组 IMU、当前/上次运动状态和步态、有符号 sub-gait、最大速度、受支持的腿部里程计、
电量/电流/充电/急停，以及全部可用故障记录（最多 32 条，保留截断标志）。
缺失值显示 `<unavailable>`；BPW 的腿部里程计及时间戳显示 `<unsupported>` 并跳过调用。
一种温度列表不可用时仍展示另一种；完整简便列表不可用时，动态关节/温度快照仍展示逐项有效数据。

`connection: connecting`、`connected`、`disconnected; retrying`、`reconnected`、
`stopped` 表示每 200 ms 轮询 `isConnected()` 观察到的变化；
短于轮询周期的断连可能被采样跳过。断连帧只显示连接标志和
`telemetry=<unavailable: disconnected>`，不展示普通缓存。Ctrl+C 或 POSIX SIGTERM 会断开并正常退出。
SDK 原有自动重连行为不变。

`robot state:` 后是本机展示时间。`timestamps_ms` 依次显示机器人报文头中的关节、IMU、
里程计、运动、电池、故障时间戳；关节简便时间戳为 32 位，关节快照保留完整 64 位单调时间。
故障 `occurred_t_ms` 是 Unix epoch 毫秒。不要对不同时间域的值直接相减。
运动/步态保留原始数值，以便展示新固件尚未命名的反馈。

示例展示业务读取，不重复调用每个 `Value` / `Array` 薄封装或已弃用重载。
`Array<N>` 精确轴数、Deprecated 编译诊断、过期或无效数据拒绝等 API 边界由独立检查负责。


### 整机 SN 与机型（C++）

`RequestRobotState` 及其派生类 `MotionLevelControl`、`JointLevelControl` 提供：

| 接口 | 说明 |
| --- | --- |
| `getRobotSerialNumber(std::string*)` | 读取整机原始 SN，成功返回 `true`。 |
| `getRobotModel(RobotModel*)` | 读取 SDK 识别出的机型。 |
| `getRobotSerialNumberValue()` | 返回 `std::optional<std::string>`。 |
| `getRobotModelValue()` | 返回 `std::optional<RobotModel>`。 |
| `getControlMode(ControlMode*)` | 读取当前控制模式，成功返回 `true`。 |
| `getControlModeValue()` | 返回 `std::optional<ControlMode>`。 |

`RobotModel` 定义于 `include/motion_types.h`：

| 枚举 | SDK 枚举值 |
| --- | --- |
| `Unknown` | `0` |
| `BPX` | `1` |
| `BPXPro` | `2` |
| `BPW` | `3` |
| `BPWAuto` | `4` |

对于 BPW 系列，整机 SN 以 `A210` 开头时，SDK 返回 `RobotModel::BPWAuto`。
整机 SN 为空或具有其他前缀时，SDK 返回 `RobotModel::BPW`。
支持 BPW 的旧版 SDK 仍将这两种机型都识别为 `BPW`。

```cpp
// 在 connect() 后的状态读取循环中调用。
auto sn = robot_state.getRobotSerialNumberValue();
auto model = robot_state.getRobotModelValue();
if (sn && model) {
    // *sn 为空表示机器人未读到 SN；*model 为识别出的机型。
}
```

`connect()` 返回前会尝试同步获取身份信息，自动重连时会重新查询。使用当前固件时，若未收到有效身份应答，SDK 会自动重试，成功后 `isConnected()` 才会返回 `true`。不支持身份查询的旧固件仍可建立状态查询和运动控制连接。
身份信息不可用时，查询接口返回 `false` / `std::nullopt`。
空 SN 表示序列号不可用，`Unknown` 表示机型未知。
连接初始化和自动重连时，成功获取身份信息后打印一次：

```text
robot identity: SN=A210JS261223S00001, model=BPW-Auto
```

当前控制模式随状态反馈更新，可通过 `getControlMode()` 或 `getControlModeValue()` 读取。
`ControlMode` 取值为 `Unknown=0`、`RemoteControl=1`（APP/遥控器）、`Navigator=2`（导航）。
未收到有效反馈或断连时返回 `false` / `std::nullopt`。

## 运控调用层

头文件：`include/motion_level_control.h`

类：`mirrorme_robot_sdk::MotionLevelControl`

该层用于发送高层机器人控制指令。它继承自 `RequestRobotState`，因此同一个对象既可以发送运动指令，也可以读取机器人状态。

连接与设置：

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

控制接口：

| 接口                                         | 说明                             |
| ------------------------------------------ | ------------------------------ |
| `setMotionCommandRate(uint16_t rate_hz)`   | 设置周期性指令发送频率。                   |
| `setControlMode(ControlMode mode)` | 在当前运动连接上请求切换至 `RemoteControl` 或 `Navigator`，返回 `ControlModeSwitchResult`。 |
| `setVelocityControlFlag(bool enabled)`     | 已弃用：`true` 选择 `Navigator`，`false` 选择 `RemoteControl`；不返回切换结果。 |
| `setZeroPositionsFlag()` | 请求 BPX/BPX-Pro 零位准备；识别为 BPW 时拒绝。 |
| `setWalk()` | 切换普通行走步态。 |
| `setTrotRun()` | 选择已有 BPX-Pro 慢跑步态（`TrotRun=15`）；BPW 不支持。 |
| `setRunning()`                             | 切换到跑步步态。                       |
| `setTumbler()` | 请求 BPX/BPX-Pro 倒地爬起；返回请求是否发送成功。 |
| `setLeftFlip()`                            | 请求左侧翻动作。                       |
| `setRightFlip()`                           | 请求右侧翻动作。                       |
| `setBipedal()`                             | 切换到双足正立步态。                     |
| `setInvBipedal()`                          | 切换到双足倒立步态。                     |
| `setUpJump()` | 请求 BPX 向上跳。 |
| `setFrontJump()` | 请求 BPX 向前跳。 |
| `setBackJump()` | 请求 BPX 向后跳。 |
| `setLeftJump()` | 请求 BPX 向左跳。 |
| `setRightJump()` | 请求 BPX 向右跳。 |
| `setPronk()`                               | 切换到 Pronk 跳跃步态。                |
| `setPace()`                                | 切换到 Pace 步态。                   |
| `setBound()`                               | 切换到 Bound 步态。                  |
| `setVelocity(float x, float y, float yaw)` | 发送机身速度/偏航速度指令。                 |
| `setStandUp()`                             | 请求站立模式。                        |
| `setSitDown()`                             | 请求坐下模式。                        |
| `setChargingSitDown()` | 请求充电坐下；返回命令是否发送成功。 |
| `setCarryMode(bool enabled)` | 开启或关闭搬运模式（关节锁定），支持 BPX、BPX-Pro、BPW 和 BPW-Auto。返回命令是否发送成功。 |
| `setDamping()`                             | 请求关节阻尼模式。                      |

已移除未实现的 Python 占位接口 `setUpright()`。四足起立使用 `setStandUp()`，
BPX 双足正立或倒立使用 `setBipedal()` / `setInvBipedal()`。

连接就绪且机器人处于运动模式后，调用 `setChargingSitDown()` 请求充电坐下。
它发送目标状态 `24`、Walk 步态和零速度；机器端仍执行静止时间及状态切换检查。
返回 `true` 仅表示发送成功，不代表动作完成。执行中，`getCurrentMotionState()`
返回 `MotionState::ChargingSitDown`；进入阻尼后，当前状态为 `Passive`，
`getLastMotionState()` 返回 `ChargingSitDown`。这些字段沿用最高 10 Hz 的运动状态反馈。
上一状态不是完成标志，阻尼请求或安全保护也可能提前中断动作；充电器是否插入需另读
`getChargerIn1/2()`，硬急停开关状态见 `getHardEstop()`。

在 BPX、BPX-Pro、BPW 和 BPW-Auto 上（需要配套固件），调用 `setCarryMode(bool enabled)` 开启或关闭搬运模式（关节锁定）。连接不支持该功能的旧版运控固件时，`setCarryMode()` 会在本地打印错误日志并直接返回 `false`，不发送控制报文，也不影响当前活跃的控制会话。连接支持该功能的固件时，`setCarryMode(true)` 发送目标状态 `8`（`MotionState::JointLocking`）、Walk 步态和零速度：机器人处于趴下状态（`MotionState::LyingDown`）时直接进入搬运锁定；处于站立或运动状态时先减速清零、切回可趴下步态并趴下后再进入锁定。`setCarryMode(false)` 发送目标状态 `0`（`MotionState::LyingDown`）和零速度，用于解除搬运锁定（或在趴下过渡期间取消锁定）回到趴下待机。返回 `true` 仅表示命令已发送，不代表已进入或解除；可通过 `getCurrentMotionState()` / `getLastMotionState()` 观察 `MotionState::JointLocking`（`8`）。SDK 断线或重连后均保持已开启的搬运锁定，直至显式调用 `setCarryMode(false)`、由 App/键盘解除，或被阻尼、安全保护及充电联锁中断。

在 BPX/BPX-Pro 处于 `MotionState::LyingDown`（趴下状态）时，调用 `setTumbler()`
请求倒地爬起。每次调用发送一次恢复请求，内容为六轴全零和子步态 0；SDK 的周期
重发不会重复触发该请求。返回 `true` 仅表示请求已发送，不代表恢复完成，机器端
仍会执行安全检查。恢复过程中步态反馈为 `MotionGait::Tumbler`（`11`）。

五种定向跳跃适用于 BPX。连接就绪后，在机器人进入运动模式且速度指令为零时调用。
每次调用请求一次跳跃。`setPronk()` 用于切换 Pronk 步态。
`setBipedal()` / `setInvBipedal()` 适用于 BPX，BPX-Pro 不支持正立和倒立。


BPX/BPX-Pro 使用 `setZeroPositionsFlag()` 标零前，必须确认机器人足底、小腿以及小腿和大腿连接处均接触地面。
C++ 和 Python 运动示例先识别机型，再对 BPX/BPX-Pro 请求零位准备；BPW 跳过该请求。
SDK 本身也会拒绝对已识别 BPW 的标零请求。

### 切换速度源

配套的 BPX 和 BPX-Pro 固件提供显式速度源切换。使用支持该功能的 SDK 时，新建和重连的运动会话
均从 `RemoteControl` 开始。旧版 SDK 沿用原有连接行为。App 和 SDK 都可以选择
`RemoteControl` 或 `Navigator`，以机器人最后一次成功处理的切换为准。选择 `Navigator`
需要已建立的运动会话。控制锁、充电互锁或急停生效时，机器人可以拒绝切换到 `Navigator`。

配套运控连续 200 ms（默认值）未收到有效 SDK 速度帧时，会切回 `RemoteControl`，即使 TCP 仍在线。需要恢复运动时，请重新选择 `Navigator`，确认成功后再下发新速度。

机器人每次应用新的 `Navigator` 选择时，都会使用新的速度代次。SDK 请求成功或收到 App 切换的设备反馈后，
可直接调用 `setVelocity()` 或 `setPose()` 发送新的控制指令。机器人在收到属于此次切换的 SDK 指令前
保持静止。可通过 `getControlMode()` 读取当前速度源。

C++ 在运动连接建立后发送请求。

```cpp
// After motion.connect() and once motion.isConnected() is true.
const auto result = motion.setControlMode(mirrorme_robot_sdk::ControlMode::Navigator);
if (result != mirrorme_robot_sdk::ControlModeSwitchResult::Success) {
    return 1;
}
```

Python 使用同名方法，返回 `ControlModeSwitchResult` 枚举值。

```python
from mirrorme_robot_sdk import ControlMode, ControlModeSwitchResult

# After motion.connect() and once motion.isConnected() is true.
result = motion.setControlMode(ControlMode.Navigator)
if result != ControlModeSwitchResult.Success:
    raise RuntimeError(f"Velocity-source request returned {result.name}")
```

| 结果 | 含义 |
| --- | --- |
| `Success = 0` | 机器人已确认所请求的速度源。 |
| `Unsupported = 1` | 当前设备或固件不支持显式速度源切换。 |
| `InvalidMode = 2` | 请求的模式不可选择。 |
| `NotConnected = 3` | 当前 SDK 运动会话不可用。 |
| `Rejected = 4` | 机器人拒绝本次请求，例如控制锁生效。 |
| `Timeout = 5` | 等待超时，切换结果尚未确认。可通过 `getControlMode()` 读取后续状态。 |
| `Busy = 6` | 已有速度源切换请求正在处理。 |

C++ 和 Python 的 `setVelocityControlFlag(bool)` 均已弃用。该接口保留 `void` / `None`
返回，`true` 路由到 `Navigator`，`false` 路由到 `RemoteControl`；Python 会发出
`DeprecationWarning`。它不再控制报文数值解释。新代码应使用 `setControlMode()`，
以便获取切换失败结果。

### 运动示例流程

直连的 C++ 和 Python 示例在运动演示前申请 `Navigator`。设备确认切换成功后开始演示。
如果固件不支持切换或拒绝请求，示例退出。机器人确认坐下后，示例切回 `RemoteControl`。

[C++](example/motion_level_control_example.cpp) 与
[Python](example/motion_level_control_example.py) 使用相同流程：

1. 最多等待 10 秒，确认连接已完成、型号明确为 BPX/BPX-Pro/BPW/BPW-Auto，且已收到运动状态和步态反馈。
   型号未知或不可用时不开始动作。
2. BPX/BPX-Pro 请求零位准备，BPW 跳过，然后准备 1 秒。
3. 请求起立，最多等待 10 秒，确认新的运动反馈时间戳报告 `Motion`（`6`）。
4. 零速切换 `Walk`，最多等待 10 秒，确认新反馈的状态为 `6`、步态为 `Walk`（`0`）；
   BPW 上即平地步态。
5. 使用 SI 速度控制发送 `(x, y, yaw) = (0, 0, 1.0)`，持续 3 秒；yaw 为 **1.0 rad/s**，
   不是归一化输入。随后发送零速度，持续 2 秒。
6. 请求坐下，最多等待 10 秒，确认新反馈为 `LyingDown`（`0`），然后断开。

示例配置 50 Hz 指令频率，主控制循环间隔为 20 ms，每 200 ms 打印反馈。
起立、Walk 和坐下均只接受该阶段首个成功命令后的新时间戳确认；
仅状态/步态数值变化、时间戳未推进时不进入下一阶段。
初始就绪确认后，连接丢失、运动反馈时间戳 1 秒不更新、阶段等待超时或命令返回失败，
都会停止示例；即使 SDK 随后重连，也不自动恢复演示流程。

Ctrl+C 或 POSIX SIGTERM 请求正常退出。清理仅在 Walk/yaw/零速阶段且仍连接时尝试发送零速度；
进入坐下阶段后，示例通过 `disconnect()` 结束运动会话。
这些就绪和阶段等待属于示例自身的流程与校验。SDK `connect()` 发起期望连接，由示例另行确认就绪。


### 原地模式（PoseTracking）

BPX 和 BPX-Pro 支持通过 `setPoseTracking()` 请求原地模式。机器人须已处于 `MotionState::Motion`；请求会将六轴全部清零，以满足步态切换条件。返回 `true` 只表示命令已发送，需要等待 `getCurrentGait()` / `getCurrentGaitEnum()` 返回 `PoseTracking` 后，再发送非零姿态输入。

`setPose(x, y, z, r)` 在 C++ 和 Python 中都接收四个有限的归一化值，每个值须在 `[-1, 1]` 内，`r` 对应 yaw 输入。这些不是以米或弧度表示的位姿。

- `setPose()` 自动使用归一化控制，不改变当前速度源。启用显式速度源切换时，需先切到 `Navigator` 再下发姿态指令；切换到 `Navigator` 后可直接发送新的 `setPose()`，无需先调用 `setVelocity()`。
- 未在当前连接中调用 `setPoseTracking()`、启用显式速度源切换时未处于 `Navigator`、已选择其他步态、连接未就绪或数值非法时，`setPose()` 返回 `false`，保留上一条有效命令。Python 的参数数量或类型错误抛出 `TypeError`。
- `setPose()` 更新后由 SDK 后台周期发送，直到后续命令覆盖；它不会自动等待步态反馈。使用 `setPose()` 控制原地姿态，使用 `setVelocity()` 控制行走速度。
- `setPose(0, 0, 0, 0)` 回到中性输入。`setWalk()` 等步态选择接口离开原地模式时会清零六轴；下一条 `setVelocity()` 使用绝对速度值，非零行走命令应在步态反馈确认后发送。
- 断线会清零全部六轴；重连后须重新选择原地模式。

完整示例：[C++](example/pose_tracking_example.cpp)、[Python](example/pose_tracking_example.py)。随包提供的 Linux x86_64/aarch64、Windows x86_64 和 macOS arm64 库均包含这两个新接口。

两个示例复用公共命令行参数，支持 `--robot-ip`、`--state-port`（别名 `--robot-state-port`）、`--tcp-local-port`、`--state-rate` 和 `-h/--help`，默认值与其他运动控制示例一致：

示例连接后先申请 `Navigator` 控制权，再自动调用 `setStandUp()`，等待状态反馈为 `Motion` 后进入原地模式，依次测试 `x → y → z → r`。每个通道先在 `-1000` 保持 1 秒，再用 3 秒线性增加到 `1000`，每 20 ms 更新一次（共 151 个值），其余通道始终为零。发送前除以 `1000` 转为 SDK 的归一化输入，终端打印原始 `x/y/z/r` 值；`r` 对应 SDK 的 `yaw` 通道。每个通道到达 `1000` 后保持 1 秒，再归零并等待 1 秒，随后测试下一个通道。最后一个通道也归零等待 1 秒，再切回 `Walk`，随后调用 `setSitDown()` 自动趴下，等待状态反馈为 `LyingDown` 后切回 `RemoteControl` 并断开退出。站立和趴下的完成等待各最多 10 秒，超时或发送失败时停止流程、恢复 `RemoteControl` 并断开连接。

```bash
./build/pose_tracking_example --robot-ip <机器人IP> --state-rate 100
python3 example/pose_tracking_example.py --robot-ip <机器人IP> --state-rate 100
```

```cpp
// 在连接就绪、机器人处于 Motion 状态后请求。
const bool sent = motion.setPoseTracking();
// 在后续状态循环确认进入原地模式，再发送姿态。
if (sent && motion.getCurrentGaitEnum() == mirrorme_robot_sdk::MotionGait::PoseTracking) {
    motion.setPose(0.1f, -0.1f, 0.0f, 0.0f);
}
```

## 关节控制层

头文件：`include/joint_level_control.h`

类：`mirrorme_robot_sdk::JointLevelControl`

BPX、BPX-Pro、BPW 和 BPW-Auto 的配套运控默认等待首个有效关节指令 1000 ms，后续有效指令间隔达到 200 ms 时清除目标并转入 `JointDamping`。

该层用于直接发送关节控制指令。它同样继承 `RequestRobotState` 的全部状态查询接口，因此应用程序可以在同一个循环中发送关节目标并读取机器人状态。

建议关节级开发使用有线连接。

当 BPX/BPX-Pro 处于 `DevelopingState` 时，高频关节状态会通过关节状态通道上传。`JointLevelControl` 会在后台接收该数据流，并通过 `HighRate` 接口提供最新数据包。

关节控制模型为：

```text
torque = kp * (target_position - current_position)
       + kd * (target_velocity - current_velocity)
       + torque_feed_forward
```

配套运控对前馈力矩与估算合成力矩的绝对值分别校验。BPX-Pro 每条腿的髋侧摆、髋俯仰和膝关节上限分别为 33、33 和 50 N·m，BPX 各轴均为 30 N·m。新指令任一轴超限时整帧丢弃。如果反馈变化导致执行中的目标超限，运控会清零并进入关节阻尼。

连接与设置：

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

客户端使用 `getJointCount()` 确定完整指令的长度，所有受支持的机型均可通过 `getJointStates()` 读取反馈。表中五个单字段更新接口适用于已发送完整指令的 BPX/BPX-Pro。

| 接口                                       | 说明                |
| ---------------------------------------- | ----------------- |
| `setJointCommand(kp, pos, kd, vel, tff)` | 发送完整的 12 轴或 16 轴关节指令。 |
| `setJointKp(kp)`                         | 更新并发送关节 `kp`。     |
| `setJointPosition(pos)`                  | 更新并发送目标关节位置。      |
| `setJointKd(kd)`                         | 更新并发送关节 `kd`。     |
| `setJointVelocity(vel)`                  | 更新并发送目标关节速度。      |
| `setJointTorqueFeedForward(tff)`         | 更新并发送前馈力矩。        |
| `recoverJointControl(timeout_ms = 6000)` | 显式恢复已连接的关节会话，返回布尔值。 |
| `setZeroJointCommand()`                  | 发送清零后的关节指令。       |

高频状态接口：

| 接口                                       | 说明                              |
| ---------------------------------------- | ------------------------------- |
| `getJointPositionHighRate(float[12])`    | 来自 `DevelopingState` 的最新高频关节位置。 |
| `getJointVelocityHighRate(float[12])`    | 来自 `DevelopingState` 的最新高频关节速度。 |
| `getJointTorqueHighRate(float[12])`      | 来自 `DevelopingState` 的最新高频关节力矩。 |
| `getImuRpyHighRate(float[3])`            | 最新高频 IMU 横滚、俯仰、偏航角。             |
| `getImuQuatHighRate(float[4])`           | 最新高频 IMU 四元数。                   |
| `getImuAccHighRate(float[3])`            | 最新高频 IMU 加速度。                   |
| `getImuOmegaHighRate(float[3])`          | 最新高频 IMU 角速度。                   |
| `getJointStateTimestampHighRate(float*)` | 最新高频数据包携带的时间戳。                  |
| `getJointStateSeqHighRate(uint32_t*)`    | 最新高频数据包的序列号。                    |

在 BPX/BPX-Pro 上，`example/joint_level_control_example.cpp` 演示了如何发送关节指令，并周期性打印运动状态、步态、电池电量、IMU RPY，以及前六个关节的高频位置、速度和力矩。

## 命名与 2.0.0 迁移

| 项目 | 名称 |
| --- | --- |
| 项目名称 | MirrorMe Robot SDK |
| pip 分发包名 | `mirrorme-robot-sdk` |
| Python 导入包 / C++ 命名空间 | `mirrorme_robot_sdk` |
| 配置 / 版本头文件 | `mirrorme_robot_sdk_config.h` / `mirrorme_robot_sdk_version.h` |
| 构建及配置前缀 | `MIRRORME_ROBOT_SDK_*` |
| 原生库基础名称 | `mirrorme_robot_sdk_<arch>` |

分发包名使用连字符，导入包和 wheel 文件名使用下划线。2.0.0 调整了原先的
`bpx-sdk-open` 分发名、`bpx_sdk` 导入名/命名空间和 `BPX_SDK_*` 构建名称。
应用需要更新导入、命名空间引用、配置/版本头文件及构建参数，安装 `mirrorme-robot-sdk`，
并使用匹配的 2.0.0 头文件与动态库重新编译 C++ 程序。本次迁移不保留旧 C++ 二进制 ABI。
现有网络报文布局、枚举值和通信端点保持一致；此次迁移未新增其他机型能力或 16 关节控制 API。

本分发仓库包含公共头文件、预编译 C++ 原生库、Python 绑定和示例。CMake 工程构建示例，
Python 源码安装编译绑定并链接随包原生库；完整原生实现单独维护。发布前需要为各平台
重新构建新名称的原生库与 wheel，旧 BPX 库和 wheel 不直接改名为 2.0.0 产物。

发布准备顺序：先在 Linux、Windows 和 macOS 构建改名后的原生实现，将匹配的库和
头文件同步到本仓库，再运行本仓库的 wheel 工作流。缺少重建原生库的平台不能生成
新名称的 wheel。

## 环境要求与安装步骤

环境要求：

- Linux 下需要 Ubuntu 22.04 及以上版本。
- macOS 下使用当前随包提供的 aarch64 SDK 二进制。
- Windows 下使用当前随包提供的 x86_64 SDK 二进制。
- Python 3.8 及以上版本（使用 Python 封装时需要）。Windows 下需要 64 位 Python。

安装步骤：

在源码 worktree 内编译 SDK 示例（本机 bare/worktree 布局下为 `mirrorme_robot_sdk/master`）：

```bash
mkdir build
cd build
cmake ..
make
```

Windows 下可以打开 x64 Native Tools Command Prompt for VS，并在 `mirrorme_robot_sdk` 目录内执行：

```bat
cmake -S . -B build\windows_x64_examples -G "NMake Makefiles" -DCMAKE_BUILD_TYPE=Release
cmake --build build\windows_x64_examples
```

编译完成后，生成的示例可执行文件位于 `build/`。

CMake 会根据当前系统架构自动链接对应的动态库。如有其他链接或构建需求，请修改 `CMakeLists.txt`。

### Python 跳跃与状态查询

`RequestRobotState`、`MotionLevelControl` 和 `JointLevelControl` 均提供
`getRobotSerialNumber()` 和 `getRobotModel()`：前者返回字符串，后者返回机型整数；
未获取到身份信息时返回 `None`。空字符串表示 SN 不可用。

```python
# 在已连接对象的状态读取循环中使用。
sn = robot.getRobotSerialNumber()
model = robot.getRobotModel()
if sn is not None and model is not None:
    print(sn, mirrorme_robot_sdk.RobotModel(model).name)
```

机型枚举为 `RobotModel.Unknown = 0`、`BPX = 1`、`BPXPro = 2`、`BPW = 3`、`RobotModel.BPWAuto = 4`。
BPW 系列中，整机 SN 以 `A210` 开头的机型为 BPW-Auto。
判断是否收到机型时请使用 `model is not None`，因为 `Unknown` 的值是 `0`。

这三个类也提供 `getControlMode()`，返回控制模式整数；未收到反馈或断连时返回 `None`。

```python
mode = robot.getControlMode()
if mode is not None:
    print(mirrorme_robot_sdk.ControlMode(mode).name)
```

`ControlMode` 取值为 `Unknown=0`、`RemoteControl=1`、`Navigator=2`。

`getChargerIn1()`、`getChargerIn2()` 返回 `0`（未插入）或 `1`（已插入），尚无反馈时返回 `None`。
C++ 和 Python 示例均在状态输出中显示这两个值。

`getHardEstop()` 在机器人硬急停开关按下（所有关节掉电）期间返回 `1`，释放后返回 `0`，
1 Hz 反馈到达前返回 `None`。该状态由 1 Hz 状态标志位 bit 2 携带，需要机器人固件支持
发布。示例的状态输出行中同样包含该值。

`getFaultState()` 返回专用 1 Hz UDP 通道（head `0x00F0`）的全量活动故障快照：
Python 为 `{'entry_count': int, 'truncated': bool, 'entries': [{'code': int,
'occurred_t_ms': int}]}`，C++ 为 `RobotFaultState` 结构体。最多 32 条，按
severity 降序排列，`entries[0]` 即当前最高优先级故障；机器人无故障时仍以
`entry_count=0` 心跳包持续上报。返回 `None`/false 仅表示尚未收到故障包
（例如旧固件）。`occurred_t_ms` 为 Unix epoch 毫秒；可使用 `fault_code.h`
中的位域解码辅助（`DecodeFaultSeverity/Module/SubModule/SubCode`）渲染故障码。
示例保留 `faults=<count>[+truncated] top=0x…` 摘要；状态查询示例另逐条打印全部记录及其 epoch 发生时间。
需要机器人固件支持该通道；`getFaultTimestamp()` 返回故障报文头中的机器人相对时间戳，
与 epoch 发生时间分属不同时间域。

#### 当前固件实际会报告的故障码

下表列出当前机器人固件在故障通道上**实际会检测并报告**的全部故障码（已逐一对
照检测代码路径核实）。枚举中定义但未列出的码仅作预留，当前固件不会在线上出现。
除特别注明外，`sub_module` 为关节编号（0-11）；severity 编码在故障码中
（当前固件只会出现 `1=Warning`、`2=Error`）。

| 模块 | 子码 | 含义 | sub_module | 典型 severity |
| --- | --- | --- | --- | --- |
| `0x02` 关节 | `0x0001` | 关节位置超限 | 关节编号 | Error |
| `0x02` 关节 | `0x0002` | 关节速度超限 | 关节编号 | Error |
| `0x02` 关节 | `0x0004` | 无关节数据反馈 | 关节编号 | Error |
| `0x02` 关节 | `0x0005` | 电机过温 | 最热关节 | Warning（预警带）/ Error（保护带） |
| `0x02` 关节 | `0x0007` | 非法关节位置反馈（NaN） | 关节编号 | Error |
| `0x02` 关节 | `0x0008` | 非法关节速度反馈（NaN） | 关节编号 | Error |
| `0x02` 关节 | `0x000A` | 关节通信断开 | 关节编号 | Error |
| `0x02` 关节 | `0x000B` | 关节执行不到位 | 关节编号 | Error（站立过程判定） |
| `0x02` 关节 | `0x000C` | 膝关节型号不一致 | `0xFF` | Error |
| `0x02` 关节 | `0x000D` | 关节装配位置错误 | 关节编号 | Error |
| `0x02` 关节 | `0x000E` | 电机温度相对异常（同类关节温差过大） | 关节编号 | Warning |
| `0x02` 关节 | `0x000F` | CAN ID 重复 | 关节编号 | Error |
| `0x02` 关节 | `0x0010` | 关节 SN 不合规 | 关节编号 | Error |
| `0x02` 关节 | `0x0011` | 关节通信同时断连 | `0xFF` | Error |
| `0x03` 驱动器 | `0x0001` | 驱动器过压 | 关节编号 | Warning / Error（需软急停类） |
| `0x03` 驱动器 | `0x0002` | 驱动器欠压 | 关节编号 | Warning / Error（需软急停类） |
| `0x03` 驱动器 | `0x0003` | 驱动器过温 | 关节编号 | Warning（预警带）/ Error（保护带） |
| `0x03` 驱动器 | `0x0004` | 电机堵转保护 | 关节编号 | Warning / Error（需软急停类） |
| `0x03` 驱动器 | `0x0005` | 驱动器温度相对异常（同类关节温差过大） | 关节编号 | Error |
| `0x03` 驱动器 | `0x0006` | 编码器未校准 | 关节编号 | Warning / Error（需软急停类） |
| `0x03` 驱动器 | `0x0007` | ADC 自检失败 | 关节编号 | Warning / Error（需软急停类） |
| `0x04` IMU | `0x0001` | 加速度超限 | `0xFF` | Warning |
| `0x04` IMU | `0x0004` | 无加速度数据 | `0xFF` | Error |
| `0x05` 电池 | `0x0004` | 电池电量过低 | `0xFF` | Error |

当前不会报告（仅枚举预留）：`0x01` 运动控制整组；关节 `0x0003/0x0006/0x0009`；
IMU `0x0002/0x0003`；电池 `0x0001/0x0002/0x0003/0x0005/0x0006`。

`MotionLevelControl` 提供五个跳跃方法，返回值均为 `None`：

| 方法 | 动作 |
| --- | --- |
| `setUpJump()` | 向上跳 |
| `setFrontJump()` | 向前跳 |
| `setBackJump()` | 向后跳 |
| `setLeftJump()` | 向左跳 |
| `setRightJump()` | 向右跳 |

这些动作适用于 BPX。连接就绪后，在机器人进入运动模式且速度指令为零时调用；
每次调用请求一次跳跃。对应步态为 `MotionGait.Jump = 12`。
使用前请安装更新后的 Python 包，并确认机器人固件支持相应功能。

### Python 调用库

Python 封装位于 `mirrorme_robot_sdk` 包中，直接链接当前项目自带的 C++ 动态库。安装：

```bash
python3 -m pip install .
```

Windows Python 封装只支持 x86_64。构建时会使用 `lib/mirrorme_robot_sdk_x86_64.lib` 链接原生扩展，并将
`bin/mirrorme_robot_sdk_x86_64.dll` 安装到 Python 包内。

Linux 下 Python 构建会根据当前机器架构选择 `lib/libmirrorme_robot_sdk_<arch>.so`。macOS 下 Python 构建会选择
`lib/libmirrorme_robot_sdk_<arch>.dylib`；当前仓库随包提供的是面向 Apple Silicon 的
`lib/libmirrorme_robot_sdk_aarch64.dylib`。如需覆盖自动架构检测，可在构建时设置
`MIRRORME_ROBOT_SDK_ARCH=x86_64` 或 `MIRRORME_ROBOT_SDK_ARCH=aarch64`。

使用 `python3 -m pip install .` 从源码安装时，会在本机编译 Python 原生扩展，因此构建机器需要 C++17 编译器和 Python 开发头文件。Windows 源码构建需要安装 Microsoft C++ Build Tools。使用预构建 wheel 安装的用户不需要安装这些编译工具。

#### 构建 Wheel

为当前系统和当前 Python 解释器构建一个 wheel：

```bash
python3 scripts/build_wheels.py --out-dir wheelhouse
```

使用 `cibuildwheel` 为当前系统构建配置范围内的全部 CPython wheel：

```bash
python3.11 scripts/build_wheels.py --cibuildwheel --out-dir wheelhouse
```

运行 `cibuildwheel` 时，宿主 Python 解释器需要为 3.11 或更新版本。

在 Linux 上，可以用一条命令完成环境准备和 release wheel 构建：

```bash
./scripts/build_linux_wheels.sh
```

该命令会使用 `uv` 创建或复用基于 Python 3.11 且包含 `pip` 的
`.venv-cibw-linux`，安装或升级 `cibuildwheel>=4.3.1,<5`，并将 wheel 输出到
`wheelhouse`。如需更改输出目录，可将目录路径作为第一个参数传入。

在 Windows 上，可使用对应的 PowerShell 脚本：

```powershell
.\scripts\build_windows_wheels.ps1
```

该脚本会使用 `uv` 创建或复用基于 Python 3.11 的 `.venv-cibw-win`，并将
wheel 输出到 `wheelhouse`。如需更改输出目录，可将目录路径作为第一个位置参数传入：

```powershell
.\scripts\build_windows_wheels.ps1 dist\wheels
```

如需在本次构建中忽略代理环境变量和 Windows 系统代理，可使用
`-DisableProxy`；脚本退出时会恢复原来的代理配置：

```powershell
.\scripts\build_windows_wheels.ps1 -DisableProxy
```

在本地 macOS 上，`cibuildwheel` 只会使用 python.org 安装包提供的 CPython
Framework。构建脚本会自动跳过本机未安装的 CPython 版本。

从本地 wheelhouse 安装：

```bash
pip3 install --no-index --find-links wheelhouse mirrorme-robot-sdk
```

如果 pip 版本过旧，无法识别较新的 wheel 平台标签，安装时可能出现下面的报错：

```text
Looking in links: wheelhouse
ERROR: Could not find a version that satisfies the requirement mirrorme-robot-sdk (from versions: none)
ERROR: No matching distribution found for mirrorme-robot-sdk
```

遇到这个报错时，先升级 pip，然后重新执行安装命令：

```bash
pip3 install --upgrade pip
```

安装完成后，可以用下面的命令验证导入：

```bash
python3 -c "import mirrorme_robot_sdk; print('ok')"
```

安装完成后可在 Python 中使用和 C++ SDK 对应的三类对象：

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

Python 1.0.10 新增 `MotionLevelControl.setChargingSitDown() -> bool` 和
`MotionState.ChargingSitDown = 24`。更新原生 SDK 头文件、动态库不会自动重建已安装的
Python 扩展，需要执行 `python3 -m pip install --upgrade --force-reinstall .` 重新安装，
或安装 1.0.10 wheel。状态读取仍返回整数或 `None`，可直接与枚举比较。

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

Python 1.0.11 新增 `MotionLevelControl.setTumbler() -> bool` 和
`MotionGait.Tumbler = 11`，用于 BPX/BPX-Pro 在趴下状态（`MotionState.LyingDown`）
下请求倒地爬起：

```python
# motion 是已连接的 MotionLevelControl；机器人处于趴下状态。
sent = motion.setTumbler()
print("recovery request sent:", sent)
# 在后续控制循环中轮询反馈。
if motion.getCurrentGait() == mirrorme_robot_sdk.MotionGait.Tumbler:
    print("self-righting in progress")
```

使用配套固件时，可通过 `MotionLevelControl.setCarryMode(enabled: bool) -> bool` 在 BPX、BPX-Pro、
BPW 和 BPW-Auto 上开启或关闭搬运模式。通过 `MotionState.JointLocking = 8` 确认已锁定。

```python
# 开启搬运模式（关节锁定）。
if motion.setCarryMode(True):
    # 轮询反馈，确认进入 JointLocking（8）。
    if motion.getCurrentMotionState() == mirrorme_robot_sdk.MotionState.JointLocking:
        print("carry mode active")

# 关闭搬运模式，回到 LyingDown（0）。
motion.setCarryMode(False)
```

Python 方法名与 C++ SDK 保持一致。读取类接口成功时返回
`list`、`dict`、`int` 或 `float`，暂未收到有效数据时返回 `None`。`getLegOdom()` 返回包含 `velocity_body`、`position`、`orientation`、`angular_velocity` 四个列表字段的 dict。完整关节指令的每组数据都按当前轴数填写。以下示例适用于已连接且处于 Developing 状态的客户端。

```python
count = joint.getJointCount()
if count and joint.setZeroJointCommand():
    zeros = [0.0] * count
    joint.setJointCommand(zeros, zeros, zeros, zeros, zeros)
```

示例文件：
`example/request_robot_state_example.py`、
`example/motion_level_control_example.py`、
`example/joint_level_control_example.py`

## 运行说明

SDK 通过网络与 BPX 实现通讯。请根据「网络连接与 IP」选用正确的机器人 IP；若与 `DEFAULT_SERVER_IP` 不同，请在连接前通过 `setRobotIp` 进行设置。运行程序前，建议先在开发主机上 `ping` 该 IP，确认网络连通后再调用 `connect()`。

### Server/client 示例

`motion_level_control_server_example` 持有 SDK 连接，client 通过文本命令控制服务端。C++ 和 Python 客户端、服务端可以交叉使用。先启动一个服务端，再在另一终端运行客户端：

```bash
# C++（在仓库根目录运行）
./build/motion_level_control_server_example --robot-ip 192.168.1.143
./build/motion_level_control_client_example status
./build/motion_level_control_client_example wifi

# Python（先安装 Python SDK；与上述 C++ 服务端二选一）
python3 example/motion_level_control_server_example.py --robot-ip 192.168.1.143
python3 example/motion_level_control_client_example.py status
python3 example/motion_level_control_client_example.py wifi
```

服务端默认监听 `127.0.0.1:50051`。跨机器使用时，服务端通过 `--listen-ip` 指定监听地址，客户端通过 `--server-ip` 指定服务端地址；端口分别使用 `--listen-port` 和 `--server-port`。该示例没有认证，仅适用于可信网络。一个服务端依次处理客户端连接；客户端不带命令时进入交互模式。

`wifi` 单独查询机器人 `wlan0`，返回连接状态、SSID、IPv4、信号质量、RSSI（dBm）和时间信息。`sample_time_local` 由服务端将 `unix_timestamp_ms` 转换为服务端电脑所在时区的时间，包含毫秒和 UTC 偏移量。暂时无快照时返回 `OK wifi=<unavailable>`。

`status` 返回连接状态、SN、机型、ControlMode、当前/上一运动状态、步态、最大速度以及电池和充电状态；暂不可用的字段显示 `<unavailable>`。服务端每秒打印带本机毫秒时间戳的状态，`battery_level`、`battery_current`、`charger_in1`、`charger_in2` 和 `hard_estop` 位于同一行。

示例命令现为 `gait run`，调用 `setRunning()` / `MotionGait.Running = 8`；
`gait running` 不再接受，BPW 仍不支持 `run`。使用新命令须更新并重启 server；SDK API 和枚举名不变。

已有原生 BPX-Pro 慢跑步态也同步提供 Python `setTrotRun()` / `MotionGait.TrotRun = 15`
及示例命令 `gait trotrun`，速度上限为 `[2.5, 0.5, 2.0]`。

步态命令中，BPW 和 BPW-Auto 仅支持 `gait walk`。不支持的动作返回错误。

支持 `status`、`wifi`、`zero`、`stand`、`stand-spin`、`tumbler`、`sit`、`charging-sit`、`carry on|off`、`damping`、`stop`、`velocity X Y YAW`、`velocity-control on|off` 和 `gait NAME`；`jump up|front|back|left|right` 分别对应向上、向前、向后、向左、向右跳跃（BPX）。实际可用动作以机型支持为准。客户端 `-h`/`--help` 可在不连接服务端时查看完整命令；连接后输入 `help` 可查看命令及全部步态、跳跃选项，`quit`（或 `shutdown`）关闭服务端。客户端显示的 `OK` 表示命令已被服务端处理，不表示机器人已完成动作。
`velocity-control on` 每次都向机器人申请 `Navigator`，即使当前已显示为 `Navigator`，也要等机器人确认后才返回 `OK`。每次申请成功后请发送一条新的 `velocity` 命令。`velocity` 仅在机器人上报 `Navigator` 时发送绝对速度值。无法上报速度控制来源的旧固件不支持这些命令。`velocity-control off` 选择 `RemoteControl`。`stop` 先发送零速，再选择 `RemoteControl`。

`stand-spin` 异步执行起立并原地转圈的组合动作：等待新的 `Motion` 与 `Walk` 反馈，以 `1.0 rad/s` 偏航 3 秒，随后零速并保持站立。执行期间拒绝其他运动命令，仍可查询 `status` 和 `wifi`，并可用 `stop` 中止。机器人确认 `Navigator` 后才开始动作，结束后恢复 `RemoteControl`。起立与 Walk 确认各最多等待 10 秒；连接丢失或运动反馈停更 1 秒会停止组合动作，并由服务端记录日志。

```bash
./build/motion_level_control_client_example stand-spin
python3 example/motion_level_control_client_example.py stand-spin
```

两种服务端的 `charging-sit` 命令均调用 `setChargingSitDown()`。执行中查询 `status`
可见 `motion_state=24(ChargingSitDown)`；退出到阻尼后可见
`last_motion_state=24(ChargingSitDown)`。

```bash
./build/motion_level_control_client_example charging-sit
./build/motion_level_control_client_example status
python3 example/motion_level_control_client_example.py charging-sit
python3 example/motion_level_control_client_example.py status
```

两种服务端的 `tumbler` 命令均调用 `setTumbler()`。在机器人趴下时发送；恢复过程中
查询 `status` 可见 `gait=11(Tumbler)`。

两种服务端的 `carry on` 和 `carry off` 命令分别调用 `setCarryMode(true)` 和 `setCarryMode(false)`（支持 BPX、BPX-Pro、BPW 和 BPW-Auto，需要配套固件）。锁定期间查询 `status` 可见 `motion_state=8(JointLocking)`；解除回到趴下待机后可见 `last_motion_state=8(JointLocking)`。

```bash
./build/motion_level_control_client_example carry on
./build/motion_level_control_client_example status
./build/motion_level_control_client_example carry off
python3 example/motion_level_control_client_example.py carry on
python3 example/motion_level_control_client_example.py status
python3 example/motion_level_control_client_example.py carry off
```

## 许可证

MirrorMe Robot SDK 使用 Apache License 2.0。该许可证覆盖本仓库发布的源码、头文件、
示例、Python 绑定、预编译 MirrorMe Robot SDK 原生库和 wheel。详情见 [LICENSE](LICENSE)、
[NOTICE](NOTICE) 和 [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md)。
