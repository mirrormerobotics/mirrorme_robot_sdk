"""Formatting shared by the robot state and control examples."""
import json
from datetime import datetime, timezone

import mirrorme_robot_sdk


def is_bpw_model(model):
    return model in (mirrorme_robot_sdk.RobotModel.BPW, mirrorme_robot_sdk.RobotModel.BPWAuto)


def is_known_model(model):
    return model in (mirrorme_robot_sdk.RobotModel.BPX, mirrorme_robot_sdk.RobotModel.BPXPro) or is_bpw_model(model)


def model_name(model):
    return {
        mirrorme_robot_sdk.RobotModel.BPX: "BPX",
        mirrorme_robot_sdk.RobotModel.BPXPro: "BPX-Pro",
        mirrorme_robot_sdk.RobotModel.BPW: "BPW",
        mirrorme_robot_sdk.RobotModel.BPWAuto: "BPW-Auto",
    }.get(model, "Unknown")


def print_identity_availability(robot, show_identity=False):
    sn = robot.getRobotSerialNumber()
    model = robot.getRobotModel()
    if show_identity:
        sn_text = "<unavailable>" if sn is None else sn or "<empty>"
        model_text = "<unavailable>"
        if model is not None:
            model_text = f"{model_name(model)} ({model})"
        print(f"robot identity: serial_number={sn_text} model={model_text}", flush=True)
    elif sn is None or model is None:
        print("robot identity: <unavailable>", flush=True)
    if is_bpw_model(model):
        print(f"{model_name(model)}: basic state and motion (walk) supported; "
              "fixed 12-joint state/temperature, leg odometry and 12-axis high-rate feedback unsupported; dynamic joint state/temperature feedback is negotiated automatically.", flush=True)


def format_control_mode(robot):
    mode = robot.getControlMode()
    if mode is None:
        return "<unavailable>"
    return f"{mirrorme_robot_sdk.ControlMode(mode).name} ({mode})"


def format_wifi_sample_time(unix_ms):
    if unix_ms is None:
        return "<unavailable>"
    seconds, milliseconds = divmod(unix_ms, 1000)
    try:
        local = datetime.fromtimestamp(seconds, timezone.utc).astimezone()
    except (OverflowError, OSError, ValueError):
        return "<unavailable>"
    return f'"{local:%Y-%m-%d %H:%M:%S}.{milliseconds:03d} {local:%z}"'


def format_wifi_status(robot):
    wifi = robot.getWifiStatus()
    if wifi is None:
        return "wifi=<unavailable>"
    connected = format_optional(wifi["connected"]).lower()
    quality = wifi["signal_quality"]
    signal = f"{quality}%" if quality is not None else "<unavailable>"
    rssi = wifi["rssi_dbm"]
    strength = f"{rssi} dBm" if rssi is not None else "<unavailable>"
    name = wifi["ssid"]
    if name is not None:
        name = "".join("?" if ord(ch) < 32 or ord(ch) == 127 else ch for ch in name)
        name = json.dumps(name, ensure_ascii=False)
    return (f"wifi_connected={connected} signal_quality={signal} rssi={strength} "
            f"monotonic_timestamp_ms={wifi['monotonic_timestamp_ms']} age_ms={wifi['age_ms']} "
            f"unix_timestamp_ms={format_optional(wifi['unix_timestamp_ms'])} "
            f"sample_time_local={format_wifi_sample_time(wifi['unix_timestamp_ms'])} "
            f"ipv4_address={format_optional(wifi['ipv4_address'])} ssid={format_optional(name)}")


def format_joint_count(robot):
    snapshot = robot.getJointStates()
    if snapshot is None:
        snapshot = robot.getJointTemperatures()
    return str(len(snapshot['joints'])) if snapshot is not None else "unknown"


def format_number(value):
    return "<unavailable>" if value is None else f"{value:.6g}"


def format_optional(value):
    return "<unavailable>" if value is None else str(value)


def format_tuple(values):
    if values is None:
        return "<unavailable>"
    return "(" + ", ".join(format_number(value) for value in values) + ")"


def print_joint_list(name, values):
    if values is None:
        print(f"  {name}=<unavailable>")
        return
    print(f"  {name} count={len(values)} values=[" +
          ", ".join(format_number(value) for value in values) + "]")


def print_joint_states(robot):
    snapshot = robot.getJointStates()
    if snapshot is None:
        print("  joint_states=<unavailable>")
        return
    print(f"  joint_states count={len(snapshot['joints'])} "
          f"timestamp_ms={snapshot['timestamp_ms']} age_ms={snapshot['age_ms']} "
          f"sequence={snapshot['sequence']} topology_revision={snapshot['topology_revision']}")
    for joint in snapshot['joints']:
        values = {name: format_number(joint[name])
                  for name in ('position', 'velocity', 'torque')}
        print(f"    joint_id={joint['joint_id']} position={values['position']} "
              f"velocity={values['velocity']} torque={values['torque']}")


def print_joint_temperatures(robot):
    snapshot = robot.getJointTemperatures()
    if snapshot is None:
        print("  joint_temperatures=<unavailable>")
        return
    print(f"  joint_temperatures count={len(snapshot['joints'])} "
          f"timestamp_ms={snapshot['timestamp_ms']} age_ms={snapshot['age_ms']} "
          f"sequence={snapshot['sequence']} topology_revision={snapshot['topology_revision']}")
    for joint in snapshot['joints']:
        motor, driver = joint['motor_celsius'], joint['driver_celsius']
        print(f"    joint_id={joint['joint_id']} "
              f"motor_celsius={format_number(motor)} "
              f"driver_celsius={format_number(driver)}")


def print_fault_details(robot):
    faults = robot.getFaultState()
    if faults is None:
        print("  fault_details=<unavailable>")
        return
    print(f"  fault_details count={faults['entry_count']} "
          f"truncated={str(bool(faults['truncated'])).lower()}")
    for index, fault in enumerate(faults['entries']):
        print(f"    fault index={index} code=0x{fault['code']:x} "
              f"occurred_t_ms={fault['occurred_t_ms']}")


def format_power_state(robot):
    level = robot.getBatteryLevel()
    current = robot.getBatteryCurrent()
    in1 = robot.getChargerIn1()
    in2 = robot.getChargerIn2()
    estop = robot.getHardEstop()
    faults = robot.getFaultState()
    level_text = f"{level}%" if level is not None else "<unavailable>"
    current_text = f"{current:.3f}" if current is not None else "<unavailable>"
    if faults is None:
        fault_text = "<unavailable>"
    else:
        fault_text = f"{faults['entry_count']}{'+' if faults['truncated'] else ''}"
        if faults["entries"]:
            fault_text += f" top=0x{faults['entries'][0]['code']:x}"
    return (f"battery_level={level_text} battery_current={current_text} "
            f"charger_in1={in1 if in1 is not None else '<unavailable>'} "
            f"charger_in2={in2 if in2 is not None else '<unavailable>'} "
            f"hard_estop={estop if estop is not None else '<unavailable>'} "
            f"faults={fault_text}")
