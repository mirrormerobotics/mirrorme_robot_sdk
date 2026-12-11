import argparse
import math
from datetime import datetime
import socket
import sys
import threading
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import mirrorme_robot_sdk
from example_feedback import format_control_mode, format_power_state, format_joint_count, print_identity_availability
from request_robot_state_example import print_robot_version


DEFAULT_LISTEN_PORT = 50051


def _uint16(text):
    try:
        value = int(text, 10)
    except ValueError as exc:
        raise argparse.ArgumentTypeError("expected an integer") from exc
    if value < 0 or value > 65535:
        raise argparse.ArgumentTypeError("expected a value in range 0..65535")
    return value


def _positive_uint16(text):
    value = _uint16(text)
    if value == 0:
        raise argparse.ArgumentTypeError("expected a value in range 1..65535")
    return value


def parse_args():
    parser = argparse.ArgumentParser(
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=(
            "Commands: zero, stand, stand-spin, tumbler, sit, charging-sit, carry on|off, damping, stop, status,\n"
            "          velocity X Y YAW (requires Navigator), velocity-control on|off,\n"
            "          gait walk|rough|trotrun|run|bipedal|inv_bipedal|pronk|pace|bound|left_flip|right_flip,\n"
            "          jump up|front|back|left|right, quit"
        ),
    )
    parser.add_argument("--robot-ip", default=mirrorme_robot_sdk.DEFAULT_SERVER_IP)
    parser.add_argument(
        "--state-port",
        "--robot-state-port",
        dest="robot_state_port",
        type=_uint16,
        default=mirrorme_robot_sdk.DEFAULT_CLIENT_ROBOT_STATE_UDP_PORT,
    )
    parser.add_argument("--tcp-local-port", type=_uint16, default=0)
    parser.add_argument("--state-rate", dest="state_rate_hz", type=_positive_uint16, default=100)
    parser.add_argument("--listen-ip", default="127.0.0.1")
    parser.add_argument("--listen-port", type=_positive_uint16, default=DEFAULT_LISTEN_PORT)
    return parser.parse_args()


def motion_state_name(value):
    try:
        return mirrorme_robot_sdk.MotionState(value).name
    except ValueError:
        return "Unknown"


def motion_gait_name(value):
    try:
        return mirrorme_robot_sdk.MotionGait(value).name
    except ValueError:
        return "Unknown"


def status_line(motion):
    state = motion.getCurrentMotionState()
    last_state = motion.getLastMotionState()
    gait = motion.getCurrentGait()
    velocity = motion.getMaxVelocity()
    sn = motion.getRobotSerialNumber()
    model = motion.getRobotModel()
    model_name = {0: "Unknown", 1: "BPX", 2: "BPX-Pro", 3: "BPW"}.get(model, "Unknown")
    return (
        f"OK connected={int(motion.isConnected())} "
        f"SN={sn if sn is not None else '<unavailable>'} "
        f"model={model_name if model is not None else '<unavailable>'} "
        f"control_mode={format_control_mode(motion)} "
        f"motion_state={str(state) + '(' + motion_state_name(state) + ')' if state is not None else '<unavailable>'} "
        f"last_motion_state={str(last_state) + '(' + motion_state_name(last_state) + ')' if last_state is not None else '<unavailable>'} "
        f"gait={str(gait) + '(' + motion_gait_name(gait) + ')' if gait is not None else '<unavailable>'} "
        f"max_vel={velocity if velocity is not None else '<unavailable>'} "
        f"joint_count={format_joint_count(motion)} "
        f"{format_power_state(motion)}"
    )


def print_telemetry_loop(motion, sdk_lock, stop_event):
    while not stop_event.is_set():
        with sdk_lock:
            state = status_line(motion)[3:]
        timestamp = datetime.now().isoformat(sep=" ", timespec="milliseconds")
        print(f"robot state: {timestamp} {state}", flush=True)
        stop_event.wait(1.0)


class StandSpinAction:
    def __init__(self, motion, sdk_lock):
        self.motion = motion
        self.sdk_lock = sdk_lock
        self.worker = None
        self.active = threading.Event()
        self.cancel_requested = threading.Event()

    def start(self):
        if self.active.is_set():
            return "stand-spin already in progress"
        if not self.motion.isConnected():
            return "stand-spin requires an active robot connection"
        if self.motion.getRobotModel() not in (
                mirrorme_robot_sdk.RobotModel.BPX,
                mirrorme_robot_sdk.RobotModel.BPXPro,
                mirrorme_robot_sdk.RobotModel.BPW):
            return "stand-spin requires an identified robot model"
        if (self.motion.getMotionStateTimestamp() is None or
                self.motion.getCurrentMotionState() is None or
                self.motion.getCurrentGait() is None):
            return "stand-spin requires motion state and gait feedback"
        if self.worker is not None:
            self.worker.join()
        self.cancel_requested.clear()
        self.active.set()
        self.worker = threading.Thread(target=self.run, name="stand-spin", daemon=True)
        self.worker.start()
        return None

    def cancel(self):
        self.cancel_requested.set()

    def finish(self):
        self.cancel()
        if self.worker is not None:
            self.worker.join()

    def run(self):
        phase = "stand-up"
        phase_started = time.monotonic()
        last_feedback_change = phase_started
        last_timestamp = None
        phase_baseline = None
        phase_command_sent = False
        yaw_started = None
        velocity_phase = False
        navigator_selected = False
        completed = False
        failure = None

        while not self.cancel_requested.is_set():
            with self.sdk_lock:
                now = time.monotonic()
                if not self.motion.isConnected():
                    failure = "connection lost"
                    break
                timestamp = self.motion.getMotionStateTimestamp()
                state = self.motion.getCurrentMotionState()
                gait = self.motion.getCurrentGait()
                if timestamp is None or state is None or gait is None:
                    failure = "motion feedback unavailable"
                    break
                if last_timestamp is None:
                    last_timestamp = timestamp
                    phase_baseline = timestamp
                    result = self.motion.setControlMode(mirrorme_robot_sdk.ControlMode.Navigator)
                    if result == mirrorme_robot_sdk.ControlModeSwitchResult.Success:
                        navigator_selected = True
                        print("stand-spin velocity source: Navigator", flush=True)
                    else:
                        failure = f"Navigator velocity source request failed (result={int(result)})"
                        break
                    print("stand-spin phase: stand-up", flush=True)
                motion_progressed = timestamp != last_timestamp
                if motion_progressed:
                    last_timestamp = timestamp
                    last_feedback_change = now
                if now - last_feedback_change >= 1.0:
                    failure = "motion feedback timeout"
                    break
                fresh = motion_progressed and phase_command_sent and timestamp != phase_baseline

                if phase == "stand-up":
                    if now - phase_started >= 10.0:
                        failure = "stand-up timeout"
                        break
                    if not self.motion.setStandUp():
                        failure = "failed to send stand-up command"
                        break
                    if not phase_command_sent:
                        phase_baseline = self.motion.getMotionStateTimestamp()
                        phase_command_sent = True
                    elif fresh and state == mirrorme_robot_sdk.MotionState.Motion:
                        velocity_phase = True
                        phase = "walk"
                        phase_started = now
                        phase_baseline = timestamp
                        phase_command_sent = False
                        print("stand-spin phase: walk; waiting for fresh Walk feedback", flush=True)
                elif phase == "walk":
                    if now - phase_started >= 10.0:
                        failure = "walk gait timeout"
                        break
                    self.motion.setWalk()
                    if not self.motion.setVelocity(0.0, 0.0, 0.0):
                        failure = "failed to send walk zero velocity command"
                        break
                    if not phase_command_sent:
                        phase_baseline = self.motion.getMotionStateTimestamp()
                        phase_command_sent = True
                    elif (fresh and state == mirrorme_robot_sdk.MotionState.Motion and
                          gait == mirrorme_robot_sdk.MotionGait.Walk):
                        phase = "yaw"
                        phase_started = now
                        phase_baseline = timestamp
                        phase_command_sent = False
                        print("stand-spin phase: yaw at 1.0 rad/s for 3 seconds", flush=True)
                else:
                    if yaw_started is not None and now - yaw_started >= 3.0:
                        if not self.motion.setVelocity(0.0, 0.0, 0.0):
                            failure = "failed to send zero velocity command"
                            break
                        completed = True
                        break
                    if not self.motion.setVelocity(0.0, 0.0, 1.0):
                        failure = "failed to send yaw velocity command"
                        break
                    if yaw_started is None:
                        yaw_started = now
            self.cancel_requested.wait(0.02)

        with self.sdk_lock:
            if velocity_phase and self.motion.isConnected():
                self.motion.setVelocity(0.0, 0.0, 0.0)
            if navigator_selected and self.motion.isConnected():
                result = self.motion.setControlMode(mirrorme_robot_sdk.ControlMode.RemoteControl)
                if result != mirrorme_robot_sdk.ControlModeSwitchResult.Success and failure is None:
                    failure = f"failed to restore RemoteControl velocity source (result={int(result)})"
        if failure is not None:
            print(f"stand-spin: {failure}", file=sys.stderr, flush=True)
        elif self.cancel_requested.is_set():
            print("stand-spin: stopped", flush=True)
        elif completed:
            print("stand-spin: completed; velocity zero", flush=True)
        self.active.clear()


def execute_command(motion, sdk_lock, stand_spin, line):
    words = line.strip().split()
    if not words:
        return "ERR empty command", False

    command = words[0]
    if command == "help":
        return (
            "OK commands: zero, stand, stand-spin, tumbler, sit, charging-sit, carry on|off, damping, stop, status, "
            "velocity X Y YAW (requires Navigator), velocity-control on|off, gait walk|rough|trotrun|run|bipedal|inv_bipedal|pronk|pace|bound|left_flip|right_flip, jump up|front|back|left|right, help, quit|shutdown",
            False,
        )

    if command in ("stop", "quit", "shutdown"):
        stand_spin.cancel()
    with sdk_lock:
        if stand_spin.active.is_set() and command not in ("stop", "status", "quit", "shutdown"):
            return "ERR stand-spin in progress; use stop to cancel", False
        return execute_motion_command(motion, words, stand_spin)


def select_control_mode(motion, mode):
    # Request Navigator again so the robot can check its current interlocks.
    if mode == mirrorme_robot_sdk.ControlMode.RemoteControl and motion.getControlMode() == mode:
        return mirrorme_robot_sdk.ControlModeSwitchResult.Success
    return motion.setControlMode(mode)


def velocity_source_error(mode, result):
    return f"ERR {mode.name} velocity source request failed (result={int(result)})"


def execute_motion_command(motion, words, stand_spin):
    command = words[0]
    if motion.getRobotModel() == mirrorme_robot_sdk.RobotModel.BPW and (
            command in ("zero", "tumbler", "charging-sit", "jump") or
            (command == "gait" and len(words) == 2 and words[1] not in ("walk", "rough"))):
        return "ERR unsupported on BPW: " + " ".join(words), False
    if command == "zero":
        motion.setZeroPositionsFlag()
        return "OK zero-position flag sent", False
    if command == "stand":
        return ("OK stand command sent" if motion.setStandUp() else "ERR stand command failed"), False
    if command == "stand-spin":
        if len(words) != 1:
            return "ERR usage: stand-spin", False
        error = stand_spin.start()
        return ("OK stand-spin started" if error is None else f"ERR {error}"), False
    if command == "tumbler":
        return ("OK tumbler command sent" if motion.setTumbler() else "ERR tumbler command failed"), False
    if command == "sit":
        return ("OK sit command sent" if motion.setSitDown() else "ERR sit command failed"), False
    if command == "charging-sit":
        return ("OK charging sit-down command sent" if motion.setChargingSitDown()
                else "ERR charging sit-down command failed"), False
    if command == "carry":
        if len(words) != 2 or words[1] not in ("on", "off"):
            return "ERR usage: carry on|off", False
        enabled = words[1] == "on"
        return (
            f"OK carry mode {words[1]} command sent"
            if motion.setCarryMode(enabled)
            else f"ERR carry mode {words[1]} command failed"
        ), False
    if command == "damping":
        return ("OK damping command sent" if motion.setDamping() else "ERR damping command failed"), False
    if command == "stop":
        mode = mirrorme_robot_sdk.ControlMode.RemoteControl
        sdk_inactive = motion.isConnected() and motion.getControlMode() == mode
        ok = sdk_inactive or motion.setVelocity(0.0, 0.0, 0.0)
        source_result = select_control_mode(motion, mode)
        if not ok:
            return "ERR stop command failed", False
        if source_result != mirrorme_robot_sdk.ControlModeSwitchResult.Success:
            return velocity_source_error(mode, source_result), False
        return "OK velocity stopped", False
    if command == "status":
        return status_line(motion), False
    if command == "velocity":
        if len(words) != 4:
            return "ERR usage: velocity X Y YAW", False
        try:
            x, y, yaw = (float(words[1]), float(words[2]), float(words[3]))
        except ValueError:
            return "ERR velocity values must be numbers", False
        if not all(math.isfinite(value) for value in (x, y, yaw)):
            return "ERR velocity values must be finite numbers", False
        if motion.getControlMode() != mirrorme_robot_sdk.ControlMode.Navigator:
            return "ERR velocity requires Navigator; use velocity-control on", False
        return ("OK velocity command sent" if motion.setVelocity(x, y, yaw) else "ERR velocity command failed"), False
    if command == "velocity-control":
        if len(words) != 2 or words[1] not in ("on", "off"):
            return "ERR usage: velocity-control on|off", False
        mode = (mirrorme_robot_sdk.ControlMode.Navigator if words[1] == "on"
                else mirrorme_robot_sdk.ControlMode.RemoteControl)
        source_result = select_control_mode(motion, mode)
        if source_result != mirrorme_robot_sdk.ControlModeSwitchResult.Success:
            return velocity_source_error(mode, source_result), False
        return f"OK velocity control {words[1]}", False
    if command == "jump":
        handlers = {"up": motion.setUpJump, "front": motion.setFrontJump,
                    "back": motion.setBackJump, "left": motion.setLeftJump,
                    "right": motion.setRightJump}
        if len(words) != 2 or words[1] not in handlers:
            return "ERR usage: jump up|front|back|left|right", False
        handlers[words[1]]()
        return "OK jump command sent", False
    if command == "gait":
        if len(words) != 2:
            return "ERR usage: gait NAME", False
        gait_handlers = {
            "walk": motion.setWalk,
            "rough": motion.setRough,
            "trotrun": motion.setTrotRun,
            "run": motion.setRunning,
            "bipedal": motion.setBipedal,
            "inv_bipedal": motion.setInvBipedal,
            "pronk": motion.setPronk,
            "pace": motion.setPace,
            "bound": motion.setBound,
            "left_flip": motion.setLeftFlip,
            "right_flip": motion.setRightFlip,
        }
        handler = gait_handlers.get(words[1])
        if handler is None:
            return "ERR unknown gait", False
        result = handler()
        if words[1] == "rough" and not result:
            return "ERR rough gait unsupported or not connected (BPW only)", False
        return "OK gait command sent", False
    if command in ("quit", "shutdown"):
        return "OK server shutting down", True
    return "ERR unknown command", False


def serve_client(conn, motion, sdk_lock, stand_spin):
    conn.sendall(b"OK motion-level server ready\n")
    should_stop = False
    with conn.makefile("r", encoding="utf-8", newline="\n") as reader:
        for line in reader:
            response, should_stop = execute_command(motion, sdk_lock, stand_spin, line)
            conn.sendall((response + "\n").encode("utf-8"))
            if should_stop:
                break
    return should_stop


def main():
    options = parse_args()

    print(f"mirrorme_robot_sdk version={getattr(mirrorme_robot_sdk, '__version__', 'unknown')}")
    motion = mirrorme_robot_sdk.MotionLevelControl()
    motion.setRobotIp(options.robot_ip)
    motion.setRobotStateUploadPort(options.robot_state_port)
    motion.setTcpLocalPort(options.tcp_local_port)
    motion.setRobotStateUploadRate(options.state_rate_hz)
    motion.setMotionCommandRate(50)

    print(
        f"robot_ip={options.robot_ip} "
        f"state_port={options.robot_state_port} "
        f"tcp_local_port={options.tcp_local_port} "
        f"state_rate={options.state_rate_hz}"
    )

    if not motion.connect():
        raise RuntimeError("failed to connect motion level control")

    print_robot_version(motion)
    print_identity_availability(motion)
    sdk_lock = threading.Lock()
    stand_spin = StandSpinAction(motion, sdk_lock)
    stop_event = threading.Event()
    telemetry_thread = threading.Thread(
        target=print_telemetry_loop,
        args=(motion, sdk_lock, stop_event),
        daemon=True,
    )

    try:
        print("motion level control started")
        telemetry_thread.start()
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as server:
            server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            server.bind((options.listen_ip, options.listen_port))
            server.listen(4)
            print(f"waiting for clients on {options.listen_ip}:{options.listen_port}")

            should_stop = False
            while not should_stop:
                conn, _ = server.accept()
                with conn:
                    print("client connected")
                    try:
                        should_stop = serve_client(conn, motion, sdk_lock, stand_spin)
                    except (ConnectionError, UnicodeError) as exc:
                        print(f"client disconnected: {exc}")
                    print("client disconnected")
    finally:
        stand_spin.finish()
        stop_event.set()
        if telemetry_thread.is_alive():
            telemetry_thread.join()
        with sdk_lock:
            motion.disconnect()


if __name__ == "__main__":
    main()
