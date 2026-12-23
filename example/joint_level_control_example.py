import math
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import mirrorme_robot_sdk
from example_options import parse_options
from example_feedback import format_power_state, format_control_mode, print_identity_availability


def print_version():
    print(f"mirrorme_robot_sdk version={getattr(mirrorme_robot_sdk, '__version__', 'unknown')}")


def print_robot_version(joint_level_control):
    robot_version = joint_level_control.getRobotVersion()
    if robot_version is None:
        print("robot version: unknown (not supported by robot)")
        return

    major, minor, patch, commit, build_date, build_time = robot_version
    print(
        f"robot version (queried on connect): "
        f"{major}.{minor}.{patch} "
        f"commit=0x{commit:x} "
        f"build={build_date}T{build_time:06d}"
    )


def format_values(values, count=6):
    return ", ".join(f"{values[i]:.3f}" for i in range(count))


def print_robot_status(joint_level_control):
    current_state = joint_level_control.getCurrentMotionState()
    current_gait = joint_level_control.getCurrentGait()
    joint_timestamp = joint_level_control.getJointStateTimestampHighRate()
    joint_seq = joint_level_control.getJointStateSeqHighRate()
    rpy = joint_level_control.getImuRpyHighRate()
    joint_pos = joint_level_control.getJointPositionHighRate()
    joint_vel = joint_level_control.getJointVelocityHighRate()
    joint_tau = joint_level_control.getJointTorqueHighRate()

    parts = ["[state]", f"control_mode={format_control_mode(joint_level_control)} {format_power_state(joint_level_control)}"]
    if current_state is not None and current_gait is not None:
        parts.append(f"motion={current_state} gait={current_gait}")
    if joint_timestamp is not None and joint_seq is not None:
        parts.append(f"high_rate_seq={joint_seq} high_rate_t={joint_timestamp:.3f}")
    if rpy is not None:
        parts.append(f"rpy=({rpy[0]:.3f}, {rpy[1]:.3f}, {rpy[2]:.3f})")
    if joint_pos is not None and joint_vel is not None and joint_tau is not None:
        parts.append(f"q[0..5]=({format_values(joint_pos)})")
        parts.append(f"dq[0..5]=({format_values(joint_vel)})")
        parts.append(f"tau[0..5]=({format_values(joint_tau)})")

    print(" ".join(parts))


def make_leg_target(abad, hip, knee):
    target = [0.0] * mirrorme_robot_sdk.JOINT_COUNT
    for leg in range(4):
        target[3 * leg + 0] = abad
        target[3 * leg + 1] = hip
        target[3 * leg + 2] = knee
    return target


def send_position_command(joint_level_control, pos):
    return joint_level_control.setJointPosition(pos)


def run_hold_stage(joint_level_control, hold_pos, duration, next_status_print):
    status_print_period = 0.2
    start = time.monotonic()

    while time.monotonic() - start < duration:
        if not send_position_command(joint_level_control, hold_pos):
            raise RuntimeError("failed to send hold joint command")

        now = time.monotonic()
        if now >= next_status_print:
            print_robot_status(joint_level_control)
            next_status_print = now + status_print_period

        time.sleep(0.01)

    return next_status_print


def run_move_stage(joint_level_control, start_pos, target_pos, duration, next_status_print):
    status_print_period = 0.2
    start = time.monotonic()
    cmd_pos = [0.0] * mirrorme_robot_sdk.JOINT_COUNT

    while True:
        elapsed = time.monotonic() - start
        alpha = min(elapsed / duration, 1.0)

        for i in range(mirrorme_robot_sdk.JOINT_COUNT):
            cmd_pos[i] = start_pos[i] + alpha * (target_pos[i] - start_pos[i])

        if not send_position_command(joint_level_control, cmd_pos):
            raise RuntimeError("failed to send moving joint command")

        now = time.monotonic()
        if now >= next_status_print:
            print_robot_status(joint_level_control)
            next_status_print = now + status_print_period

        if alpha >= 1.0:
            break

        time.sleep(0.01)

    return next_status_print


def run_bpw_stand(robot, hold_seconds):
    # Each phase uses complete FL, FR, HL, HR frames. Wheels have velocity damping only.
    kp = [150., 150., 150., 0.] * 4
    kd = [2.5, 2.5, 2.5, 1.] * 4
    zero = [0.] * 16
    # BPW has two 0.225 m links and a nominal standing hip-to-wheel height of 0.36 m.
    hip = math.acos(0.36 / (2 * 0.225))
    stand = [q for sign in (1, 1, -1, -1) for q in (0., sign * hip, -2 * sign * hip, 0.)]

    rise_seconds = 3.0
    lower_seconds = 3.0
    lower_start = rise_seconds + hold_seconds
    lower_end = lower_start + lower_seconds
    settle_end = lower_end + 0.5
    start = time.monotonic()
    folded = []
    while True:
        frame = robot.getJointStates()
        rpy = robot.getImuRpy()
        if (not robot.isConnected() or robot.getCurrentMotionState() != mirrorme_robot_sdk.MotionState.Developing
                or not frame or frame['age_ms'] > 100 or len(frame['joints']) != 16
                or not rpy or not all(math.isfinite(a) and abs(a) < 0.6 for a in rpy[:2])):
            raise RuntimeError("BPW lost joint control, fresh feedback or upright attitude")
        measured = []
        for i, joint in enumerate(frame['joints']):
            q = joint['position']
            if joint['joint_id'] != i or q is None or not math.isfinite(q):
                raise RuntimeError("Invalid BPW joint feedback")
            measured.append(q)
        if not folded:
            for i, q in enumerate(measured):
                if i % 4 == 2 and not 1.9 < (-q if i < 8 else q) < 2.88:
                    raise RuntimeError("Start the BPW stand demo in its folded resting pose")
                # Measured crouch angles can sit just outside the permitted target range.
                limit = (0.6108, 2.6354, 2.7314, 0.)[i % 4]
                folded.append(max(-limit, min(limit, q)))
            print(f"BPW: standing up, holding for {hold_seconds:g} s, then lowering", flush=True)

        elapsed = time.monotonic() - start
        phase = max(0., min(elapsed / rise_seconds, 1., (lower_end - elapsed) / lower_seconds))
        blend = phase * phase * (3. - 2. * phase)
        target = [q + blend * (goal - q) for q, goal in zip(folded, stand)]
        error = max(abs(target[i] - measured[i]) for i in range(16) if i % 4 != 3)
        settled = rise_seconds + 1.0 <= elapsed <= lower_start or elapsed >= settle_end
        if error > (0.2 if settled else 0.45):
            raise RuntimeError("BPW legs did not track the requested pose")
        if not robot.setJointCommand(kp, target, kd, zero, zero):
            raise RuntimeError("Failed to send BPW joint frame")
        if elapsed >= settle_end:
            break
        time.sleep(0.01)
    if not robot.setZeroJointCommand():
        raise RuntimeError("Failed to release BPW joint control")


def main():
    options = parse_options(True)

    print_version()

    joint_level_control = mirrorme_robot_sdk.JointLevelControl()

    # Set the robot address.
    joint_level_control.setRobotIp(options.robot_ip)

    # Set the local state receiving port.
    joint_level_control.setRobotStateUploadPort(options.robot_state_port)
    joint_level_control.setJointStateUploadPort(options.joint_state_port)

    # Use 0 to let the system choose the local connection port automatically.
    joint_level_control.setTcpLocalPort(options.tcp_local_port)

    # Set the requested robot state upload rate.
    joint_level_control.setRobotStateUploadRate(options.state_rate_hz)

    print(
        f"robot_ip={options.robot_ip} "
        f"state_port={options.robot_state_port} "
        f"joint_state_port={options.joint_state_port} "
        f"tcp_local_port={options.tcp_local_port} "
        f"state_rate={options.state_rate_hz}"
    )

    if not joint_level_control.connect():
        raise RuntimeError("failed to start joint control")

    try:
        print_robot_version(joint_level_control)
        print_identity_availability(joint_level_control)

        print("waiting for TCP control connection...")
        deadline = time.monotonic() + 5
        while not joint_level_control.isConnected():
            if time.monotonic() >= deadline:
                raise RuntimeError("Joint control connection timed out")
            time.sleep(0.01)

        if not joint_level_control.recoverJointControl():
            raise RuntimeError(
                "Could not establish the joint control zero baseline. "
                "If the charger is connected, unplug it, wait for Idle, and rerun this example."
            )
        if joint_level_control.getRobotModel() == mirrorme_robot_sdk.RobotModel.BPW:
            hold_seconds = 2.0 if options.hold_seconds is None else options.hold_seconds
            run_bpw_stand(joint_level_control, hold_seconds)
            return
        init_pos = None
        print("waiting for initial high-rate joint position...")
        while init_pos is None:
            init_pos = joint_level_control.getJointPositionHighRate()
            if init_pos is None:
                time.sleep(0.001)

        first_target_pos = make_leg_target(0.0, 0.8, -1.8)
        second_target_pos = make_leg_target(0.0, 1.2, -2.7)

        kp = [100.0] * mirrorme_robot_sdk.JOINT_COUNT
        kd = [2.0] * mirrorme_robot_sdk.JOINT_COUNT
        vel = [0.0] * mirrorme_robot_sdk.JOINT_COUNT
        tff = [0.0] * mirrorme_robot_sdk.JOINT_COUNT
        initial_command_deadline = time.monotonic() + 1.0
        while not joint_level_control.setJointCommand(kp, init_pos, kd, vel, tff):
            if time.monotonic() >= initial_command_deadline:
                raise RuntimeError("failed to set initial joint gains")
            time.sleep(0.001)

        next_status_print = time.monotonic()
        hold_duration = 1.0
        first_target_hold_duration = hold_duration if options.hold_seconds is None else options.hold_seconds
        move_duration = 2.0

        print("hold current joint position for 1s")
        next_status_print = run_hold_stage(
            joint_level_control,
            init_pos,
            hold_duration,
            next_status_print,
        )

        print("move to first target position in 2s")
        next_status_print = run_move_stage(
            joint_level_control,
            init_pos,
            first_target_pos,
            move_duration,
            next_status_print,
        )

        print(f"hold first target position for {first_target_hold_duration:g} s")
        next_status_print = run_hold_stage(
            joint_level_control,
            first_target_pos,
            first_target_hold_duration,
            next_status_print,
        )

        print("move every leg to (0, 1.2, -2.7) in 2s")
        next_status_print = run_move_stage(
            joint_level_control,
            first_target_pos,
            second_target_pos,
            move_duration,
            next_status_print,
        )

        print("hold final target position for 1s")
        run_hold_stage(
            joint_level_control,
            second_target_pos,
            hold_duration,
            next_status_print,
        )

        joint_level_control.setZeroJointCommand()
    finally:
        joint_level_control.disconnect()


if __name__ == "__main__":
    main()
