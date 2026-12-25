import argparse
import math
from dataclasses import dataclass
from typing import Optional

import mirrorme_robot_sdk


@dataclass
class Options:
    robot_ip: str
    robot_state_port: int
    joint_state_port: int
    tcp_local_port: int
    state_rate_hz: int
    hold_seconds: Optional[float] = None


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


def _state_rate(text):
    value = _positive_uint16(text)
    if value > 1000:
        raise argparse.ArgumentTypeError("expected a value in range 1..1000")
    return value


def _hold_seconds(text):
    try:
        if not text.isascii() or "_" in text:
            raise ValueError
        value = float(text)
    except ValueError as exc:
        raise argparse.ArgumentTypeError("expected a finite non-negative number of seconds") from exc
    if not math.isfinite(value) or value < 0:
        raise argparse.ArgumentTypeError("expected a finite non-negative number of seconds")
    return value


def parse_options(enable_joint_options=False):
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--robot-ip",
        default=mirrorme_robot_sdk.DEFAULT_SERVER_IP,
        help=f"Robot IP address (default: {mirrorme_robot_sdk.DEFAULT_SERVER_IP})",
    )
    parser.add_argument(
        "--state-port",
        "--robot-state-port",
        dest="robot_state_port",
        type=_uint16,
        default=mirrorme_robot_sdk.DEFAULT_CLIENT_ROBOT_STATE_UDP_PORT,
        help=(
            "Local UDP port for robot state "
            f"(default: {mirrorme_robot_sdk.DEFAULT_CLIENT_ROBOT_STATE_UDP_PORT})"
        ),
    )
    parser.add_argument(
        "--tcp-local-port",
        type=_uint16,
        default=0,
        help="Local TCP port, 0 for automatic selection (default: 0)",
    )
    parser.add_argument(
        "--state-rate",
        dest="state_rate_hz",
        type=_state_rate,
        default=100,
        help="Requested robot state upload rate, 1..1000 (default: 100)",
    )
    if enable_joint_options:
        parser.add_argument(
            "--joint-state-port",
            type=_uint16,
            default=mirrorme_robot_sdk.DEFAULT_CLIENT_JOINT_STATE_UDP_PORT,
            help=(
                "Local UDP port for high-rate joint state "
                f"(default: {mirrorme_robot_sdk.DEFAULT_CLIENT_JOINT_STATE_UDP_PORT})"
            ),
        )
        parser.add_argument(
            "--hold-seconds",
            type=_hold_seconds,
            help="Target pose hold duration in seconds (default: BPX/BPX-Pro 1, BPW/BPW-Auto 2)",
        )
    else:
        parser.set_defaults(
            joint_state_port=mirrorme_robot_sdk.DEFAULT_CLIENT_JOINT_STATE_UDP_PORT,
            hold_seconds=None,
        )

    args = parser.parse_args()
    return Options(
        robot_ip=args.robot_ip,
        robot_state_port=args.robot_state_port,
        joint_state_port=args.joint_state_port,
        tcp_local_port=args.tcp_local_port,
        state_rate_hz=args.state_rate_hz,
        hold_seconds=args.hold_seconds,
    )
