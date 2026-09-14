"""List serial ports, read Robotiq status, or run keyboard actuation."""

from __future__ import annotations

import argparse
import json
import sys
from collections.abc import Sequence

from robot_hardware.robotiq.gripper import RobotiqConfig, connected_gripper
from robot_hardware.robotiq.keyboard import KeyboardSettings, run_session


def _unit(text: str) -> int:
    value = int(text)
    if not 0 <= value <= 255:
        raise argparse.ArgumentTypeError("expected an integer from 0 to 255")
    return value


def _step(text: str) -> int:
    value = int(text)
    if not 1 <= value <= 255:
        raise argparse.ArgumentTypeError("expected an integer from 1 to 255")
    return value


def _add_endpoint(parser: argparse.ArgumentParser) -> None:
    endpoint = parser.add_mutually_exclusive_group(required=True)
    endpoint.add_argument("--config", help="TOML file containing a [robotiq] table")
    endpoint.add_argument("--port", help="Explicit serial device path")


def _config_from_args(args: argparse.Namespace) -> RobotiqConfig:
    return RobotiqConfig.from_toml(args.config) if args.config else RobotiqConfig(port=args.port)


def main(argv: Sequence[str] | None = None) -> int:
    """Run a hardware command and return zero on success."""
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    commands.add_parser("ports", help="List serial metadata without opening ports")
    status = commands.add_parser("status", help="Connect and read status without activation")
    _add_endpoint(status)
    keyboard_cmd = commands.add_parser(
        "keyboard",
        help="Activate and drive the gripper from the terminal",
    )
    _add_endpoint(keyboard_cmd)
    keyboard_cmd.add_argument("--open-position", type=_unit, default=0, help="Open target, 0..255")
    keyboard_cmd.add_argument("--open-speed", type=_unit, default=128, help="Open speed, 0..255")
    keyboard_cmd.add_argument("--open-force", type=_unit, default=128, help="Open force, 0..255")
    keyboard_cmd.add_argument(
        "--close-position", type=_unit, default=255, help="Close target, 0..255"
    )
    keyboard_cmd.add_argument("--close-speed", type=_unit, default=128, help="Close speed, 0..255")
    keyboard_cmd.add_argument("--close-force", type=_unit, default=128, help="Close force, 0..255")
    keyboard_cmd.add_argument(
        "--speed", type=_unit, default=128, help="Speed for arrow steps, 0..255"
    )
    keyboard_cmd.add_argument("--force", type=_unit, default=128, help="Initial live force, 0..255")
    keyboard_cmd.add_argument(
        "--step", type=_step, default=8, dest="position_step", help="Position step, 1..255"
    )
    keyboard_cmd.add_argument("--force-step", type=_step, default=16, help="Force step, 1..255")
    args = parser.parse_args(argv)

    try:
        if args.command == "ports":
            from serial.tools import list_ports

            fields = (
                "device",
                "description",
                "hwid",
                "manufacturer",
                "product",
                "serial_number",
                "vid",
                "pid",
                "location",
                "interface",
            )
            result = [
                {field: getattr(port, field, None) for field in fields}
                for port in list_ports.comports()
            ]
            print(json.dumps(result, indent=2, allow_nan=False))
        elif args.command == "status":
            config = _config_from_args(args)
            with connected_gripper(config) as gripper:
                snapshot = gripper.status(refreshStatus=True)
                result = {
                    key: float(value) if key == "time" else int(value)
                    for key, value in snapshot.items()
                }
            print(json.dumps(result, indent=2, allow_nan=False))
        else:
            settings = KeyboardSettings(
                open_position=args.open_position,
                open_speed=args.open_speed,
                open_force=args.open_force,
                close_position=args.close_position,
                close_speed=args.close_speed,
                close_force=args.close_force,
                speed=args.speed,
                force=args.force,
                position_step=args.position_step,
                force_step=args.force_step,
            )
            with connected_gripper(_config_from_args(args)) as gripper:
                run_session(gripper, settings)
    except Exception as exc:
        # The SDK can raise built-in errors for malformed Modbus responses.
        print(f"{type(exc).__name__}: {exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
