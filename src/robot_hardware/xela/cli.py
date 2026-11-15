"""Read XELA taxel frames from xela_server."""

from __future__ import annotations

import argparse
import json
import math
import sys
from collections.abc import Sequence

from robot_hardware.xela.stream import XelaConfig, connected_stream, stream_frame_json


def _config_from_args(args: argparse.Namespace) -> XelaConfig:
    """Build stream settings from a TOML file or an explicit host and port."""
    if args.config:
        return XelaConfig.from_toml(args.config)
    return XelaConfig(host=args.host, port=args.port)


def main(argv: Sequence[str] | None = None) -> int:
    """Read XELA taxel snapshots and return zero on success."""
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    status = commands.add_parser("status", help="Connect and print one multi-sensor snapshot")
    stream = commands.add_parser("stream", help="Print JSON snapshots until interrupted")
    plot = commands.add_parser("plot", help="Open live taxel maps and XYZ traces")
    plot.add_argument("--fps", type=int, default=60, help="Display refresh target (1..120)")
    plot.add_argument(
        "--history", type=float, default=10.0, help="Rolling history in seconds (0..60)"
    )
    start = commands.add_parser(
        "start", help="Open the gripper, restart xela_server and check the pads read zero"
    )
    start.add_argument(
        "--no-gripper",
        action="store_true",
        help="Skip the gripper: use only when no gripper driver runs and the pads are clear",
    )
    start.add_argument("--plot", action="store_true", help="Open the live viewer afterwards")
    record = commands.add_parser("record", help="Save raw snapshots and report per-axis maxima")
    record.add_argument(
        "--output", required=True, help="New JSONL recording path (never overwritten)"
    )
    record.add_argument(
        "--duration", type=float, default=60.0, help="Seconds to record (default: 60)"
    )
    record.add_argument(
        "--sensor", type=int, help="Record only this server sensor index; default: all"
    )
    record.add_argument("--note", default="", help="Description of the manual contact trial")
    for subparser in (status, stream, plot, record, start):
        endpoint = subparser.add_mutually_exclusive_group(required=True)
        endpoint.add_argument("--config", help="TOML file containing an [xela] table")
        endpoint.add_argument("--host", help="xela_server hostname or address")
        subparser.add_argument("--port", type=int, default=5000, help="WebSocket port")
    args = parser.parse_args(argv)

    try:
        if args.command == "record":
            from robot_hardware.xela.record import record_stream

            print(
                f"Preparing {args.duration:g} s recording of "
                f"{'all sensors' if args.sensor is None else f'sensor {args.sensor}'} "
                f"to {args.output}. Ctrl-C stops and saves partial data.",
                file=sys.stderr,
                flush=True,
            )
            summary = record_stream(
                _config_from_args(args),
                args.output,
                duration_s=args.duration,
                sensor=args.sensor,
                note=args.note,
            )
            print(json.dumps(summary, indent=2, allow_nan=False))
            return (
                0
                if summary["status"] in ("complete", "interrupted") and summary["broadcasts"]
                else 1
            )
        if args.command == "start":
            from robot_hardware.xela import start as xela_start

            run_plot = None
            if args.plot:
                try:
                    from robot_hardware.xela.plot import run_plot
                except ImportError as exc:
                    raise ModuleNotFoundError(
                        "--plot needs the viewer: install it with `uv sync --all-extras`. "
                        "Nothing was started."
                    ) from exc
            config = _config_from_args(args)
            options = (
                xela_start.StartOptions.from_toml(args.config)
                if args.config
                else xela_start.StartOptions()
            )
            code = xela_start.start_sensors(
                link_is_up=xela_start.can_link_is_up,
                gripper=None
                if args.no_gripper
                else xela_start.RosGripper(
                    setup_files=options.ros_setup, node=options.gripper_node
                ),
                restart_server=lambda: xela_start.restart_xela_server(options.server),
                max_force_n=lambda: xela_start.largest_force_after_start(config),
                no_gripper=args.no_gripper,
                zero_tolerance_n=options.zero_tolerance_n,
                say=lambda message: print(message, file=sys.stderr, flush=True),
            )
            if code or run_plot is None:
                return code
            return run_plot(config)
        if args.command == "plot":
            if not 1 <= args.fps <= 120:
                raise ValueError("fps must be between 1 and 120")
            if not math.isfinite(args.history) or not 0 < args.history <= 60:
                raise ValueError("history must be positive, finite and at most 60 seconds")
            try:
                from robot_hardware.xela.plot import run_plot
            except ModuleNotFoundError as exc:
                raise ModuleNotFoundError(
                    "Install the viewer with `uv sync --all-extras` "
                    "or use the standalone plotting instructions in docs/hardware-setup.md"
                ) from exc
            return run_plot(_config_from_args(args), fps=args.fps, history_s=args.history)
        with connected_stream(_config_from_args(args)) as client:
            if args.command == "status":
                print(json.dumps(stream_frame_json(client.read()), indent=2, allow_nan=False))
            else:
                try:
                    while True:
                        print(
                            json.dumps(stream_frame_json(client.read()), allow_nan=False),
                            flush=True,
                        )
                except KeyboardInterrupt:
                    return 0
    except Exception as exc:
        print(f"{type(exc).__name__}: {exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
