"""List GelSight Mini devices, print snapshots, or open a live RGB viewer."""

from __future__ import annotations

import argparse
import json
import sys
from collections.abc import Sequence
from pathlib import Path

from robot_hardware.gelsight.camera import (
    GelSightConfig,
    connected_stream,
    list_video_nodes,
    snapshot_json,
)


def _config_from_args(args: argparse.Namespace) -> GelSightConfig:
    """Load capture settings from the configured YAML file."""
    return GelSightConfig.from_yaml(args.config) if args.config else GelSightConfig()


def main(argv: Sequence[str] | None = None) -> int:
    """Read GelSight Mini snapshots and return zero on success."""
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    commands.add_parser("ports", help="List /dev/v4l/by-id nodes without opening cameras")
    status = commands.add_parser("status", help="Connect and print one multi-camera snapshot")
    stream = commands.add_parser("stream", help="Print JSON snapshots until interrupted")
    plot = commands.add_parser("plot", help="Open live RGB views for every camera")
    liveview = commands.add_parser(
        "liveview",
        help="Open the authored Kivy viewer using pinned gsrobotics capture",
    )
    for subparser in (status, stream, plot, liveview):
        subparser.add_argument(
            "--config",
            default=None,
            help="YAML settings; otherwise use built-in capture defaults",
        )
    args = parser.parse_args(argv)

    try:
        if args.command == "ports":
            result = [{"device": path, "name": Path(path).name} for path in list_video_nodes()]
            print(json.dumps(result, indent=2, allow_nan=False))
            return 0
        if args.command == "plot":
            try:
                from robot_hardware.gelsight.plot import run_plot
            except ModuleNotFoundError as exc:
                raise ModuleNotFoundError(
                    "Install the viewer with `uv sync --all-extras` "
                    "or use the standalone plotting instructions in docs/hardware-setup.md"
                ) from exc
            return run_plot(_config_from_args(args))
        if args.command == "liveview":
            from robot_hardware.gelsight.gs_liveview import run_liveview

            try:
                return run_liveview(_config_from_args(args))
            except ModuleNotFoundError as exc:
                raise ModuleNotFoundError(
                    "Install the gsrobotics liveview with "
                    "`uv sync --locked --extra gelsight --group gsrobotics`"
                ) from exc
        with connected_stream(_config_from_args(args)) as client:
            if args.command == "status":
                print(json.dumps(snapshot_json(client.read()), indent=2, allow_nan=False))
            else:
                try:
                    while True:
                        print(
                            json.dumps(snapshot_json(client.read()), allow_nan=False),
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
