"""Read a Bota SensONE Gen 0 over EtherCAT with Bota's driver.

Run with the venv's Python copy that has raw-socket rights, for example
`.venv/bin/python3.12-ecat -m robot_hardware.bota.cli status --config configs/examples/bota.toml`
(see docs/hardware-setup.md, "Bota SensONE").
"""

from __future__ import annotations

import argparse
import json
import os
import sys
from collections.abc import Iterator, Sequence
from contextlib import contextmanager, suppress
from typing import TextIO

from robot_hardware.bota.stream import BotaConfig, connected_stream, sample_json


def _config_from_args(args: argparse.Namespace) -> BotaConfig:
    if args.config:
        return BotaConfig.from_toml(args.config)
    return BotaConfig(interface=args.interface)


@contextmanager
def _stdout_for_json() -> Iterator[TextIO]:
    """Keep stdout for JSON.

    Bota's C++ driver logs to file descriptor 1, so fd 1 points at stderr while a command
    runs and the JSON goes to a duplicate of the original stdout. Raises OSError if the
    redirection cannot be set up; fd 1 is restored and every duplicate closed on all paths.
    """
    sys.stdout.flush()
    saved = os.dup(1)
    try:
        json_fd = os.dup(saved)
        try:
            out = os.fdopen(json_fd, "w", buffering=1)
        except BaseException:
            os.close(json_fd)
            raise
        try:
            os.dup2(2, 1)
            yield out
        finally:
            # Each step in its own finally: an interrupt in one still restores fd 1.
            try:
                with suppress(OSError):
                    out.close()  # flushes first
            finally:
                try:
                    with suppress(OSError):
                        sys.stdout.flush()
                finally:
                    os.dup2(saved, 1)
    finally:
        os.close(saved)


def main(argv: Sequence[str] | None = None) -> int:
    """Run one command and return zero on success."""
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    status = commands.add_parser("status", help="Start the driver and print one sample")
    stream = commands.add_parser("stream", help="Print JSON samples until interrupted")
    record = commands.add_parser("record", help="Save every sample to JSONL and summarize")
    record.add_argument("--output", required=True, help="New JSONL path (never overwritten)")
    record.add_argument("--duration", type=float, default=60.0, help="Seconds (default: 60)")
    record.add_argument("--note", default="", help="Free-text description of the trial")
    settings = commands.add_parser(
        "settings", help="Read the sensor's stored settings (SDO, read-only)"
    )
    calib = commands.add_parser(
        "calibration-on", help="Store 'calibration matrix active' in the sensor (N/Nm output)"
    )
    calib.add_argument(
        "--yes", action="store_true", help="Required: this writes the sensor's memory"
    )
    for sub in (status, stream, record, settings, calib):
        where = sub.add_mutually_exclusive_group(required=True)
        where.add_argument("--config", help="TOML file with a [bota] table")
        where.add_argument("--interface", help="EtherCAT network interface name")
    args = parser.parse_args(argv)

    try:
        with _stdout_for_json() as out:
            return _run(args, out)
    except Exception as exc:
        print(f"{type(exc).__name__}: {exc}", file=sys.stderr)
        return 1


def _run(args: argparse.Namespace, out: TextIO) -> int:
    """Run the parsed command, writing JSON to `out`."""
    config = _config_from_args(args)
    if args.command in ("settings", "calibration-on"):
        from robot_hardware.bota import settings as sdo

        if args.command == "calibration-on" and not args.yes:
            raise ValueError("calibration-on writes the sensor's stored settings; pass --yes")
        with sdo.preop_slave(config.interface) as slave:
            if args.command == "settings":
                result = {**sdo.read_identity(slave), **sdo.read_settings(slave)}
            else:
                identity = sdo.check_identity(slave, config.product_name, config.serial_number)
                stored = sdo.store_calibration_on(slave, lambda: sdo.restart_slave(slave))
                result = {**identity, **stored}
        print(json.dumps(result, indent=2), file=out)
        return 0
    if args.command == "record":
        from robot_hardware.bota.record import record_stream

        print(
            f"Recording {args.duration:g} s to {args.output}. Ctrl-C stops and saves.",
            file=sys.stderr,
            flush=True,
        )
        summary = record_stream(config, args.output, duration_s=args.duration, note=args.note)
        print(json.dumps(summary, indent=2, allow_nan=False), file=out)
        return 0 if summary["status"] in ("complete", "interrupted") and summary["samples"] else 1
    with connected_stream(config) as client:
        if args.command == "status":
            print(json.dumps(sample_json(client.read()), indent=2, allow_nan=False), file=out)
        else:
            try:
                while True:
                    print(
                        json.dumps(sample_json(client.read()), allow_nan=False),
                        file=out,
                        flush=True,
                    )
            except KeyboardInterrupt:
                return 0
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
