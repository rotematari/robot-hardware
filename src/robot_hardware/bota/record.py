"""Append-only Bota SensONE recordings with rate, interval, noise and temperature summaries."""

from __future__ import annotations

import json
import math
import signal
import threading
import time
from pathlib import Path
from typing import Any

import numpy as np

from robot_hardware.bota.stream import BotaConfig, ReadCancelled, connected_stream, sample_json

AXES = ["fx", "fy", "fz", "tx", "ty", "tz"]


def _stats(rows: list[list[float]]) -> dict[str, Any] | None:
    """Per-axis statistics over rows whose six values are all finite; None if there are none."""
    a = np.asarray(rows, dtype=np.float64).reshape(-1, len(AXES))
    a = a[np.all(np.isfinite(a), axis=1)]
    if not len(a):
        return None
    return {
        "mean": np.round(a.mean(axis=0), 6).tolist(),
        "std": np.round(a.std(axis=0), 6).tolist(),
        "min": np.round(a.min(axis=0), 6).tolist(),
        "max": np.round(a.max(axis=0), 6).tolist(),
    }


def summarize(
    monotonic_ns: list[int], wrenches: list[list[float]], temps: list[float]
) -> dict[str, Any]:
    """Rate, host-seen interval percentiles, per-axis statistics and temperature range."""
    out: dict[str, Any] = {"samples": len(wrenches)}
    if len(monotonic_ns) >= 2:
        t = np.asarray(monotonic_ns, dtype=np.int64)
        dt_us = np.diff(t) / 1e3
        span = (t[-1] - t[0]) / 1e9
        out["rate_hz"] = round((len(t) - 1) / span, 3) if span > 0 else None
        p = np.percentile(dt_us, [1, 5, 50, 95, 99])
        out["interval_us"] = dict(
            zip(["p1", "p5", "p50", "p95", "p99"], np.round(p, 2).tolist(), strict=True)
        )
        out["interval_max_us"] = round(float(dt_us.max()), 2)
        out["gaps_over_2ms"] = int((dt_us > 2000).sum())
    out["wrench_axes"] = AXES
    out["nonfinite_wrench_samples"] = int(
        sum(not all(math.isfinite(v) for v in row) for row in wrenches)
    )
    out["wrench"] = _stats(wrenches)  # finite samples only
    finite = [x for x in temps if math.isfinite(x)]
    out["temperature_C"] = (
        {"min": round(min(finite), 3), "max": round(max(finite), 3)} if finite else None
    )
    return out


def record_stream(
    config: BotaConfig,
    output: str | Path,
    *,
    duration_s: float = 60.0,
    note: str = "",
) -> dict[str, Any]:
    """Record every sensor update to JSONL: metadata line, one line per sample, summary line.

    Existing files are never overwritten. Ctrl-C stops and keeps the samples already
    written; the summary records the status.
    """
    if not math.isfinite(duration_s) or duration_s <= 0:
        raise ValueError("duration must be positive and finite")
    path = Path(output)
    path.parent.mkdir(parents=True, exist_ok=True)
    stamps: list[int] = []
    wrenches: list[list[float]] = []
    temps: list[float] = []
    invalid = 0
    polls = 0
    status, error = "complete", None
    started = time.monotonic()
    with path.open("x", encoding="utf-8", buffering=1024 * 1024) as file:
        metadata = {
            "record_type": "metadata",
            "schema": "bota.recording.v1",
            "created_unix_s": time.time(),
            "interface": config.interface,
            "product_name": config.product_name,
            "serial_number": config.serial_number,
            "sinc_length": config.sinc_length,
            "requested_duration_s": duration_s,
            "note": note,
            "frames": "force/torque applied to the tool side, sensor frame; IMU frame has the same axes",
            "timestamps": "receive_unix_ns / receive_monotonic_ns: host clocks when the sample was first seen; "
            "driver_timestamp_us: driver counter, not a device clock",
            "sampling": "one record per observed change of the wrench or invalid flag (Gen 0 EtherCAT is polled; "
            "two bit-identical consecutive updates are recorded once)",
        }
        file.write(json.dumps(metadata, allow_nan=False) + "\n")
        file.flush()
        stop = threading.Event()
        previous = None
        if threading.current_thread() is threading.main_thread():
            previous = signal.signal(signal.SIGINT, lambda *_: stop.set())
        # The stop-only handler stays installed until the summary is written.
        try:
            client = None
            try:
                with connected_stream(config) as client:
                    started = time.monotonic()
                    deadline = started + duration_s
                    last_flush = started
                    while time.monotonic() < deadline and not stop.is_set():
                        sample = client.read(stop)
                        record = sample_json(sample)
                        record.update(record_type="sample", elapsed_s=time.monotonic() - started)
                        file.write(
                            json.dumps(record, allow_nan=False, separators=(",", ":")) + "\n"
                        )
                        stamps.append(sample.receive_monotonic_ns)
                        wrenches.append(sample.wrench.tolist())
                        temps.append(sample.temperature_c)
                        invalid += int(sample.invalid)
                        now = time.monotonic()
                        if now - last_flush >= 1.0:
                            file.flush()
                            last_flush = now
            except ReadCancelled as exc:
                if notes := getattr(exc, "__notes__", []):  # the driver failed to close
                    status, error = "error", "; ".join(["stopped", *notes])
            except Exception as exc:
                notes = getattr(exc, "__notes__", [])
                status, error = "error", "; ".join([f"{type(exc).__name__}: {exc}", *notes])
            finally:
                if client is not None:
                    polls = client.polls
            if stop.is_set() and status == "complete":
                status = "interrupted"
            if status == "complete" and not stamps:
                status = "empty"
            summary = {
                "record_type": "summary",
                "status": status,
                "error": error,
                "output": str(path),
                "duration_s": round(time.monotonic() - started, 3),
                "polls": polls,
                "invalid_samples": invalid,
                **summarize(stamps, wrenches, temps),
            }
            file.write(json.dumps(summary, allow_nan=False) + "\n")
            file.flush()
        finally:
            if previous is not None:
                signal.signal(signal.SIGINT, previous)
    return summary
